#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "mtest.h"
#include "uplink_log.h"

using namespace mabur;
namespace fs = std::filesystem;

namespace {

// A card directory and a fake /proc/mounts under the scratch dir.
struct Tree {
  fs::path base;
  UplinkLogCfg cfg;
  UplinkLogPaths paths;
  explicit Tree(bool mounted = true) {
    static int n = 0;
    base = fs::path(MABUR_TEST_SCRATCH_DIR) /
           ("uplog_" + std::to_string(::getpid()) + "_" + std::to_string(n++));
    fs::remove_all(base);
    fs::create_directories(base / "card");
    cfg.enable = true;
    cfg.dir = (base / "card").string();
    paths.mounts = (base / "mounts").string();
    set_mounted(mounted);
  }
  ~Tree() { fs::remove_all(base); }
  void set_mounted(bool m) {
    std::ofstream f(paths.mounts);
    f << "/dev/root / squashfs ro 0 0\n";
    if (m) f << "/dev/mmcblk0p1 " << cfg.dir << " vfat rw 0 0\n";
  }
};

std::vector<std::string> lines_of(const std::string& path) {
  std::ifstream f(path);
  std::vector<std::string> out;
  std::string l;
  while (std::getline(f, l)) out.push_back(l);
  return out;
}

UplinkSample rcf(uint64_t t_us, uint16_t seq, uint8_t prof, uint8_t ra, uint8_t rb) {
  UplinkSample s;
  s.t_us = t_us;
  s.type = 1;
  s.rcf = true;
  s.seq = seq;
  s.prof = prof;
  s.rssi[0] = ra;
  s.rssi[1] = rb;
  s.snr[0] = 30;
  s.snr[1] = -2;
  s.rate = 0x80;
  s.bw = 0;
  s.tuned_w = 20;
  s.ch = 132;
  return s;
}

}  // namespace

TEST(writes_header_and_one_line_per_frame_from_t0) {
  Tree t;
  UplinkLog log(t.cfg, t.paths);
  log.push(rcf(5'000'000, 7, 3, 60, 55));
  UplinkSample tel;
  tel.t_us = 5'020'000;
  tel.type = 4;
  log.push(tel);
  CHECK(log.service(0));
  log.shutdown();
  REQUIRE(!log.path().empty());
  CHECK(fs::path(log.path()).filename() == "uplink-0000.log");
  const auto l = lines_of(log.path());
  REQUIRE(l.size() == 3);
  CHECK(l[0].rfind("uplinklog 1 dir=", 0) == 0);
  CHECK(l[1] == "U 0 1 7 3 60 55 30 -2 128 0 20 132");
  CHECK(l[2] == "U 20000 4 - - 0 0 0 0 0 0 0 0");
}

TEST(nothing_is_written_until_the_card_is_mounted_and_nothing_is_lost) {
  Tree t(/*mounted=*/false);
  UplinkLog log(t.cfg, t.paths);
  log.push(rcf(1, 1, 0, 50, 50));
  CHECK(!log.service(0));
  CHECK(log.path().empty());
  CHECK(fs::is_empty(t.cfg.dir));
  // Mounted later: the next retry (a second on) opens the file.
  t.set_mounted(true);
  log.push(rcf(2, 2, 0, 50, 50));
  CHECK(!log.service(500));
  CHECK(log.service(1000));
  CHECK(!log.path().empty());
  log.shutdown();
  // Both samples waited for the card: header + 2 lines.
  CHECK(lines_of(log.path()).size() == 3);
}

TEST(index_is_one_past_the_highest_on_the_card) {
  Tree t;
  std::ofstream(fs::path(t.cfg.dir) / "uplink-0004.log") << "old\n";
  std::ofstream(fs::path(t.cfg.dir) / "record-0009.mp4") << "x";
  UplinkLog log(t.cfg, t.paths);
  log.push(rcf(1, 1, 0, 50, 50));
  log.service(0);
  CHECK(fs::path(log.path()).filename() == "uplink-0005.log");
}

TEST(stops_at_max_mb_with_a_cap_line) {
  Tree t;
  t.cfg.max_mb = 1;
  UplinkLog log(t.cfg, t.paths);
  uint64_t tus = 0;
  for (int round = 0; round < 40; ++round) {
    for (int i = 0; i < 1000; ++i) log.push(rcf(tus += 16667, static_cast<uint16_t>(i), 2, 60, 60));
    log.service(static_cast<uint64_t>(round) * 1000);
  }
  CHECK(log.capped());
  log.shutdown();
  const auto l = lines_of(log.path());
  REQUIRE(!l.empty());
  CHECK(l.back().rfind("X ", 0) == 0);
  CHECK(fs::file_size(log.path()) < 1024 * 1024 + 200);
}

TEST(a_full_batch_drops_and_logs_the_count) {
  Tree t;
  UplinkLog log(t.cfg, t.paths);
  for (size_t i = 0; i < UplinkLog::kMaxPending + 5; ++i) log.push(rcf(i, 0, 0, 1, 1));
  CHECK(log.dropped() == 5);
  log.service(0);
  log.shutdown();
  const auto l = lines_of(log.path());
  REQUIRE(!l.empty());
  CHECK(l.back().rfind("D ", 0) == 0);
  CHECK(l.back().substr(l.back().rfind(' ') + 1) == "5");
}

MTEST_MAIN
