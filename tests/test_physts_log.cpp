#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "mtest.h"
#include "physts_log.h"

using namespace maburgs;
namespace fs = std::filesystem;

namespace {

fs::path scratch() {
  static int n = 0;
  fs::path p = fs::path(MABUR_TEST_SCRATCH_DIR) /
               ("physts_" + std::to_string(::getpid()) + "_" + std::to_string(n++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

std::vector<std::string> lines(const std::string& path) {
  std::ifstream f(path);
  std::vector<std::string> v;
  for (std::string l; std::getline(f, l);) v.push_back(l);
  return v;
}

PhystsSample sample(uint64_t t, uint8_t card, uint8_t crc, uint8_t page) {
  PhystsSample s;
  s.t_us = t;
  s.card = card;
  s.crc = crc;
  s.rate = 15;
  s.bw = 0;
  s.len = 1400;
  s.ch = 149;
  s.raw_len = 32;
  for (int i = 0; i < 32; ++i) s.raw[i] = static_cast<uint8_t>(i);
  s.raw[0] = page;
  return s;
}

}  // namespace

TEST(nothing_is_kept_before_set_dir) {
  const fs::path d = scratch();
  PhystsLog log(1, "auto:0x1e", 8);
  log.push(sample(1, 0, 0, 1));
  CHECK(!log.service(0));
  log.set_dir(d.string());
  log.push(sample(2, 1, 1, 2));
  CHECK(log.service(0));
  log.shutdown();
  const auto l = lines((d / "physts.log").string());
  CHECK(l.size() == 2);
  CHECK(l[0] == "physts 1 card=1 page=auto:0x1e max_mb=8");
  CHECK(l[1] ==
        "F 2 1 1 15 0 1400 149 "
        "020102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
  CHECK(log.dropped() == 0);
  fs::remove_all(d);
}

TEST(stops_at_max_mb_with_a_cap_line) {
  const fs::path d = scratch();
  PhystsLog log(0, "2", 1);
  log.set_dir(d.string());
  // ~110 bytes a line: 1 MiB is ~9.5k lines, so 12k crosses it.
  for (int round = 0; round < 3; ++round) {
    for (int i = 0; i < 4000; ++i) log.push(sample(static_cast<uint64_t>(round * 4000 + i), 0, 0, 2));
    log.service(static_cast<uint64_t>(round));
  }
  CHECK(log.capped());
  log.shutdown();
  const auto l = lines((d / "physts.log").string());
  CHECK(!l.empty() && l.back().rfind("X ", 0) == 0 && l.back().find(" cap") != std::string::npos);
  CHECK(fs::file_size(d / "physts.log") < 1024 * 1024 + 256);
  fs::remove_all(d);
}

TEST(drops_are_counted_and_logged) {
  const fs::path d = scratch();
  PhystsLog log(1, "4", 8);
  log.set_dir(d.string());
  for (size_t i = 0; i < PhystsLog::kMaxPending + 5; ++i) log.push(sample(i, 0, 0, 4));
  CHECK(log.dropped() == 5);
  log.service(0);
  log.shutdown();
  const auto l = lines((d / "physts.log").string());
  CHECK(l.back().rfind("D ", 0) == 0 && l.back().find(" 5") != std::string::npos);
  fs::remove_all(d);
}

TEST(hold_keeps_snr_evm_across_other_pages) {
  PhyHold h;
  uint8_t r[32] = {};
  int8_t snr[2], evm[2];
  // A page-2 frame before any page 1/4: left as devourer filled it (0).
  r[0] = 2;
  snr[0] = snr[1] = evm[0] = evm[1] = 0;
  physts_hold(r, 32, h, snr, evm);
  CHECK(snr[0] == 0 && !h.have);
  // Page 1: devourer's values pass and become the hold.
  r[0] = 1;
  snr[0] = 40; snr[1] = 36; evm[0] = -50; evm[1] = -44;
  physts_hold(r, 32, h, snr, evm);
  CHECK(h.have && h.snr[0] == 40 && h.evm[1] == -44);
  // Page 2: zeros from devourer are replaced by the hold.
  r[0] = 2;
  snr[0] = snr[1] = evm[0] = evm[1] = 0;
  physts_hold(r, 32, h, snr, evm);
  CHECK(snr[0] == 40 && snr[1] == 36 && evm[0] == -50 && evm[1] == -44);
  // Page 4: read from the report at page 1's offsets and held.
  r[0] = 4;
  r[16] = static_cast<uint8_t>(-30); r[17] = static_cast<uint8_t>(-28);
  r[24] = 20; r[25] = 18;
  snr[0] = snr[1] = evm[0] = evm[1] = 0;
  physts_hold(r, 32, h, snr, evm);
  CHECK(snr[0] == 20 && snr[1] == 18 && evm[0] == -30 && evm[1] == -28);
  CHECK(h.snr[0] == 20);
  // CCK and a missing report are left alone.
  r[0] = 0;
  snr[0] = 7;
  physts_hold(r, 32, h, snr, evm);
  CHECK(snr[0] == 7);
  physts_hold(nullptr, 0, h, snr, evm);
  CHECK(snr[0] == 7);
}

MTEST_MAIN
