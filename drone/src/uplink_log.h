#pragma once
// Per-frame uplink log (`[uplink_log]`): one line for every CRC-clean RC
// frame the drone hears from the GS, with that frame's per-chain RSSI/SNR,
// so a replay can ask whether the uplink sees a fade before the GS's verdict
// reaches the drone. Data only: nothing here acts on the link.
//
// Threads:
//   - push()    : the RX thread (rx_callback). Copies one small record under
//                 a mutex held for a push_back; never touches the card. When
//                 the pending batch is full the record is dropped and
//                 counted, so a stalled card never stalls RX.
//   - service() : the writer thread ("mbr-uplog", nice 19), or a test. The
//                 only code that opens, writes or syncs the file.
//
// The file is `<dir>/uplink-NNNN.log`, one past the highest index already
// in `dir`, opened only while `dir` is a mount point in /proc/mounts (a
// missing card never writes into the root filesystem). It is synced every
// kSyncMs so a power cut at landing loses at most that much, and closed for
// good once it reaches max_mb.
//
// Format (`uplinklog 1`, space separated, one record per line):
//   uplinklog 1 dir=<dir> max_mb=<n>                       # first line
//   U <t_us> <type> <seq> <prof> <rssi_a> <rssi_b> <snr_a> <snr_b> <rate> <bw> <tuned_w> <ch>
//   D <t_us> <dropped_total>                               # when drops grew
//   X <t_us> cap                                           # last line at max_mb
// t_us is the drone's steady clock, from the first record. type is the RC
// frame type (rc_proto.h T_*). seq and prof are the RCF's seq and profile
// (the rung the GS commands), "-" for other types: prof edges line up with
// the GS ctl.log's E lines, which gives the clock offset between the two
// logs. rate/bw are the frame's own (devourer RxAtrib), tuned_w/ch the
// drone radio's width and channel when it arrived.
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "config.h"

namespace mabur {

struct UplinkSample {
  uint64_t t_us = 0;
  uint8_t type = 0;
  bool rcf = false;     // seq/prof are valid
  uint16_t seq = 0;
  uint8_t prof = 0;
  uint8_t rssi[2] = {0, 0};
  int8_t snr[2] = {0, 0};
  uint16_t rate = 0;
  uint8_t bw = 0;
  uint8_t tuned_w = 0;
  uint8_t ch = 0;
};

struct UplinkLogPaths {
  std::string mounts = "/proc/mounts";
};

class UplinkLog {
 public:
  static constexpr size_t kMaxPending = 4096;  // ~70 s of RCFs at 60/s
  static constexpr int kSyncMs = 2000;

  explicit UplinkLog(const UplinkLogCfg& cfg, UplinkLogPaths paths = {});
  ~UplinkLog();
  UplinkLog(const UplinkLog&) = delete;
  UplinkLog& operator=(const UplinkLog&) = delete;

  void start_thread();
  void shutdown();  // drains, syncs and closes; idempotent

  void push(const UplinkSample& s);
  // One writer iteration at now_ms (steady clock): opens the file when it
  // can, writes what is pending, syncs every kSyncMs. True if it wrote.
  bool service(uint64_t now_ms);

  uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  const std::string& path() const { return path_; }  // writer/test thread
  bool capped() const { return capped_; }             // writer/test thread

 private:
  bool try_open();
  void write_line(const char* s, size_t n);
  void sync_now();

  UplinkLogCfg cfg_;
  UplinkLogPaths paths_;

  std::mutex mx_;
  std::condition_variable cv_;
  std::vector<UplinkSample> pending_;
  bool quit_ = false;
  std::atomic<uint64_t> dropped_{0};

  // Writer side only.
  std::thread thr_;
  bool shut_ = false;
  std::FILE* f_ = nullptr;
  std::string path_;
  uint64_t bytes_ = 0;
  bool capped_ = false;
  bool t0_set_ = false;
  uint64_t t0_us_ = 0;
  uint64_t last_sync_ms_ = 0;
  uint64_t last_open_try_ms_ = 0;
  bool open_tried_ = false;
  uint64_t dropped_logged_ = 0;
  bool dirty_ = false;
};

}  // namespace mabur
