#pragma once
// PHY-status hunt log (`[physts_hunt]`, experiment): one line per drone
// frame on every card with the raw 32-byte Jaguar3 PHY-status report, so
// devourer's tools/physts_hunt.py can look for a field that moves before
// frames fail. One card (`card`) is switched to another report page
// (devourer DeviceConfig::Rx::physts_page); the others stay on page 1 and
// give the baseline on the same frames. Data only: nothing here acts on the
// link.
//
// Threads:
//   - push()    : every card's RX thread (RadioFrontend::on_packet). A
//                 push_back under a mutex; past kMaxPending the record is
//                 dropped and counted, so a slow disk never stalls RX. A
//                 no-op until set_dir(): the cards start before maburgs
//                 knows its debug-log session directory, and the object is
//                 built before them so it outlives them.
//   - service() : the writer thread ("mbr-physts", nice 19), or a test. The
//                 only code that opens, writes or syncs the file.
//
// The file is `<dir>/physts.log` in the debug-log session directory,
// opened for append (a rejoined session gets a second header line). It is
// synced every kSyncMs and closed for good once this run wrote max_mb.
//
// Format (`physts 1`, space separated):
//   physts 1 card=<hunt card> page=<spec> max_mb=<n>        # first line
//   F <t_us> <card> <crc> <rate> <bw> <len> <ch> <raw hex>
//   D <t_us> <dropped_total>                                # when drops grew
//   X <t_us> cap                                            # last line at max_mb
// t_us is the steady clock in µs, the same clock ctl.log's t_ms counts in
// ms, so the two line up directly. crc 1 = FCS failed. rate/bw are devourer's
// RxAtrib data_rate/bw; ch the channel the card was tuned to. The report's
// page is the low nibble of its first byte.
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace maburgs {

struct PhystsSample {
  uint64_t t_us = 0;
  uint16_t rate = 0;
  uint16_t len = 0;
  uint8_t card = 0;
  uint8_t crc = 0;
  uint8_t bw = 0;
  uint8_t ch = 0;
  uint8_t raw_len = 0;
  uint8_t raw[32] = {};
};

class PhystsLog {
 public:
  static constexpr size_t kMaxPending = 32768;  // ~10 s of two cards' frames
  static constexpr int kSyncMs = 2000;

  PhystsLog(int hunt_card, std::string page, int max_mb);
  ~PhystsLog();
  PhystsLog(const PhystsLog&) = delete;
  PhystsLog& operator=(const PhystsLog&) = delete;

  // Arms the log: frames pushed from now on go to <dir>/physts.log. Once,
  // before start_thread().
  void set_dir(const std::string& dir);
  void start_thread();
  void shutdown();  // drains, syncs and closes; idempotent

  void push(const PhystsSample& s);
  // One writer iteration at now_ms: opens the file if not yet, writes what
  // is pending, syncs every kSyncMs. True if it wrote.
  bool service(uint64_t now_ms);

  uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  const std::string& path() const { return path_; }
  bool capped() const { return capped_; }

 private:
  bool try_open();
  void write_line(const char* s, size_t n);
  void sync_now();

  std::string dir_, page_;
  int hunt_card_, max_mb_;

  std::mutex mx_;
  std::condition_variable cv_;
  std::vector<PhystsSample> pending_;
  bool quit_ = false;
  std::atomic<bool> armed_{false};
  std::atomic<uint64_t> dropped_{0};

  // Writer side only.
  std::thread thr_;
  bool shut_ = false;
  std::FILE* f_ = nullptr;
  std::string path_;
  uint64_t bytes_ = 0;
  bool capped_ = false;
  bool open_failed_ = false;
  uint64_t last_sync_ms_ = 0;
  uint64_t last_t_us_ = 0;
  uint64_t dropped_logged_ = 0;
  bool dirty_ = false;
};

// The hunt card's SNR/EVM while its PHY status is on another page. devourer
// fills SNR/EVM only from page 1 and leaves 0 otherwise; fed into the
// per-card EMAs, those zeros would read as a dying card. Page 1 refreshes
// the hold; page 4 carries the same per-path EVM/SNR at page 1's offsets
// (vendor phy_sts_rpt_jgr3_type4) and is read directly; any other OFDM page
// gets the last held values (none before the first page 1/4 frame). CCK
// (page 0) and frames without a report are left alone.
struct PhyHold {
  bool have = false;
  int8_t snr[2] = {0, 0};
  int8_t evm[2] = {0, 0};
};

inline void physts_hold(const uint8_t* raw, uint8_t raw_len, PhyHold& h, int8_t snr[2],
                        int8_t evm[2]) {
  if (raw == nullptr || raw_len < 28) return;
  const uint8_t page = raw[0] & 0x0F;
  if (page == 0) return;
  if (page == 4) {
    evm[0] = static_cast<int8_t>(raw[16]);
    evm[1] = static_cast<int8_t>(raw[17]);
    snr[0] = static_cast<int8_t>(raw[24]);
    snr[1] = static_cast<int8_t>(raw[25]);
  }
  if (page == 1 || page == 4) {
    h.have = true;
    for (int i = 0; i < 2; ++i) {
      h.snr[i] = snr[i];
      h.evm[i] = evm[i];
    }
    return;
  }
  if (!h.have) return;
  for (int i = 0; i < 2; ++i) {
    snr[i] = h.snr[i];
    evm[i] = h.evm[i];
  }
}

}  // namespace maburgs
