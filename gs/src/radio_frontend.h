#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <pthread.h>

#include <thread>
#include <vector>

#include <libusb.h>

#include "body_queue.h"
#include "card_scan.h"
#include "dot11.h"
#include "link_card.h"
#include "logger.h"
#include "own_air.h"
#include "scout_radio.h"
#include "usb_late.h"
#include "mabur/uplink_slot.h"
#include <mutex>
#include <optional>

// Forward declarations for devourer types
class WiFiDriver;
class IRtlRadio;
struct Packet;

namespace devourer {
class UsbDeviceLock;
}

namespace maburgs {

// Default VID:PID scan list for an unqualified Cfg (usb_pid == 0): the
// Realtek chips this project has ever shipped with. Lives here, not in the
// .cpp, so usb_id_matches() below (and the web page's device chooser) can
// see it.
inline constexpr uint16_t kScanPids[] = {0xa81a, 0x881a, 0x8812};

class RadioFrontend : public LinkCard {
 public:
  struct UsbId { uint16_t vid, pid; };
  struct Cfg {
    uint16_t usb_vid = 0x0bda;
    uint16_t usb_pid = 0;      // 0 = scan {0xa81a,0x881a,0x8812}
    int index = 0;             // ordinal among matching devices
    uint8_t channel = 149;
    // RX width: 20, or 40 (channel is the primary 20; the secondary is the
    // standard pairing, mabur::ht40_offset). radio.width for link cards; the
    // boot scout card starts at 20 and joins at 40 via set_width().
    uint8_t width_mhz = 20;
    uint8_t card_id = 0;
    // Set by the startup scan (card_scan.h): open the device at this
    // physical port instead of the index-th VID/PID match. Survives the
    // card re-enumerating at a new bus address, which the ordinal does not.
    bool by_port = false;
    ScannedCard port;
    // Non-empty: the device is the index-th whose VID:PID is in this list
    // (the web page's chooser list). usb_vid/usb_pid/by_port are then
    // ignored.
    std::vector<UsbId> ids;
    // Collect the USB lateness gauge (take_usb_late). Off on maburgs: a
    // mutexed push per CRC-good frame on the RX thread the GS has no
    // consumer for.
    bool usb_late_gauge = false;
    // > 0: unpack + CRC-check video bodies of that SBI stream (0 base,
    // 1 enhance) on this card's RX thread with this block payload
    // (UepDecoder::block_payload), so the core loop does not do it for
    // every card's copy in series. 0 = leave it to the decoder.
    std::array<int, 2> sbi_block_payload{0, 0};
    // radio.fast_hop_at_80 / batched_tune / lean_width / lean_verify
    // (config.h).
    bool fast_hop_at_80 = false;
    bool batched_tune = true;
    bool lean_width = false;
    bool lean_verify = true;
    bool spur_ext = false;    // radio.spur_ext: devourer's 5880 MHz notch (8822E)
    int switch_rt_prio = 0;   // radio.switch_rt_prio (mabur/rt_boost.h)
    // [slot] (config.h SlotGsCfg): uplink-slot experiment. enable = learn
    // the drone's beacon grid and program VO (AIFS, no backoff, lifetime)
    // at bring-up.
    bool slot_enable = false;
    int slot_interval_tu = 49;
    int slot_aim_us = 1250;
    int slot_lead_us = 1500;
    int slot_lifetime_us = 1000;
    int slot_vo_aifs_us = 30;
    int slot_lock_timeout_ms = 1000;
  };

  RadioFrontend(Cfg cfg, BodyQueue& out);
  ~RadioFrontend();                               // stop() if running
  bool open_and_start() override;                 // full bring-up; false on any failure
  void stop() override;                           // StopRxLoop + join + release usb
  // Why the last open_and_start() returned false: "libusb_init", "no
  // device", "claim failed rc=<n>", "unsupported chip". Empty after a
  // success.
  const std::string& open_error() const { return open_error_; }
  void take_usb_late(int64_t& p99_us, int64_t& max_us);   // zeros unless usb_late_gauge
  bool ready() const override;                    // InitWrite completed
  bool alive() const override;                    // RX loop thread still running
  uint64_t rx_frames() const override;
  uint64_t tx_frames() const override;  // control frames handed to the radio OK
  uint64_t tx_fail() const override;    // send_control calls that returned false
  uint64_t foreign() const override;   // CRC-clean frames dropped by the SA filter
  bool send_control(const std::vector<uint8_t>& body) override;  // false pre-ready/on error
  // Uplink slot (link_card.h). Thread-safe: the RX thread feeds the grid,
  // the core loop asks, the slot sender thread sends.
  std::optional<uint64_t> slot_submit_us(uint64_t now_us) const override;
  bool send_control_slot(const std::vector<uint8_t>& body) override;
  std::string slot_report() override;
  bool can_scout() const override { return true; }

  // ScoutRadio interface: the scout thread's control plane on this card.
  // FastRetune, or at 80 MHz (or a 40 MHz pair-side change) the full
  // channel set via FastSetChannel unless cfg.fast_hop_at_80; false
  // pre-ready.
  bool retune(uint8_t ch) override;
  // Full channel set (FastSetChannel: batched with cfg.batched_tune, else
  // devourer's plain SetMonitorChannel path) to `ch` at `width_mhz`
  // (20|40|80; at 80 ch is the primary, any 20 of its block): the boot
  // scout card joining the 40 MHz link once the pick freezes (docs/bw40.md
  // "Boot scan scores every half"), and the per-rung width switches
  // (width_policy.h). False when the width has no channel there (nothing
  // recorded) or pre-ready -- the width is then still recorded as desired,
  // so the next open_and_start() comes up at it (width_resync.h).
  bool set_width(uint8_t ch, uint8_t width_mhz) override;
  uint8_t width() const override { return width_.load(std::memory_order_acquire); }  // current/desired RX width
  uint8_t max_width() const override { return 80; }
  bool retune_width(uint8_t ch, uint8_t width_mhz) override { return set_width(ch, width_mhz); }
  ScoutEnergy read_energy(bool with_nhm) override;  // GetRxEnergy -> ScoutEnergy
  ScoutEnergy read_energy_scout() override;         // GetRxEnergyScout -> ScoutEnergy
  ScoutFrames frames() const override {
    return ScoutFrames{own_.load(std::memory_order_relaxed), foreign_.load(std::memory_order_relaxed),
                       own_air_us_.load(std::memory_order_relaxed)};
  }
  bool arm_nhm_busy(uint16_t period_4us) override;  // arms the card's NHM window
  NhmBusyRead read_nhm_busy() override;
  // Debug: the chip's programmed central channel (RF18 readback), -1 if unknown.
  int tuned_central() override;              // reads it back
  CardCaps caps() const override { return caps_; }            // filled in open_and_start() after InitWrite
  uint8_t channel() const override { return channel_.load(std::memory_order_acquire); }  // last channel handed to InitWrite/retune

 private:
  // The last FastSetChannel's devourer breakdown to stderr (chset_stats.h).
  std::vector<pthread_t> switch_threads_();   // for mabur::RtBoost
  // rt_note: the switch boost's note (mabur/rt_boost.h), "" when off.
  void log_set_stats_(const char* what, uint8_t from, uint8_t to, const char* rt_note);
  void on_packet(const Packet& pkt);

  // rx_pace gauge (usb-feed probe, docs/findings/2026-08-31-dq-spike.md
  // §16): per
  // accepted body, the inter-arrival delta on TWO clocks — the chip's RX TSF
  // (RxAtrib.tsfl, µs at the antenna, upstream of ALL host processing) and
  // this host's mono_us stamp. Whichever clock carries the ~360 µs/body
  // spacing names the pace-setter (air/drone vs GS host). Pump-thread-owned
  // (one RadioFrontend per card), reported to stderr every 5 s. Deltas
  // > 5 ms are inter-burst gaps, counted but not folded into the hists.
  static constexpr int kPaceBuckets = 9;
  uint64_t rp_last_mono_ = 0;
  uint32_t rp_last_tsfl_ = 0;
  uint64_t rp_n_ = 0, rp_gaps_ = 0;
  uint64_t rp_tsfl_sum_ = 0, rp_host_sum_ = 0;
  uint64_t rp_tsfl_hist_[kPaceBuckets] = {};
  uint64_t rp_host_hist_[kPaceBuckets] = {};
  uint64_t rp_last_report_us_ = 0;

  Cfg cfg_;
  BodyQueue& out_;
  std::shared_ptr<Logger> logger_;
  libusb_context* usb_ctx_ = nullptr;
  libusb_device_handle* handle_ = nullptr;
  std::shared_ptr<WiFiDriver> driver_;
  std::shared_ptr<IRtlRadio> device_;
  std::thread rx_thread_;
  std::atomic<bool> ready_{false};
  std::atomic<bool> alive_{false};
  std::atomic<uint64_t> rx_frames_{0};
  std::atomic<uint64_t> foreign_{0};
  std::atomic<uint64_t> tx_frames_{0};
  std::atomic<uint64_t> tx_fail_{0};
  uint16_t tx_seq_ = 0;
  // Sends come from the core loop and (uplink slot) the slot sender thread.
  std::mutex tx_mu_;
  // Uplink slot: the drone's beacon grid in this card's TSF (RX thread
  // feeds, others read; slot_mu_). slot_unwrap_ is RX-thread only.
  mutable std::mutex slot_mu_;
  mabur::slot::Grid slot_grid_{49};
  mabur::slot::TsfUnwrap slot_unwrap_;
  bool slot_vo_ok_ = false;          // VO programmed at bring-up
  std::atomic<uint64_t> slot_sent_{0};
  std::shared_ptr<devourer::UsbDeviceLock> usb_lock_;
  std::atomic<uint64_t> own_{0};
  // Own video airtime: published copy of
  // own_air_'s running total. own_air_ itself is RX-thread only.
  std::atomic<uint64_t> own_air_us_{0};
  OwnAirAcc own_air_;
  std::atomic<uint8_t> channel_{0};
  // RX width the card is tuned to, or will InitWrite at on the next open
  // (set_width() records it even pre-ready). Seeded from cfg_.width_mhz.
  std::atomic<uint8_t> width_{20};
  // What on_packet() stamps RxBody::rx_channel with: the channel this card
  // is KNOWN to have been tuned to when the frame arrived. Distinct from
  // channel_ (the commanded position, published after FastRetune returns)
  // because it is cleared to 0 BEFORE the retune starts, so every frame
  // delivered across the retune reads "unknown" rather than being
  // attributed to either side of it. Nothing but the stamp reads it, so
  // channel()'s existing readers are unaffected.
  std::atomic<uint8_t> rx_channel_{0};
  CardCaps caps_;
  std::string open_error_;
  UsbLate late_;
};

// pure, testable without libusb
inline bool usb_id_matches(const RadioFrontend::Cfg& c, uint16_t vid, uint16_t pid) {
  if (!c.ids.empty()) {
    for (const auto& id : c.ids) if (id.vid == vid && id.pid == pid) return true;
    return false;
  }
  if (vid != c.usb_vid) return false;
  if (c.usb_pid != 0) return pid == c.usb_pid;
  for (uint16_t p : kScanPids) if (pid == p) return true;
  return false;
}

}  // namespace maburgs
