#pragma once
// LinkCard: what main.cpp drives on every radio card, USB (RadioFrontend)
// or CPE510 relay (RemoteCard).
// ScoutRadio supplies retune()/retune_width()/read_energy*()/frames()/nhm.
#include <cstdint>
#include <optional>
#include <vector>

#include "relay_stats.h"
#include "scout_radio.h"
#include "sweep_types.h"

namespace maburgs {

class LinkCard : public ScoutRadio {
 public:
  // lifecycle
  virtual bool open_and_start() = 0;
  virtual void stop() = 0;
  virtual bool ready() const = 0;
  virtual bool alive() const = 0;
  virtual CardCaps caps() const = 0;
  // One call per core-loop pass. RadioFrontend: nothing to do.
  virtual void tick(uint64_t now_ms) { (void)now_ms; }
  // rx
  virtual uint64_t rx_frames() const = 0;
  virtual uint64_t foreign() const = 0;
  // tx
  virtual bool send_control(const std::vector<uint8_t>& body) = 0;
  // Uplink-slot experiment (mabur/uplink_slot.h): host time (mono us) at
  // which to hand an RCF to this card so it airs in the drone's next TBTT
  // hold, or nullopt (no locked grid on this card / not supported). The
  // send itself goes on the VO queue.
  virtual std::optional<uint64_t> slot_submit_us(uint64_t now_us) const {
    (void)now_us;
    return std::nullopt;
  }
  virtual bool send_control_slot(const std::vector<uint8_t>& body) { return send_control(body); }
  // One stderr line about the slot state, "" when none.
  virtual std::string slot_report() { return ""; }
  virtual uint64_t tx_frames() const = 0;
  virtual uint64_t tx_fail() const = 0;
  // tuning; false = not applied, caller keeps its old cur_ch
  virtual bool set_width(uint8_t ch, uint8_t width_mhz) = 0;
  virtual uint8_t channel() const = 0;
  virtual uint8_t width() const = 0;
  // Widest RX tuning this card can take: 80 for the USB 8812EU cards
  // (VHT80), 40 for anything else (a CPE510 relay is 11n). width_policy.h
  // widens only cards that can.
  virtual uint8_t max_width() const { return 40; }
  virtual int tuned_central() = 0;   // -1 unknown
  // Energy reads exist (FA/CCA/NHM): may serve as boot or in-flight scout.
  virtual bool can_scout() const = 0;
  virtual std::optional<RelayStatsIn> relay_stats() const { return std::nullopt; }
  // Relay sweep (mabur-relay v4 SCAN):
  // the card surveys a channel list itself and reports later -- an async
  // burst, unlike ScoutRadio's synchronous dwells. USB cards: unsupported.
  // read_survey_window(): op-channel airtime over the span since the
  // previous call (relay SURVEY); invalid across a retune/sweep or < 100 ms.
  virtual bool can_sweep() const { return false; }
  virtual bool start_sweep(const std::vector<uint8_t>& ch, uint8_t passes, uint8_t observe_ms) { (void)ch; (void)passes; (void)observe_ms; return false; }
  virtual std::optional<SweepResult> take_sweep_result() { return std::nullopt; }
  virtual bool sweeping() const { return false; }
  virtual SurveyWindow read_survey_window() { return {}; }
};

}  // namespace maburgs
