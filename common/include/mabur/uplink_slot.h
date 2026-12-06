#pragma once
// Uplink-slot experiment (docs/uplink-slot-experiment.md): a hardware-timed
// quiet window for the GS's RCFs, after Tipo Man's slot protocol.
//
//   drone  beacons every interval_tu (devourer StartBeacon) and holds its
//          own TX for hold_us after each TBTT (SetTbttProhibit): a quiet
//          window on a fixed grid, cut by the chip, not by software.
//   GS     learns that grid from the drone's beacons (each card's own RX
//          timestamp, tsfl), maps its card's TSF onto the host clock from
//          the video frames' (tsfl, arrival) pairs, and hands each RCF to
//          the card so it airs aim_us into the window, on VO with no
//          backoff and a short FIFO lifetime (SetEdcaParam/SetTxLifetime).
//   drone  histograms where in its own period each RCF arrived: the one
//          number that says whether the reports land in the window.
//
// Everything here is pure (no device, no clock): tests/test_uplink_slot.cpp.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace mabur::slot {

constexpr uint32_t kTuUs = 1024;
constexpr uint32_t period_us(int interval_tu) { return static_cast<uint32_t>(interval_tu) * kTuUs; }

// The canonical mabur address (dot11 SA/BSSID on every mabur frame).
constexpr uint8_t kSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
constexpr size_t kBeaconLen = 24 + 12 + 2;  // header, fixed fields, empty SSID

// The drone's slot beacon: an 802.11 beacon from the mabur address with the
// interval in its fixed field and an empty SSID. Raw MPDU (StartBeacon
// strips a radiotap header; this has none -- its duration field reads 0).
// The MAC stamps the timestamp field at the TX instant.
inline std::vector<uint8_t> build_beacon(int interval_tu) {
  std::vector<uint8_t> f(kBeaconLen, 0);
  f[0] = 0x80;  // beacon
  std::memset(f.data() + 4, 0xff, 6);
  std::memcpy(f.data() + 10, kSa, 6);
  std::memcpy(f.data() + 16, kSa, 6);
  // body: timestamp[8] (MAC-filled), beacon interval[2], capability[2]
  f[24 + 8] = static_cast<uint8_t>(interval_tu & 0xff);
  f[24 + 9] = static_cast<uint8_t>((interval_tu >> 8) & 0xff);
  f[24 + 12] = 0;  // SSID element id
  f[24 + 13] = 0;  // length 0
  return f;
}

// A drone slot beacon as received (802.11 header first). Returns its
// interval in TU, or 0 when it is not one.
inline int beacon_interval_tu(const uint8_t* d, size_t len) {
  if (len < 24 + 12 || d[0] != 0x80) return 0;
  if (std::memcmp(d + 10, kSa, 6) != 0 || std::memcmp(d + 16, kSa, 6) != 0) return 0;
  return d[24 + 8] | (d[24 + 9] << 8);
}

// How long the drone must hold so the window has quiet in it: the longest
// PPDU that may have started just before TBTT - setup, plus the margin the
// report needs. frames_per_ppdu > 1 when the op aggregates. Never below
// floor_us; capped at the register's ~131 ms.
inline uint32_t hold_us(double phy_mbps, int frames_per_ppdu, int frame_bytes, int margin_us,
                        int floor_us) {
  double ppdu = 40.0;  // preamble + headers, us
  if (phy_mbps > 0.1)
    ppdu += static_cast<double>(std::max(frames_per_ppdu, 1)) * frame_bytes * 8.0 / phy_mbps;
  const double h = std::max<double>(ppdu + std::max(margin_us, 0), std::max(floor_us, 0));
  return static_cast<uint32_t>(std::min(h, 131000.0));
}

// The chip's RX timestamp is the TSF's low 32 bits; the grid needs the full
// count (2^32 us is not a whole number of periods). Frames arrive many
// times a second, so a backward step of more than half the range is a wrap.
class TsfUnwrap {
 public:
  uint64_t operator()(uint32_t tsfl) {
    if (have_) {
      if (tsfl < last_ && last_ - tsfl > 0x80000000u) hi_ += 1ull << 32;
      else if (tsfl > last_ && tsfl - last_ > 0x80000000u && hi_ >= (1ull << 32))
        return hi_ - (1ull << 32) + tsfl;  // a late frame from before the wrap
    }
    have_ = true;
    last_ = tsfl;
    return hi_ + tsfl;
  }

 private:
  bool have_ = false;
  uint32_t last_ = 0;
  uint64_t hi_ = 0;
};

// GS side: the drone's beacon grid in one card's TSF, and that TSF on the
// host clock.
//
// Grid: the latest beacon's RX timestamp anchors it (tsf_b + k x period);
// a beacon more than kJumpUs off the prediction is held as a candidate and
// adopted only when the next one agrees with it (one late beacon must not
// move the grid; a real move -- drone restart -- shows twice).
// Clock: host = tsf + offset, offset = the minimum of (arrival - tsf) over
// the last two kOffsetBinUs bins: the fastest USB delivery, the same
// constant every time, so the lead_us the caller adds absorbs it.
class Grid {
 public:
  static constexpr uint64_t kJumpUs = 300;
  static constexpr uint64_t kOffsetBinUs = 1000000;

  explicit Grid(int interval_tu = 49, uint64_t lock_timeout_us = 1000000)
      : period_(period_us(interval_tu)), timeout_(lock_timeout_us) {}

  void on_frame(uint64_t tsf, uint64_t mono_us) {
    const int64_t off = static_cast<int64_t>(mono_us) - static_cast<int64_t>(tsf);
    if (mono_us - bin_start_ >= kOffsetBinUs || !have_bin_) {
      prev_min_ = have_bin_ ? cur_min_ : off;
      cur_min_ = off;
      bin_start_ = mono_us;
      have_bin_ = true;
    } else {
      cur_min_ = std::min(cur_min_, off);
    }
  }

  void on_beacon(uint64_t tsf, uint64_t mono_us) {
    on_frame(tsf, mono_us);
    ++beacons_;
    last_beacon_mono_ = mono_us;
    if (!have_anchor_) {
      anchor_ = tsf;
      have_anchor_ = true;
      return;
    }
    const uint64_t d = tsf >= anchor_ ? tsf - anchor_ : anchor_ - tsf;
    const uint64_t r = d % period_;
    const uint64_t err = std::min(r, period_ - r);
    if (err <= kJumpUs) {
      anchor_ = tsf;  // follows the drift
      have_cand_ = false;
      return;
    }
    ++jumps_;
    if (have_cand_) {
      const uint64_t dc = tsf >= cand_ ? tsf - cand_ : cand_ - tsf;
      const uint64_t rc = dc % period_;
      if (std::min(rc, period_ - rc) <= kJumpUs) {
        anchor_ = tsf;  // confirmed: the grid moved
        have_cand_ = false;
        ++moves_;
        return;
      }
    }
    cand_ = tsf;
    have_cand_ = true;
  }

  bool locked(uint64_t now_mono) const {
    return have_anchor_ && have_bin_ && beacons_ >= 3 && now_mono - last_beacon_mono_ <= timeout_;
  }

  // Host time to hand a frame to the card so it airs aim_us after the
  // beacon timestamp of the first window that can still be met
  // (submit >= now). lead_us: submit -> air plus the fastest RX delivery
  // folded into the offset. nullopt when not locked.
  std::optional<uint64_t> next_submit(uint64_t now_mono, uint32_t aim_us, uint32_t lead_us) const {
    if (!locked(now_mono)) return std::nullopt;
    const int64_t off = std::min(cur_min_, prev_min_);
    const int64_t now_tsf = static_cast<int64_t>(now_mono) - off;
    const int64_t a = static_cast<int64_t>(anchor_);
    const int64_t p = static_cast<int64_t>(period_);
    // first window w = a + k p with w + aim - lead >= now_tsf
    const int64_t want = now_tsf + static_cast<int64_t>(lead_us) - static_cast<int64_t>(aim_us);
    int64_t k = (want - a) / p;
    if (a + k * p < want) ++k;
    const int64_t w = a + k * p;
    const int64_t submit = w + static_cast<int64_t>(aim_us) - static_cast<int64_t>(lead_us) + off;
    return static_cast<uint64_t>(std::max<int64_t>(submit, static_cast<int64_t>(now_mono)));
  }

  uint64_t beacons() const { return beacons_; }
  uint64_t jumps() const { return jumps_; }
  uint64_t moves() const { return moves_; }
  uint32_t period() const { return period_; }

 private:
  uint32_t period_;
  uint64_t timeout_;
  bool have_anchor_ = false, have_cand_ = false, have_bin_ = false;
  uint64_t anchor_ = 0, cand_ = 0;
  uint64_t beacons_ = 0, jumps_ = 0, moves_ = 0;
  uint64_t last_beacon_mono_ = 0;
  uint64_t bin_start_ = 0;
  int64_t cur_min_ = 0, prev_min_ = 0;
};

// Drone side: where in the beacon period each RCF arrived, in 1 ms bins.
// TBTT is at tsf % period == 0 (StartBeacon puts the grid there).
class PhaseHist {
 public:
  explicit PhaseHist(int interval_tu = 49) : period_(period_us(interval_tu)) {}
  void on_frame(uint64_t tsf, uint32_t hold_us) {
    const uint32_t ph = static_cast<uint32_t>(tsf % period_);
    ++bins_[std::min<size_t>(ph / 1000, bins_.size() - 1)];
    ++n_;
    if (ph < hold_us) ++in_hold_;
  }
  uint64_t n() const { return n_; }
  uint64_t in_hold() const { return in_hold_; }
  // "in_hold=a/n ms0..: c0 c1 ..." over the first `show` ms, then the rest
  // summed -- a stderr line, reset by the caller.
  std::string summary(int show = 8) const {
    std::string s = "in_hold=" + std::to_string(in_hold_) + "/" + std::to_string(n_) + " ms:";
    uint64_t rest = 0;
    for (size_t i = 0; i < bins_.size(); ++i) {
      if (static_cast<int>(i) < show) s += " " + std::to_string(bins_[i]);
      else rest += bins_[i];
    }
    return s + " rest " + std::to_string(rest);
  }
  void reset() { bins_.fill(0); n_ = in_hold_ = 0; }

 private:
  uint32_t period_;
  std::array<uint64_t, 64> bins_{};
  uint64_t n_ = 0, in_hold_ = 0;
};

}  // namespace mabur::slot
