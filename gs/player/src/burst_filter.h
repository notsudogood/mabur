#ifndef MABUR_PLAYER_BURST_FILTER_H_
#define MABUR_PLAYER_BURST_FILTER_H_

#include <algorithm>
#include <array>
#include <cstdint>

namespace maburplay {

// Keeps transient lateness bursts out of the regulator's lateness window
// (lateness_window.h, display.burst_exclude_ms).
//
// The window's p99 - p1 sets the display allowance, and a sample leaves it
// only when it ages out (~10 s). A burst of late frames -- an encoder
// overshoot queueing on the drone, a fade's FEC-recovered frames, a rung
// change -- therefore lifts the allowance by a few ms at once, which moves
// every frame's capture-time slot later by as much: the phase lock reads it
// as an error, and until it has steered the phase back the stream runs one
// refresh late. Those frames are late whatever the allowance is, so they say
// nothing about the clean-link spread the allowance is meant to cover.
//
// admit() compares a frame's transit (arrival - capture, µs) with the median
// of the last kSize transits (~2 s at 60 fps), which includes the frames it
// kept out, and admits it unless it is more than threshold_us over that
// median. A lasting step in delivery time (a slower rung) moves the median
// within about a second, after which its frames are admitted again; only the
// transient is dropped. threshold_us <= 0 admits everything. Before
// kMinSamples transits there is no median and every frame is admitted.
class BurstFilter {
 public:
  static constexpr int kSize = 120;
  static constexpr int kMinSamples = 30;

  explicit BurstFilter(int64_t threshold_us) : threshold_us_(threshold_us) {}

  bool admit(int64_t transit_us) {
    bool ok = true;
    if (threshold_us_ > 0 && n_ >= kMinSamples) {
      std::copy(ring_.begin(), ring_.begin() + n_, scratch_.begin());
      auto b = scratch_.begin();
      std::nth_element(b, b + n_ / 2, b + n_);
      ok = transit_us - scratch_[static_cast<size_t>(n_ / 2)] <= threshold_us_;
    }
    ring_[static_cast<size_t>(head_)] = transit_us;
    head_ = (head_ + 1) % kSize;
    if (n_ < kSize) ++n_;
    if (!ok) ++excluded_;
    return ok;
  }

  // Frames kept out of the lateness window since construction.
  uint64_t excluded() const { return excluded_; }

 private:
  const int64_t threshold_us_;
  std::array<int64_t, kSize> ring_{};
  std::array<int64_t, kSize> scratch_{};
  int head_ = 0;
  int n_ = 0;
  uint64_t excluded_ = 0;
};

}  // namespace maburplay

#endif  // MABUR_PLAYER_BURST_FILTER_H_
