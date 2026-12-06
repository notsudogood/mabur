#include "mabur/uplink_slot.h"
#include "mtest.h"
using namespace mabur::slot;

TEST(beacon_round_trips_its_interval_and_rejects_others) {
  auto b = build_beacon(49);
  CHECK(b.size() == kBeaconLen);
  CHECK(b[0] == 0x80);
  CHECK(beacon_interval_tu(b.data(), b.size()) == 49);
  // StartBeacon reads bytes [2:3] as a radiotap length: they must be 0.
  CHECK(b[2] == 0 && b[3] == 0);
  auto data = b; data[0] = 0x08;                 // a data frame
  CHECK(beacon_interval_tu(data.data(), data.size()) == 0);
  auto other = b; other[11] ^= 1;                // someone else's beacon
  CHECK(beacon_interval_tu(other.data(), other.size()) == 0);
  CHECK(beacon_interval_tu(b.data(), 30) == 0);  // too short
}

TEST(hold_covers_the_longest_ppdu_plus_margin_with_a_floor) {
  // 1500 B single at MCS4/80 VHT (~117 Mb/s): ~143 us + 40 + 400 -> floor 2500
  CHECK(hold_us(117.0, 1, 1500, 400, 2500) == 2500);
  // 6 x 1405 B aggregate at MCS0/20 (6.5 Mb/s): ~10.4 ms + 40 + 400
  const uint32_t h = hold_us(6.5, 6, 1405, 400, 2500);
  CHECK(h > 10700 && h < 10900);
  CHECK(hold_us(0.01, 6, 1405, 400, 2500) == 2500);   // no rate: floor
  CHECK(hold_us(0.2, 31, 1500, 0, 0) == 131000);       // register cap
}

TEST(tsf_unwrap_carries_the_high_word) {
  TsfUnwrap u;
  CHECK(u(0xFFFFFF00u) == 0xFFFFFF00ull);
  CHECK(u(0x00000100u) == 0x100000100ull);
  CHECK(u(0xFFFFFFF0u) == 0xFFFFFFF0ull);      // a late frame from before the wrap
  CHECK(u(0x00000200u) == 0x100000200ull);
  CHECK(u(0x70000000u) == 0x170000000ull);   // frames come every few ms in
  CHECK(u(0xE0000000u) == 0x1E0000000ull);   // practice; steps < 2^31 here
  CHECK(u(0x00000010u) == 0x200000010ull);
}

namespace {
constexpr uint32_t P = 49 * 1024;
// A card whose TSF runs `off` behind the host clock, video every 2 ms with
// USB delivery of 400 us + a jitter pattern, beacons every period at
// TSF = t0 + k P (+ late, for chosen k).
struct Sim {
  Grid g{49};
  uint64_t tsf_of(uint64_t mono) const { return mono - 1000000; }
  void run(uint64_t from, uint64_t to, uint64_t beacon_t0) {
    for (uint64_t t = from; t < to; t += 2000) g.on_frame(tsf_of(t), t + 400 + (t / 2000 % 7) * 90);
    for (uint64_t b = beacon_t0; b < tsf_of(to); b += P)
      if (b >= tsf_of(from)) g.on_beacon(b, b + 1000000 + 400);
  }
};
}  // namespace

TEST(grid_locks_and_aims_into_the_window) {
  Sim s;
  s.run(2000000, 3000000, 1000000 + 7000);
  const uint64_t now = 3000000;
  CHECK(s.g.locked(now));
  auto sub = s.g.next_submit(now, 1250, 1500);
  REQUIRE(sub.has_value());
  CHECK(*sub >= now);
  // offset = host - tsf = 1000000 + 400 (fastest delivery): the frame airs
  // at submit + lead - 400 in host time, i.e. TSF submit + lead - 400 - 1e6.
  const uint64_t air_tsf = *sub + 1500 - 400 - 1000000;
  const uint64_t ph = (air_tsf - (1000000 + 7000)) % P;
  CHECK(ph == 1250);
  CHECK(*sub - now < P + 1);   // never more than one period away
}

TEST(grid_is_not_locked_without_beacons_or_after_timeout) {
  Grid g(49, 1000000);
  for (uint64_t t = 0; t < 500000; t += 1000) g.on_frame(t, t + 500);
  CHECK(!g.locked(500000));
  CHECK(!g.next_submit(500000, 1250, 1500).has_value());
  for (int k = 0; k < 3; ++k) g.on_beacon(7000 + k * P, 7500 + k * P);
  CHECK(g.locked(7500 + 2 * P));
  CHECK(!g.locked(7500 + 2 * P + 1000001));
}

TEST(one_late_beacon_does_not_move_the_grid_two_do) {
  Grid g(49);
  for (int k = 0; k < 4; ++k) g.on_beacon(5000 + k * P, 5400 + k * P);
  g.on_beacon(5000 + 4 * P + 2000, 5400 + 4 * P + 2000);   // late by 2 ms
  CHECK(g.jumps() == 1 && g.moves() == 0);
  g.on_beacon(5000 + 5 * P, 5400 + 5 * P);                 // back on grid
  CHECK(g.moves() == 0);
  // the drone restarted: its grid moved by 9 ms, twice in a row
  g.on_beacon(5000 + 6 * P + 9000, 5400 + 6 * P + 9000);
  g.on_beacon(5000 + 7 * P + 9000, 5400 + 7 * P + 9000);
  CHECK(g.moves() == 1);
  const uint64_t t0 = 5400 + 7 * P + 9000;
  for (uint64_t t = t0; t < t0 + 3000; t += 500) g.on_frame(t - 400, t);
  auto sub = g.next_submit(t0 + 3000, 1000, 400);
  REQUIRE(sub.has_value());
  CHECK((*sub + 400 - 400 - (5000 + 9000)) % P == 1000);
}

TEST(phase_hist_counts_arrivals_inside_the_hold) {
  PhaseHist h(49);
  h.on_frame(10 * P + 300, 2500);
  h.on_frame(10 * P + 2400, 2500);
  h.on_frame(11 * P + 2600, 2500);
  h.on_frame(12 * P + 30000, 2500);
  CHECK(h.n() == 4 && h.in_hold() == 2);
  CHECK(h.summary(4) == "in_hold=2/4 ms: 1 0 2 0 rest 1");
  h.reset();
  CHECK(h.n() == 0);
}

MTEST_MAIN
