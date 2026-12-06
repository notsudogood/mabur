#include "hop_verdict.h"
#include "mtest.h"
using namespace maburgs;
static HopCfg cfg() { HopCfg c; return c; }   // config defaults
static VerdictCardIn card(double rssi, double snr, double foreign_ps, double fa_ps, double crc_ps = 0) {
  VerdictCardIn c; c.valid = true; c.rssi_dbm = rssi; c.snr_db = snr;
  c.foreign = (uint32_t)(foreign_ps * 0.15 + 0.5); c.fa = (uint32_t)(fa_ps * 0.15 + 0.5);
  c.cca = c.fa; c.crc_fail = (uint32_t)(crc_ps * 0.15 + 0.5); return c;
}
// 5 s of clean windows at rung 5 to build the references
// (clean on both readings: 0 pre- and post-FEC loss, both valid).
static double warm(HopVerdict& v, double t = 0) {
  VerdictLinkIn clean; clean.pre_fec_loss = 0.0; clean.recovered = 20; clean.post_valid = true;
  for (int i = 0; i < 40; ++i, t += 150) v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, clean, 5);
  return t;
}
TEST(baseline_is_healthy) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.005, 20}, 5);
  CHECK(o.v == Verdict::Healthy); CHECK(!o.trigger); CHECK(o.ref_rung == -1);
}
TEST(co_channel_802_11_neighbour_is_interfered_after_two_windows) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  // spike jam250c120: loss 4-8 %, foreign 237/s, FA 2/s, RSSI rose to -55, SNR 33
  auto o1 = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o1.v == Verdict::Interfered); CHECK(!o1.trigger); CHECK(o1.ref_rung == 5);
  CHECK(o1.evidence & kEvImpaired); CHECK(o1.evidence & kEvContended); CHECK(!(o1.evidence & kEvRaised));
  auto o2 = v.window(t + 150, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 4);  // ladder demoted meanwhile
  CHECK(o2.trigger); CHECK(o2.ref_rung == 5);   // snapshot taken at the FIRST impaired window
}
TEST(o4_raised_floor_is_interfered_even_with_rssi_up) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-48, 30, 0, 744, 130), card(-50, 27, 0, 388, 130)}, {0.85, 5}, 0);
  CHECK(o.v == Verdict::Interfered); CHECK(o.evidence & kEvRaised); CHECK(!(o.evidence & kEvFading));
}
// GS session 0045, 191.4 s: card 1 alone counted 17-19 false detections per
// window (113-127/s), card 0 1-2, no foreign traffic, impaired by repairs --
// and the 2-of-3 trigger hopped the link onto a channel 6-8 dB weaker. One
// card's own count is that card, not the air both cards share.
// Revert (any card, all_cards ignored): the default reads Interfered.
TEST(one_cards_false_detections_alone_are_not_raised) {
  // The references sit where the drone was (-70s): this is not a fade.
  auto warm_mid = [](HopVerdict& v) {
    double t = 0;
    VerdictLinkIn clean; clean.recovered = 20; clean.post_valid = true;
    for (int i = 0; i < 40; ++i, t += 150) v.window(t, {card(-74, 20, 0, 7), card(-70, 21, 0, 40)}, clean, 4);
    return t;
  };
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_mid(v);
  auto o = v.window(t, {card(-75, 19, 0, 13), card(-71, 20, 0, 127)}, {0.04, 20}, 4);
  CHECK(!(o.evidence & kEvRaised)); CHECK(!(o.evidence & kEvFading)); CHECK(o.v == Verdict::Unknown);
  HopCfg any = cfg(); any.verdict.all_cards = false;
  HopVerdict w(any, BusyCfg{}, 2); t = warm_mid(w);
  auto p = w.window(t, {card(-75, 19, 0, 13), card(-71, 20, 0, 127)}, {0.04, 20}, 4);
  CHECK(p.evidence & kEvRaised); CHECK(p.v == Verdict::Interfered);
}
// Same rule for foreign frames: session 0045 at close range had card 0
// decoding 6-19 foreign frames per window while card 1 decoded none.
TEST(one_cards_foreign_frames_alone_are_not_contended) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 0, 2)}, {0.06, 80}, 5);
  CHECK(!(o.evidence & kEvContended)); CHECK(o.v == Verdict::Unknown);
}
// A card mid-dwell (invalid) does not veto: the cards that have a reading
// decide.
TEST(all_cards_ignores_a_card_without_a_reading) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  VerdictCardIn dead; dead.valid = false;
  auto o = v.window(t, {card(-55, 33, 237, 2), dead}, {0.06, 80}, 5);
  CHECK(o.evidence & kEvContended); CHECK(o.v == Verdict::Interfered);
}
// GS session 0046, 402-413 s: a range fade took ~10 s to reach -77 dBm and
// then sat there; at MCS0 the link lost 8-13 % with false detections on the
// cards and read `interfered` for 7 windows, because the 5 s reference had
// sunk with the fade. Here: 10 s at -47, a 5 s slide to -76 and 5 s parked
// there, all healthy (so all unfrozen, all in the history), then loss at
// -78 with both cards raised. The 20 s median still holds the near-field
// level; a 5 s one is the parked -76.
// Revert (RSSI history back to 5 s): the default reads Interfered.
TEST(slow_range_fade_stays_fading_on_the_long_reference) {
  for (int ref_ms : {20000, 5000}) {
    HopCfg c = cfg(); c.verdict.fading_ref_ms = ref_ms;
    HopVerdict v(c, BusyCfg{}, 2);
    double t = 0;
    VerdictLinkIn clean; clean.recovered = 20; clean.post_valid = true;
    for (int i = 0; i < 67; ++i, t += 150) v.window(t, {card(-47, 35, 0, 4), card(-52, 33, 0, 4)}, clean, 8);
    for (int i = 0; i < 33; ++i, t += 150) {
      const double r = -47.0 - 29.0 * (i + 1) / 33.0;
      v.window(t, {card(r, 20, 0, 4), card(r - 5, 15, 0, 4)}, clean, 3);
    }
    for (int i = 0; i < 33; ++i, t += 150) v.window(t, {card(-76, 19, 0, 4), card(-81, 12, 0, 4)}, clean, 0);
    auto o = v.window(t, {card(-78, 18, 0, 130), card(-82, 11, 0, 200)}, {0.10, 0}, 0);
    CHECK(o.evidence & kEvRaised);
    if (ref_ms == 20000) { CHECK(o.evidence & kEvFading); CHECK(o.v == Verdict::Unknown); }
    else { CHECK(!(o.evidence & kEvFading)); CHECK(o.v == Verdict::Interfered); }
  }
}
TEST(fade_is_fade_not_interfered) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-90, 8, 0, 0, 30), card(-86, 10, 0, 10, 5)}, {0.05, 90}, 1);
  CHECK(o.v == Verdict::Fade); CHECK(o.evidence & kEvWeak); CHECK(!o.trigger);
}
TEST(loss_with_no_domain_evidence_is_unknown) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.08, 100}, 5);
  CHECK(o.v == Verdict::Unknown); CHECK(!o.trigger);
}
TEST(off_channel_blocking_reads_as_raised) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o = v.window(t, {card(-59, 28, 0, 209, 94), card(-59, 28, 0, 299, 130)}, {0.04, 70}, 4);
  CHECK(o.v == Verdict::Interfered); CHECK(o.evidence & kEvRaised);
}
TEST(recovered_rate_alone_marks_impaired_and_its_reference_freezes) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);          // recovered mean 20/window
  auto o1 = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.0, 100}, 5);   // 5x
  CHECK(o1.evidence & kEvImpaired);
  for (int i = 1; i < 30; ++i) v.window(t + 150 * i, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.0, 100}, 0);
  auto o2 = v.window(t + 150 * 30, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.0, 100}, 0);
  CHECK(o2.evidence & kEvImpaired);   // frozen mean: 100 is still 5x the pre-onset 20
}
TEST(skipped_card_does_not_contribute_and_one_card_fade_covered_is_healthy) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  VerdictCardIn dead; dead.valid = false;
  auto o = v.window(t, {card(-61, 30, 0, 4), dead}, {0.004, 20}, 5);
  CHECK(o.v == Verdict::Healthy);
  auto o2 = v.window(t + 150, {card(-88, 9, 0, 4), card(-61, 30, 0, 4)}, {0.004, 20}, 5);
  CHECK(o2.v == Verdict::Healthy);   // best card is fine and the link is not impaired
}
TEST(references_thaw_after_three_healthy_windows) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(v.ref_rung() == 5);
  for (int i = 1; i <= 3; ++i) v.window(t + 150 * i, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 3);
  CHECK(v.ref_rung() == -1);
}
// Guard fix: a mid-dwell (invalid) card with no trailing RSSI history yet
// must not have its frozen reference fabricated from a stale rssi_dbm=0
// reading. Freeze while card 1 has never once been valid (so its history is
// empty), then let card 1 come back as the best card and check its fading
// evidence is not fabricated from a bogus 0 dBm reference.
TEST(frozen_reference_for_a_mid_dwell_card_is_not_fabricated_from_zero) {
  HopVerdict v(cfg(), BusyCfg{}, 2);
  VerdictCardIn dead; dead.valid = false;
  double t = 0;
  // 5 s of clean windows -- card 1 hasn't dwelt on home once yet, so its
  // trailing RSSI history stays empty the whole time.
  for (int i = 0; i < 40; ++i, t += 150) v.window(t, {card(-61, 30, 0, 4), dead}, {0.0, 20}, 5);
  // Card 0 goes interfered: freezes references, including card 1's (still
  // invalid this window, still no history) -- it must not get ref_rssi = 0.
  auto o1 = v.window(t, {card(-55, 33, 237, 2), dead}, {0.06, 80}, 5);
  CHECK(o1.v == Verdict::Interfered);
  CHECK(v.ref_rung() == 5);
  // Card 1 now comes back as the best card (much stronger than card 0) with
  // a perfectly normal RSSI. If its frozen reference had been fabricated as
  // 0 dBm, this reading (well above 0) would spuriously read as "fading"
  // relative to that bogus reference -- it must not.
  auto o2 = v.window(t + 150, {card(-55, 33, 237, 2), card(-40, 30, 0, 4)}, {0.06, 80}, 5);
  CHECK(!(o2.evidence & kEvFading));
}
// weak takes priority over interfered evidence: a link that is weak but
// NOT currently fading (RSSI stable, just low) and also shows genuine
// jammer symptoms (contended) must still classify as Fade and must never
// trigger a hop -- the ladder owns weak links, not the hop.
TEST(weak_takes_priority_over_contended_when_not_fading) {
  HopVerdict v(cfg(), BusyCfg{}, 2);
  double t = 0;
  // Warm at RSSI -80 / SNR 10, no loss: not impaired, so these windows are
  // Healthy and the per-card RSSI references build at -80 (not frozen).
  for (int i = 0; i < 40; ++i, t += 150) v.window(t, {card(-80, 10, 0, 4), card(-80, 10, 0, 4)}, {0.0, 20}, 5);
  // Now: loss 6% (> loss_pct 3) -> impaired. RSSI/SNR still -80/10 -> weak.
  // RSSI unchanged from the just-built -80 reference -> NOT fading.
  // foreign 237/s (> foreign_pps 50) -> contended.
  auto o = v.window(t, {card(-80, 10, 237, 2), card(-80, 10, 237, 2)}, {0.06, 20}, 5);
  CHECK(o.v == Verdict::Fade);
  CHECK(!o.trigger);
  CHECK(o.evidence & kEvImpaired);
  CHECK(o.evidence & kEvWeak);
  CHECK(o.evidence & kEvContended);
  CHECK(!(o.evidence & kEvFading));
}
// C1: every VerdictOut carries the wall-clock span its counter deltas were
// gathered over, because the consumer (main.cpp -> HopController) re-feeds
// a cached one on every ~10 ms control tick between 150 ms windows and has
// to be able to tell a fresh verdict from a pre-hop one.
TEST(every_window_carries_the_span_it_was_measured_over) {
  HopVerdict v(cfg(), BusyCfg{}, 2);
  auto o1 = v.window(1000, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  CHECK(o1.t_start_ms == 1000 && o1.t_ms == 1000);   // first window: no previous one
  auto o2 = v.window(1150, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  CHECK(o2.t_start_ms == 1000 && o2.t_ms == 1150);
  auto o3 = v.window(1300, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  CHECK(o3.t_start_ms == 1150 && o3.t_ms == 1300);
  // Even a window with no valid card at all (every card mid-dwell) gets an
  // honest span rather than the default 0/0.
  VerdictCardIn dead; dead.valid = false;
  auto o4 = v.window(1450, {dead, dead}, {0.0, 20}, 5);
  CHECK(o4.v == Verdict::Unknown && o4.t_start_ms == 1300 && o4.t_ms == 1450);
}
// I4: the rung-store blank's arming edge (gs/src/hop_blank.h) -- the
// FIRST interfered window of a frozen episode, once and once only until a
// thaw. Deliberately not ref_frozen, which is keyed on `impaired` and so
// is set through fades and unknown windows too.
TEST(first_interfered_fires_once_per_frozen_episode) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  // A fade freezes the references but is not interference: no edge.
  auto f = v.window(t, {card(-90, 8, 0, 0, 30), card(-86, 10, 0, 10, 5)}, {0.05, 90}, 1);
  CHECK(f.v == Verdict::Fade && f.ref_frozen && !f.first_interfered);
  t += 150;
  auto o1 = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o1.v == Verdict::Interfered && o1.first_interfered);
  t += 150;
  auto o2 = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o2.v == Verdict::Interfered && !o2.first_interfered);   // same episode
  // A thaw re-arms it.
  for (int i = 1; i <= 3; ++i) v.window(t + 150 * i, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  auto o3 = v.window(t + 600, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o3.first_interfered);
  // ...and so does reset(), the other thaw rule.
  v.reset();
  auto o4 = v.window(t + 750, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o4.first_interfered);
}
TEST(ref_frozen_marks_the_impaired_episode) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  CHECK(!v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5).ref_frozen);
  t += 150;
  auto o = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o.v == Verdict::Interfered);
  CHECK(o.ref_frozen);                      // the first impaired window itself
  t += 150;
  CHECK(v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5).ref_frozen);
  t += 150;
  CHECK(v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5).ref_frozen);
  t += 150;   // third consecutive healthy window: thaw
  CHECK(!v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5).ref_frozen);
}
// reset() is the other thaw rule: a hop's verify window ending. It had zero
// callers in the tree until main.cpp gained HopAction::VerifyPass; this pins
// what it has to clear, including the latched persistence window -- a trigger
// built from windows measured on the channel we have just left must not
// survive the hop.
TEST(reset_thaws_the_snapshot_and_clears_the_latched_trigger) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto o1 = v.window(t, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  auto o2 = v.window(t + 150, {card(-55, 33, 237, 2), card(-55, 33, 237, 2)}, {0.06, 80}, 5);
  CHECK(o1.ref_frozen && o2.trigger && v.ref_rung() == 5);
  v.reset();
  CHECK(v.ref_rung() == -1);
  // One clean window on the NEW channel: no latched trigger, no frozen
  // reference, and `fading` measured against the trailing history rather
  // than the old channel's frozen median.
  auto o3 = v.window(t + 300, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  CHECK(!o3.trigger && !o3.ref_frozen && o3.v == Verdict::Healthy);
}
// Bench: main.cpp fed the aggregator's RAW EMAs (RSSI ~64, SNR ~66 half-dB)
// straight into rssi_dbm/snr_db, so `weak` (rssi < -78 dBm && snr < 12 dB)
// could never trip and Fade was unreachable on hardware. The conversion lives
// next to the engine so scan.log V lines and flightreport's medians read in
// dBm/dB like ctl.log does.
TEST(raw_units_convert_to_dbm_and_db) {
  CHECK(rssi_raw_to_dbm(64.0) == -46.0);
  CHECK(snr_raw_to_db(66.0) == 33.0);
  CHECK(rssi_raw_to_dbm(0.0) == 0.0);   // "no frame heard yet" keeps the no-reference sentinel
}
TEST(converted_edge_of_range_reading_is_fade) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  const double r = rssi_raw_to_dbm(28), s = snr_raw_to_db(20);   // -82 dBm, 10 dB
  auto o = v.window(t, {card(r, s, 0, 4), card(r, s, 0, 4)}, {0.06, 80}, 5);
  CHECK(o.v == Verdict::Fade); CHECK(o.evidence & kEvWeak);
  // The same numbers unconverted are what the bug fed: never weak.
  auto raw = v.window(t + 150, {card(28, 20, 0, 4), card(28, 20, 0, 4)}, {0.06, 80}, 5);
  CHECK(!(raw.evidence & kEvWeak));
}
// ---- sustained unexplained loss (flight 2026-10-11, channel 64)
// Default window 150 ms, sustained_ms 10000 -> 66 windows of history.
// Loss FEC could not repair: pre- and post-FEC alike, so these tests hold
// under either sustained_post_fec setting.
static VerdictLinkIn lossy(double loss, bool valid = true) {
  VerdictLinkIn l; l.pre_fec_loss = loss; l.recovered = 20; l.loss_valid = valid;
  l.post_fec_loss = loss; l.post_valid = valid; return l;
}
// Feeds `n` windows; returns the first window index that triggered, or -1.
static int feed(HopVerdict& v, double& t, int n, double loss, double rssi = -45, double snr = 38,
                VerdictOut* last = nullptr) {
  int fired = -1;
  for (int i = 0; i < n; ++i, t += 150) {
    auto o = v.window(t, {card(rssi, snr, 0, 4), card(rssi, snr - 1, 0, 4)}, lossy(loss), 3);
    if (o.trigger && fired < 0) fired = i;
    if (last) *last = o;
  }
  return fired;
}
// 1 % per window: under loss_pct (3 %) and with the recovered rate at its
// reference, so no per-window term ever fires. 40 clean warm-up windows
// sit in the 66-window history: the mean reaches 0.5 % at the 33rd lossy
// window, and the 2-of-3 persistence trigger follows one window later.
TEST(sustained_loss_with_no_visible_cause_is_interfered) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  VerdictOut o;
  CHECK(feed(v, t, 31, 0.01, -45, 38, &o) < 0);
  CHECK(o.v == Verdict::Healthy); CHECK(!(o.evidence & kEvSustained));
  const int fired = feed(v, t, 10, 0.01, -45, 38, &o);
  CHECK(fired >= 0 && fired <= 4);
  CHECK(o.v == Verdict::Interfered);
  CHECK(o.evidence & kEvSustained); CHECK(o.evidence & kEvImpaired);
  CHECK(!(o.evidence & (kEvContended | kEvRaised | kEvBlocked)));
  CHECK(v.sustained_loss() >= 0.005);
}
// Every clean-channel window of two flights stayed under 0.3 % on a 10 s
// mean; the threshold is 0.5 %.
TEST(loss_under_the_sustained_threshold_never_hops) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  VerdictOut o;
  CHECK(feed(v, t, 400, 0.004, -45, 38, &o) < 0);
  CHECK(!(o.evidence & kEvSustained));
}
// Low SNR is range, not interference: the ladder owns it, however long it
// loses. Weak (-90/8) and merely low (-74/16, not weak) alike.
TEST(sustained_loss_at_low_snr_never_hops) {
  for (double rssi : {-90.0, -74.0}) {
    const double snr = rssi < -80 ? 8 : 16;
    HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
    VerdictOut o;
    for (int i = 0; i < 200; ++i, t += 150) {
      o = v.window(t, {card(rssi, snr, 0, 0), card(rssi - 1, snr - 1, 0, 0)}, lossy(0.02), 0);
      CHECK(!o.trigger);
    }
    CHECK(!(o.evidence & kEvSustained)); CHECK(v.sustained_loss() > 0.019);
  }
}
// Sustained loss that becomes a fade (RSSI 10 dB under the reference frozen
// at the onset) stops reading interfered: the trigger lets go within the
// 3-window persistence.
TEST(sustained_loss_that_turns_into_a_fade_stops_triggering) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  CHECK(feed(v, t, 80, 0.02, -61, 30) >= 0);
  VerdictOut o;
  for (int i = 0; i < 3; ++i, t += 150)
    o = v.window(t, {card(-71, 25, 0, 4), card(-72, 24, 0, 4)}, lossy(0.02), 2);
  CHECK(o.v == Verdict::Unknown); CHECK(o.evidence & kEvFading); CHECK(o.evidence & kEvSustained);
  CHECK(!o.trigger);
}
// A relay card's SNR is RSSI above a calibrated floor, not a measurement.
TEST(sustained_rule_needs_a_real_snr) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  VerdictOut o;
  for (int i = 0; i < 120; ++i, t += 150) {
    auto relay = card(-45, 40, 0, 4); relay.snr_valid = false;
    o = v.window(t, {relay, VerdictCardIn{}}, lossy(0.02), 3);
    CHECK(!o.trigger);
  }
  CHECK(!(o.evidence & kEvSustained));
}
// A hop order drops the history: the verify window on the target must not
// inherit the old channel's loss, and a withdrawn order has to rebuild a
// full history before it can trigger again.
TEST(forget_loss_needs_a_full_new_history) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  CHECK(feed(v, t, 80, 0.02) >= 0);
  v.forget_loss();
  CHECK(v.sustained_loss() < 0);
  VerdictOut o;
  feed(v, t, 65, 0.02, -45, 38, &o);
  CHECK(!(o.evidence & kEvSustained));
  feed(v, t, 1, 0.02, -45, 38, &o);
  CHECK(o.evidence & kEvSustained);
}
TEST(reset_after_a_landed_hop_clears_the_history) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v, 0);
  feed(v, t, 80, 0.02);
  v.reset();
  CHECK(v.sustained_loss() < 0);
  v.window(t, {card(-45, 38, 0, 4), card(-45, 37, 0, 4)}, lossy(0.02), 3);
  v.new_session();
  CHECK(v.sustained_loss() < 0);
}
// Blanked windows (a hop in progress, no traffic) read 0 loss with
// valid=false: they must neither dilute the history nor count toward it.
TEST(invalid_loss_windows_do_not_feed_the_history) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = 0;
  for (int i = 0; i < 200; ++i, t += 150)
    v.window(t, {card(-45, 38, 0, 4), card(-45, 37, 0, 4)}, lossy(0.0, false), 3);
  CHECK(v.sustained_loss() < 0);
  feed(v, t, 66, 0.01);
  CHECK(v.sustained_loss() > 0.0099);
  for (int i = 0; i < 100; ++i, t += 150)
    v.window(t, {card(-45, 38, 0, 4), card(-45, 37, 0, 4)}, lossy(0.0, false), 3);
  CHECK(v.sustained_loss() > 0.0099);
}
// Backlog item 7 (flight 2026-10-12: 112 -> 64 with zero foreign traffic
// at 0.34 % pre-FEC loss, all repaired). Loss the repair data covered costs
// no video: with the default sustained_post_fec it never builds a sustained
// verdict, however long it lasts; the pre-FEC rule (false) still fires on it.
TEST(repaired_loss_never_sustains_by_default_but_does_on_the_pre_fec_rule) {
  auto repaired = [](double pre) {
    VerdictLinkIn l; l.pre_fec_loss = pre; l.recovered = 20; l.loss_valid = true;
    l.post_fec_loss = 0.0; l.post_valid = true; return l;
  };
  for (bool post : {true, false}) {
    HopCfg c = cfg(); c.verdict.sustained_post_fec = post;
    HopVerdict v(c, BusyCfg{}, 2); double t = warm(v, 0);
    int fired = -1; VerdictOut o;
    for (int i = 0; i < 200; ++i, t += 150) {
      o = v.window(t, {card(-45, 38, 0, 4), card(-45, 37, 0, 4)}, repaired(0.01), 3);
      if (o.trigger && fired < 0) fired = i;
    }
    if (post) { CHECK(fired < 0); CHECK(!(o.evidence & kEvSustained)); CHECK(v.sustained_loss() == 0.0); }
    else      { CHECK(fired >= 0); CHECK(o.evidence & kEvSustained); }
  }
}
// A window with no post-FEC reading (nothing expected) neither dilutes nor
// fills the post-FEC history.
TEST(post_fec_history_skips_windows_without_a_reading) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = 0;
  VerdictLinkIn none; none.pre_fec_loss = 0.02; none.loss_valid = true; none.post_valid = false;
  for (int i = 0; i < 200; ++i, t += 150)
    v.window(t, {card(-45, 38, 0, 4), card(-45, 37, 0, 4)}, none, 3);
  CHECK(v.sustained_loss() < 0);
}
TEST(sustained_loss_pct_zero_disables) {
  HopCfg c = cfg(); c.verdict.sustained_loss_pct = 0;
  HopVerdict v(c, BusyCfg{}, 2); double t = warm(v, 0);
  VerdictOut o;
  CHECK(feed(v, t, 200, 0.02, -45, 38, &o) < 0);
  CHECK(!(o.evidence & kEvSustained));
}

MTEST_MAIN

static maburgs::VerdictCardIn busy_card(double busy, double own, bool valid = true) {
  maburgs::VerdictCardIn c;
  c.valid = true; c.rssi_dbm = -48; c.snr_db = 30;
  c.busy_valid = valid; c.nhm_busy_pct = busy; c.own_air_pct = own;
  return c;
}
// Bench run 1: 80 % loss, no foreign/FA, strong signal, air 95 % busy.
// blocked_pct default is 50 (hw spike findings,
// docs/findings/2026-09-25-nhm-airtime-spike.md), not 30 -- 95-2=93 still
// clears it.
TEST(long_frame_jam_is_interfered_via_blocked) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.80;
  maburgs::VerdictOut o;
  double t = 0;
  for (int i = 0; i < 3; ++i) o = v.window(t += 150, {busy_card(95, 2)}, bad, 0);
  CHECK(o.v == maburgs::Verdict::Interfered);
  CHECK(o.evidence & maburgs::kEvBlocked);
  CHECK(o.trigger);
}
// Same jam at 40 % busy: blocked only when radio.scan.blocked_pct (BusyCfg)
// is lowered to 30 -- the threshold is the engine's input, not a constant.
TEST(blocked_threshold_comes_from_busy_cfg) {
  maburgs::HopCfg cfg;
  BusyCfg b; b.blocked_pct = 30;
  maburgs::HopVerdict low(cfg, b, 1), def(cfg, BusyCfg{}, 1);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.80;
  maburgs::VerdictOut ol, od;
  double t = 0;
  for (int i = 0; i < 3; ++i) { ol = low.window(t += 150, {busy_card(40, 2)}, bad, 0); od = def.window(t, {busy_card(40, 2)}, bad, 0); }
  CHECK(ol.evidence & maburgs::kEvBlocked);
  CHECK(!(od.evidence & maburgs::kEvBlocked));
}
TEST(busy_but_healthy_link_stays_healthy) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
  maburgs::VerdictLinkIn ok; ok.pre_fec_loss = 0.0;
  auto o = v.window(150, {busy_card(95, 2)}, ok, 0);
  CHECK(o.v == maburgs::Verdict::Healthy);
}
TEST(own_airtime_is_subtracted) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.20;
  auto o = v.window(150, {busy_card(60, 45)}, bad, 0);   // 15 % foreign < 50
  CHECK(!(o.evidence & maburgs::kEvBlocked));
  CHECK(o.v == maburgs::Verdict::Unknown);
}
TEST(blocked_beats_fading_but_not_weak) {
  maburgs::HopCfg cfg;
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.5;
  {  // fading: RSSI 15 dB under its trailing reference (analog desense)
    maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
    maburgs::VerdictLinkIn ok;
    double t = 0;
    for (int i = 0; i < 10; ++i) v.window(t += 150, {busy_card(0, 2)}, ok, 0);
    auto c = busy_card(100, 2); c.rssi_dbm = -63;
    auto o = v.window(t += 150, {c}, bad, 0);
    CHECK(o.evidence & maburgs::kEvFading);
    CHECK(o.v == maburgs::Verdict::Interfered);
  }
  {  // weak: range edge
    maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
    auto c = busy_card(100, 2); c.rssi_dbm = -85; c.snr_db = 5;
    auto o = v.window(150, {c}, bad, 0);
    CHECK(o.v == maburgs::Verdict::Fade);
  }
}
TEST(no_busy_reading_is_todays_verdict) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 1);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.8;
  auto o = v.window(150, {busy_card(100, 0, /*valid=*/false)}, bad, 0);
  CHECK(o.v == maburgs::Verdict::Unknown);
  CHECK(!(o.evidence & maburgs::kEvBlocked));
}
// Blocked is the MINIMUM foreign-busy reading across cards that have one, not
// any-card's. Reverting to any-card makes
// weak_diversity_card_alone_is_not_blocked fail (it would see card A's foreign
// 65 alone and call Interfered).
TEST(weak_diversity_card_alone_is_not_blocked) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 2);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.2;
  auto a = busy_card(70, 5);    // foreign 65 -- would clear blocked_pct(50) alone
  auto b = busy_card(70, 68);   // foreign 2 -- the same interferer, seen weakly
  auto o = v.window(150, {a, b}, bad, 0);
  CHECK(!(o.evidence & maburgs::kEvBlocked));
  CHECK(o.v != maburgs::Verdict::Interfered);
}
TEST(interferer_seen_by_both_cards_is_blocked) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 2);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.2;
  auto a = busy_card(95, 2);   // foreign 93
  auto b = busy_card(95, 2);   // foreign 93
  auto o = v.window(150, {a, b}, bad, 0);
  CHECK(o.evidence & maburgs::kEvBlocked);
  CHECK(o.v == maburgs::Verdict::Interfered);
}
TEST(card_without_reading_does_not_veto) {
  maburgs::HopCfg cfg;
  maburgs::HopVerdict v(cfg, BusyCfg{}, 2);
  maburgs::VerdictLinkIn bad; bad.pre_fec_loss = 0.2;
  auto a = busy_card(95, 2);                     // foreign 93, only reading card
  auto b = busy_card(100, 0, /*valid=*/false);   // no busy reading this window
  auto o = v.window(150, {a, b}, bad, 0);
  CHECK(o.evidence & maburgs::kEvBlocked);
  CHECK(o.v == maburgs::Verdict::Interfered);
}

// ---- a floor on the recovered-symbols impaired term --------------------
// Bench (session 0232): on a clean channel whose trailing recovered mean is
// ~0.2/window, 1-5 recovered symbols read "3x the reference" and marked the
// window impaired with 0 % loss -- which, next to 112's ambient FA background
// (`raised`), hopped a perfectly good link into a blocked channel.
// recovered_min (default 8) removes ~97 % of those. Revert (drop
// `&& recovered >= recovered_min` in hop_verdict.cpp):
// recovered_below_floor_is_not_impaired fails (impaired, not healthy).
static double warm_quiet(HopVerdict& v, double t = 0) {
  // trailing recovered mean ~0.2/window: one recovered symbol every 5th window
  for (int i = 0; i < 40; ++i, t += 150)
    v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, (uint32_t)(i % 5 == 0 ? 1 : 0)}, 5);
  return t;
}
TEST(recovered_below_floor_is_not_impaired) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_quiet(v);
  auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 2}, 5);
  CHECK(!(o.evidence & kEvImpaired));
  CHECK(o.v == Verdict::Healthy);
}
// Revert (floor compared with > 12 instead of >=, or floor applied to the
// loss term too): the at/above-floor case must still be impaired.
TEST(recovered_at_floor_is_impaired) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_quiet(v);
  auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 12}, 5);
  CHECK(o.evidence & kEvImpaired);
  HopVerdict v8(cfg(), BusyCfg{}, 2); t = warm_quiet(v8);
  auto o8 = v8.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 8}, 5);
  CHECK(o8.evidence & kEvImpaired);   // exactly the floor counts
}
// Revert (treat 0 as "use the default"): the zero-floor window stays healthy.
TEST(recovered_min_zero_disables_floor) {
  HopCfg c = cfg(); c.verdict.recovered_min = 0;
  HopVerdict v(c, BusyCfg{}, 2); double t = warm_quiet(v);
  auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 2}, 5);
  CHECK(o.evidence & kEvImpaired);
}

// ---- a starved window is impaired --------------------------------------
// Earlier bench run: the drone was completely starved by a jam (zero own
// frames on every card) and the verdict read `healthy` -- no frames means
// no loss. main.cpp now sets VerdictLinkIn::starved.
// Revert (drop `|| link.starved`): starved_and_blocked_is_interfered reads
// Healthy with no kEvStarved.
TEST(starved_and_blocked_is_interfered) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  VerdictLinkIn s; s.pre_fec_loss = 0.0; s.recovered = 0; s.starved = true;
  auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, s, 5);
  CHECK(o.v == Verdict::Interfered);
  CHECK(o.evidence & kEvStarved);
  CHECK(o.evidence & kEvBlocked);
  CHECK(o.evidence & kEvImpaired);
}
// Starved with nothing else to explain it falls through to Unknown, like
// any other unexplained impairment -- never a trigger on its own.
// Revert (classify starved as Interfered directly): this reads Interfered.
TEST(starved_alone_is_unknown) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  VerdictLinkIn s; s.starved = true;
  VerdictOut o;
  for (int i = 0; i < 3; ++i) o = v.window(t + 150 * i, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, s, 5);
  CHECK(o.v == Verdict::Unknown);
  CHECK(o.evidence & kEvStarved);
  CHECK(!o.trigger);
}
// The reference-poisoning check: a starved window is impaired, so it freezes
// the references and pushes nothing into the trailing histories; after the
// starve ends, the recovered reference is still the pre-starve one.
TEST(starved_windows_do_not_feed_the_trailing_references) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);   // recovered mean 20
  VerdictLinkIn s; s.starved = true;             // recovered 0 while starved
  for (int i = 0; i < 30; ++i, t += 150) {
    auto o = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, s, 5);
    CHECK(o.ref_frozen);
  }
  // 3 healthy windows thaw. 12 recovered is well under 3x the pre-starve
  // mean of 20 -- had the 30 zero-recovered starved windows been pushed,
  // the mean would sit near 2 and 12 would trip (it clears the floor of 8).
  // Revert (push histories regardless of frozen_): this window is impaired.
  for (int i = 0; i < 3; ++i, t += 150) v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 20}, 5);
  auto ok = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 12}, 5);
  CHECK(!(ok.evidence & kEvImpaired));
}

// ---- an AU-rate collapse counts as starved -----------------------------
// Bench (GS session 0232): a long-frame jam let a trickle of own
// frames through (5-30/s vs ~3200/s), so the zero-own-frames rule missed
// it and the loss tracker had nothing to measure yet: the second window
// read `healthy` and broke the 2-of-3 persistence. The AU count against its
// trailing mean catches it.
static VerdictLinkIn au_link(uint32_t au) { VerdictLinkIn l; l.recovered = 20; l.au_count = au; return l; }
static double warm_au(HopVerdict& v, uint32_t au, double t = 0, int n = 10) {
  for (int i = 0; i < n; ++i, t += 150) v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, au_link(au), 5);
  return t;
}
// Revert (drop the au_count term from `starved`): Healthy, no kEvStarved.
TEST(au_collapse_is_starved) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_au(v, 9);
  auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(1), 5);
  CHECK(o.evidence & kEvStarved);
  CHECK(o.evidence & kEvImpaired);
  CHECK(o.v == Verdict::Interfered);
}
// Revert (threshold 0.5 instead of starved_frac): 4 < 4.5 reads starved.
TEST(half_rate_is_not_starved) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_au(v, 9);
  auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(4), 5);
  CHECK(!(o.evidence & kEvStarved));
  CHECK(o.v == Verdict::Healthy);
}
// No history (first window, or a trailing mean under 2 AUs): the AU rule
// has no baseline and stays silent; own frames are present so the
// zero-own-frames rule is not set either.
// Revert (drop `au_ref >= 2.0`): 0 < 0.25 * 0 is false anyway, so the
// second half pins it -- a mean of 1 with au_count 0 would read starved.
TEST(no_au_baseline_is_not_starved) {
  HopVerdict v(cfg(), BusyCfg{}, 2);
  auto o = v.window(0, {busy_card(98, 0), busy_card(98, 0)}, au_link(0), 5);
  CHECK(!(o.evidence & kEvStarved));
  CHECK(o.v == Verdict::Healthy);
  HopVerdict w(cfg(), BusyCfg{}, 2); double t = warm_au(w, 1);
  auto p = w.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(0), 5);
  CHECK(!(p.evidence & kEvStarved));
}
// Revert (ignore starved_frac == 0): au 1 against 9 reads starved.
TEST(starved_frac_zero_disables_au_rule) {
  HopCfg c = cfg(); c.verdict.starved_frac = 0.0;
  HopVerdict v(c, BusyCfg{}, 2); double t = warm_au(v, 9);
  auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(1), 5);
  CHECK(!(o.evidence & kEvStarved));
  CHECK(o.v == Verdict::Healthy);
}
// A starved window freezes the references; every later window of the
// episode compares against the pre-freeze AU rate, not a mean poisoned by
// the collapse itself. 30 windows at 1 AU would drag a live mean under the
// 2-AU baseline floor and silence the rule mid-jam.
// Revert (push au_hist_ regardless of frozen_ and read the live mean):
// the later windows lose kEvStarved.
TEST(frozen_au_reference_is_used_while_frozen) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_au(v, 9, 0, 33);
  for (int i = 0; i < 30; ++i, t += 150) {
    auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(1), 5);
    CHECK(o.evidence & kEvStarved);
    CHECK(o.ref_frozen);
  }
  // reset() drops the frozen snapshot; the trailing history (still 9s)
  // survives, so the rule keeps its baseline.
  v.reset();
  auto r = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(1), 5);
  CHECK(r.evidence & kEvStarved);
}
// A new in-session verdict run (hop_active rising edge) drops the AU
// baseline: the frame rate before an outage says nothing about the one
// after it. rssi/recovered histories are left alone.
// Revert (new_session() a no-op): the first window at 0 AUs reads starved.
TEST(new_session_clears_au_baseline) {
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm_au(v, 9);
  v.new_session();
  for (int i = 0; i < 3; ++i, t += 150) {
    auto o = v.window(t, {busy_card(98, 0), busy_card(98, 0)}, au_link(0), 5);
    CHECK(!(o.evidence & kEvStarved));
  }
  // recovered history survived: 100 is 5x the pre-session mean of 20
  auto r = v.window(t, {card(-61, 30, 0, 4), card(-61, 29, 0, 4)}, {0.0, 100}, 5);
  CHECK(r.evidence & kEvImpaired);
}
TEST(weak_without_a_real_snr_fires_on_rssi_alone) {
  // Relay-only evidence this window: RSSI -90 dBm, "SNR" reads RSSI+95 = 5
  // -- but even if it read 40 the card must still be weak, because its SNR
  // is not a measurement.
  HopVerdict v(cfg(), BusyCfg{}, 2); double t = warm(v);
  auto relay = card(-90, 40, 0, 0, 30); relay.snr_valid = false;
  auto o = v.window(t, {relay, VerdictCardIn{}}, {0.05, 90}, 1);
  CHECK(o.v == Verdict::Fade); CHECK(o.evidence & kEvWeak);
  // A Realtek card with the same numbers and a real SNR of 40 is NOT weak.
  HopVerdict u(cfg(), BusyCfg{}, 2); t = warm(u);
  auto o2 = u.window(t, {card(-90, 40, 0, 0, 30), VerdictCardIn{}}, {0.05, 90}, 1);
  CHECK(!(o2.evidence & kEvWeak));
}
