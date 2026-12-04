#include <cmath>
#include <string>

#include "ladder_controller.h"
#include "mtest.h"

using namespace maburgs;

namespace {

// Test ladder: {mcs, overhead} per rung, [0] = failsafe.
// Overhead values are 2x the pre-airtime-balance-uep fixture:
// budget() used to scale via uep_layer_overhead(1, ov) = 2*ov (post-flatten
// kUepRefOverhead=0.5, cmd_overhead/0.25 baseline), and now reads the
// literal overhead directly -- doubling every value here keeps every
// numeric expectation in this file unchanged.
// same-rate-fixed-pairs: overhead_enh is set explicitly here (equal
// to overhead_base) rather than left at the struct default, since
// budget_enh_for()/s3-probe scoring now reads it directly.
const std::vector<Rung> kLadder = {{0, 2.0, 2.0}, {2, 1.0, 1.0}, {4, 0.5, 0.5},
                                    {5, 0.5, 0.5}, {6, 0.3, 0.3}, {7, 0.2, 0.2}};

LadderCfg make_cfg() {
  LadderCfg cfg;
  cfg.ladder = kLadder;
  return cfg;
}

// Same ladder with the probe stream OFF. Every legacy-behaviour test below
// (probation, penalties, fade, s3 demotes, timeouts) promotes on ok(0.0)
// samples, which carry no probe window: with the probe ENABLED the gate
// reads NoInfo and HOLDS those promotes forever, so the legacy semantics are
// pinned with the gate disabled and the gate itself is tested on its own.
LadderCfg make_cfg_noprobe() {
  LadderCfg cfg = make_cfg();
  cfg.probe.enable = false;
  return cfg;
}

LinkHealth ok(double pre) {
  LinkHealth h;
  h.sample_valid = true;
  h.pre_fec_loss = pre;
  h.residual_loss = 0.0;
  h.video_starved = false;
  return h;
}

// Drives ok(0.0) samples at a 50 ms cadence until the controller reaches
// `target` (or higher, which should not happen for well-formed tests).
void promote_to(LadderController& ctl, double& t, int target) {
  while (ctl.rung() < target) {
    ctl.update(ok(0.0), t);
    t += 50;
    REQUIRE(t < 1e6);
  }
}

// Feeds neutral-utilization samples (u == util_fraction, comfortably between
// up_util and down_util) at a 50 ms cadence for at least dt_total ms. Used to
// run the clock past a rung's probation window without the sample itself
// causing any promote/demote.
void feed_for(LadderController& ctl, double& t, double dt_total,
              double util_fraction) {
  const double end = t + dt_total;
  for (; t <= end; t += 50) {
    ctl.update(ok(util_fraction * ctl.budget_base()), t);
  }
}

// Healthy base sample carrying a usable probe window measured at `rung` with
// union block loss `loss` (and usable s3 for the steady-state paths). The
// probe streak is counted in BODIES (probe per AU), so every okp() sample
// advances the cumulative expected-body counter by kBodiesPerSample: 3 per
// 50 ms = 60 probes/s, one per AU at 60 fps.
constexpr uint64_t kBodiesPerSample = 3;
uint64_t g_probe_bodies = 0;
LinkHealth okp(double pre, int probe_rung, double loss) {
  LinkHealth h = ok(pre);
  h.s3_valid = true; h.s3_expected_syms = 500;
  h.probe_valid = true; h.probe_loss = loss;
  h.probe_expected_syms = 60; h.probe_rung = probe_rung;
  g_probe_bodies += kBodiesPerSample;
  h.probe_bodies_total = g_probe_bodies;
  h.rf_snr_db = 30.0;
  return h;
}
// Wall time a clean streak of cfg.probe.clean_bodies takes at okp()'s cadence.
double clean_streak_ms(const LadderCfg& cfg) {
  return 50.0 * static_cast<double>(cfg.probe.clean_bodies) / kBodiesPerSample;
}

// Healthy sample WITH usable s3 but NO probe window: the gate reads NoInfo
// while a probe is commanded, so this is the steady-state s3 fixture only.
LinkHealth ok3(double pre, double s3_pre = 0.0, double s3_resid = 0.0) {
  LinkHealth h = ok(pre);
  h.s3_valid = true;
  h.s3_pre_fec_loss = s3_pre;
  h.s3_residual_loss = s3_resid;
  h.s3_expected_syms = 500;
  h.rf_snr_db = 30.0;
  return h;
}

// Healthy sample with RF labels for the fade trigger.
LinkHealth rf(double pre, double snr_db, double rssi_dbm) {
  LinkHealth h = ok(pre);
  h.rf_snr_db = snr_db;
  h.rf_rssi_dbm = rssi_dbm;
  return h;
}

// Feeds dt_total ms of steady RF at a 50 ms cadence so the fade EWMAs settle
// on a baseline. Utilization is neutral (0.3 — above up_util, below down_util)
// so the window itself provokes neither a promote nor a demote: a baseline fed
// at u == 0 accrues a clean window and promotes out from under the test
// clean_ms after it starts. Feed at least probation_ms to also retire the
// preceding promote's probation.
void fade_baseline(LadderController& ctl, double& t, double dt_total,
                   double snr_db, double rssi_dbm) {
  const double end = t + dt_total;
  for (; t < end; t += 50) {
    ctl.update(rf(0.3 * ctl.budget_base(), snr_db, rssi_dbm), t);
  }
}

int penalty_ms_for(const LadderController& ctl, double now_ms, int rung) {
  for (const auto& pr : ctl.penalized(now_ms)) {
    if (pr.first == rung) return pr.second;
  }
  return -1;
}

}  // namespace

TEST(budget_is_literal_overhead_fraction) {
  // rung overhead_base 0.3 -> budget 0.3/1.3: budget_base_for() is the
  // rung's literal FEC command overhead directly since
  // airtime-balance-uep deleted the uep_layer_overhead scaling call (a
  // no-op since the UEP flatten).
  LadderCfg cfg;
  cfg.ladder = {{7, 0.3, 0.3}};
  LadderController c(cfg);
  CHECK(std::abs(c.budget_base_for(0) - 0.3 / 1.3) < 1e-9);
}

// same-rate-fixed-pairs: budget_base()/budget_enh_for() score each
// sid off its OWN overhead now, not a shared value.
TEST(per_sid_budgets) {
  LadderCfg cfg;
  cfg.ladder = {{1, 1.0, 0.5}};
  LadderController ctl(cfg);
  CHECK(std::abs(ctl.budget_base() - 1.0 / 2.0) < 1e-9);
  CHECK(std::abs(ctl.budget_enh_for(0) - 0.5 / 1.5) < 1e-9);
}

TEST(budget_uses_literal_overhead) {
  LadderController ctl(make_cfg_noprobe());
  // rung 0: overhead 2.0 (doubled fixture, see kLadder) -> budget = 2.0/3.0.
  CHECK(std::abs(ctl.budget_base() - (2.0 / 3.0)) < 1e-9);

  double t = 0;
  promote_to(ctl, t, 5);  // walk all the way to the top rung {7, 0.2}
  CHECK(ctl.rung() == 5);
  // top rung: overhead 0.2 -> budget = 0.2/1.2.
  CHECK(std::abs(ctl.budget_base() - (0.2 / 1.2)) < 1e-9);
}

TEST(starts_at_failsafe) {
  LadderController ctl(make_cfg());
  CHECK(ctl.rung() == 0);
}

TEST(promote_needs_clean_window) {
  LadderController ctl(make_cfg_noprobe());
  bool promoted = false;
  double promote_t = -1;
  for (double t = 0; t <= 5000; t += 50) {
    const bool changed = ctl.update(ok(0.0), t);
    if (changed) {
      promoted = true;
      promote_t = t;
    } else {
      CHECK(ctl.rung() == 0);  // no promote before clean_ms
    }
  }
  CHECK(promoted);
  CHECK(promote_t >= 5000 - 1e-9);  // promote at/after 5000 ms
  CHECK(ctl.rung() == 1);
  CHECK(ctl.probation_ms_left(promote_t) > 0);
}

TEST(residual_demotes_immediately) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  REQUIRE(ctl.rung() == 2);

  // Drive time forward past this rung's probation with neutral health so the
  // upcoming residual demote below is NOT scored as a probation failure.
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);

  LinkHealth bad = ok(0.0);
  bad.residual_loss = 0.01;
  CHECK(ctl.update(bad, t));
  CHECK(ctl.rung() == 1);
  CHECK(ctl.last_event().reason == CtlReason::Residual);
  CHECK(ctl.counters().demotes_residual == 1);

  // A second residual sample only 50 ms later demotes again -- residual
  // demotes are exempt from min_between_changes_ms (150 ms default).
  t += 50;
  CHECK(ctl.update(bad, t));
  CHECK(ctl.rung() == 0);
  CHECK(ctl.counters().demotes_residual == 2);
}

TEST(util_demote_needs_confirm) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);  // clear rung 2's probation
  REQUIRE(ctl.probation_ms_left(t) == 0);
  REQUIRE(ctl.rung() == 2);

  const double b = ctl.budget_base();
  const LinkHealth high = ok(0.7 * b);
  const LinkHealth low = ok(0.0);

  // One interleaved low sample resets the confirm window: 150 ms high, one
  // low sample, another 150 ms high -- 300 ms of "high" samples in total,
  // well over confirm_ms(250), but none of it should demote because the low
  // sample in the middle restarts the window.
  double window_start = t;
  for (; t < window_start + 150; t += 50) CHECK(!ctl.update(high, t));
  CHECK(!ctl.update(low, t));
  t += 50;
  double window2_start = t;
  for (; t < window2_start + 150; t += 50) CHECK(!ctl.update(high, t));
  CHECK(ctl.rung() == 2);

  // Reset once more to a clean slate, then check the precise confirm_ms
  // boundary: no change while sustained above down_util for 200 ms, demote
  // once it has been continuously above for 250 ms.
  CHECK(!ctl.update(low, t));
  t += 50;
  const double confirm_start = t;
  for (; t <= confirm_start + 200; t += 50) CHECK(!ctl.update(high, t));
  CHECK(ctl.rung() == 2);

  bool changed = false;
  for (; !changed; t += 50) {
    changed = ctl.update(high, t);
    REQUIRE(t < confirm_start + 1000);  // safety cap
  }
  CHECK(t - confirm_start >= cfg.confirm_ms - 1e-9);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.last_event().reason == CtlReason::Util);
  CHECK(ctl.counters().demotes_util == 1);
}

TEST(probation_fail_penalizes_and_doubles) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;

  // --- 1st promotion into rung 1: fail probation immediately (u > down_util
  // while on probation demotes right away, reason Probation). ---
  promote_to(ctl, t, 1);
  REQUIRE(ctl.rung() == 1);
  REQUIRE(ctl.probation_ms_left(t) > 0);
  double fail1_t = t;
  CHECK(ctl.update(ok(0.7 * ctl.budget_base()), fail1_t));
  CHECK(ctl.rung() == 0);
  CHECK(ctl.last_event().reason == CtlReason::Probation);
  CHECK(ctl.counters().probation_fails == 1);
  CHECK(penalty_ms_for(ctl, fail1_t, 1) == cfg.penalty_base_ms);
  t = fail1_t + 50;

  // --- Clean-climb again: promotion into rung 1 is blocked until the
  // penalty above expires, even though the clean window itself is satisfied
  // long before that. ---
  promote_to(ctl, t, 1);
  REQUIRE(ctl.rung() == 1);
  CHECK(t >= fail1_t + cfg.penalty_base_ms);

  // --- Fail again during the 2nd probation: the penalty doubles. ---
  double fail2_t = t;
  CHECK(ctl.update(ok(0.7 * ctl.budget_base()), fail2_t));
  CHECK(ctl.rung() == 0);
  CHECK(ctl.counters().probation_fails == 2);
  CHECK(penalty_ms_for(ctl, fail2_t, 1) == 2 * cfg.penalty_base_ms);
  t = fail2_t + 50;

  // --- Clean-climb a third time (blocked until the doubled penalty
  // expires), then SURVIVE this probation: the failure count resets. ---
  promote_to(ctl, t, 1);
  REQUIRE(ctl.rung() == 1);
  CHECK(t >= fail2_t + 2 * cfg.penalty_base_ms);
  feed_for(ctl, t, cfg.probation_ms + 200, 0.0);
  REQUIRE(ctl.rung() == 1);  // survived: no demote, no further climb
  REQUIRE(ctl.probation_ms_left(t) == 0);

  // Leave rung 1 without touching probation bookkeeping (already expired),
  // climb back a 4th time, and fail immediately: if the survival above truly
  // reset the failure count, this costs the BASE penalty again rather than
  // doubling further.
  LinkHealth residual = ok(0.0);
  residual.residual_loss = 0.01;
  ctl.update(residual, t);
  REQUIRE(ctl.rung() == 0);
  t += 50;
  promote_to(ctl, t, 1);
  REQUIRE(ctl.rung() == 1);
  double fail3_t = t;
  CHECK(ctl.update(ok(0.7 * ctl.budget_base()), fail3_t));
  CHECK(ctl.rung() == 0);
  CHECK(penalty_ms_for(ctl, fail3_t, 1) == cfg.penalty_base_ms);
}

// Regression: fail_count_[rung] is only reset by surviving probation, so a
// persistently marginal link that keeps failing probation on the same rung
// accumulates k without bound. penalize_rung() computes
// penalty_base_ms << (k-1) before clamping to penalty_max_ms, so an
// uncapped k eventually shifts a (long long) by >= its bit width, which is
// UB regardless of the later std::min saturation. Drive many consecutive
// probation failures on rung 1 (well past 64) and confirm the penalty
// duration stays exactly capped at penalty_max_ms with no crash.
TEST(penalty_duration_caps_after_many_consecutive_failures) {
  auto cfg = make_cfg_noprobe();
  // Tiny timings so a fail-reclimb-fail cycle costs only a couple of 50ms
  // ticks; probation_ms must stay comfortably above one tick (50ms) so the
  // failing sample below still lands inside the just-opened probation
  // window instead of finding it already survived.
  cfg.clean_ms = 10;
  cfg.probation_ms = 100;
  cfg.hold_after_down_ms = 0;
  cfg.min_between_changes_ms = 0;
  cfg.penalty_base_ms = 1;
  cfg.penalty_max_ms = 4;
  LadderController ctl(cfg);
  double t = 0;
  constexpr int kFailures = 80;  // > 64: would UB-shift pre-fix
  double last_fail_t = 0;
  for (int i = 0; i < kFailures; ++i) {
    promote_to(ctl, t, 1);
    REQUIRE(ctl.rung() == 1);
    REQUIRE(ctl.probation_ms_left(t) > 0);
    last_fail_t = t;
    CHECK(ctl.update(ok(0.7 * ctl.budget_base()), last_fail_t));
    CHECK(ctl.rung() == 0);
    t = last_fail_t + 50;
  }
  CHECK(ctl.counters().probation_fails == static_cast<uint64_t>(kFailures));
  CHECK(penalty_ms_for(ctl, last_fail_t, 1) == cfg.penalty_max_ms);
}

TEST(starved_forces_bottom) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 3);
  REQUIRE(ctl.rung() == 3);

  LinkHealth starved;
  starved.sample_valid = true;
  starved.video_starved = true;
  // Debounce: samples inside starved_confirm_ms (300) withhold but do not
  // demote; the drop fires once the run has persisted past the window.
  const double t0 = t;
  bool dropped = false;
  while (t - t0 <= 400) {
    dropped = ctl.update(starved, t);
    if (dropped) break;
    CHECK(ctl.rung() == 3);  // still holding during the confirm window
    t += 50;
  }
  CHECK(dropped);
  CHECK(t - t0 >= 300);  // did not fire early
  CHECK(ctl.rung() == 0);
  CHECK(ctl.last_event().reason == CtlReason::Starved);
  CHECK(ctl.counters().starved_drops == 1);

  // Invalid samples afterward change nothing.
  LinkHealth invalid;
  invalid.sample_valid = false;
  for (int i = 0; i < 5; ++i) {
    t += 50;
    CHECK(!ctl.update(invalid, t));
  }
  CHECK(ctl.rung() == 0);
}

TEST(transient_starved_is_ignored) {
  // hw: a rung transition re-keys the drone FEC stream and yields
  // 1-2 zero-completion decode windows on a healthy link. Those must not
  // demote — only a starved run persisting past starved_confirm_ms may.
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 2);
  REQUIRE(ctl.rung() == 2);

  LinkHealth starved;
  starved.sample_valid = true;
  starved.video_starved = true;
  LinkHealth healthy;
  healthy.sample_valid = true;
  healthy.pre_fec_loss = 0.01;

  for (int burst = 0; burst < 3; ++burst) {
    // Two starved windows (100 ms) — the op-switch glitch shape.
    for (int i = 0; i < 2; ++i) {
      CHECK(!ctl.update(starved, t));
      t += 50;
    }
    // Healthy samples resume; the starved run must reset.
    for (int i = 0; i < 10; ++i) {
      ctl.update(healthy, t);
      t += 50;
    }
  }
  CHECK(ctl.rung() == 2);
  CHECK(ctl.counters().starved_drops == 0);
}

TEST(timeout_forces_bottom) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  REQUIRE(ctl.rung() == 2);

  CHECK(ctl.on_tick(t + cfg.feedback_timeout_ms + 1));
  CHECK(ctl.rung() == 0);
  CHECK(ctl.last_event().reason == CtlReason::Timeout);
  CHECK(ctl.counters().timeout_drops == 1);

  CHECK(!ctl.on_tick(t + cfg.feedback_timeout_ms + 5000));
  CHECK(ctl.counters().timeout_drops == 1);
}

// Regression: update() used to stamp last_feedback_ms_ unconditionally, even
// on an invalid (sample_valid=false) sample. VrxController calls update() on
// every RCF slot while in SESSION, so a run where the S1 window never produces
// a valid sample (but video is still nominally arriving) stamped the feedback
// clock forever and permanently suppressed on_tick()'s blind-side timeout,
// holding an aggressive rung on zero real measurements. Confirm the timeout
// still fires off the last REAL sample despite a continuous stream of invalid
// updates in between.
TEST(invalid_samples_do_not_suppress_feedback_timeout) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  REQUIRE(ctl.rung() == 2);

  LinkHealth invalid;
  invalid.sample_valid = false;
  bool timed_out = false;
  for (int i = 0; i < 200 && !timed_out; ++i) {
    CHECK(!ctl.update(invalid, t));  // invalid sample: never a decision...
    timed_out = ctl.on_tick(t);      // ...and never resets the timeout clock.
    t += 50;
    REQUIRE(t < 1e6);
  }
  REQUIRE(timed_out);
  CHECK(ctl.rung() == 0);
  CHECK(ctl.last_event().reason == CtlReason::Timeout);
  CHECK(ctl.counters().timeout_drops == 1);
}

TEST(hold_after_downgrade) {
  auto cfg = make_cfg_noprobe();
  cfg.clean_ms = 100;  // isolate hold_after_down_ms as the binding gate
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 1);
  REQUIRE(ctl.rung() == 1);

  // Clear rung 1's probation with neutral health, so the demote below is a
  // genuine confirm-window Util demote rather than an immediate Probation
  // one.
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);

  const double b = ctl.budget_base();
  bool demoted = false;
  for (int i = 0; i < 20 && !demoted; ++i) {
    demoted = ctl.update(ok(0.7 * b), t);
    t += 50;
  }
  REQUIRE(demoted);
  CHECK(ctl.last_event().reason == CtlReason::Util);
  CHECK(ctl.rung() == 0);
  const double down_t = ctl.last_event().t_ms;

  // Perfect health from here on: clean_ms(100) is satisfied almost
  // immediately, but promotion must not happen before down_t + 4000.
  for (; t < down_t + cfg.hold_after_down_ms; t += 50) {
    CHECK(!ctl.update(ok(0.0), t));
  }
  CHECK(ctl.rung() == 0);

  bool promoted = false;
  for (int i = 0; i < 20 && !promoted; ++i) {
    promoted = ctl.update(ok(0.0), t);
    t += 50;
  }
  CHECK(promoted);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.last_event().t_ms >= down_t + cfg.hold_after_down_ms - 1e-9);
}

// --- continuous probe gate ---------------------------------------------

TEST(probe_rung_is_offset_clamped_to_top) {
  LadderCfg cfg = make_cfg();
  cfg.probe.rung_offset = 2;
  LadderController c(cfg);
  CHECK(c.probe_rung() == 2);
  double t = 0;
  cfg.probe.enable = false;  // climb without the gate, then re-check
  LadderController d(cfg);
  promote_to(d, t, 5);
  CHECK(d.probe_rung() == -1);          // disabled
  cfg.probe.enable = true;
  LadderController e(cfg);
  t = 0;
  // drive e to the top with clean probes
  while (e.rung() < 5) { e.update(okp(0.0, e.probe_rung(), 0.0), t); t += 50; REQUIRE(t < 1e6); }
  CHECK(e.probe_rung() == -1);          // top rung: nothing to probe
}

TEST(clean_probe_streak_gates_the_promote) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  // Lossy probe: the base trigger is satisfied after clean_ms but the
  // promote holds, without a penalty.
  for (; t < cfg.clean_ms + 2000; t += 50) c.update(okp(0.0, c.probe_rung(), 0.9), t);
  CHECK(c.rung() == 0);
  CHECK(c.counters().probe_holds == 1);
  CHECK(c.penalized(t).empty());
  CHECK(c.probe_gate(t).state == ProbeGateState::Lossy);
  // Probe turns clean: promote lands once the streak reaches
  // probe.clean_bodies expected bodies.
  const double t_clean = t;
  while (c.rung() == 0) { c.update(okp(0.0, c.probe_rung(), 0.0), t); t += 50; REQUIRE(t < t_clean + 5000); }
  CHECK(c.rung() == 1);
  CHECK(t - t_clean >= clean_streak_ms(cfg));
  CHECK(t - t_clean < clean_streak_ms(cfg) + 200);
  CHECK(c.counters().promotes_probed == 1);
  CHECK(c.last_event().reason == CtlReason::PromoteProbed);
  CHECK(c.probation_ms_left(t) > 0);
}

// The streak is a BODY count, not a duration (probe per AU):
// the same clean_bodies takes half the wall time at 60 probes/s (one per
// AU at 60 fps) as at 30/s (30 fps, or the old enh-only cadence), so the
// gate's confidence -- (1-p)^n over n bodies -- never depends on the frame
// rate or the layer split, only on the config.
TEST(probe_clean_streak_is_counted_in_bodies_not_ms) {
  LadderCfg cfg = make_cfg();
  cfg.clean_ms = 500;           // link streak out of the way
  cfg.probe.clean_bodies = 90;
  // 60 probes/s: okp() advances 3 bodies per 50 ms sample -> 1500 ms.
  LadderController fast(cfg);
  double t = 0;
  while (fast.rung() == 0) { fast.update(okp(0.0, fast.probe_rung(), 0.0), t); t += 50; REQUIRE(t < 1e5); }
  CHECK(t >= 1500);
  CHECK(t < 1700);
  // 30 probes/s: 1.5 bodies per sample -> the same 90 bodies take 3000 ms.
  LadderController slow(cfg);
  t = 0;
  double bodies = 0;
  while (slow.rung() == 0) {
    LinkHealth h = okp(0.0, slow.probe_rung(), 0.0);
    bodies += 1.5;
    h.probe_bodies_total = static_cast<uint64_t>(bodies);
    slow.update(h, t); t += 50; REQUIRE(t < 1e5);
  }
  CHECK(t >= 3000);
  CHECK(t < 3200);
}

TEST(clean_but_short_probe_streak_is_not_a_hold) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  // Base link stays clean throughout (u_ never trips up_util); keep the
  // probe Lossy until just before the base clean_ms gate opens, then flip
  // it Clean -- by the time the promote block first checks the gate the
  // Clean streak is short. Spec §4.4: that is "wait", not a hold.
  for (; t < cfg.clean_ms - 100; t += 50) c.update(okp(0.0, c.probe_rung(), 0.9), t);
  for (; t <= cfg.clean_ms + 50; t += 50) c.update(okp(0.0, c.probe_rung(), 0.0), t);
  CHECK(c.rung() == 0);  // not promoted: streak hasn't reached probe.clean_bodies
  CHECK(c.probe_gate(t).state == ProbeGateState::Clean);
  CHECK(c.probe_gate(t).streak_bodies < static_cast<uint64_t>(cfg.probe.clean_bodies));
  CHECK(c.counters().probe_holds == 0);
}

TEST(probe_scores_against_the_candidates_enh_budget) {
  LadderCfg cfg = make_cfg();  // rung1 ov_enh 1.0 -> budget 0.5; rung2 0.5 -> 0.333
  LadderController c(cfg);
  double t = 0;
  c.update(okp(0.0, c.probe_rung(), 0.20), t);  // 0.20/0.5 = 0.4 < down_util 0.6
  CHECK(c.probe_gate(t).state == ProbeGateState::Clean);
  CHECK(std::abs(c.probe_gate(t).u - 0.4) < 1e-9);
  c.update(okp(0.0, c.probe_rung(), 0.35), t += 50);  // 0.7 > 0.6
  CHECK(c.probe_gate(t).state == ProbeGateState::Lossy);
}

TEST(noinfo_holds_while_a_probe_is_commanded) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  for (; t < cfg.clean_ms + 3000; t += 50) c.update(ok3(0.0), t);  // no probe window
  CHECK(c.rung() == 0);
  CHECK(c.probe_gate(t).state == ProbeGateState::NoInfo);
  CHECK(c.counters().probe_holds == 1);
}

// Low-power mode (docs/link-adaptation.md "Low-power (disarmed) mode") at
// the code-default low_power.fps 15 (the bundle ships 30), so the per-AU probe books 15 AU/s x bpb 4 = 30
// expected symbols in the gate's 500 ms window (bench session 0147 read
// probe_n 28-32). The original min_syms = 40 floor was sized against 60 fps
// (120 per window) and made every low-power sample unusable: the gate sat in
// NoInfo for the whole 115 s pre-arm period and held every promote
// (`P 9614278 1 clean ... 115446`, the first gate edge of the session,
// landing the instant the FC armed). The floor must sit under that rate.
TEST(probe_gate_has_information_at_the_low_power_au_rate) {
  // The 15 fps feed: 28 expected symbols per window, bodies at 15/s (3 per
  // 200 ms), so clean_bodies = 90 takes 6 s instead of 1.5 s. Stops at the
  // first promote (or at `until`).
  auto feed = [](LadderController& c, double& t, double until) {
    uint64_t bodies = g_probe_bodies;
    for (int i = 0; t < until; t += 50, ++i) {
      LinkHealth h = okp(0.0, c.probe_rung(), 0.0);
      h.probe_expected_syms = 28;
      if (i % 4 == 0) bodies += 3;
      h.probe_bodies_total = bodies;
      c.update(h, t);
      if (c.rung() != 0) break;
    }
    g_probe_bodies = bodies;
  };
  {
    // Revert pin: the old floor holds the promote forever as NoInfo.
    LadderCfg cfg = make_cfg();
    cfg.probe.min_syms = 40;
    LadderController c(cfg);
    double t = 0;
    feed(c, t, cfg.clean_ms + 10000);
    CHECK(c.rung() == 0);
    CHECK(c.probe_gate(t).state == ProbeGateState::NoInfo);
    CHECK(c.counters().probe_holds == 1);
  }
  {
    // Shipped floor: the same feed is a usable Clean sample and the promote
    // lands once the 90-body streak has accrued at the thin rate.
    LadderCfg cfg = make_cfg();
    REQUIRE(cfg.probe.min_syms <= 28);
    LadderController c(cfg);
    double t = 0;
    feed(c, t, cfg.clean_ms + 10000);
    CHECK(c.rung() == 1);
    CHECK(c.counters().promotes_probed == 1);
    CHECK(c.counters().probe_holds == 0);
    // ...and it took the 90-body streak at 15 bodies/s: ~6 s, not 1.5 s.
    CHECK(t >= 6000.0);
    CHECK(t < 6000.0 + 500.0);
  }
}

TEST(probe_disabled_falls_back_to_legacy_direct_promote) {
  LadderCfg cfg = make_cfg();
  cfg.probe.enable = false;
  LadderController c(cfg);
  double t = 0;
  promote_to(c, t, 1);
  CHECK(c.rung() == 1);
  CHECK(c.last_event().reason == CtlReason::Promote);
  CHECK(c.probe_gate(t).state == ProbeGateState::Off);
}

TEST(probe_silence_decays_to_noinfo_and_resets_the_streak) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  for (; t < 1000; t += 50) c.update(okp(0.0, c.probe_rung(), 0.0), t);
  CHECK(c.probe_gate(t).state == ProbeGateState::Clean);
  for (; t < 1000 + cfg.probe.silence_ms + 100; t += 50) c.update(ok3(0.0), t);
  CHECK(c.probe_gate(t).state == ProbeGateState::NoInfo);
  CHECK(c.probe_gate(t).streak_bodies == 0);
}

TEST(rung_change_resets_the_probe_streak) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  while (c.rung() == 0) { c.update(okp(0.0, c.probe_rung(), 0.0), t); t += 50; REQUIRE(t < 1e6); }
  // Right after the promote the new rung's probe has no streak yet.
  CHECK(c.probe_gate(t).streak_bodies < 2 * kBodiesPerSample);
}

TEST(probe_edges_are_recorded_with_labels) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  c.update(okp(0.0, c.probe_rung(), 0.0), t);
  CHECK(c.last_probe_edge().state == ProbeGateState::Clean);
  CHECK(c.last_probe_edge().rung == 1);
  for (int i = 0; i < 10; ++i) c.update(okp(0.0, c.probe_rung(), 0.0), t += 50);
  c.update(okp(0.0, c.probe_rung(), 0.9), t += 50);
  const ProbeEdge& e = c.last_probe_edge();
  CHECK(e.state == ProbeGateState::Lossy);
  CHECK(std::abs(e.prev_dur_ms - 550.0) < 1e-9);
  CHECK(std::abs(e.snr_db - 30.0) < 1e-9);
  CHECK(e.u > 1.0);
}

TEST(demotes_still_win_and_the_gate_follows_the_new_rung) {
  LadderCfg cfg = make_cfg();
  LadderController c(cfg);
  double t = 0;
  while (c.rung() < 2) { c.update(okp(0.0, c.probe_rung(), 0.0), t); t += 50; REQUIRE(t < 1e6); }
  feed_for(c, t, cfg.probation_ms + 100, 0.3);
  LinkHealth bad = okp(0.0, c.probe_rung(), 0.0);
  bad.residual_loss = 0.01;
  CHECK(c.update(bad, t));
  CHECK(c.rung() == 1);
  CHECK(c.probe_rung() == 2);
}

TEST(event_carries_snr) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  LinkHealth bad = ok3(0.0); bad.residual_loss = 0.05;
  promote_to(ctl, t, 1);
  ctl.update(bad, t);
  CHECK(ctl.last_event().reason == CtlReason::Residual);
  CHECK(ctl.last_event().snr_db == 30.0);
}

// --- s3 steady-state demotes ---------------------------------------------

// s3 residual demotes on the FIRST window, matching the s1 residual path. What
// makes a 0 ms confirm safe is that attribution is EXACT, not fast: the
// watermark lives in symbol-sequence space (sw_decoder.h), so pre-transition
// debris is absent from the input rather than outrun by a shorter window.
TEST(s3_residual_demotes_on_the_first_window) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 4);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);  // retire probation
  const int before = ctl.rung();
  const bool changed = ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t);
  CHECK(changed);
  CHECK(ctl.rung() == before - 1);
  CHECK(ctl.counters().demotes_s3_residual == 1);
  CHECK(ctl.last_event().reason == CtlReason::S3Residual);
}

// The ctl log's S line pairs a rung with window-derived loss numbers, so the
// rung must be the one the loss was MEASURED on. rung() is the live value and
// has already stepped down by the time a demote returns, so a row built from
// it files the loss against the rung the link demoted TO. Measured on real
// flights: 15/16 and 13/13 smear samples landed within 200 ms of a
// demote, which made the true culprit rung invisible in every per-rung table.
// measured_rung() is stamped before any decision block and is what the log
// must record.
TEST(measured_rung_is_the_rung_the_loss_was_measured_on) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 4);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);  // retire probation
  const int before = ctl.rung();
  // A residual demote: the loss happened while the link was on `before`.
  LinkHealth h = ok(0.3 * ctl.budget_base());
  h.residual_loss = 0.02;
  REQUIRE(ctl.update(h, t));
  CHECK(ctl.rung() == before - 1);        // live rung has stepped down
  CHECK(ctl.measured_rung() == before);   // ...but the loss belongs to `before`
}

// On a tick with no transition the two must agree, or every quiet row in the
// log would disagree with itself.
TEST(measured_rung_equals_rung_when_no_demote) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);
  REQUIRE(!ctl.update(ok(0.3 * ctl.budget_base()), t));
  CHECK(ctl.measured_rung() == ctl.rung());
}

TEST(s3_residual_demote_is_exempt_from_min_between_changes) {
  // s1's instant residual path is exempt from min_between_changes_ms; s3's
  // now is too. s3_settle_ms (300) is longer than min_between_changes_ms
  // (150), so the blank would mask the spacing gate entirely — zero it to
  // isolate what this test is actually about.
  LadderCfg cfg = make_cfg_noprobe();
  cfg.s3_settle_ms = 0;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 4);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  const int before = ctl.rung();
  REQUIRE(ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t));
  t += 50;  // well inside min_between_changes_ms (150)
  CHECK(ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t));
  CHECK(ctl.rung() == before - 2);
}

// THE safety test. With the confirm window gone, s3_settle_ms
// blanking is the only guard the CONTROLLER still owns between a rung
// transition and a cascade on that transition's own FEC re-key debris.
// Attribution removes the debris upstream in main.cpp and the controller
// cannot tell the difference, so this pins the half the controller can
// defend on its own.
TEST(instant_s3_residual_still_respects_the_settle_blank) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 4);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // First demote opens the blank via mark_transition().
  REQUIRE(ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t));
  const int after_first = ctl.rung();
  const double transition_t = t;
  // Debris keeps arriving for the whole blank. Nothing may fire.
  for (t += 50; t < transition_t + cfg.s3_settle_ms; t += 50)
    CHECK(!ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t));
  CHECK(ctl.rung() == after_first);
}

TEST(s3_util_confirmed_demotes) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  t += cfg.probation_ms + cfg.s3_settle_ms + 200;
  const double start = t;
  // s3 pre-FEC loss high enough that u3 > down_util but no residual, s1 clean:
  for (; ctl.rung() == 2 && t - start < 2000; t += 50) ctl.update(ok3(0.0, 0.2), t);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.counters().demotes_s3_util == 1);
  CHECK(ctl.last_event().reason == CtlReason::S3Util);
}

// Coverage regression: the s3 residual path went instant and took its two
// confirm-window gap tests with it
// (`s3_residual_confirm_window_resets_across_an_s3_gap` /
// `..._an_invalid_sample_gap`), but the continuity gate they drove
// (ladder_controller.cpp, just above the s3_live/!s3_live split) also guards
// the s3 UTIL confirm window, which is still elapsed-time and still live.
// Nothing left in the suite drove a real s3_valid=false or sample_valid=false
// gap through it. One bad window, ~800 ms of no measurement, one more bad
// window would satisfy "800 - 0 >= confirm_ms" and demote on two samples
// 800 ms apart -- exactly the two-sample demote the confirm window exists to
// prevent. Breaking the run on any discontinuity errs toward NOT demoting.
// (Verified: this variant, with sample_valid staying true through the gap,
// still passes if the continuity gate is deleted -- the redundant `!s3_live`
// reset a few lines below covers it. It is the invalid-sample sibling right
// below that actually pins the gate; kept here anyway as the s3-side
// documentation half of the same finding, mirroring the pair that was
// deleted.)
TEST(s3_util_confirm_window_resets_across_an_s3_gap) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  t += cfg.probation_ms + cfg.s3_settle_ms + 200;
  ctl.update(ok3(0.0, 0.2), t);   // one bad window stamps s3_util_start_ms_
  t += 50;

  LinkHealth gap = ok3(0.0, 0.2);  // s3 util pressure present but UNMEASURABLE
  gap.s3_valid = false;
  gap.s3_expected_syms = 0;
  const double gap_end = t + 800;
  for (; t < gap_end; t += 50) CHECK(!ctl.update(gap, t));

  // First usable sample after the gap: 800 ms of wall clock since the stamp,
  // but only ever one bad window of actual evidence.
  CHECK(!ctl.update(ok3(0.0, 0.2), t));
  CHECK(ctl.rung() == 2);
  CHECK(ctl.counters().demotes_s3_util == 0);

  // A genuinely sustained run still demotes, timed from the post-gap sample.
  const double fresh = t;
  t += 50;
  for (; ctl.rung() == 2 && t - fresh < 2000; t += 50)
    ctl.update(ok3(0.0, 0.2), t);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.counters().demotes_s3_util == 1);
  CHECK(ctl.last_event().t_ms - fresh >= cfg.confirm_ms);
}

// The sibling half, and the only thing that exercises the continuity gate
// itself: update() early-returns on !sample_valid long before block 5a, so
// the "unmeasurable window breaks the run" branch inside 5a (the one the
// test above relies on) never runs at all during an s1 fade -- only the
// continuity gate, comparing against the stale s3_last_live_ms_, catches it
// on the far side of the gap. The run must still break.
TEST(s3_util_confirm_window_resets_across_an_invalid_sample_gap) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  t += cfg.probation_ms + cfg.s3_settle_ms + 200;
  ctl.update(ok3(0.0, 0.2), t);   // one bad window stamps s3_util_start_ms_
  t += 50;

  LinkHealth invalid;              // s1 window saw no symbols at all
  invalid.sample_valid = false;
  const double gap_end = t + 800;
  for (; t < gap_end; t += 50) CHECK(!ctl.update(invalid, t));

  CHECK(!ctl.update(ok3(0.0, 0.2), t));
  CHECK(ctl.rung() == 2);
  CHECK(ctl.counters().demotes_s3_util == 0);
}

TEST(s3_demote_kill_switch) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.s3_demote = false;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  t += cfg.probation_ms + cfg.s3_settle_ms + 200;
  for (double e = t; e < t + 3000; e += 50) ctl.update(ok3(0.0, 0.2, 0.05), e);
  CHECK(ctl.rung() == 2);                    // inert
}

TEST(s3_demote_during_probation_books_fail) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);                     // rung 2 now on probation
  t += cfg.s3_settle_ms + 100;
  const double start = t;
  for (; ctl.rung() == 2 && t - start < 3000; t += 50) ctl.update(ok3(0.0, 0.02, 0.01), t);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.counters().probation_fails == 1);
  CHECK(penalty_ms_for(ctl, t, 2) > 0);
}

TEST(rung_store_feeds_parked_samples) {
  LadderController ctl(make_cfg());
  double t = 0;
  ctl.update(ok(0.0), t);
  CHECK(ctl.rungs().stat(0).u.n == 1);
  t += 50;
  ctl.update(ok(0.0), t);
  CHECK(ctl.rungs().stat(0).u.n == 2);
  CHECK(ctl.rungs().stat(1).u.n == 0);
}

TEST(rung_store_blanks_post_transition_samples) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 1);
  const uint64_t n_before = ctl.rungs().stat(1).u.n;
  ctl.update(ok(0.0), t + 10);   // inside s3_settle_ms (300) blank: no feed
  CHECK(ctl.rungs().stat(1).u.n == n_before);
  ctl.update(ok(0.0), t + 400);  // past the blank: feeding resumes
  CHECK(ctl.rungs().stat(1).u.n == n_before + 1);
}

TEST(rung_store_residual_demote_sample_feeds_measured_rung) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 2);
  feed_for(ctl, t, 400, 0.5);    // clears the post-promote blank
  const uint64_t n_before = ctl.rungs().stat(2).u.n;
  LinkHealth bad = ok(0.0);
  bad.residual_loss = 0.01;
  ctl.update(bad, t);
  CHECK(ctl.rung() == 1);
  CHECK(ctl.rungs().stat(2).u.n == n_before + 1);  // fed BEFORE the demote
  CHECK(ctl.rungs().stat(2).resid.v > 0.0);
  CHECK(ctl.rungs().stat(2).exits_bad == 1);
  CHECK(ctl.rungs().stat(1).visits >= 1);
}

TEST(rung_store_util_demote_not_a_bad_exit) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 1);
  feed_for(ctl, t, 4000, 0.5);   // survive probation (3000 ms)
  const uint32_t bad_before = ctl.rungs().stat(1).exits_bad;
  for (int i = 0; i < 20 && ctl.rung() == 1; ++i) {
    ctl.update(ok(0.9 * ctl.budget_base()), t);
    t += 50;
  }
  CHECK(ctl.rung() == 0);
  CHECK(ctl.rungs().stat(1).exits_bad == bad_before);
}

// The probe column is labeled by the rung that was PROBED, not by the
// candidate whose budget scored it: with rung_offset 2 those differ.
TEST(rung_store_probe_labels_the_probed_rung) {
  LadderCfg cfg = make_cfg();
  cfg.probe.rung_offset = 2;
  LadderController c(cfg);
  c.update(okp(0.0, 2, 0.1), 0);
  CHECK(c.rungs().stat(2).probe_u.n == 1);
  CHECK(c.rungs().stat(1).probe_u.n == 0);
}

TEST(rung_store_evm_feeds_only_when_sampled) {
  LadderController ctl(make_cfg());
  double t = 0;
  LinkHealth h = ok(0.0);
  h.rf_evm_db = -20.0;
  ctl.update(h, t);
  CHECK(ctl.rungs().stat(0).evm_n == 1);
  CHECK(std::abs(ctl.rungs().stat(0).evm_db - -20.0) < 1e-9);
  t += 50;
  ctl.update(ok(0.0), t);         // NaN EVM (ok() default): no feed
  CHECK(ctl.rungs().stat(0).evm_n == 1);
}

TEST(rung_store_s3_steady_state_feeds_current_rung) {
  LadderController ctl(make_cfg());
  double t = 0;
  ctl.update(ok3(0.0), t);        // first sample; s3_live at rung 0
  CHECK(ctl.rungs().stat(0).u3.n >= 1);
}

MTEST_MAIN

// --- fade-aware demotes: regime cascade (Part A) --------------------------

TEST(fade_regime_cascade_shortens_util_confirm) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  // Clear rung 3's probation with neutral health, so the first demote below
  // is a genuine confirm-window Util demote (which arms the regime) rather
  // than an immediate Probation one (which deliberately does not).
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // First demote: sustained over-down_util pressure pays the FULL confirm.
  const double bad = 0.9 * ctl.budget_base();  // u = 0.9 > down_util 0.6
  double first_demote_t = -1;
  for (int i = 0; i < 40 && first_demote_t < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) first_demote_t = t;
  REQUIRE(first_demote_t > 0);
  CHECK(ctl.rung() == 2);
  // Regime armed: the NEXT demote confirms in fade.confirm_ms (100) +
  // min_between_changes (150) instead of confirm_ms (250).
  double second_demote_t = -1;
  for (int i = 0; i < 40 && second_demote_t < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) second_demote_t = t;
  REQUIRE(second_demote_t > 0);
  CHECK(ctl.rung() == 1);
  // In-regime step latency: >= 150 (min_between floor), < 250 (old confirm).
  const double step = second_demote_t - first_demote_t;
  CHECK(step >= 150.0);
  CHECK(step < 250.0);
}

TEST(fade_regime_expires_back_to_full_confirm) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.hold_ms = 500;  // short regime for the test
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  // Clear rung 3's probation so the demote below is a confirmed Util one,
  // which ARMS the regime — a Probation demote does not, and would leave
  // this test measuring legacy timing and asserting nothing about expiry.
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  const double bad = 0.9 * ctl.budget_base();
  double d1 = -1;
  for (int i = 0; i < 40 && d1 < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) d1 = t;
  REQUIRE(d1 > 0);
  REQUIRE(ctl.fade_active(d1));  // the regime really did arm
  // Go clean past the regime expiry, then re-apply pressure: the demote
  // must pay the FULL confirm_ms again (>= 250 from pressure onset).
  for (double end = t + 800; t < end; t += 50) ctl.update(ok(0.0), t);
  const double pressure_start = t;
  REQUIRE(!ctl.fade_active(pressure_start));  // regime expired before re-load
  double d2 = -1;
  for (int i = 0; i < 40 && d2 < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) d2 = t;
  REQUIRE(d2 > 0);
  CHECK(d2 - pressure_start >= 250.0);
}

TEST(fade_regime_s3_blanking_invariant_holds) {
  // In-regime s3-residual steps still respect s3_settle_ms — the re-key blank
  // is NOT shortened by the regime. There is no separate confirm to shorten
  // any more: the demote fires on the first live sample after the blank, in or
  // out of the regime.
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  // Clear rung 3's probation so the demote below is a confirmed Util one.
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // Enter the regime via a confirmed s1 util demote.
  const double bad = 0.9 * ctl.budget_base();
  double demote_t = -1;
  for (int i = 0; i < 40 && demote_t < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) demote_t = t;
  REQUIRE(demote_t > 0);
  // Immediately feed continuous s3 residual pressure (clean s1). The s3
  // demote may not fire before s3_settle_ms (300, blanks s3_live) has
  // elapsed, but fires instantly on the first live sample after that.
  double s3_demote_t = -1;
  for (int i = 0; i < 40 && s3_demote_t < 0; ++i, t += 50)
    if (ctl.update(ok3(0.0, 0.0, /*s3_resid=*/0.02), t)) s3_demote_t = t;
  REQUIRE(s3_demote_t > 0);
  CHECK(ctl.last_event().reason == CtlReason::S3Residual);
  CHECK(s3_demote_t - demote_t >= cfg.s3_settle_ms);        // blank fully honored
  CHECK(s3_demote_t - demote_t < cfg.s3_settle_ms + 50.0);  // fires on the very next sample
}

TEST(fade_cascade_kill_switch_is_legacy) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.cascade = false;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  // Clear rung 3's probation so BOTH demotes below run the confirm-window
  // Util path. Without this the first is an immediate Probation demote that
  // never arms the regime, and the assertion below would hold identically
  // with cascade=true — i.e. it would not test the kill switch at all.
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  const double bad = 0.9 * ctl.budget_base();
  double d1 = -1, d2 = -1;
  for (int i = 0; i < 40 && d1 < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) d1 = t;
  for (int i = 0; i < 40 && d2 < 0; ++i, t += 50)
    if (ctl.update(ok(bad), t)) d2 = t;
  REQUIRE(d1 > 0); REQUIRE(d2 > 0);
  CHECK(d2 - d1 >= 250.0);  // full confirm both times = today's behavior
  // The regime is still ARMED (and still observable) with the cascade killed
  // — only its effect on the confirm windows is suppressed, so the exported
  // label stays truthful about what the link is doing.
  CHECK(ctl.fade_active(d2));
  CHECK(!ctl.fade_active(d2 + cfg.fade.hold_ms));
}

// --- Part B: predictive fade trigger ---

TEST(fade_predict_fires_on_joint_ramp) {
  LadderCfg cfg = make_cfg_noprobe();
  // Keep rung 3's probation open across the whole test so the "no penalty
  // path" assertions below are load-bearing: a fade demote booked like the
  // residual/util ones would charge a probation failure and penalize the rung.
  cfg.probation_ms = 8000;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  // Establish baselines: 3 s of steady RF.
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) > 0);
  const auto before = ctl.counters();
  // Joint fade: RSSI -12 dB, SNR -6 dB — over both thresholds (8/4) once the
  // fast EWMA (tau 300 ms) catches up; must fire with reason fade.
  bool fired = false;
  double fire_t = -1;
  const double fade_start = t;
  for (double end = t + 2000; t < end && !fired; t += 50)
    if (ctl.update(rf(0.0, 27.0, -67.0), t)) { fired = true; fire_t = t; }
  REQUIRE(fired);
  CHECK(ctl.rung() == 2);
  CHECK(ctl.last_event().reason == CtlReason::Fade);
  CHECK(ctl.counters().demotes_fade == before.demotes_fade + 1);
  CHECK(ctl.counters().probation_fails == before.probation_fails);  // no penalty path
  CHECK(ctl.penalized(t).empty());
  // Sustain requirement: cannot fire before trigger_ms (300) of sustained
  // over-threshold, and the fast EWMA needs ~2-3 taus to cross — so the
  // fire lands well after fade_start + trigger_ms.
  CHECK(fire_t - fade_start >= cfg.fade.trigger_ms);
  // Regime armed by the fade demote:
  CHECK(ctl.fade_active(t));
}

TEST(fade_predict_requires_both_signals) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // RSSI-only drop: never fires.
  for (double end = t + 2000; t < end; t += 50)
    CHECK(!ctl.update(rf(0.0, 33.0, -70.0), t));
  CHECK(ctl.rung() == 3);
  // SNR-only drop: never fires.
  for (double end = t + 2000; t < end; t += 50)
    CHECK(!ctl.update(rf(0.0, 25.0, -55.0), t));
  CHECK(ctl.rung() == 3);
}

TEST(fade_predict_nan_breaks_sustain_run) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.trigger_ms = 300;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // Joint fade but a NaN window every 200 ms: the 300 ms sustain can never
  // complete, so it never fires.
  int i = 0;
  for (double end = t + 3000; t < end; t += 50, ++i) {
    LinkHealth h = (i % 4 == 3) ? ok(0.0)  // NaN RF fields (ok() leaves them NaN)
                                 : rf(0.0, 27.0, -67.0);
    CHECK(!ctl.update(h, t));
  }
  CHECK(ctl.rung() == 3);
}

TEST(fade_predict_gates_min_rung_and_kill_switch) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.min_rung = 3;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);  // below min_rung
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  for (double end = t + 2000; t < end; t += 50)
    CHECK(!ctl.update(rf(0.0, 27.0, -67.0), t));
  CHECK(ctl.rung() == 2);

  LadderCfg cfg2 = make_cfg_noprobe();
  cfg2.fade.predict = false;
  LadderController ctl2(cfg2);
  double t2 = 0;
  promote_to(ctl2, t2, 3);
  fade_baseline(ctl2, t2, 3200, 33.0, -55.0);
  REQUIRE(ctl2.probation_ms_left(t2) == 0);
  for (double end = t2 + 2000; t2 < end; t2 += 50)
    CHECK(!ctl2.update(rf(0.0, 27.0, -67.0), t2));
  CHECK(ctl2.rung() == 3);
}

TEST(fade_baseline_asymmetry_survives_3s_fade) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.min_rung = 99;  // block firing; test the EWMAs only
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  fade_baseline(ctl, t, 5000, 33.0, -55.0);
  // 3 s deep fade: baseline (fall tau 20 s) must NOT erode below threshold —
  // delta stays >= rssi_db the whole time after the fast EWMA settles.
  t += 50;
  for (double end = t + 3000; t < end; t += 50) ctl.update(rf(0.0, 27.0, -67.0), t);
  CHECK(ctl.fade_drssi() >= cfg.fade.rssi_db);
  CHECK(ctl.fade_dsnr() >= cfg.fade.snr_db);
}

TEST(fade_predict_fires_once_per_fade_event) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // 6 s of ONE sustained joint fade. The slow baseline falls at tau 20 s, so
  // delta() stays over threshold for the whole run; without a latch the
  // sustain run simply re-accrues and steps down again every trigger_ms
  // (300) — min_between_changes_ms (150) is no spacing gate at all. One fade
  // event must cost exactly one rung; anything further is Part A's job, on
  // MEASURED loss.
  // Utilization is neutral (0.3) rather than 0 so no clean window accrues:
  // a promote partway through would confound the rung count.
  int fires = 0;
  for (double end = t + 6000; t < end; t += 50)
    if (ctl.update(rf(0.3 * ctl.budget_base(), 27.0, -67.0), t)) ++fires;
  CHECK(fires == 1);
  CHECK(ctl.counters().demotes_fade == 1);
  CHECK(ctl.rung() == 4);
  CHECK(ctl.last_event().reason == CtlReason::Fade);
}

TEST(fade_predict_rearms_after_recovery) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // Fade event 1.
  for (double end = t + 2000; t < end; t += 50)
    ctl.update(rf(0.3 * ctl.budget_base(), 27.0, -67.0), t);
  CHECK(ctl.counters().demotes_fade == 1);
  const int after_first = ctl.rung();
  // Recovery: RF back to baseline. delta() dropping back under threshold is
  // what re-arms the latch — a latch that never re-armed would be a worse bug
  // than the repeated firing it fixes.
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.fade_drssi() < cfg.fade.rssi_db);
  REQUIRE(ctl.fade_dsnr() < cfg.fade.snr_db);
  // Fade event 2: a genuinely new event fires again, once.
  int fires = 0;
  for (double end = t + 2000; t < end; t += 50)
    if (ctl.update(rf(0.3 * ctl.budget_base(), 27.0, -67.0), t)) ++fires;
  CHECK(fires == 1);
  CHECK(ctl.counters().demotes_fade == 2);
  CHECK(ctl.rung() == after_first - 1);
}

TEST(fade_predict_latch_survives_nan_blip) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  fade_baseline(ctl, t, 3200, 33.0, -55.0);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  // Fade event fires once.
  for (double end = t + 2000; t < end; t += 50)
    ctl.update(rf(0.3 * ctl.budget_base(), 27.0, -67.0), t);
  REQUIRE(ctl.counters().demotes_fade == 1);
  const int after_first = ctl.rung();
  // A NaN telemetry blip mid-fade is absence of evidence, not evidence of
  // recovery — the RF condition is still genuinely over threshold either side
  // of it (the staleness gate NaNs these labels deliberately). Breaking
  // the sustain run on it is conservative; releasing the latch would not be.
  CHECK(!ctl.update(ok(0.3 * ctl.budget_base()), t));  // ok() leaves the RF labels NaN
  t += 50;
  REQUIRE(ctl.fade_drssi() >= cfg.fade.rssi_db);
  REQUIRE(ctl.fade_dsnr() >= cfg.fade.snr_db);
  // The same fade continues: the latch must still hold.
  int fires = 0;
  for (double end = t + 2000; t < end; t += 50)
    if (ctl.update(rf(0.3 * ctl.budget_base(), 27.0, -67.0), t)) ++fires;
  CHECK(fires == 0);
  CHECK(ctl.counters().demotes_fade == 1);
  CHECK(ctl.rung() == after_first);
}

// --- fade EWMA feed ---

// The EWMA feed used to sit below block 4's residual-demote
// return, so it was skipped during exactly the loss phase of a fade and
// fade_drssi/fade_dsnr (sideport link.ctl.fade, ctl-log S line) froze at
// stale values through the episodes the feature will be tuned from.
TEST(fade_ewmas_feed_on_a_residual_demote_tick) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  for (double end = t + 3200; t < end; t += 50)
    ctl.update(rf(0.3 * ctl.budget_base(), 33.0, -55.0), t);
  const double before = ctl.fade_drssi();
  REQUIRE(before < 1.0);
  LinkHealth h = rf(0.0, 25.0, -70.0);
  h.residual_loss = 0.01;  // instant residual demote: returns before block 4b
  REQUIRE(ctl.update(h, t));
  CHECK(ctl.last_event().reason == CtlReason::Residual);
  CHECK(ctl.fade_drssi() > before + 1.0);
  CHECK(ctl.fade_dsnr() > 0.0);
}

// The fade regime's shortened s3-util confirm used to be gated on
// link.attrib: with attribution off, the ~200 ms of debris that outlives
// s3_settle_ms lands between the in-regime 100 ms confirm and the legacy
// window, and u3 is scored against s3's much smaller budget so debris
// clears s3_down_util easily. Attribution is unconditional now, so the
// guard went with the switch and only the shortening remains.
TEST(fade_regime_shortens_the_s3_util_confirm) {
  auto follow_on_demotes = []() {
    LadderCfg cfg = make_cfg_noprobe();
    cfg.s3_demote = true;
    LadderController ctl(cfg);
    double t = 0;
    promote_to(ctl, t, 4);
    feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
    REQUIRE(ctl.probation_ms_left(t) == 0);
    const double bad = 0.9 * ctl.budget_base();
    double last_change = -1;
    for (int i = 0; i < 40 && last_change < 0; ++i, t += 50)
      if (ctl.update(ok(bad), t)) last_change = t;
    REQUIRE(last_change > 0);
    REQUIRE(ctl.fade_active(last_change));
    int follow_on = 0;
    for (double end = t + 4000; t < end; t += 50) {
      // Pre-FEC s3 debris only — no residual, so this exercises the util
      // path in 5b rather than the residual path in 5a. s1 stays clean.
      const double debris = (t - last_change < 500.0) ? 0.2 : 0.0;
      if (ctl.update(ok3(0.0, debris), t)) {
        ++follow_on;
        last_change = t;
      }
    }
    return follow_on;
  };
  CHECK(follow_on_demotes() > 0);
}

// --- hop restore + store blanking (in-flight hop) ---

// restore() re-enters a rung directly: no probe gate (probe is ENABLED in
// make_cfg() here, so a normal promote from 0 would need one), probation
// cleared immediately, and the ctl-log event says why.
TEST(restore_reenters_rung_without_probe_and_clears_probation) {
  auto cfg = make_cfg();          // probe ENABLED: a normal promote would need a probe
  LadderController ctl(cfg);
  double t = 0;
  feed_for(ctl, t, 1000, 0.0);
  REQUIRE(ctl.rung() == 0);
  ctl.restore(5, t);
  CHECK(ctl.rung() == 5);
  CHECK(ctl.last_event().reason == CtlReason::HopRestore);
  CHECK(ctl.last_event().from == 0 && ctl.last_event().to == 5);
  CHECK(ctl.probation_ms_left(t) == 0);
  CHECK(std::string(to_string(CtlReason::HopRestore)) == "hop_restore");
}

// blank_store() gates all three RungStore write sites: while blanked, the
// per-rung sample count (RungStat::u.n, exported as link.rungs[i].n) must
// not move even under elevated util; once the deadline passes, writes
// resume. The elevated-phase util (0.5) is deliberately kept UNDER
// down_util (0.6, the ladder default): at or above down_util a confirmed
// util demote fires within eff_confirm_ms regardless of blank_store (it
// gates the STORE only, never decisions), which would carry the sample off
// rung 2 for good and make the post-blank resumption unobservable on
// stat(2) -- not a blank_store bug, just the wrong util to probe it with.
TEST(blank_store_gates_every_store_write) {
  auto cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 2);
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);
  const auto before = ctl.rungs().stat(2).u.n;
  ctl.blank_store(t + 1000);
  feed_for(ctl, t, 600, 0.5);              // elevated util, but blanked
  CHECK(ctl.rung() == 2);                  // still parked: this really tests the blank
  CHECK(ctl.rungs().stat(2).u.n == before);
  feed_for(ctl, t, 600, 0.3);              // past the blank: writes resume
  CHECK(ctl.rungs().stat(2).u.n > before);
}

// blank_store() must gate ONLY the RungStore write, never the s3 demote
// decision itself -- the ladder runs UNFROZEN through the whole
// detect+hop+settle window (a demote or two, each an IDR, is expected and
// wanted), while the store simply must not learn from a window it knows is
// unrepresentative of the rung on a clean channel. This pins the split: with a
// blank active, an s3 residual condition that would normally demote still
// demotes, but the per-rung s3_resid EWMA it was measured on does not advance.
TEST(blank_store_does_not_suspend_s3_decisions_only_the_ewma) {
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 4);
  feed_for(ctl, t, cfg.probation_ms + 200.0, 0.3);  // retire probation
  const int before_rung = ctl.rung();
  const auto before_n = ctl.rungs().stat(before_rung).s3_resid.n;
  ctl.blank_store(t + 1000);
  const bool changed = ctl.update(ok3(0.3 * ctl.budget_base(), 0.0, 0.02), t);
  CHECK(changed);
  CHECK(ctl.rung() == before_rung - 1);
  CHECK(ctl.counters().demotes_s3_residual == 1);
  CHECK(ctl.last_event().reason == CtlReason::S3Residual);
  CHECK(ctl.rungs().stat(before_rung).s3_resid.n == before_n);
}

// --- fast fall (link.fast_fall_pre) ---------------------------------------
// kLadder goodput (HT20 rate / (1 + overhead_base)): 2.17, 9.75, 26.0, 34.7,
// 45.0, 54.2 Mb/s.

TEST(fast_fall_off_steps_one_rung) {
  LadderController ctl(make_cfg_noprobe());
  CHECK(ctl.fall_target(5, 0.7) == 4);
  CHECK(ctl.fall_target(1, 0.9) == 0);
  CHECK(ctl.fall_target(0, 0.9) == 0);
}

TEST(fast_fall_lands_on_the_rung_that_fits_what_gets_through) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fast_fall_pre = 0.5;
  LadderController ctl(cfg);
  CHECK(ctl.fall_target(5, 0.3) == 4);   // under the threshold: one rung
  CHECK(ctl.fall_target(5, 0.5) == 2);   // 54.2 x 0.5 = 27.1 -> 26.0
  CHECK(ctl.fall_target(5, 0.7) == 1);   // 54.2 x 0.3 = 16.3 -> 9.75
  CHECK(ctl.fall_target(4, 0.5) == 1);   // 45.0 x 0.5 = 22.5 -> 9.75 (26.0 does not fit)
  CHECK(ctl.fall_target(5, 1.0) == 0);   // nothing gets through
  CHECK(ctl.fall_target(2, 0.6) == 1);   // never less than one rung: 26.0 x 0.4 = 10.4 -> 9.75
}

TEST(fast_fall_on_a_residual_demote) {
  for (double ff : {0.0, 0.5}) {
    LadderCfg cfg = make_cfg_noprobe();
    cfg.fast_fall_pre = ff;
    LadderController ctl(cfg);
    double t = 0;
    promote_to(ctl, t, 5);
    LinkHealth h = ok(0.7);
    h.residual_loss = 0.1;
    CHECK(ctl.update(h, t));
    CHECK(ctl.rung() == (ff > 0 ? 1 : 4));
    CHECK(ctl.counters().fast_falls == (ff > 0 ? 1u : 0u));
    CHECK(ctl.last_event().reason == CtlReason::Residual);
  }
}

TEST(fast_fall_on_a_util_demote) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fast_fall_pre = 0.5;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  feed_for(ctl, t, 4000, 0.3);   // past probation, neutral load
  REQUIRE(ctl.rung() == 5);
  for (int i = 0; i < 40 && ctl.rung() == 5; ++i, t += 50) ctl.update(ok(0.6), t);
  CHECK(ctl.rung() == 1);        // 54.2 x 0.4 = 21.7 -> 9.75
  CHECK(ctl.last_event().reason == CtlReason::Util);
  CHECK(ctl.counters().fast_falls == 1u);
}

// --- promote latency guard (link.promote_lat_guard_ms) ----------------------
// Bench 2026-10-23 (ch 132, 4/20 -> 3/40): transit crossed 100 ms 0.7-1.2 s
// after each promote and kept climbing; the residual demote came 1.1-2.2 s
// after. A good promote's worst was 74 ms, for ~250 ms.

namespace {
LinkHealth okt(double transit_ms) {
  LinkHealth h = ok(0.0);
  h.transit_ms = transit_ms;
  return h;
}
}  // namespace

TEST(lat_guard_off_never_demotes) {
  LadderController ctl(make_cfg_noprobe());
  double t = 0;
  promote_to(ctl, t, 3);
  for (int i = 0; i < 20; ++i, t += 50) ctl.update(okt(300.0), t);
  CHECK(ctl.rung() == 3);
  CHECK(ctl.counters().demotes_latency == 0u);
}

TEST(lat_guard_sends_a_promote_that_cannot_drain_back) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.promote_lat_guard_ms = 100;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  const double promoted = t - 50;
  REQUIRE(ctl.probation_ms_left(t) > 0);
  // Inside the 300 ms post-change blank: a width switch's stall, ignored.
  for (; t < promoted + 300; t += 50) ctl.update(okt(250.0), t);
  CHECK(ctl.rung() == 3);
  // Past the blank: over at t0, t0+50 -- not yet sustained 100 ms.
  ctl.update(okt(120.0), t); t += 50;
  ctl.update(okt(140.0), t); t += 50;
  CHECK(ctl.rung() == 3);
  CHECK(ctl.update(okt(160.0), t));          // t0+100: back where it came from
  CHECK(ctl.rung() == 2);
  CHECK(ctl.last_event().reason == CtlReason::Latency);
  CHECK(ctl.counters().demotes_latency == 1u);
  CHECK(ctl.counters().probation_fails == 1u);
  bool pen3 = false;
  for (const auto& p : ctl.penalized(t)) pen3 = pen3 || p.first == 3;
  CHECK(pen3);
}

TEST(lat_guard_needs_it_sustained) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.promote_lat_guard_ms = 100;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  t += 300;
  // The good promote's shape: over for 100 ms at most between dips, and a
  // NaN window (no AU closed) breaks the run rather than bridging it.
  const double seq[] = {120, 150, 60, 130, 160, std::numeric_limits<double>::quiet_NaN(),
                        170, 180, 40, 74};
  for (double v : seq) { ctl.update(okt(v), t); t += 50; }
  CHECK(ctl.rung() == 3);
  CHECK(ctl.counters().demotes_latency == 0u);
}

TEST(lat_guard_only_during_probation) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.promote_lat_guard_ms = 100;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  feed_for(ctl, t, cfg.probation_ms + 200, 0.3);   // probation survived
  REQUIRE(ctl.rung() == 3);
  REQUIRE(ctl.probation_ms_left(t) == 0);
  for (int i = 0; i < 10; ++i, t += 50) {
    LinkHealth h = okt(300.0);
    h.pre_fec_loss = 0.3 * ctl.budget_base();
    ctl.update(h, t);
  }
  CHECK(ctl.rung() == 3);
  CHECK(ctl.counters().demotes_latency == 0u);
}

// --- fade.mode = edge_per -------------------------------------------------
// kLadder is all 20 MHz, so these open the width gate with edge_min_bw = 20.

namespace {
LadderCfg edge_cfg() {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fade.mode = FadeCfg::Mode::EdgePer;
  cfg.fade.edge_min_bw = 20;
  return cfg;
}

// Settles the SNR baseline at snr_db with no card losing, at neutral util.
void edge_baseline(LadderController& ctl, double& t, double snr_db) {
  for (const double end = t + 3200; t < end; t += 50) {
    LinkHealth h = rf(0.3 * ctl.budget_base(), snr_db, -55.0);
    h.card_loss_max = 0.0;
    ctl.update(h, t);
  }
}

int edge_fires(LadderController& ctl, double& t, double ms, double snr_db, double card_loss) {
  int n = 0;
  for (const double end = t + ms; t < end; t += 50) {
    LinkHealth h = rf(0.3 * ctl.budget_base(), snr_db, -55.0);
    h.card_loss_max = card_loss;
    if (ctl.update(h, t) && ctl.last_event().reason == CtlReason::Fade) ++n;
  }
  return n;
}
}  // namespace

TEST(edge_per_fires_when_falling_near_the_edge_with_a_card_losing) {
  LadderController ctl(edge_cfg());
  double t = 0;
  promote_to(ctl, t, 5);
  edge_baseline(ctl, t, 30.0);
  // SNR 30 -> 20 (falling 10 dB, under 22), one card losing 5 %; RSSI flat.
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 1);   // latched: once per fall
  CHECK(ctl.rung() == 4);
  CHECK(ctl.counters().demotes_fade == 1u);
  CHECK(ctl.last_event().detail.rfind("edge_per ", 0) == 0);
}

TEST(edge_per_needs_all_three) {
  {  // falling and near the edge, but no card losing
    LadderController ctl(edge_cfg());
    double t = 0;
    promote_to(ctl, t, 5);
    edge_baseline(ctl, t, 30.0);
    CHECK(edge_fires(ctl, t, 2000, 20.0, 0.0) == 0);
  }
  {  // falling with a card losing, but far from the edge (40 -> 30)
    LadderController ctl(edge_cfg());
    double t = 0;
    promote_to(ctl, t, 5);
    edge_baseline(ctl, t, 40.0);
    CHECK(edge_fires(ctl, t, 2000, 30.0, 0.05) == 0);
  }
  {  // near the edge with a card losing, but not falling (steady at 20)
    LadderController ctl(edge_cfg());
    double t = 0;
    promote_to(ctl, t, 5);
    edge_baseline(ctl, t, 20.0);
    CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 0);
  }
}

TEST(edge_per_stays_off_narrower_rungs) {
  LadderCfg cfg = edge_cfg();
  cfg.fade.edge_min_bw = 80;   // kLadder is 20 MHz
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  edge_baseline(ctl, t, 30.0);
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 0);
  CHECK(ctl.rung() == 5);
}

TEST(edge_per_ignores_an_impossible_snr) {
  // An 8812EU left in its 10 MHz MAC clock read SNR ~0 while it decoded
  // fine: a reading under 5 dB is broken, not a fade.
  LadderController ctl(edge_cfg());
  double t = 0;
  promote_to(ctl, t, 5);
  edge_baseline(ctl, t, 30.0);
  CHECK(edge_fires(ctl, t, 2000, 0.5, 0.05) == 0);
  CHECK(ctl.rung() == 5);
}

TEST(edge_per_rearms_once_the_snr_recovers) {
  LadderController ctl(edge_cfg());
  double t = 0;
  promote_to(ctl, t, 5);
  edge_baseline(ctl, t, 30.0);
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 1);
  edge_baseline(ctl, t, 30.0);   // back up: the delta falls under 6 dB
  REQUIRE(ctl.fade_dsnr() < 6.0);
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 1);
  CHECK(ctl.counters().demotes_fade == 2u);
}

TEST(rssi_snr_mode_ignores_card_loss) {
  // The default mode is unchanged: an SNR-only fall with a card losing
  // never fires it.
  LadderCfg cfg = make_cfg_noprobe();
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 5);
  edge_baseline(ctl, t, 30.0);
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.5) == 0);
}

// --- fast fall keyed on residual loss (link.fast_fall_resid) ----------------

TEST(fast_fall_resid_lands_on_the_fit) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.fast_fall_resid = 0.2;
  LadderController ctl(cfg);
  CHECK(ctl.fall_target(5, 0.0, 0.1) == 4);    // under the threshold: one rung
  CHECK(ctl.fall_target(5, 0.0, 0.5) == 2);    // 54.2 x 0.5 = 27.1 -> 26.0
  CHECK(ctl.fall_target(5, 0.0, 0.7) == 1);    // 54.2 x 0.3 = 16.3 -> 9.75
  cfg.fast_fall_pre = 0.5;
  LadderController both(cfg);
  CHECK(both.fall_target(5, 0.7, 0.5) == 1);   // the deeper target wins
  CHECK(both.fall_target(5, 0.5, 0.7) == 1);
}

TEST(fast_fall_resid_on_a_residual_demote_logs_why) {
  for (double ff : {0.0, 0.2}) {
    LadderCfg cfg = make_cfg_noprobe();
    cfg.fast_fall_resid = ff;
    LadderController ctl(cfg);
    double t = 0;
    promote_to(ctl, t, 5);
    LinkHealth h = ok(0.0);        // the pre-FEC window reads ~0 mid-slide
    h.residual_loss = 0.6;
    CHECK(ctl.update(h, t));
    CHECK(ctl.rung() == (ff > 0 ? 1 : 4));   // 54.2 x 0.4 = 21.7 -> 9.75
    CHECK(ctl.counters().fast_falls == (ff > 0 ? 1u : 0u));
    CHECK(ctl.last_event().detail.rfind("fast_fall ", 0) == (ff > 0 ? 0u : std::string::npos));
  }
}

// --- link.down_mcs_cap -----------------------------------------------------

namespace {
// The bundle's ladder shape: 20 MHz MCS0-4, then MCS3/4 at 40 and at 80.
const std::vector<Rung> kWidthLadder = {
    {0, 1.0, 0.75, 20}, {1, 0.75, 0.5, 20}, {2, 0.5, 0.25, 20},
    {3, 0.5, 0.25, 20}, {4, 0.5, 0.25, 20}, {3, 0.5, 0.25, 40},
    {4, 0.5, 0.25, 40}, {3, 0.5, 0.25, 80}, {4, 0.25, 0.25, 80}};
LadderCfg width_cfg(bool cap) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.ladder = kWidthLadder;
  cfg.down_mcs_cap = cap;
  return cfg;
}
}  // namespace

TEST(mcs_cap_steps_never_raise_the_mcs) {
  LadderController off(width_cfg(false));
  for (int r = 1; r <= 8; ++r) CHECK(off.step_below(r) == r - 1);
  LadderController on(width_cfg(true));
  const int want[9] = {0, 0, 1, 2, 3, 3, 5, 5, 7};   // 7 -> 5 and 5 -> 3 skip the MCS4 rungs
  for (int r = 0; r <= 8; ++r) CHECK(on.step_below(r) == want[r]);
  CHECK(on.fall_target(7, 0.0, 0.0) == 5);
  CHECK(on.fall_target(6, 0.0, 0.0) == 5);   // MCS4/40 -> MCS3/40: lower MCS, allowed
}

TEST(mcs_cap_a_slow_residual_walk_skips_the_mcs4_rungs) {
  for (bool cap : {false, true}) {
    LadderController ctl(width_cfg(cap));
    double t = 0;
    promote_to(ctl, t, 8);
    feed_for(ctl, t, 4000, 0.3);   // past rung 8's probation
    std::vector<int> walk;
    LinkHealth h = ok(0.0);
    h.residual_loss = 0.01;        // a little loss after repair: one step per sample
    for (int i = 0; i < 12 && ctl.rung() > 0; ++i, t += 200) {
      REQUIRE(ctl.update(h, t));
      walk.push_back(ctl.rung());
    }
    if (cap) {
      CHECK((walk == std::vector<int>{7, 5, 3, 2, 1, 0}));
      CHECK(ctl.counters().mcs_cap_skips == 2u);
    } else {
      CHECK((walk == std::vector<int>{7, 6, 5, 4, 3, 2, 1, 0}));
      CHECK(ctl.counters().mcs_cap_skips == 0u);
    }
    CHECK(ctl.counters().fast_falls == 0u);
  }
}

TEST(mcs_cap_residual_demote_logs_why) {
  LadderController ctl(width_cfg(true));
  double t = 0;
  promote_to(ctl, t, 7);
  feed_for(ctl, t, 4000, 0.3);
  LinkHealth h = ok(0.0);
  h.residual_loss = 0.01;
  CHECK(ctl.update(h, t));
  CHECK(ctl.rung() == 5);
  CHECK(ctl.last_event().reason == CtlReason::Residual);
  CHECK(ctl.last_event().detail == "mcs_cap skipped=1");
}

TEST(mcs_cap_applies_to_a_failed_promote) {
  for (bool cap : {false, true}) {
    LadderController ctl(width_cfg(cap));
    double t = 0;
    promote_to(ctl, t, 7);   // 6 -> 7, rung 7 on probation
    CHECK(ctl.update(ok(0.7 * ctl.budget_base()), t));
    CHECK(ctl.last_event().reason == CtlReason::Probation);
    CHECK(ctl.rung() == (cap ? 5 : 6));
  }
}

TEST(mcs_cap_caps_a_fast_fall_target) {
  LadderCfg cfg = width_cfg(false);
  cfg.fast_fall_resid = 0.2;
  LadderController off(cfg);
  const int fit = off.fall_target(7, 0.0, 0.6);
  REQUIRE(fit < 6);
  cfg.down_mcs_cap = true;
  LadderController on(cfg);
  const int capped = on.fall_target(7, 0.0, 0.6);
  CHECK(capped <= fit);
  CHECK(kWidthLadder[static_cast<size_t>(capped)].mcs <= 3);
  if (kWidthLadder[static_cast<size_t>(fit)].mcs <= 3) CHECK(capped == fit);
}

TEST(mcs_cap_applies_to_the_fade_demote) {
  LadderCfg cfg = width_cfg(true);
  cfg.fade.mode = FadeCfg::Mode::EdgePer;
  cfg.fade.edge_min_bw = 20;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 7);
  edge_baseline(ctl, t, 30.0);
  CHECK(edge_fires(ctl, t, 2000, 20.0, 0.05) == 1);
  CHECK(ctl.rung() == 5);
  CHECK(ctl.last_event().reason == CtlReason::Fade);
  CHECK(ctl.last_event().detail.rfind("edge_per ", 0) == 0u);
  CHECK(ctl.last_event().detail.find(" mcs_cap skipped=1") != std::string::npos);
}

TEST(edge_per_edge_follows_the_rung_width) {
  // The same 33 -> 25 dB fall with a card losing: under the 80 MHz edge
  // (26), over the 40 and 20 MHz ones (22).
  for (int top : {8, 6, 4}) {
    LadderCfg cfg = width_cfg(false);
    cfg.fade.mode = FadeCfg::Mode::EdgePer;
    cfg.fade.edge_min_bw = 20;
    cfg.fade.edge_snr_db_20 = 22.0;
    cfg.fade.edge_snr_db_40 = 22.0;
    cfg.fade.edge_snr_db_80 = 26.0;
    LadderController ctl(cfg);
    double t = 0;
    promote_to(ctl, t, top);
    edge_baseline(ctl, t, 33.0);
    CHECK(edge_fires(ctl, t, 2000, 25.0, 0.05) == (top == 8 ? 1 : 0));
    CHECK(ctl.rung() == (top == 8 ? 7 : top));
  }
}

TEST(edge_snr_for_picks_the_width_band) {
  FadeCfg f;
  f.edge_snr_db_20 = 21.0;
  f.edge_snr_db_40 = 23.0;
  f.edge_snr_db_80 = 25.0;
  CHECK(f.edge_snr_for(5) == 21.0);
  CHECK(f.edge_snr_for(10) == 21.0);
  CHECK(f.edge_snr_for(20) == 21.0);
  CHECK(f.edge_snr_for(40) == 23.0);
  CHECK(f.edge_snr_for(80) == 25.0);
  CHECK(f.edge_snr_for(160) == 25.0);
}

TEST(mcs_cap_leaves_the_latency_guard_alone) {
  LadderCfg cfg = width_cfg(true);
  cfg.promote_lat_guard_ms = 100;
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 7);   // came from 6
  LinkHealth h = ok(0.0);
  h.transit_ms = 150.0;
  bool fired = false;
  for (int i = 0; i < 40 && !fired; ++i, t += 50)
    fired = ctl.update(h, t) && ctl.last_event().reason == CtlReason::Latency;
  CHECK(fired);
  CHECK(ctl.rung() == 6);   // back to the rung it came from, MCS4/40 or not
}

// --- link.penalty_clear_on_climb --------------------------------------------

TEST(climbing_past_a_rung_forgets_its_failures) {
  for (bool clear : {false, true}) {
    LadderCfg cfg = make_cfg_noprobe();
    cfg.penalty_clear_on_climb = clear;
    cfg.probation_ms = 8000;   // longer than clean_ms: a climb never survives it
    LadderController ctl(cfg);
    double t = 0;
    promote_to(ctl, t, 1);
    CHECK(ctl.update(ok(0.7 * ctl.budget_base()), t));   // fail rung 1: k = 1
    REQUIRE(ctl.rung() == 0);
    t += 50;
    promote_to(ctl, t, 2);   // back past rung 1 before its probation could end
    LinkHealth r = ok(0.0);
    r.residual_loss = 0.01;
    for (int i = 0; i < 2; ++i, t += 200) ctl.update(r, t);
    REQUIRE(ctl.rung() == 0);
    promote_to(ctl, t, 1);
    const double fail_t = t;
    CHECK(ctl.update(ok(0.7 * ctl.budget_base()), fail_t));
    CHECK(penalty_ms_for(ctl, fail_t, 1) == (clear ? 1 : 2) * cfg.penalty_base_ms);
  }
}

// --- link.recover --------------------------------------------------------

namespace {
// Time to climb from the current rung to `target` on clean loss at the
// given RSSI (SNR flat).
double climb_ms(LadderController& ctl, double& t, int target, double rssi) {
  const double t0 = t;
  for (; ctl.rung() < target && t < t0 + 60000; t += 50) ctl.update(rf(0.0, 30.0, rssi), t);
  return t - t0;
}
LadderCfg recover_cfg(bool on) {
  LadderCfg cfg = make_cfg_noprobe();
  cfg.hold_after_down_ms = 0;   // the bundle's value
  cfg.recover.enable = on;
  return cfg;
}
// Up to rung 5 on a steady -55 dBm, then a dip at -75 dBm walks it down to 2.
void dip_to_2(LadderController& ctl, double& t) {
  promote_to(ctl, t, 5);
  for (const double end = t + 4000; t < end; t += 50)
    ctl.update(rf(0.3 * ctl.budget_base(), 30.0, -55.0), t);
  LinkHealth h = rf(0.0, 18.0, -75.0);
  h.residual_loss = 0.05;
  for (int i = 0; i < 3; ++i, t += 200) ctl.update(h, t);
  REQUIRE(ctl.rung() == 2);
}
}  // namespace

TEST(recover_climbs_back_fast_once_rssi_returns) {
  for (bool on : {false, true}) {
    LadderController ctl(recover_cfg(on));
    double t = 0;
    dip_to_2(ctl, t);
    const double ms = climb_ms(ctl, t, 5, -56.0);
    CHECK(ctl.rung() == 5);
    // Normal pace: clean_ms (5000) a rung. Recovery: 750 + the gates.
    if (on) CHECK(ms < 3 * 1000.0); else CHECK(ms >= 3 * 5000.0);
    if (on) CHECK(ctl.last_event().detail.rfind("recover ", 0) == 0);
  }
}

TEST(recover_waits_for_the_signal) {
  LadderController ctl(recover_cfg(true));
  double t = 0;
  dip_to_2(ctl, t);
  // RSSI still 10 dB down: normal pace.
  const double ms = climb_ms(ctl, t, 3, -65.0);
  CHECK(ms >= 5000.0);
  CHECK(ctl.last_event().detail.empty());
}

TEST(recover_stops_at_the_rung_the_dip_left) {
  // A dip from rung 4 to 2: fast back to 4, normal pace above it.
  LadderController ctl(recover_cfg(true));
  double t = 0;
  promote_to(ctl, t, 4);
  for (const double end = t + 4000; t < end; t += 50)
    ctl.update(rf(0.3 * ctl.budget_base(), 30.0, -55.0), t);
  LinkHealth h = rf(0.0, 18.0, -75.0);
  h.residual_loss = 0.05;
  for (int i = 0; i < 2; ++i, t += 200) ctl.update(h, t);
  REQUIRE(ctl.rung() == 2);
  CHECK(climb_ms(ctl, t, 4, -55.0) < 2 * 1000.0);
  CHECK(climb_ms(ctl, t, 5, -55.0) >= 5000.0);
}

TEST(recover_failed_promote_ends_the_fast_pace) {
  LadderCfg cfg = recover_cfg(true);
  LadderController ctl(cfg);
  double t = 0;
  dip_to_2(ctl, t);
  climb_ms(ctl, t, 3, -55.0);
  REQUIRE(ctl.rung() == 3);
  CHECK(ctl.update(rf(0.7 * ctl.budget_base(), 30.0, -55.0), t));   // probation fail
  REQUIRE(ctl.rung() == 2);
  t += 50;
  // Rung 3 is now penalized (penalty_base_ms); once that lapses, the climb
  // is back at the normal pace.
  const double ms = climb_ms(ctl, t, 3, -55.0);
  CHECK(ms >= cfg.penalty_base_ms);
  CHECK(ctl.last_event().detail.empty());
}

TEST(recover_failed_promote_opens_no_episode) {
  // A promote that falls straight back is not a dip: no fast climb after it.
  LadderCfg cfg = recover_cfg(true);
  LadderController ctl(cfg);
  double t = 0;
  promote_to(ctl, t, 3);
  for (const double end = t + 200; t < end; t += 50)   // still on probation
    ctl.update(rf(0.3 * ctl.budget_base(), 30.0, -55.0), t);
  REQUIRE(ctl.probation_ms_left(t) > 0);
  LinkHealth h = rf(0.0, 30.0, -55.0);
  h.residual_loss = 0.05;
  CHECK(ctl.update(h, t));
  REQUIRE(ctl.rung() == 2);
  t += 50;
  // Rung 3 is penalized; once that lapses the climb is the normal pace.
  const double ms = climb_ms(ctl, t, 3, -55.0);
  CHECK(ms >= cfg.penalty_base_ms);
  CHECK(ctl.last_event().detail.empty());
}
