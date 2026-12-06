#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "narrow_mode.h"
#include "ladder_controller.h"
#include "mabur/channel_set.h"
#include "mabur/link_key.h"
#include "mabur/uep_encoder.h"
#include "mabur/nack_tracker.h"

namespace maburgs {

/// USB device identifier for a radio card (VID, PID, instance index).
struct CardCfg {
  uint16_t usb_vid = 0x0bda;
  uint16_t usb_pid = 0;
  int index = 0;
};

/// Channel search + measurement over radio.channels. dwell/settle/min_rounds
/// are the measurement; search_ms the DISC burst at the start of an unlinked
/// dwell; op_window_ms the one-card beacon window on op; search_after_ms how
/// long every card holds op after a loss before sweeping; pick_margin how
/// much a candidate must beat the current channel by; one_card_ms the
/// one-card silent measurement prelude; max_ms the ceiling on an open pick.
/// What counts as busy air. Shared by every measurer -- the boot scout
/// and its pair ranker, the in-flight scout and its ranker, the verdict
/// engine -- so it lives under [radio.scan], not [hop]: a pinned GS with
/// no reactive hop still measures.
struct BusyCfg {
  int busy_dbm = -83;         // nf::kNhmAbsThDbm bucket edge (nhm_busy.h::busy_dbm_is_edge)
  double blocked_pct = 50.0;  // foreign busy airtime that makes a window/channel "blocked"
};

struct ScanCfg {
  int dwell_ms = 250;
  int settle_ms = 30;
  int min_rounds = 3;
  int search_ms = 100;
  int op_window_ms = 300;
  int search_after_ms = 5000;
  int pick_margin = 20;
  // Airtime margin (2026-10-11): with NHM busy readings, the start-up pick
  // keeps the current channel (where the link is, else the remembered one)
  // unless another is this many percentage points less busy. The event
  // score (pick_margin) then decides only without readings. 0 = off.
  double pick_busy_margin_pct = 5.0;
  int one_card_ms = 5000;
  int max_ms = 30000;
  BusyCfg busy;
};

/// In-flight channel hop verdict thresholds (the verdict engine).
struct HopVerdictCfg {
  double loss_pct = 3.0;
  double recovered_x = 3.0;
  // Floor on the recovered-symbols impaired term: fewer recovered symbols
  // than this never mark a window impaired, whatever the trailing mean.
  // 0 disables. Bench session 0232: 97 % of recovered-only
  // impaired windows at <= 3 % loss had 1-8 recovered.
  int recovered_min = 8;
  int weak_rssi_dbm = -78;
  int weak_snr_db = 12;
  int fading_drop_db = 6;
  // How far back the best card's RSSI reference reaches (median of the
  // unfrozen windows in this span). A range fade takes 10 s and more to
  // develop; with 5 s the reference sank with it and `fading` let go while
  // the signal was still 30 dB down (GS session 0046 412 s, -77 to -83 dBm
  // at MCS0, read `interfered`). The recovered and AU references stay 5 s.
  int fading_ref_ms = 20000;
  int foreign_pps = 50;
  int fa_pps = 100;
  // `contended` and `raised` need every card that has a reading this window
  // to see it (the minimum across valid cards, as `blocked` already does).
  // GS cards sit centimetres apart: a real transmitter or noise source
  // reaches both. One card's own count is that card: session 0045's hop at
  // 191.5 s rode card 1's 17-19 false detections per window against card
  // 0's 1-2, and card 1 read 3-7x card 0 through two sessions whichever was
  // stronger. false = any card (the rule before gs26).
  bool all_cards = true;
  // AU rate below this fraction of the trailing per-window AU mean reads
  // `starved` even when a trickle of own frames still arrives (bench
  // session 0232: 5-30 own frames/s under a long-frame jam).
  // 0 disables the AU term. 60->30 fps low-power is 0.5, so keep it below.
  double starved_frac = 0.25;
  // Sustained unexplained loss (flight 2026-10-11): an impaired window that
  // is neither weak nor fading, and carries no foreign/FA/busy evidence,
  // classifies `interfered` instead of `unknown` once the mean pre-FEC loss
  // over the last sustained_ms of valid windows reaches sustained_loss_pct.
  // Channel 64 lost 0.5-3.8 % at 33-40 dB SNR for 100 s with no visible
  // cause, and `unknown` never hops. A 10 s mean >= 0.5 % separated it from
  // every clean-channel window of two flights (0 of ~3,200). 0 disables.
  int sustained_ms = 10000;
  double sustained_loss_pct = 0.5;
  // ...and only while the best card's measured SNR is at least this: loss
  // at high SNR is not a range problem (channel 64 lost at 33-40 dB), while
  // a fade slower than the fading_ref_ms RSSI reference is absorbed into it
  // and never reads `fading`. A card without a real SNR (relay) never satisfies it.
  int sustained_min_snr_db = 20;
  // What the sustained-loss mean is taken over (backlog item 7, 2026-10-20):
  // true = post-FEC loss only (source symbols the decoder abandoned: video
  // the viewer lost), false = pre-FEC loss (the 2026-10-11 rule). Pre-FEC
  // fired on the link's own repaired loss at 35 Mb/s -- flight 2026-10-12
  // hopped 112 -> 64 with zero foreign traffic at 0.34 % pre-FEC that FEC
  // repaired in full -- and each hop costs ~130 ms of video.
  bool sustained_post_fec = true;
};

/// In-flight channel hop (docs/inflight-channel-hop.md). Runs in
/// auto mode only: radio.channel = N pins the link and the reactive layer
/// is off (ChannelCore::reactive_). What counts as busy air is
/// radio.scan.busy, shared with the boot scout.
struct HopCfg {
  int window_ms = 150;
  int persist = 2;
  int dwell_observe_ms = 5;
  int dwell_period_ms = 333;
  int rank_visits = 5;
  int rank_max_age_ms = 10000;
  // 1000, not 500: hops touching the 8822E spur pairs confirmed in
  // 423-460 ms, and 500 withdrew orders the drone had already obeyed -- a
  // 60 s split (bench 2026-09-26). Code and bundle alike since gs14.
  int confirm_ms = 1000;
  // While the op channel reads blocked, an unconfirmed order is kept this
  // long (from the order) before it is withdrawn -- the jam that blocks the
  // op usually blocks the uplink carrying the order too (bench session
  // 0232). <= confirm_ms disables the extension.
  int confirm_extend_ms = 3000;
  int verify_ms = 1000;
  int cooldown_ms = 2000;
  int max_hops_per_min = 4;
  int backoff_ms = 30000;
  int one_card_repeats = 5;
  // Freshness-burst pacing when the burst card is a relay: its sweep blanks
  // it for ~280 ms, so 333 ms (dwell_period_ms) in Hold would leave it ~85
  // % deaf.
  int relay_burst_period_ms = 1000;
  // In-flight scouting takes a card off the link channel for ~8 ms dwells
  // (backlog item 7). scout_fast_rungs = false pauses them while the op
  // rung is 40 or 80 MHz and the last verdict is healthy -- the fast rungs
  // have the least FEC margin and the most to lose -- and lets them run at
  // the 20 MHz rungs and whenever the link is impaired (when a better
  // channel is worth finding). scout_better_margin_db > 0 also pauses them
  // while the card that would dwell is the better receiver by at least that
  // much SNR (unless impaired): the dwell would leave the link on the worse
  // card (flight 2026-10-12: card 1 lost ~3x what card 0 did).
  bool scout_fast_rungs = false;
  double scout_better_margin_db = 3.0;
  // A hop order puts the ladder back on the rung it flew before the trouble
  // began (the verdict's ref_rung): right after an interferer, wrong in a
  // fade. true = when the order's verdict carries range evidence (weak or
  // fading), the ladder keeps its current rung instead of being raised to
  // ref_rung (a lower ref_rung is still taken). Flight 0009: two orders in
  // one fade raised rung 2 and 0 to MCS4/40 and the link starved at once.
  // false = the restore as before gs17.
  bool fade_keeps_rung = true;
  HopVerdictCfg verdict;
};

/// Radio hardware: channel, bandwidth, cards, and transmit card selection.
struct RadioCfg {
  // The channel set: the drone parks on a member, the
  // GS picks among them. Both ends list the same set (the drone's may be a
  // superset). Validated by mabur::channel_set_issue.
  std::vector<uint8_t> channels{40, 64, 112, 144};
  // `channel = "auto"` -> nullopt (measure the set, boot hop); a member ->
  // pinned there, no measurement.
  std::optional<uint8_t> pin;
  // HT20/HT40: validated to 20 or 40 in
  // config.cpp, and 40 additionally requires `channel` to sit on a standard
  // 5 GHz pair (mabur::ht40_offset) -- a 20-tuned receiver cannot hear a 40
  // MHz transmission at all (docs/bw40.md).
  uint8_t width = 20;
  // Cards drop to 20 MHz while a 20 MHz rung is flown (width_policy.h),
  // ~0.5-1 dB on video there; the 20 -> 40 probe widens one card first.
  // Off = the cards stay at the home width (40) on every rung below 80.
  // On in code and bundle alike since gs14 (the bundle since gs10).
  bool narrow_20 = true;
  // Card hops: false = a card tuned 80 MHz, or one whose 40 MHz pair side
  // changes, takes devourer's FastSetChannel (the full channel set, batched)
  // -- the 80 MHz lean hop (FastRetune) is the prime suspect for the
  // after-hop deafness in docs/next-build-backlog.md item 0. true = every
  // hop is FastRetune, as gs8/gs9 did.
  bool fast_hop_at_80 = false;
  // devourer's batched channel set (DeviceConfig tuning.batched_chset): a
  // card width switch or a FastSetChannel hop sends its register writes in
  // batches -- ~60 USB round trips instead of ~190, est. a few ms instead of
  // 65-91 ms. false = the plain path, one round trip per register access.
  bool batched_tune = true;
  // devourer's lean width switch (tuning.lean_width) on every card: a width
  // switch writes only what the full set would change, and falls back to
  // the full set when unsure. On by default after gs15: 11-13 ms per card
  // switch against 25-36 (bench, 0 readback misses). The cards' 40 <-> 20
  // switches have not run lean on a real chip. Needs batched_tune.
  bool lean_width = true;
  // With lean_width: read back and fall back on any difference.
  bool lean_verify = true;
  // > 0: each card width switch and full-set hop runs its calling thread
  // and that card's RX thread at this SCHED_FIFO priority, then restores
  // both (mabur/rt_boost.h). The drone measured 14-17 ms with it against
  // 79-135 without; the GS cards (25-36 ms) have not run it. 0 = off, the
  // default: the GS switches one card at a time, so a switch never deafens
  // it, and 60 would outrank the player's frame-release thread (10).
  int switch_rt_prio = 0;
  // Log a warning at start for each channel of the set (or the pin) where
  // an RTL8812EU drone's radio stalls on its own spur (mabur/spur_channels.h:
  // 153, 161, 169, 177; 173 at 40/80). Warns only, never refuses.
  bool spur_warn = true;
  // devourer's 5880 MHz notch (tuning.spur_ext_8822e: 177@20 and the
  // 173+177 pair) on every card. Not a vendor setting, untested on air.
  bool spur_ext = false;
  // Empty + auto_scan: probe the bus and use every supported card found
  // (card_scan.h). A non-empty list pins exactly those devices and skips
  // the probe entirely -- that is the config-only way to fly one card.
  std::vector<CardCfg> cards;
  bool auto_scan = true;
  int tx_card = -1;            // -1 = auto-select (Plan 2)
  // CPE510 mabur-relay units (protocol v4 over UDP), "ipv4:port" each
  // (numeric; the UDP transport resolves nothing). Every entry becomes a RemoteCard AFTER the USB cards, in this order. Empty =
  // none. Several are supported by the code; the CPE firmware fixes every
  // unit at 10.83.11.1, so more than one needs a firmware addressing change.
  std::vector<std::string> relays;
  ScanCfg scan;
};

/// FEC configuration: sliding-window decoder parameters.
struct FecCfg {
  // Per-layer symbol size (stream 0..1); must match the drone's fec config
  // layer-for-layer or that layer's SBI framing misparses on the receive
  // side: subblocks_failed (sbf) climbs for that layer, or — if the
  // mismatched stride exceeds the body region — bodies increments while
  // symbols_in (si) stays frozen at 0. Not silent, but not bad_cfg either;
  // symbols never reach the sliding-window decoder to be flagged there.
  // JSON: scalar fans out, or 2-array.
  std::array<int, 2> symbol_size = {64, 64};
  int seq_horizon = 512;
};

/// Link-layer configuration: feedback rate, keepalive.
struct LinkCfg {
  int feedback_ms = 100;
  int beacon_keepalive_ms = 1000;
  // RCF slotting (gs-uplink-self-blanking findings): while video
  // flows, hold each control frame until the next AU completes so the send
  // lands in the drone's inter-AU idle instead of killing the next PPDU on
  // both RX cards. Max hold before sending anyway; 0 disables.
  int rcf_slot_hold_ms = 30;
  // ArrivalTracker guard, symbols: a seq is booked missing -- and shows as
  // link.pre_fec_loss, the OSD's LOSS row and the ladder's util input -- once
  // a later seq arrives this far ahead of it; a symbol heard after that
  // counts `late` and is never un-booked. The drone's parallel USB TX pool
  // (tx_threads x 3-frame URBs, ~12 bodies = 48 symbols in flight) reorders
  // bodies on air, so the old 32 (one FEC window) booked ~1 % of every burst
  // as missing-then-late on a bench with 0.008 % real loss. Bench sweep at
  // rung 5 (OSD pre-FEC loss / arr_late per s): 64 -> 0.67 % / 47,
  // 96 -> 0.23 % / 16, 128 -> 0.09 % / 5, 192 -> 0.02 % / 0.2, real repairs
  // flat at 0.1-0.6/s throughout. Cost of a bigger guard is booking delay on the
  // ladder's util input: 192 symbols is ~60 ms at rung 5, ~165 ms at rung 0,
  // both under the feedback period + probation.
  int arrival_guard_syms = 192;
  // Software NACK, base layer (docs/fec-nack.md). On in code and bundle
  // alike since gs14 (the bundle since gs10): a file without [link.nack] or
  // its enable key asks too. NackCfg's own default stays off -- the tracker
  // is shared with tools that must not ask. lookback < fec.seq_horizon
  // (checked).
  mabur::NackCfg nack = [] { mabur::NackCfg n; n.enable = true; return n; }();
  // 10 MHz bottom rung (backlog item 10, narrow_mode.h). Optional
  // [link.narrow10]: on in code and bundle alike since gs14 (absent = on);
  // NarrowCfg's own default stays off, so a ChannelCoreCfg built without
  // this config (the web GS) keeps it off. maburgs turns it off while
  // link.static_mcs pins the link (the ladder that feeds it is not ticked).
  // Its gs21 video-stop rule (`silence`) is on here too, so a kept config
  // without the key runs it.
  NarrowCfg narrow10 = [] {
    NarrowCfg n;
    n.enable = true;
    n.silence = true;
    return n;
  }();
  // Static-link mode: when static_mcs >= 0 the adaptive controller is
  // bypassed entirely and every RCF commands exactly this MCS/FEC overhead
  // (HT, 20 MHz). Rendezvous/keep-alive/failsafe machinery is unaffected.
  // For bench debugging with a fixed operating point.
  int static_mcs = -1;
  // gs18: first-boot floor calibration (floor_cal.h). A d19 drone that has
  // not verified 40/80 MHz at its learned IGI floor gets those widths held
  // for it while disarmed and linked, with the progress on screen.
  bool floor_cal = true;
  // Actual-air overhead (airtime-balance-uep): literal, not a scaled cmd
  // value. Default 0.5 is the old cmd-value default (0.25) x2 -- see the
  // rule note in gs/src/config.cpp's load_config. Same-rate fixed pairs:
  // a base/enh pair, both defaulting to the old scalar's value, each
  // applied to its own stream.
  double static_overhead_base = 0.5;
  double static_overhead_enh = 0.5;
  // Width of the static-pin op (link.static_mcs >= 0), 20 or 40; 40 needs
  // radio.width = 40. Lets the bench pin a 40 MHz rung.
  int static_bw = 20;

  // Measured-loss ladder controller config (docs/link-adaptation.md): rungs
  // (post-`max_mcs` filter) plus the util/timing thresholds LadderController
  // decides on. Default ladder is the static feasibility floor — rung 0 is
  // the failsafe every controller starts and falls back to. mcs6 rides ov
  // 0.5, i.e. cmd-value 0.25 (not the originally designed 0.15): with bpb=4
  // a dead body is a 4-symbol cluster, and 0.15 leaves the s3 window unable
  // to absorb two dead bodies — see
  // docs/findings/2026-07-27-mcs6-bench-anomaly.md ov0.25 experiment.
  // Values are actual-air overhead (airtime-balance-uep, global rule:
  // every cmd-value default this migration touches x2) — {0,1.0}->{0,2.0},
  // {2,0.5}->{2,1.0}, {4,0.25}->{4,0.5}, {5,0.25}->{5,0.5}, {6,0.25}->{6,0.5},
  // {7,0.1}->{7,0.2}.
  // Same-rate fixed pairs: overhead is a base/enh pair; the
  // struct default duplicates each rung's value into both fields.
  //
  // The multi-rung drop (fast_fall_pre 0.5) and the promote latency guard
  // (promote_lat_guard_ms 100) are on in code and bundle alike since gs15;
  // the edge_per fade rule, the residual-keyed drop (fast_fall_resid 0.2),
  // penalty_clear_on_climb and link.recover since the build after gs15
  // (operator's choice 2026-10-30, unflown), and down_mcs_cap since gs21
  // (flights 0019-0021), so a GS config written before those keys existed
  // runs them too. The edge_per rule's per-width edge (24/24/26 dB at
  // 20/40/80 MHz) on every rung 20 MHz and wider since gs25 (flight 0035:
  // at 22 dB, 80 MHz only, it never fired). LadderCfg's own defaults stay
  // off for the controller's unit tests.
  LadderCfg ladder_cfg = [] {
    LadderCfg l{{{0, 2.0, 2.0},
                 {2, 1.0, 1.0},
                 {4, 0.5, 0.5},
                 {5, 0.5, 0.5},
                 {6, 0.5, 0.5},
                 {7, 0.2, 0.2}}};
    l.fast_fall_pre = 0.5;
    l.promote_lat_guard_ms = 100;
    l.fade.mode = FadeCfg::Mode::EdgePer;
    l.fade.edge_snr_db_20 = 24.0;
    l.fade.edge_snr_db_40 = 24.0;
    l.fade.edge_snr_db_80 = 26.0;
    l.fade.edge_min_bw = 20;
    l.fast_fall_resid = 0.2;
    l.penalty_clear_on_climb = true;
    l.down_mcs_cap = true;
    l.recover.enable = true;
    return l;
  }();

  // Pairing key (docs/link-pairing.md): the key FILE path. The
  // file is read at load; a missing file means the compiled-in default (and
  // a boot log line), a malformed one fails boot naming the file.
  std::string key_file = "/etc/mabur.key";
  mabur::LinkKey key = mabur::kDefaultLinkKey;   // resolved at load
  bool key_is_default = true;
  std::string key_source;                        // path, "default", or "link.key" (GS overlay)
};

/// Video reassembly tuning (PR C: the RTP output destination is gone --
/// video leaves maburgs via the shm AU ring; see AuRingOutCfg):
/// gap_timeout_ms before an unfilled chunk gap is truncated, and lookahead
/// frames ahead of head-of-line before it is force-advanced.
struct VideoCfg {
  int frame_gap_timeout_ms = 50;
  // Rate-aware ceiling for the gap timeout (gap_timeout_policy.h): at low
  // rungs the TX window's repair lifetime outlives the fixed floor, so the
  // timeout stretches toward the window's time-span, clamped here. 0
  // disables the stretch (fixed floor). Must stay below FrameStream's
  // 500 ms stall-reset backstop; the config range enforces that.
  int frame_gap_timeout_max_ms = 150;
  int frame_lookahead = 8;
};

/// MSP DisplayPort OSD side-channel output: whole reassembled snapshots go
/// out as UDP datagrams (maburplay renders them).
/// symbol_size/window must match the drone's msp config.
struct MspCfg {
  bool enable = false;
  std::string out_host = "127.0.0.1";
  int out_port = 14560;
  int symbol_size = 1312;
  int window = 16;
};

/// One stats-sideport destination.
struct StatsOut {
  std::string host = "127.0.0.1";
  int port = 8300;
};

/// Stats sideport: periodic UDP JSON datagram with link/FEC/video stats
/// (docs/observability.md).
///
/// `out` is the destination list and is ALWAYS non-empty after load: with
/// no `out` key it holds the single legacy host/port pair. It exists
/// because UDP unicast delivers a datagram to exactly one socket
/// (SO_REUSEPORT load-balances, it does not duplicate), so consumers
/// cannot simply share a port -- which is why statsrec has to re-emit, and
/// why maburplay's OSD would otherwise depend on statsrec staying alive.
///
/// `enable` gates the UDP sinks ONLY -- :8302 feeds maburplay's GS OSD, so
/// turning debug logging on or off must never blank it, and turning `enable`
/// off must not disable flight.jsonl (gs/src/stats_sink.h). `interval_ms` is
/// the snapshot cadence, shared by the sideport and flight.jsonl; there is
/// deliberately no separate debug_log.flight_period_ms.
struct StatsCfg {
  bool enable = false;
  int interval_ms = 500;  // clamped to [100, 10000] at load
  std::vector<StatsOut> out{StatsOut{}};
};

/// Shared-memory AU ring for the native player / ausniff gate.
struct AuRingOutCfg {
  bool enable = false;
  std::string path = "/dev/shm/mabur-au";
  std::string socket = "/run/mabur-au.sock";
  int slot_kb = 512;    // payload capacity per slot
  int slot_count = 16;  // 16 x 512 KiB = 8 MiB default ring
};

/// Debug logs: the per-session directory of machine-parsed files (ctl, probe,
/// au, flight jsonl written by maburgs; lat written by maburplay, which
/// follows the /tmp/mabur-session marker and has no config of its own).
/// Default OFF: nothing is written until this is turned on.
struct DebugLogCfg {
  bool enable = false;
  std::string dir = "/media/dvr/log";
  int ctl_period_ms = 1000;  // ctl.log S lines
  int rung_period_s = 10;    // ctl.log R lines (the per-rung store snapshot)
};

/// Uplink-slot experiment (docs/uplink-slot-experiment.md,
/// mabur/uplink_slot.h): RCFs are aimed into the drone's TBTT hold. The grid
/// comes from the drone's beacons (interval_tu must match its [slot]);
/// aim_us is measured from the beacon's RX timestamp, lead_us is submit ->
/// air plus the fastest USB delivery (one constant, tuned on the bench).
/// The TX cards' VO category runs AIFS vo_aifs_us with no backoff and a
/// lifetime_us FIFO lifetime; RCFs ride VO, everything else is unchanged.
/// Without a locked grid (no beacons for lock_timeout_ms) RCFs go the
/// normal way (link.rcf_slot_hold_ms).
struct SlotGsCfg {
  bool enable = true;
  int interval_tu = 49;
  int aim_us = 1250;
  int lead_us = 1500;
  int lifetime_us = 1000;
  int vo_aifs_us = 30;
  int lock_timeout_ms = 1000;
  int report_s = 10;
};

/// Ground station configuration: radio, FEC, link, video reassembly, AU ring, MSP OSD.
struct Config {
  RadioCfg radio;
  FecCfg fec;
  LinkCfg link;
  VideoCfg video;
  MspCfg msp;
  StatsCfg stats;
  AuRingOutCfg au_ring;
  DebugLogCfg debug_log;
  HopCfg hop;
  SlotGsCfg slot;

  /// Builds decoder configuration with per-stream RS and UEP overhead
  /// (2 streams since the airtime-balance-uep fold-in).
  std::array<mabur::UepLayerCfg, 2> uep_layers() const;
};

/// One radio/width validation failure: `field` and `why` exactly as
/// load_config reports them ("config: ...: <field>: <why>").
struct ConfigIssue {
  std::string field, why;
};

/// radio.width's own checks: 20 or 40, and 40 only on a channel with a
/// standard 5 GHz HT40 pair (mabur::ht40_offset). load_config runs it on the
/// file's radio section; the web GS runs it on its page channel/width
/// override. std::nullopt = OK.
std::optional<ConfigIssue> radio_width_issue(uint8_t channel, int width);

/// Ladder/static-pin width vs the receiver's tuned width: a 40 MHz rung or
/// static_bw pin needs width 40 (a 20-tuned receiver cannot hear HT40).
/// load_config runs it against radio.width; the web GS (GS mode) against
/// its override. std::nullopt = OK.
std::optional<ConfigIssue> link_width_issue(const LinkCfg& link, int width);

/// Loads configuration from a TOML file (MABUR_GS_BUNDLE_DIR/maburgs.default.toml).
/// Fail-fast: missing keys use struct defaults; unknown keys, out-of-range values,
/// or missing file throw std::runtime_error("config: <file>:<line>: <field>: <why>").
///
/// `defaulted`, when non-null, receives "dotted.key=value" for every known
/// key the file did not set. main() prints it once at startup so a
/// hand-transcribed config shows its gaps in the log, not in the air.
///
/// `overlay_path`, when non-empty, names a second TOML file deep-merged into
/// the main document BEFORE any validation: tables merge key-by-key, every
/// other value (arrays included -- `[[link.ladder]]` replaces the whole
/// ladder) replaces. Strict-key and range checks then run on the merged
/// document exactly as for a single file. The web GS writes its config form
/// as an overlay; maburgs never passes one.
Config load_config(const std::string& path,
                   std::vector<std::string>* defaulted = nullptr,
                   const std::string& overlay_path = {});

}  // namespace maburgs
