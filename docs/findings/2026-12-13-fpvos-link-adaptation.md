# How fpvOS / Open8030 handles fades, and what mabur can take from it

**Status:** research only, nothing built. The ladder this compares against is
described in `docs/link-adaptation.md`; the uplink slot it informs lives on
branch `claude/uplink-slot-experiment` (`docs/uplink-slot-experiment.md`).

**Question:** a link has to work on the first flight through a new place (no
learned map, no per-place presets). How does fpvOS, an open firmware for
AR8030 digital FPV gear, cope with deep fast fades such as flying behind
concrete?

**Sources read** (public, shallow clones, 2026-12-13):
[gehee/fpvOS](https://github.com/gehee/fpvOS)
(`br-external/package/open8030/README.md`, `bb_config_fpvos_gnd.json`) and
[gehee/Open8030](https://github.com/gehee/Open8030)
(`docs/configuration.md`, `docs/wireless-protocol.md`). Open8030 is an open
re-implementation of the AR8030 radio firmware; its MCS table is the stock
vendor table.

## Answer: it does not predict; it reacts within a frame or two

1. **Slotted uplink in every radio frame.** The AR8030 runs a fixed frame:
   prepare intervals, broadcast receive, a special-user interval and the
   ground's (DEV) transmit slot. Their error-rule window of 256 frames is
   "about 1.2 s at 20 MHz", so a frame is ~4.7 ms (our arithmetic): the
   ground can talk to the air unit about every 5 ms.
2. **Down fast, up slow.** The ground scores every received frame (SNR plus
   the radio's own LDPC decode result) over an 8-sample window. It leaves an
   MCS row after 4 errored samples in 8 or 2 in a row, with a 15 ms
   `dw_keep_time`; it climbs only after 300 ms clean (`up_keep_time`); 50 ms
   `hold_time` between decisions; each row's up/down SNR thresholds sit
   ~1.5-2 dB apart.
3. **Resends repair small loss.** The radio re-sends errored frames itself.
   fpvOS found (indoor flight, 2026-11-16) that refusing a row for ~1 %
   errored frames held the MCS at its lowest at 20 dB SNR, because
   reflections keep a small error rate up; its default profile (BALANCED)
   has no errored-frame rule and lets resends repair.
4. **Rows below MCS0** (MCS -1, -2) for the deepest fades.
5. **Profiles** (low latency / balanced / quality) are a standing user
   preference, switched live, not per-place presets.
6. **Automatic width** 20 <-> 40 MHz on some receivers: narrow under one SNR,
   widen over a higher one, a stricter narrowing point for 4 s after a widen.

Counterparts: Open8030's own docs say sustained adaptation under loss is
unverified in its re-implementation (the tuning comes from stock firmware);
the AR8030 changes MCS in hardware, cheaply, while a mabur rung change also
moves the encoder bitrate and goes through the transition blanks; it is a
different PHY and coding, so none of its numbers transfer directly.

## What it means for mabur

mabur's fastest step-down is ~130 ms (post-FEC loss: one 50 ms tick plus the
~80 ms abandonment horizon); the predictor ~0.5 s. fpvOS's is ~15-30 ms. The
gap is two things:

- **Deciding on FEC abandonment instead of the radio's per-frame verdict.**
  The per-card FCS-fail count (`crc_fail`) is our per-frame verdict and is
  already counted.
- **Feedback every 50 ms (`feedback_ms`) instead of every ~5 ms.**

Candidates, all unbuilt and unreplayed:
1. A fast step-down: one rung after 2 feedback ticks in a row with
   bad-FCS or missing frames on the best card; climb back as today.
   Risk: in bando a single burst steps down, and every step is a visible
   bitrate change.
2. Faster feedback: an RCF per uplink slot (below).
3. Lean on FEC + NACK for short, small loss rather than stepping on it
   (fpvOS's BALANCED lesson).
4. 10 MHz as the "below MCS0" row, entered faster than today's video-stop
   rule.

## Slot rate: is ~5 ms worth it for us?

Estimate, unmeasured. Our hold per slot is the longest PPDU the drone can
start just before the tick + 400 µs, plus the drone's beacon (~0.15 ms);
the AR8030's slot is part of a designed frame with short guards.

| rung (longest PPDU) | hold per slot | at 16.7 ms (per frame) | at 8 ms | at 5 ms |
|---|---|---|---|---|
| MCS0/20, one 1405 B body (1.73 ms) | ~2.3 ms | 14 % | 28 % | 45 % |
| MCS3/20, 6-body aggregate (2.6 ms) | ~3.2 ms | 19 % | 40 % | 64 % |
| MCS3/20, one body (0.47 ms) | ~1.0 ms | 6 % | 13 % | 21 % |
| MCS4/40, 6-body aggregate (0.83 ms) | ~1.4 ms | 8 % | 17 % | 28 % |
| MCS4/80, 6-body aggregate (0.39 ms) | ~0.95 ms | 6 % | 12 % | 19 % |

The slot is meant to lift the video airtime budget from 0.6 to ~0.8
(+0.2). At 5 ms the hold eats all of that on every rung and more on the
low ones, so the link would carry less video than today. At one slot per
video frame it costs 6-19 %. A 5 ms grid only becomes affordable if the
drone stops starting long PPDUs just before the tick (option 3 in
`docs/uplink-slot-experiment.md`), which brings the hold near 0.5-0.6 ms,
~10-12 % at 5 ms.

What 5 ms would buy over ~16 ms: a 2-tick step-down in ~10 ms instead of
~33 ms, and a NACK's first send ~2.5 ms sooner on average. The encoder can
only act once per video frame (16.7 ms at 60 fps); MCS and FEC can act per
packet.
