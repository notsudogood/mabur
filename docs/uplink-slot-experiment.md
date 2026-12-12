# Uplink-slot experiment

A side project, on its own branches (`claude/uplink-slot-experiment` in
mabur, sbc-groundstations and openipc-builder) and its own release tags. The
mainline gs/d images do not carry it. The design is Tipo Man's slot
protocol (`docs/next-build-backlog.md` item 17): the drone's chip cuts a
quiet window on a fixed grid, and the GS aims its reports (RCF) into it.

## What runs

**Drone** (`[slot]` in `/etc/mabur.toml`, `drone/src/main.cpp`):
- beacons every `interval_tu` (49 TU = 50.2 ms) from the mabur address
  (devourer `StartBeacon`);
- holds its own TX from `setup_us` before each beacon tick until the hold
  after it (devourer `SetTbttProhibit`, register 0x540). The hold follows
  the op: the longest PPDU it can send (an aggregate at low rungs) +
  `margin_us`, never under `hold_us`, so the window has quiet in it even
  when a long frame started just before the tick;
- `carrier_sense = "off"` (Tipo Man's setup: the drone never defers);
- logs every `report_s` where in its own period each RCF arrived:
  `maburd slot: rcf in_hold=a/n ms: c0 c1 c2 ... rest r hold h us` --
  1 ms bins from the beacon tick, `in_hold` = arrivals inside the hold.
  **This is the number that says whether the experiment works.** Also
  `maburd slot: hold N us at mcsX/BW` on every hold change.

**GS** (`[slot]` in `/config/maburgs.toml`, `gs/src/radio_frontend.cpp`,
`gs/src/slot_sender.h`):
- each card learns the drone's beacon grid in its own TSF (beacon RX
  timestamps) and maps that TSF onto the host clock from every frame's
  (timestamp, arrival) pair, fastest arrival wins (`mabur/uplink_slot.h`);
- each card's VO category runs AIFS `vo_aifs_us` (30) with no backoff and a
  `lifetime_us` (1 ms) FIFO lifetime (devourer `SetEdcaParam`,
  `SetTxLifetime`);
- an RCF for a card with a locked grid is handed to the card at
  beacon RX time + `aim_us` - `lead_us`, from its own thread, on VO;
  a newer RCF for the same window replaces the older. Without a locked grid
  (no beacons for `lock_timeout_ms`) RCFs take the normal path
  (`link.rcf_slot_hold_ms`). NACK, DISC and calibration frames never use
  the slot;
- logs every `report_s`: `maburgs slot: handed=.. late=.. superseded=..
  failed=.. | card N LOCKED beacons=.. jumps=.. moves=.. sent=.. vo=on`.

`interval_tu` must be the same at both ends.

## Bench before flying

1. Flash both images, power up, link at close range.
2. GS log: `LOCKED` on the TX card, `beacons` rising ~20/s, `moves` 0,
   `late` near 0.
3. Drone log: `in_hold` close to `n`. If the arrivals sit in one bin
   outside the hold, the window is missed by a constant: move `aim_us` /
   `lead_us` on the GS by that many ms (a higher `lead_us` = earlier).
   If they spread over many bins, the hand-off timing is too loose for the
   hold: raise the drone's `hold_us`.
4. Compare RCF delivery (OSD uplink %) and video loss against a mainline
   pair at the same place.

## What is not known (2026-12-06)

Nothing here has run on hardware. Open, in the order a bench settles them:
- whether the 8812EU's TBTT hold stops the data queues and not only clears
  room for the beacon (devourer `src/jaguar3/CLAUDE.md`);
- whether the 1 ms FIFO lifetime applies to injected frames;
- the GS's submit -> air time over USB (`lead_us` 1500 is a guess) and its
  spread: if it is wider than the hold, reports land outside it;
- what the beacon's RX timestamp marks relative to the drone's tick (folded
  into `aim_us`).

Costs, known up front: an RCF waits up to one period (~50 ms) for its
window (feedback latency); the hold takes ~5 % of the air at the 2.5 ms
floor and much more at low rungs that aggregate; the drone with carrier
sense off talks over anyone else on the channel.

## Planned after the first bench (not built)

**One slot per video frame, so NACK can use it.** A NACK only helps
inside the frame's 50-100 ms deadline (`docs/fec-nack.md`), and with one
slot per ~50 ms most answers would land late; that is why NACK skips the
slot today. Plan: shorten `interval_tu` to about one frame period (~16 TU
at 60 fps), so a NACK waits ~8 ms on average and at most ~16 ms, then
route NACKs into the slot. Fallbacks if the hold costs too much: keep
NACK outside the slot as now, or run the fast grid only while there is
loss. Estimate, unmeasured: on the high rungs the video airtime budget
can rise from 0.6 to ~0.8 for a hold of a few %; on the low rungs the
hold costs more (below).

**Keeping the hold short on the low rungs.** The hold is the longest PPDU
the drone can start just before the tick, plus margin, so at one slot per
frame it is what limits the low rungs: ~13 % of the air at MCS0/20 with
single 1405 B bodies (~1.7 ms each), far more with 6-body aggregates.
Those rungs use ~13-18 % of the air today, so the cost lands where air is
spare. Padding with dummy frames does not help: it adds air and shortens
nothing. In order of effort:
1. No aggregation on the low rungs (the existing per-rung `no_agg`):
   config only, costs per-PPDU overhead on rungs that have air to spare.
   Measure it in the same bench.
2. Smaller bodies on the low rungs (~700 B, half the blocks per body):
   the hold at MCS0/20 drops from ~13 % to ~8 % (estimate). Changes the
   FEC packing and adds preamble overhead and packets to track.
3. The drone does not start a long PPDU just before the tick: it knows
   the grid (TSF/TBTT), so it sends a large aggregate after the slot and
   only short ones before it. The hardware hold then only covers a short
   packet on every rung, aggregation stays on. Most work: the USB
   submit-to-air time varies, so it needs a guard that eats part of the
   gain.
