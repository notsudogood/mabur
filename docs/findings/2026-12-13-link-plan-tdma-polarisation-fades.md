# Link plan: TDMA uplink slot, cross-polarisation, and fast fades

**Status:** plan and research, nothing built or measured. Ladder behaviour at
HEAD: `docs/link-adaptation.md`. The TDMA uplink slot's design and bench
steps: `docs/uplink-slot-experiment.md` on branch
`claude/uplink-slot-experiment`. fpvOS evidence:
`docs/findings/2026-12-13-fpvos-link-adaptation.md`.

## Goal

High bitrate per rung, glitch-free video, and latency spikes only at the
absolute limit (MCS0 at 10 MHz). It has to work on the first flight through
a new place: no learned map and no per-place presets for the pilot to
switch. Bitrate may fall with range; about 4 Mb/s at 30 km is acceptable.

## 1. Fades come in two kinds

- **Range fades are slow.** Session 0046 went from -47 to about -80 dBm in
  ~12 s, about 3 dB/s. The current `edge_per` predictor reads the SNR
  *delta*, so on a slow slide its baseline follows the signal down and it
  can stay quiet. A rule on the SNR *level* against where each rung really
  starts losing fits better (flight 0035: loss onset at 20.3 dB on a 40 MHz
  rung, 22.2 dB on a 20 MHz one, against the 24 dB edge).
- **Environment fades are fast** (freestyle, bando, flying behind
  concrete). A wall corner gives 20-100 ms of radio warning at 5.8 GHz
  (first Fresnel zone 0.5-1.6 m crossed at 15-30 m/s, our arithmetic). The
  predictor needs ~0.5 s (300 ms smoothing + `trigger_ms` 300), and
  shortening `trigger_ms` alone helps little: the post-FEC loss rule
  already fires at ~130 ms, and the 300 ms hold is what rejects SNR jumps
  when the label card changes.

Ruled out for "first time, every time": a learned map of bad spots
(needs repeat flights and GPS; GPS error is larger than the edge), 3D
building maps, and vision on the drone camera (it cannot see where the GS
is; no spare compute).

## 2. Handling fast fades: react within a frame or two

fpvOS / Open8030 does not predict either. It steps down after 2 errored
frames in a row or 4 in 8 (~15-30 ms), climbs after 300 ms clean, and lets
radio resends repair small loss. A ~1 % error rule pinned it at the lowest
MCS indoors, so its default has none. mabur's fastest step-down is ~130 ms
because it waits for FEC abandonment (~80 ms) and feedback every 50 ms.

Planned, in this order:
1. **Fast step-down on per-frame verdicts:** one rung after 2 feedback ticks
   in a row with bad-FCS (`crc_fail`) or missing frames on the best card;
   the climb back stays slow (clean window + probe gate).
2. **Faster feedback:** an RCF per uplink slot (section 3).
3. **Lean on FEC + NACK for short, small loss** rather than stepping on it.
4. **10 MHz as the row below MCS0**, entered sooner than today's video-stop
   rule (+3 dB; 5 MHz +6 dB).
5. **Drone attitude as an instant drone-side "brace".** The drone already
   reads `MSP_STATUS`; add `MSP_ATTITUDE` (~50 Hz). On a hard bank, flip
   or dive: drop the ENH layer (the existing congestion shed), spend the
   freed air on base FEC, and step one MCS down locally; release when
   level. No GS round trip, no encoder change, no IDR. It covers
   antenna-pattern fades only, not walls. First build: log attitude only,
   then set thresholds from a bando and a range flight.
6. **GS works out the fade type itself:** many short deep dips mean bando
   behaviour (a margin rung, heavier base FEC, ignore short dips, fast
   climb, shorter TX-card hold); slow slides mean range behaviour (the SNR
   level rule). Automatic, with hysteresis; no preset for the pilot.

Counterparts: a 2-tick trigger steps down on a single burst, and every
mabur rung change is a visible bitrate change (fpvOS's MCS change is
cheap hardware); an ENH drop halves the frame rate for the moment; the
bando boundary and attitude thresholds are guesses until there are logs.

## 3. TDMA uplink slot

The drone's chip holds its own TX on a fixed beacon grid (TBTT hold) and
the GS aims its reports into the quiet window. AR8030 links do the same in
hardware, with a ground slot in every ~4.7 ms frame. Built on its own
branch, not yet benched.

- **What it buys:** the video airtime budget can rise from 0.6 to ~0.8
  (roughly 25-30 % more video per rung on the high rungs), and the GS
  stops transmitting over its own video.
- **One slot per video frame (~16 TU at 60 fps), not per ~50 ms**, so NACK
  can use it: a NACK must land inside the frame's 50-100 ms deadline;
  through the old slotter it waited 44 ms p50 and usually missed. Per
  frame, it waits ~8 ms on average, at most ~16 ms. Fallbacks: NACK
  outside the slot as today, or fast slots only during loss.
- **Not 5 ms.** Our hold per slot is the longest PPDU the drone may start
  before the tick + 400 µs + its beacon. Estimated cost per rung:

  | rung | per frame (16.7 ms) | 8 ms | 5 ms |
  |---|---|---|---|
  | MCS0/20 | 14 % | 28 % | 45 % |
  | MCS3/20, aggregates | 19 % | 40 % | 64 % |
  | MCS3/20, single bodies | 6 % | 13 % | 21 % |
  | MCS4/40 | 8 % | 17 % | 28 % |
  | MCS4/80 | 6 % | 12 % | 19 % |

  At 5 ms the hold costs more than the ~0.2 of airtime the slot frees.
- **Keeping the hold short on the low rungs** (dummy frames do not help:
  they add air and shorten nothing): no aggregation there (`no_agg`,
  config), then half-size bodies (~700 B, hold at MCS0/20 ~13 % -> ~8 %),
  then a drone that does not start a long PPDU just before the tick (hold
  ~0.5-0.6 ms on every rung; only then is a 5 ms grid affordable, ~10-12 %).

Counterparts: the drone runs carrier sense off and talks over anyone else
on the channel; open on the bench: whether the 8812EU's TBTT hold stops the
data queues, whether the 1 ms FIFO lifetime applies to injected frames,
and the GS's USB submit-to-air spread.

## 4. Polarisation

All antennas are RHCP today.

- **GS mixed polarisation for bando (keep):** one GS card on an LHCP or
  linear antenna. A reflection flips circular hand, so an RHCP receiver
  rejects single-bounce paths that are often the only path behind a wall;
  the odd card catches them. mabur already merges both cards' packets, and
  `TxSelector` sends the uplink from the card that hears the drone best,
  so it needs no code. Cost: in open sky the odd card hears the RHCP drone
  ~15-20 dB weaker (estimate), so near the edge of range one card's
  diversity is lost. A per-flight antenna swap, or measure whether the loss
  is small enough to leave it fitted.
- **Two spatial streams with RHCP + LHCP on each radio (drop for this
  goal):** doubles the PHY rate at the same width at short range
  (`docs/two-streams.md`), but replaces STBC, loses the GS card's array
  gain, rides the 8812EU's weaker TX chain, and costs ~3 dB on every rung,
  the bottom ones included: about 30 % less range.

## 5. Range: 4 Mb/s at 30 km

Estimate, not measured: free-space loss at 30 km on 5.8 GHz is ~137 dB; a
stock module at ~25 dBm, a 2 dBi drone antenna and a ~13 dBi ground patch
give ~-97 dBm, against ~-88 to -91 dBm for MCS1-2/20. Short by ~6-9 dB
before any fade margin. Closing it:
- a high-power PA module on the **drone** (the 5 W BL-M8812EU2-5W claims
  37 dBm; check the board's 5 V supply, heat, and ground-side overload at
  takeoff);
- more ground antenna gain (patch or helical, both directions);
- height, for Fresnel clearance and the earth's curve.

A high-power module on the **ground** only strengthens the uplink. Worth it
if logs show the uplink failing before the video; the uplink already runs
MCS0/20 LDPC+STBC, and a single-radio drone cannot receive a narrower
uplink than its own video width.

## 6. Order of work

1. Bench the TDMA slot pair as built (does the hold work, do reports land
   in it).
2. Bench per-frame slots with `no_agg` on the low rungs: real hold cost and
   NACK timing.
3. Replay the fast step-down rule and the SNR-level range rule on recorded
   flights (0035, 0045-0047, 0007/0008), scored as the predictor was:
   freezes warned, lead time, needless steps per minute.
4. Drone: log `MSP_ATTITUDE` beside the link logs, behind a switch.
5. Fly one bando and one range session with logging; one bando session
   with a GS card on LHCP or linear.
6. Build the winners behind switches: fast step-down, faster feedback,
   attitude brace, automatic fade type.

## Addendum 2026-12-14: 2SS on 40 MHz instead of 80 MHz, and the antenna setup

**Decision (operator):** give up the 80 MHz rungs; the top of the ladder
becomes two spatial streams at 40 MHz (HT MCS11/12, 108/162 Mb/s PHY, about
MCS3/MCS4 at 80 MHz). This replaces section 4's "drop" for two streams and
its GS mixed-polarisation idea. Background and bench plan:
`docs/two-streams.md`.

**Antenna setup:**

| where | antenna 1 | antenna 2 |
|---|---|---|
| drone (8812EU) | RHCP on path B (the stronger TX chain) | LHCP on path A |
| GS card A (range) | RHCP patch | LHCP patch, same model, aimed the same way |
| GS card B (close in, overhead, bando) | RHCP omni | LHCP omni, same model |

Rules behind it:
- **Each GS card holds both hands.** A card separates the two streams on
  its own; the cards only merge finished packets. A card with one hand
  only (all RHCP, or all LHCP) hears one drone antenna 15-20 dB above the
  other and cannot decode 2SS in open sky.
- **Same antenna type on a card.** Both streams use one MCS, so the weaker
  one sets the limit; a patch beside an omni leaves one stream ~6-10 dB
  down where the patch points (estimate).
- **No linear antennas in this set.** A linear antenna hears RHCP and LHCP
  equally, so it does not help separate them (the APA-M25 idea is out).
- **RHCP on path B:** path A delivered ~2.5x fewer MCS7 frames on the
  bench; a frame sent from one chain goes out on path B and reaches the
  RHCP ground antennas and other RHCP gear.
- Reflections flip the hand, so in a bando the streams swap antennas; the
  receiver re-estimates the mix on every packet.

**Frequency coverage:** the antennas must cover 5.15-5.7 GHz (channels
36-132); most FPV circular antennas are tuned to ~5.65-5.95 GHz.
Candidates (vendor specs, unverified): TrueRC X²-AIR MK II patch (~13
dBic, 5.1-7.0 GHz, RHCP and LHCP, SMA male), TrueRC X-Air MK II patch
(9.5-10.5 dBic, 5.1-6.7 GHz, RP-SMA), TrueRC CP5 omni (5.1-5.9 GHz); an
AliExpress "triple feed patch 4.9-6.2 GHz LHCP & RHCP" listing (not read).
Check a patch's hand on arrival: with the RHCP drone close by, the RHCP
patch should read ~15-20 dB above the LHCP one on the same port.

**In the ladder:** 2SS rungs sit at the top, reached only through the probe
gate (a 2SS rung is promoted to only after its probe passes) and left by
the fast step-down (section 2), which matters more here because 2SS gives
up STBC's fade protection. Behind a switch, and only on drones fitted with
cross-polarised antennas.

**Costs:**
- The one-stream rungs lose ~3 dB in open sky against all-RHCP (each GS
  antenna now mostly hears one drone antenna instead of both), about 30 %
  less range at the bottom of the ladder. This works against section 5's
  30 km goal; a range quad can stay single-hand.
- 2SS at 40 MHz at best matches 80 MHz's rate; it does not beat it. The
  SSC338Q's CPU caps video at ~45 Mb/s either way; the extra rate pays off
  only on a faster air unit.
- One stream rides the 8812EU's weaker path A; the 2SS power table is
  uncalibrated; never benched.

**Added to the order of work, before any ladder change:** bench
`linkbench-tx --nss 2 --bw 40 --mcs 3` and `--mcs 4` (`--ldpc`, no
`--stbc`) with exactly this antenna set, and the one-stream STBC rungs on
the same antennas, to measure how far 2SS holds and what the bottom rungs
lose.

## Addendum 2026-12-22: the drone senses the fade from the uplink

**Idea.** On one channel the path is roughly the same both ways, so a fade
that hits the video also hits the GS's uplink frames. The drone hears every
uplink frame and gets its per-chain RSSI/SNR from the PHY. It can see a fade
start, or uplink frames stop arriving, and brace on its own instead of
waiting for the GS to measure, decide and send a verdict. No firmware change.

**What maburd does today** (checked 2026-12-22): it records uplink RSSI/SNR
from every CRC-clean RC frame (`drone/src/main.cpp`, `uplink_track`), but
only as a slow EMA (`UplinkTrack`, alpha 0.1, `drone/src/telemetry.cpp`)
that it sends back to the GS as telemetry (`up_rssi`/`up_snr`). Nothing on
the drone acts on it. The drone's only local reaction to the uplink is the
failsafe after 1000 ms without the GS (`link.failsafe_ms`).

**Proposal**, the same local action as the attitude brace (section 2,
item 5): drop ENH, spend the freed air on base FEC, step one MCS down; the GS
ladder stays the owner and the brace releases on recovery or the GS's next
verdict.

Triggers, from raw per-frame samples (not the telemetry EMA):
1. **Fast drop:** best-chain uplink RSSI falls N dB below its own short
   median within a few frames.
2. **Missing uplink:** with the TDMA slot, the drone knows when an uplink
   frame is due; one or two missed slots in a row is a fade signal. The
   uplink flies MCS0/20 LDPC+STBC, so it dies later than the video.

Sample rate: one RCF per `feedback_ms` (50 ms) today, about 20 a second;
one per video frame (~60 a second) with the slot.

Counterparts:
- **Not a perfect mirror.** The uplink comes from whichever GS card
  `TxSelector` picked (3 dB margin, 2 s hold), possibly another antenna type
  than the card receiving the video best, so multipath nulls differ between
  directions. Use it for the onset of a deep fade (shadowing), not as a
  level.
- **Steps that are not fades:** a `TxSelector` card change moves the uplink
  RSSI by the antennas' gain difference, and the drone's own width switch
  moves it too (at 40/80 the wide IGI floor dulls its receiver: flight 0009
  lost the uplink ~10 dB early). The baseline must reset on both. The drone
  can see its own width; the GS card change would have to ride in the RCF
  if it does not already.
- **Fights with the GS ladder** if the brace is long or sticky; keep it
  short, bounded, and released by the GS.
- Unmeasured: whether the uplink drop leads the video loss by enough to
  matter.

**First build (data only, behind a switch):** log raw uplink RSSI/SNR per RC
frame with a timestamp (and the drone's width) next to the existing link
logs; replay against the GS-side loss on a bando and a range flight to read
the lead time and the false triggers per minute. Then decide the thresholds.
Added to the order of work beside the `MSP_ATTITUDE` log (section 6, item 4).

*Built 2026-12-22:* `[uplink_log]` in maburd (off by default; format in
`docs/observability.md` "Drone uplink log"). Not yet flown.

## Addendum 2026-12-22 (2): a hidden per-frame quality metric, and GS-side firmware

**To look at: a quality metric that warns before frames fail.** Today each
GS card gives, per frame, per-chain RSSI/SNR/EVM, CFO and the FCS verdict.
FCS is pass/fail, so it says nothing until frames are already lost, and EVM
was rejected as a fade input (it tracks TX distortion per MCS,
`2026-08-10-evm-sweep.md`). The AR8030 grades each frame with its own LDPC
decoder's result (`2026-12-13-fpvos-link-adaptation.md`). If the 8822E has
something similar (an LDPC iteration count, a decoder margin, a per-frame
noise or AGC figure), it would show a fade building while frames still pass,
on every card, and could weight cross-card combining (backlog item 19) and
the uplink TX-card choice.

Where to look, host-side first (no firmware needed to find it):
1. **The other PHY-status pages.** Every frame carries a 32-byte PHY-status
   report; devourer pins page 1 (`0x8C0[25:22]=1`) and parses only its
   power/EVM/SNR/CFO bytes (`src/jaguar3/FrameParserJaguar3.h`). Pages 2-6
   put other fields at the same offsets (layouts in the vendor
   `phydm_phystatus.h`, not yet read for this). Dump every byte of each page
   per frame.
2. **BB counter registers** that move with decode errors (CRC/LDPC/FA
   counters beyond the FA/CCA ones devourer already reads), polled every
   few ms.
3. **Method:** an attenuation sweep down through the MCS cliff, logging those
   bytes and counters beside the FCS verdict; keep only a field that moves
   *before* the FCS failures start, at more than one MCS and width.

Firmware only matters if such a figure exists but only inside the chip
(not in the PHY status or a host-readable register). Nothing is known yet;
it may not exist.

**GS-side firmware: little to gain for making the two cards work together.**
The two cards are separate chips on separate USB links with separate clocks;
neither firmware can see the other card, so all combining has to happen on
the GS host, as it does today (best copy per sub-block, and item 19).
- Signal-level combining across the cards (MRC) needs both cards' raw
  samples on one clock: not possible on these chips, firmware or not.
- Both cards sending the same uplink frame at once would interfere (separate
  oscillators, CFO); one card's two chains already send STBC.
- Per-card firmware could at most hand the host better per-frame
  information (the metric above), which is the same research item.
- The uplink slot timing, TSF mapping and fast hops already run on the host
  or through existing firmware commands (the H2C channel switch).
