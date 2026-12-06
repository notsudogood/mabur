# Sessions 0045–0047: hops in fades, lag, and a full SD card

**Status:** historical. The verdict changes this led to are described in
`docs/inflight-channel-hop.md` ("Both cards, and a 20 s fade reference");
the REC field and `dvr.reserve_mb` in `docs/observability.md`.

**Build:** GS gs25 (`# reglog 6`), RunCam WiFiLink GS, two RTL8812EU cards,
channels 36/100/116/132. Drone d22. Flown by the user; logs from the GS
card.

**Question:** the pilot reported that with hopping on the link still
switched channels during severe fade-outs, that there was still lag ("the
predictor was not sensitive enough"), and that the OSD said REC FAULT.

## Sessions

| session | mode | span | what is in it |
|---|---|---|---|
| 0045 | auto, then pinned from 238 s (maburgs restarted) | 11–~280 s | three reactive hops at 191.5, 205.5, 209.0 s |
| 0046 | pinned | 362–496 s | one range fade 402–414 s, a battery swap at 477 s |
| 0047 | pinned | 496–1088 s | every log over a few KB stops at ~640 s |

## 0047: the SD card filled

The DVR and the debug logs share `/media/dvr`. Every large log ends
mid-line on a cluster boundary: flight.jsonl, frame.log, au.log at
~640 s, reg.log ~650 s, all file sizes multiples of 8192. The small logs
carry on: scan.log to 786.9 s, fec.log to 892.9 s, arq.log to 1088 s (and
closed cleanly). Recording started at arming (~590 s), so the card filled
about 50 s later. The recorder had no stop of its own: under 64 MiB it only
turned the OSD to REC FAULT and kept writing. Counterpart: the card's
fill level before the flight is not in the logs; that it filled is
inferred from the file shapes, which nothing else explains (a power cut
would truncate every file at about the same time).

## Hops and false `interfered` calls

A replay of the verdict over the logged scan.log `V` windows (the window's
own card counters, with the RSSI reference rebuilt from the 200 ms
sideport) reproduces every logged `interfered` window: 37/37 in 0045, 8/8
in 0046, 1/1 in 0047. The rebuilt 5 s reference agrees with the logged
`fading` bit on 151/158 and 45/52 windows.

1. **0045, 191.5 s (132 → 36): a fade read as interference.** Drone at
   −71…−76 dBm, down ~10 dB in 2 s, MCS3/20. Evidence 0x11: impaired by
   FEC repairs, and `raised` from card 1 alone, at 17–19 false detections
   per window against a limit of 15; card 0 saw 1–2. No foreign frames, NHM
   busy equal to the link's own airtime. Channel 36 was 6–8 dB weaker for
   that flight (−80…−84 dBm, 75–100 % loss for ~1 s). The switch lost ~1 s
   of video (second 192: 7 frames, worst 190 ms e2e), the link went to the
   10 MHz fallback until 203.8 s and sat on MCS0 until 211.4 s.
2. **0046, 412.4–413.3 s: a slow range fade read as interference.** The
   signal went from −47 dBm (399 s) to −77…−83 dBm over ~12 s with
   healthy windows in between, so the 5 s trailing RSSI reference thawed
   and sank with it. At 412.4 s `fading` let go while the link at MCS0 lost
   8–13 %; card 1's false detections made it `interfered` for 7 windows
   (pinned, so nothing hopped).
3. **0045, 205.5 and 209.0 s: drone a few metres away under a metal roof.**
   The pilot sat in a gazebo with metal poles and roof. −28…−45 dBm, SNR
   38 dB, 3–47 % loss, and both cards counting 70–1100 false detections
   per window. 0045's pinned stretch shows the same at 244–246 s with the
   drone beside the GS (−20 dBm, 6–31 % loss), and 0046's takeoff at 377 s
   (−31 dBm, 500–3000 false detections, 2–5 % loss).
4. **0046, 477 s:** SNR 38 dB to nothing in one step — the battery swap.
   After 5 s without the drone the spare card searched all four channels
   (`link.channel` cycling every ~0.2 s on the sideport); expected search
   behaviour in both modes.

Card 1 is consistently the noisier card: median false detections per
non-healthy window 7 vs 2 (0045, card 1 the stronger card in 44 of 97
windows) and 30 vs 4 (0046).

**Changed in gs26:** `contended`/`raised` need every valid card
(`hop.verdict.all_cards`, as `blocked` already did) and the RSSI reference
is a 20 s median (`hop.verdict.fading_ref_ms`). Replayed: 0045 37 → 18
`interfered` windows, its 191.5 s trigger gone; 0046 8 → 0; 0047 1 → 0.
**Not changed:** the close-in windows (item 3) still read `interfered` —
both cards agree there, and the DJI O4 bench case reads the same way
(both cards 170–930 false detections/s at −48 dBm,
`2026-09-14-chanmig-spike.md`), so a strong-signal exemption would blind
the verdict to a real jammer near the GS. Counterparts: the replay walks
logged windows only (unlogged windows repeat the previous verdict), and
the RSSI reference is an approximation; interference that starts while
the signal is falling now reads `unknown` for up to ~10 s; one card's own
evidence no longer counts, even when real.

## Lag

e2e p50 held at 31–40 ms through every fade. Two things added to it:

- **Repair waits in fades:** single frames waiting for FEC repair, worst
  50–83 ms (p99 per second), about one second in two while fading
  (0045: 154, 158, 172, 182, 186, 189, 191 s; 0046: 5 of the 12 fade
  seconds 402–413). `fec` p99 27–53 ms in those seconds.
- **Display re-lock after a delay step:** leaving the 10 MHz fallback at
  203.8 s (0045) made video arrive ~10 ms sooner; the phase lock walked at
  its 2 ms/s catch-up and took 6 s to re-lock (`lock=acq` 203.7–209.7 s),
  with e2e 46–48 ms instead of 38 ms for ~3 s of it.

**The fade predictor (`edge_per`)** did not lead 0046's fade: the SNR fell
35 → 24 dB in 0.5 s at 401.5 s, but its three legs (SNR delta ≥ 6, SNR ≤
26 dB, a card losing ≥ 2 %) each flickered (SNR 24–28 around the line, the
worst card's loss 10 → 6 → 0 → 12 %), restarting the 300 ms hold; the
loss-driven demote fired first (402.50 s) and `fade` 250 ms later.
Replayed over 0045/0046/0047 and 0035 (13.1 min; the replay places only
3 of 6 logged fade fires within 0.2 s, so it is rough): hysteresis on the
SNR leg (2 dB) plus a 400 ms hold on the card-loss leg warns 5 of 30
loss-driven step-downs against 3 as shipped, at 7 steps for nothing
against 4 (0.53 vs 0.31/min). Not shipped: two more warnings for three
more needless steps, and neither lag source above is a late demote.

## Also in gs26

The REC field shows the GS card's free space (`● REC 12:47 3.2G`), a card
under `dvr.reserve_mb` (512 MiB) reads `REC FULL` instead of `REC FAULT`,
and the recorder stops there so the logs keep room.
