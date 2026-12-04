# Flight 0035: display holds after dips, and a fade rule that never fired

**Status:** the changes this led to ship in gs25 and are described in
`docs/phase-lock.md` ("Catch-up"), `docs/observability.md` ("Regulator
line", `alw=` and `bx=`) and `docs/link-adaptation.md` ("Edge rule").

One flight of drone "Mary" (WiFiLink2, 8812EU) on gs24, same area as an
earlier flight of drone "Janet" with the same air unit. The pilot reported
lag that felt worse, step-downs that seemed late, and one latency spike.
Logs: `flight.jsonl` (5 Hz), `ctl.log`, `lat.log`, `frame.log`, `reg.log`.

## What the lag was

- 86 % of armed frames reached the glass at about 41 ms, 14 % one refresh
  later (~57 ms), 0.6 % two or more later (74 ms and up). On the ground
  with the link idle it was 25-28 ms.
- 39 of 683 armed seconds had a median frame lag over 50 ms.

## The spike (t ~ 570 s)

SNR 36.5 dB. The camera produced 100-128 kB frames for half a second
(~55 Mb/s on a rung paced for 40); they queued and lag stepped 69 -> 86 ->
103 ms. Encoder overshoot, not the link: a lower rung carries less.

## The holds

After each dip the display ran one refresh late for several seconds
(`frame.log` chains of 3 and 5 s). The mechanism:

1. A burst of late frames (FEC-recovered frames in a dip, or a queue)
   widens the regulator's lateness window.
2. The allowance (p99 - p1 + 1 ms, capped at 16 ms) jumps by ~3 ms.
3. Every frame's capture-time slot moves later by as much, so frames land
   just past their refresh.
4. The phase lock pulls the phase back at 1 ms/s acquiring, 1/3 ms/s once
   locked, so the hold lasts until it has. The HDMI trim sat at its
   +-2000 ppm bound for part of it.

Replayed offline (a model of the regulator, not the regulator):
- Lowering `sched_cap_ms` to 12 nearly doubles the missed slots (the
  model counts ~70 a minute against the regulator's own ~56), so the cap
  is not the lever.
- Keeping frames more than 8 ms over the recent typical transit out of
  the window about halves the jump (+2.5 ms instead of +5) with no extra
  missed slots on a calm stretch.

Against it: the phase lock and the display refresh are not modelled
exactly, and the replay cannot say how the goggles take a larger trim
swing (seen steady at -70 to -300 ppm only).

## The fade rule (`edge_per`)

It never fired. It needs, held 300 ms: SNR 6 dB under its baseline, SNR
at or under 22 dB, one GS card losing >= 2 %, and an 80 MHz rung.
- The three MCS4/80 step-downs that followed an SNR fall came at 25-27 dB;
  the SNR crossed 22 only after the loss-driven step.
- Two dips on 40 and 20 MHz rungs (loss onset at 20.3 and 22.2 dB) met
  the other conditions about a second early but were outside the width
  gate.
- Two of the bad moments were not fades: the 570 s spike, and loss at
  141 s with no signal drop.

A 26 dB edge replayed: 4 fires, all near real loss, one ahead of a
step-down, none for nothing. The best setting got ahead of 2 of the 11
loss-driven step-downs, by under a second each. These dips are fast (SNR
5-10 dB down in half a second). One flight, `flight.jsonl` at 5 Hz, and
the take-off rows carry no per-card loss: indicative only.

## Calibration

Mary's log shows its TX-power calibration was not in effect; Janet flew
uncalibrated too, so calibration is not the difference between the two.

## What changed (gs25)

- `display.phase_catchup_mfps` 120 / `phase_catchup_locked` true: the
  lock pulls back at up to 2 ms/s. Host sim over 60 starts: a +3 ms jump's
  worst case 9.2 -> 6.2 s, median 5.1 -> 4.8 s (a -3 ms jump's median
  4.4 -> 5.0 s, worse); a 5 ms jump's median 5.8 -> 3.4 s. Sensor
  actuator, no trim clamp in the model.
- `display.burst_exclude_ms` 8 (above).
- `link.fade.edge_snr_db_20/40/80` 24/24/26 and `edge_min_bw` 20.
  Against it: on MCS0-3/20 a 24 dB edge is far above where those rungs
  lose, so a step there can be for nothing.

All three are unflown.
