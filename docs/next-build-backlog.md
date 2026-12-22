# Next build backlog

What the operator has agreed goes into the next GS (and drone) build, in
order. Each item names its evidence. Remove an item when it ships.

**d23 (agreed 2026-12-22).** Drone only, no wire change: pairs with whatever d22 pairs with.

| Change | Why | Counterpart |
|---|---|---|
| Drone: `[uplink_log]` writes every CRC-clean RC frame's per-chain RSSI/SNR, RCF seq and commanded rung to `uplink-NNNN.log` on the SD card (off in code and bundle; `enable = true` to log) | the drone-side fade-sensing idea (`docs/findings/2026-12-13-link-plan-tdma-polarisation-fades.md`, addendum 2026-12-22) needs raw per-frame uplink samples to replay against GS-side loss; today maburd keeps only a slow EMA for telemetry | data only, nothing acts on it. Host tests only (`test_uplink_log`); not cross-built or run on a drone here. Needs a card in the drone; a new file per maburd start; ~3 KB/s at one RCF per video frame |

**gs27 (agreed 2026-12-06).** GS only.

| Change | Why | Counterpart |
|---|---|---|
| GS player: the menu can be seen before the first video frame. Where the OSD has its own plane above the splash, the standalone OSD commit runs over the splash; where they share the primary plane (`osd_on_primary`), opening the menu drops the splash for a plain background with the menu on it | operator 2026-12-06: with no video link since boot the menu cannot be reached. `DrmPresenter::commit_osd_if_pending()` holds every standalone OSD commit while `splash_active` (so the shared-plane topology keeps its splash), and the splash stays until the first decoded frame, so the stick is read but nothing draws. Once video has been seen, a later link loss already shows the menu | display code, host tests only; which topology the RunCam WiFiLink GS runs is not known here. Bench check: GS powered with the drone off, centre button, menu shows; then a drone power-on hands over to video as before |

**gs26 (agreed 2026-12-06, shipped).** GS only, no wire change: pairs with whatever gs25 pairs with (d20-d22). Both items are on in code and bundle, each with its own key. Evidence: `docs/findings/2026-12-06-sessions-0045-0047-fades-hops-sd.md`.

| Change | Why | Counterpart |
|---|---|---|
| GS: the channel-health verdict's `contended`/`raised` need every valid card (`hop.verdict.all_cards`, as `blocked` already did), and `fading` compares against a 20 s RSSI median (`hop.verdict.fading_ref_ms`, was a fixed 5 s) | session 0045 hopped 132 -> 36 in a fade on card 1's false detections alone (17-19/window vs card 0's 1-2): ~1 s of video lost, 36 was 6-8 dB weaker, 19 s on MCS0. Session 0046 read a ~12 s range fade as `interfered` for 7 windows once the 5 s reference sank with it. Replay over the logged windows: 0046 8 -> 0 `interfered`, 0045's fade hop gone | the close-in hops under the gazebo's metal roof (0045 205.5/209.0 s) remain: both cards agree there, as in the DJI O4 bench case. Interference that starts while the signal is falling reads `unknown` for up to ~10 s; a source only one card hears no longer counts. Replay over logged windows only. Unflown |
| GS player: the REC field shows the GS card's free space (`● REC 12:47 3.2G`, also after FAULT); under `dvr.reserve_mb` (512) the recorder stops and the field reads `REC FULL` until the button is pressed again | session 0047's card filled 50 s after arming: the OSD said REC FAULT, and every log over a few KB stopped with the recording | the REC box is five glyphs wider for `dvr.target` gs and both (`999G`), and takes that strip from the FC OSD; a recording ends up to 1 s after the card crosses the reserve; host tests only |

**Not taken (2026-12-06):** hysteresis on the `edge_per` fade rule (SNR leg 2 dB, card-loss leg held 400 ms). Replayed on 0045/0046/0047/0035: 5 of 30 loss-driven step-downs warned against 3, for 7 needless steps against 4 (0.53 vs 0.31/min); the replay places only 3 of 6 logged fade fires within 0.2 s.

**gs25 + d22 (agreed 2026-12-04, shipped).** No wire change: gs25 pairs with d20-d22, d22 with gs19 and gs21-gs25. The three player/link items are on in code and bundle (operator's choice); each has its own key to turn it off.

| Change | Why | Counterpart |
|---|---|---|
| GS player: the phase lock pulls back at up to 2 ms/s (`display.phase_catchup_mfps` 120, was 60 acquiring), also once locked while off by over 1 ms (`display.phase_catchup_locked`, was 1/3 ms/s) | flight 0035: after dips the display ran a refresh late for 3 and 5 s while the lock re-acquired (`docs/findings/2026-12-04-flight-0035-display-holds-and-fade.md`). Host sim, 60 starts: a +3 ms jump's worst case 9.2 -> 6.2 s, a 5 ms jump's median 5.8 -> 3.4 s | around 3 ms the median does not improve (-3 ms: 4.4 -> 5.0 s); no trim clamp in the sim, and a trim at its bound gains nothing that way; larger HDMI trim swings are untested on goggles. Unflown |
| GS player: complete frames more than 8 ms over the median of the last 120 transits stay out of the allowance's lateness window (`display.burst_exclude_ms`); `# reglog 6` adds `bx=` | same flight: a burst of late frames lifted the allowance ~3 ms for ~10 s, which is what started each hold. Replay: the jump about halved (+2.5 instead of +5 ms), no extra missed slots on a calm stretch | those frames now miss their slot (`lslot`) instead of holding one; a link whose normal spread has a tail over 8 ms loses some of it from the allowance; a model of the regulator, not the regulator. Unflown |
| GS: the `edge_per` fade rule's SNR edge is per width (`link.fade.edge_snr_db_20/40/80` 24/24/26, replacing `edge_snr_db` 22) and it runs on every width (`edge_min_bw` 80 -> 20) | same flight: it never fired; the MCS4/80 step-downs that followed an SNR fall came at 25-27 dB, two dips on 40/20 MHz rungs were outside its gate. A 26 dB edge replayed: 4 fires, all near real loss, none for nothing | got ahead of 2 of 11 steps, by under a second; two data points below 80 MHz; on MCS0-3/20 the 24 dB edge is far above where those rungs lose, and a scout dwell can supply the card-loss leg there, so a step can be for nothing. Unflown |
| GS: the GS's own NACK and calibration frames stay out of each card's hardware-seq walk (Gilang b12b1d42, aggregator half; this tree has no T_MAV) | Gilang's session 0347: a NACK heard by the other card stalled its expected count for up to ~1.2 s (12 of 12 stalls right after a NACK). The walk feeds per-card `loss_pct` and the fade rule's card-loss leg | host test only here; the calibration types are this tree's addition, by the same reasoning |
| Ihor f6aae91e + Gilang f14e1afb: `parse_sps` and the skip fill refuse a picture no HEVC level allows | a forged SPS (video bodies carry no key tag) asked the skip fill for 17 GB and ended the GS | host tests only. Ihor's other hardening commits (7debb57d, 3b886fa1, c8faa265, 8b9c5fff, 14c0ea75) are not in: his repository was not reachable from this build |
| GS: the "REFUSING video ... upgrade maburd" line no longer fires at the first link loss of a current drone | it tested "no frame wire" while out of session too, with the last DiscAck's caps kept | none known |
| d22 (drone, with gs25): the config refresh's clean-slate wipe records its epoch on an unedited `/etc/mabur.toml`; a config with neither epoch nor stamp takes the normal refresh (calibration carried) | the HiLink console showed `cp: '/rom/etc/mabur.toml' and '/etc/mabur.toml' are the same file` at every start; Mary flew `calibrated = false` after a finished calibration run. Test cases 12/13 reproduce it (hard link) and fail on the d21 script | host test only (GNU cp on a hard link stands in for busybox cp on overlayfs); a drone flashed with `sysupgrade -n` still loses its calibration with the overlay, as always |

**gs21-gs24 + d21 (agreed 2026-11-03/04; gs20 was cancelled mid-build and folded into gs21; gs22 = gs21 + the display trim; gs23 = gs22 + its half-rate point, on by default, sink identified; gs24 = gs23 + the 10 MHz power-up fix).** No wire change: gs21-gs23 pair with d20 and d21, d21 with gs19 and gs21-gs23.

| Change | Why | Counterpart |
|---|---|---|
| GS: a loss-driven step down never lands on a higher MCS (`link.down_mcs_cap`, code and bundle): MCS3/80 steps to MCS3/40, MCS3/40 to MCS3/20; climbs still use MCS4/40 and MCS4/20 | flights 0019-0021 (gs19/d20, ch 132): one-rung steps MCS3/80 -> MCS4/40 failed again within 1 s 18 of 18 times and MCS3/40 -> MCS4/20 12 of 16 (MCS3/20 -> MCS2/20: 3 of 18); all six 16-28 frame glitches began with the first, on slow or medium fades | part of each count is a fade that kept deepening; costs the 25 and 13.8 Mb/s rungs on the way down. Unflown |
| GS: a video stop on MCS0/20 orders 10 MHz (`link.narrow10.silence`, code and bundle): no base-layer video for `silent_ms` (400) enters at once; a window with no video keeps the `enter_ms` run going instead of restarting it; an entry outlives the GS dropping out of the session; a video-stop entry the drone did not follow retries after `retry_ms` (5 s). New `narrow10` stats block | flights 0019/0020: 17.8 s and 17.0 s with no picture on MCS0/20 and no 10 MHz order; it came only after frames returned by themselves (588.3 s, 1163.4 s). The old rule read a no-video window as "no data" and restarted, and the GS leaves the session 1 s after the last video, which blocked it. Once on, 10 MHz was clean 88/38/60 % of the time | helps only while the drone still hears the GS (last reports before the outages: uplink -90/-91 dBm, 59-66 % delivered); needs the link already on MCS0/20; whether 10 MHz holds through such an outage is unmeasured. Unflown |
| GS (gs22): the phase lock can trim the GS's HDMI clock instead of the camera (`display.phase_actuator = "display"`, off by default; `display.trim_max_ppm` 1000) | flights 0019-0021 flew the Crop 60 preset, whose camera mode cannot run faster than 60.000 fps: the lock held 2-3 % of armed seconds with its offset at the +200 mfps limit. Bench (2026-10-24): display trim at 1080p60 locked in 6-10 s, held 10.6 min without an unlock, e2e flat at 34 ms vs a 29-44 ms swing unlocked | sink tolerance is per sink and invisible to the GS (Avatar Goggles X blanked at 100 Hz, cause unknown; 60 Hz tested only at -70..-300 ppm for 164 s); how far Crop 60 sits from the panel is unmeasured; 1920x1080@60 on an RK3566 only. Unflown |
| GS (gs24): the 10 MHz video-stop rule counts silence only once video has flowed in the session; the 10 MHz rule reads SNR in dB (it read the radio's raw half-dB); a video-stop entry climbs back on 15 dB at 10 MHz instead of entry SNR + 6 dB | bench 2026-11-04 (gs23 + d21, ch 132, hop off): 3 of 4 power-ups went to 10 MHz because the drone links ~10 s before its camera sends (`video silent 10642 ms, in session`); 1 of 4 never climbed back (entry 75.3 raw = 37.7 dB, needing a value it only reached by noise) until the drone was power-cycled, 2 climbed after a while; with hop on the GS hopped out of it | 15 dB is a judgement, not a measured MCS0/20 failure point; the loss-driven bar is now the documented 6 dB, twice what gs21-gs23 applied; session 0022's 4.5 min with no link at 20 MHz is not explained by this. Unflown |
| GS (gs23): the display actuator is the default (`display.phase_actuator = "display"`, `trim_max_ppm` 2000, code and bundle); at start and on each hotplug maburplay logs the sink from its EDID (`display sink:` name, id, HDMI/DVI, 1080p60 4:2:0 support) and skips the trim for sinks in `display.trim_skip_sinks`; the trim is checked again after the presenter's first modeset; 720p60/50 modes trim at the 74.25 MHz point | the operator asked for the lock on by default and per-display; the trim engaged before the first modeset, so a player restart (kernel parks the port at 123.75 MHz) or a boot mode at another rate would have been refused | every display now gets the trim, most never tested with it (Avatar Goggles X: -70..-300 ppm at 60 Hz only); a blank is invisible to the GS, the skip list is the remedy; the post-modeset re-engage can cost a second re-sync at start; the bound doubled. Unflown |
| GS (gs23): the display trim also engages when HPLL runs at half the 1080p60 pixel clock, 74.25 MHz (refdiv 2), at a second trim point (fbdiv 74 + 0.25 over postdivs 6x4, the same 1782 MHz VCO) | gs22 on the bench: an HDMI capture card locked (`lock=lock lerr=-0.05ms`, trim -1050 ppm with `trim_max_ppm` 2000); HDZero goggles refused at start (`HPLL reads fbdiv 99 (integer), postdivs 4x4, refdiv 2 = 74.250 MHz`) and fell back to the sensor steer, which cannot reach Crop 60 (`lock=acq lctr=196.8`) | the HDZero case turned out not to be 4:2:0: their EDID (`"ITE6802" ITE-6602`) offers none, debugfs shows RGB888, so the 74.25 MHz read was the kernel's 720p60 mode before the player's modeset, which gs23's post-modeset check covers; the half-rate point is kept for a real 4:2:0 sink, none seen, and has not run on hardware. The bench need (-1050 ppm) is past the default 1000 bound |
| Drone: `radio.wide_igi_floor = 53` in the bundle (was -1 = learn per drone); the config refresh carries a floor only when it differs from the old image's own value | the same flights: the learner stayed off (0 stalls) while 7.8 % of strong-signal MCS3/40 frames left the drone 30-88 ms late (e2e peaks 98-131 ms), 0 of 20850 at 80 MHz; bench, drone 1: 0 of 11 40 MHz promotes stalled at 53, 7 of 20 off | every drone pays ~1 dB of uplink sensitivity at 40/80 (estimate), drone 2 included; the GS's first-boot floor test no longer runs; that 53 removes these partial stalls is not yet flown |

**Queued for the build after gs15 + d16 (agreed 2026-10-25).**

| Change | Why | Counterpart |
|---|---|---|
| Merge Gilang's master (4c94bc2): phase lock pauses when the drone's frame rate does not suit the panel (fps100), player release threads, uplink delivery on the OSD, burned-OSD recorder rework | drone 1 on gs15/d16, bench: `lock=oor` while low power held the camera at 30 fps (FC connected, disarmed). Ours is tuned for 60 fps, gives up after 60 s acquiring and waits 60 s, so after arming it can take up to ~1 min to lock | the trial merge conflicts in 7 files (player main.cpp, player_config.cpp, test_player_config.cpp, observability.md, the GS bundle, test_gs_config.cpp, test_web_gs.cpp); his release threads are new to our player and unflown here |
| GS menu Camera tab: 1080p 60, 1080p 90, 720p 100 (1.1x zoom), 544p 120 wide. Apply asks the drone; it rewrites its own `venc` size/fps, reboots into it (~30 s without video), keeps the change once 100 frames encode inside 25 s, rolls it back otherwise. Refused while the FC reports armed (or its arm report went stale). 720p 100 and 544p 120 need waybeam's IMX415 driver: the drone image now ships it and loads it only after such a switch (`/etc/sensor_star6e`) | operator asked for 100/90/120/1440p modes (2026-10-25). 1440p left out: the sensor's 1440 modes are crops (~1.4x zoom), and 2560x1440@60 asks the encoder for ~2x its rated rate, past the 158 % that 1728x972@100 held on the bench. Host tests only (menu model, wire, config rewrite, apply/commit/rollback on files) | RC_VERSION 17: a flag day, drone and GS must be flashed together. 1080p 90 reads ~176 % of the encoder's rated rate and has never been benched; 720p 100 held on the bench (158 %), 544p 120 not run. Waybeam's driver is new to our image (one bench session at 100 fps); once switched in it stays loaded (delete `/etc/sensor_star6e` and reboot for stock). With no FC connected the drone cannot tell armed from disarmed and allows the switch. A 60 Hz panel shows 90/100/120 fps unevenly and phase lock pauses |
| Drone top-rung cap (MCS4/80 `max_kbps`) 40000 -> 45000 | operator's choice (2026-10-26) after a 40 Mb/s flight where the encoder sat at or near 40 on busy stretches (median 37.7, p90 42.7 Mb/s, max 47.6) with the drone's queue at most 13 ms, CPU at most 63 %, no 30 fps sheds | unmeasured between 40 (clean, one walk and one flight) and 50 (5-8 sheds to 30 fps per 3-4 min walk, queue to 33 ms, one walk). Only busy scenes go past 40 |
| Drone config refresh keeps a hand-set `radio.wide_igi_floor` (0..127) across a new image, like maburcal's calibration lines; the image's -1 is not kept | drone 1, field flight 2026-10-26 (gs15/d16, ch 132 then 116): 7 of 20 promotes onto 40 MHz held past 3 s; each failed one backed the drone's queue up to 39-143 ms and the air backlog to 70-180 ms within 1-2 s, then the latency guard demoted and the drone shed to 30 fps, on 132 with no foreign traffic at either end. Once at 80 it held (queue <= 10 ms). Drone 2 never stalls this way. The floor is per radio unit, so it belongs with the unit's config | test `drone_config_refresh.sh` case 6. The floor itself is not yet flown on drone 1 (operator sets it by hand first) |
| GS menu Settings tab: Calibrate (maburcal's run, from the goggles) and Remove cal (drone back to stock TX power, live). A calibration start is now refused while the FC reports armed, from the menu or `maburcal` | operator wants to A/B maburcal from the menu (2026-10-26). Host tests only: menu cells and staging, the remove writer (verify-then-publish, `.pre-uncal` backup), wire bytes, sideport keys | same RC_VERSION 17 flag day as the Camera tab (RCF head 19 bytes, Telem flags bits 2/5). Remove reuses the session-end live reprogram, never run on its own before. With no FC connected a run is not refused. A run started with a link change in the same Apply is held back |
| GS menu text without the see-through ring: menu text composites over its panel, no drop shadow (`draw_text_over`) | operator video of gs15: every letter had a ring where the video showed through the panel. `draw_text` writes, so its shadow replaced the panel's alpha; the host renders hid it (flat dark background). Host render over stripes: ring before, none after | white on the light grey cells (open tab, live channel) loses the shadow's edge; contrast there is ~2.9:1, darken that grey if it reads thin on the goggles |
| Fast width switch on by default: drone `radio.switch_rt_prio = 60` + `radio.lean_width = true`, GS `radio.lean_width = true` (GS boost stays 0), code and bundle | drone 1 flight 2026-10-26 (gs15/d16, ch 116, floor 53, both drone settings by hand): two full-rate 40 -> 80 MHz climbs (50.9 s, 116.2 s) with no latency spike; the two flights before, without them, spiked 64-83 ms at the first 80 MHz test frame each time and once dropped to 30 fps for ~2 s. Bench: drone 79-135 ms per switch -> 14-17 (boost) -> 7.8-8.5 (both); GS cards 25-36 -> 11-13; 0 readback misses | one flight, mostly indoors, 70 % low power; the drone's switch lines from it were not collected. 20 MHz and spur primaries have never run lean on a real chip (the readback check falls back to the full set on any difference, so the worst case is no speed-up). What the boost does to the frames around a switch is not studied. A drone config edited on d16 is reset on flash and takes the new defaults; `0` / `false` turns either off |
| Per-core CPU in the logs: the drone's telemetry carries each core's busy % (`drone.sys.cpu_core_pct`, up to 4 cores) next to the whole-chip `cpu_pct`, and the GS logs its own CPU (top-level `gs.sys.cpu_pct` / `cpu_core_pct`, read once a second); flightreport prints both (DRONE TX PATH per-core line, new GS CPU section) | operator asked 2026-10-30. Flights 0007/0008: drone whole-chip CPU p50 38-39 % / max 63-65 % armed, but cpu0 carries the FEC worker and USB senders and ran 83 % on the 12 Oct bench (35 Mb/s) while the average read ~60 %; whole-chip CPU tracks the drone's send queue (r = +0.56/+0.66) and bitrate alike, so the average cannot say whether a core saturates. GS CPU was not logged at all | Telem +4 bytes inside the unbuilt RC_VERSION 17 (same flag day as the Camera tab). Host tests only (sampler on fixture /proc/stat files, wire golden, exporter, flightreport). /proc/stat ticks are 10 ms, so a 1 s per-core figure is +-1 %. GS figure is the whole host, not maburgs alone |
| GS link control, each behind its own key and ON by default in code and bundle (operator 2026-10-30; was off when first queued): `link.fade.mode = "edge_per"` (step down when the SNR is falling AND already near the 80 MHz edge AND one GS card has started losing its own packets), `link.fast_fall_resid` (the multi-rung skip keyed on loss after FEC), `link.penalty_clear_on_climb` (climbing past a rung forgets its failures), `[link.recover]` (0.75 s a rung back up to the pre-dip rung while RSSI is back within 3 dB). Each decision adds its inputs to the `ctl: rung` line. Plus devourer a9a54fe: an 8812EU leaving 10 MHz through a full channel set gets its 80M MAC clock back | flights 0007/0008 (concrete-block dips): the current predictor warned of 0 of the 5 video freezes (replayed with its latch), the multi-rung skip never fired (its pre-FEC input restarts at every step), the climbs back took 25/15/12 s including a 10 s penalty for a 150 s-old failure, and after 0008's 10 MHz trip both GS cards read SNR ~0 for the rest of the flight. Replayed: `edge_per` warned 3 of 5 (0.1-0.6 s, one 2.2 s) with 0.42/1.05 false fires a minute against 0.94/1.47 | five freezes is no proof; the replay cannot show what an earlier step changes; most top-rung loss has no warning in any signal. The residual skip would have saved one step (~0.2 s) once in these dips. The recovery estimate (~5-8 s) assumes every faster promote holds, and 45 clean probes pass a marginal rung more often than 90. The MAC-clock link to the SNR fault is inferred (the only state the trip leaves behind), not bench-confirmed: check 20 -> 10 -> 20 on a GS card. Host tests only |
| GS raw recording writes its OSD sidecars (`.osd`, `.srt`, `.link.srt`), and continues in a new file from the next keyframe when the drone arms or disarms (`dvr.split_at_arm`, on) | operator 2026-10-30: no `.osd`/`.srt` next to any recording. Every build since the sidecars were added (gs10, 2026-10-20) armed them and never began them: nothing called `OsdRecorder::begin()`, and the unit tests drove the recorder directly. And walksnail-osd-tool renders a whole file at the rate of its start, 30 fps when the recording began disarmed in low power | the player e2e now checks the three files appear; no file has been through walksnail-osd-tool yet (the font-page mapping is the likely first fault). The split lands 1-2 s after the arm (the drone reports its arm state ~1 Hz); a flight with no FC link never splits; each split is one more file to render. RawDvr::roll is host-tested only |
| Drone: devourer's 40 MHz stall fix (wide-TX IGI floor 0x35) on by default on every image, the 8812EU one included (`radio.wide_igi_floor = -1` now means 0x35 there) | drone 1 (8812EU): 7 of 20 promotes onto 40 MHz stalled without it (2026-10-26); with 0x35 set by hand, 0 of 11 in flights 0007/0008, and the uplink at 40/80 MHz stayed clean (RCF age p99 <= 66 ms, ~19 RCF/s) | drone 2 never stalled without it and now runs it too (the edge is per unit). Costs uplink sensitivity at 40/80 MHz (~1 dB per IGI step, estimated); those rungs only fly on a strong link, so the cost at a weak uplink is unmeasured. A drone that should not have it: `wide_igi_floor = 0` |
| GS: MCS3/80 FEC 0.4/0.1 -> 0.5/0.25 (bundle) | operator's choice 2026-10-30. Flight 0007 had 19 of its 52 base-layer FEC episodes on that rung; its 35 Mb/s cap binds (117 Mb/s PHY), so the video rate does not drop | replayed on 0007/0008 it would have covered the resends in 3 of 16 resend-repaired episodes there and saved none of the 9 that lost frames (34-765 symbols lost against 4-13 extra repairs). ~10 % more air and drone FEC work at that rung (cpu0, unmeasured) |

**Before flashing the next drone image (both drones):** each carries d16's
`maburd` and `S00mabur` in its overlay (`/overlay/root/usr/bin/maburd`,
`/overlay/root/etc/init.d/S00mabur`), copied by hand. A plain `sysupgrade`
keeps the overlay, so those copies would hide the new image's program and
start script (and with it the floor carry-over above). Remove them before
the flash and keep `/etc/mabur.toml`, so the new start script refreshes it
and carries drone 1's floor. `sysupgrade -n` would wipe the floor too.

Drone 1 is back (2026-10-25): its d14 sysupgrade had stopped partway through
the rootfs (the squashfs header was written, the tail at 0x815d40 was still
erased), so the kernel panicked mounting root and `panic=20` rebooted it every
24 s. Rewritten from U-Boot over TFTP with d13's uImage + rootfs, both read
back byte-identical; d16's maburd, S00mabur and mabur.toml copied in by hand.

**173 with `radio.spur_ext` (2026-10-25, operator's report, logs not yet
read).** Both ends pinned to 173, low power off, ~3 min per run: run 1
(spur_ext off, 40 MHz max) stalled at the step to 40 as before; run 2
(spur_ext on at both ends, 40 MHz max) held 40; run 3 (on, 80 allowed)
reached 80 and held it, but only after several aborted climbs with large
momentary latency spikes. Counterpart: one run per setting on one drone; the
80 MHz case has no notch for the 5880 MHz spike (only the vendor's 5840 one),
and every width switch on a spur channel takes the slow full channel set, so
run 3's aborts are not yet attributed to either. spur_ext stays off by
default until a flight on 173 confirms run 2.

**d15 + gs14 (built 2026-10-24): fresh configs and new defaults.** None of it flown yet.

| Change | Default | Evidence / counterpart |
|---|---|---|
| Config refresh once per new image: drone `/etc/mabur.toml` (S00mabur, maburcal's calibration lines kept), GS `/config/maburgs.toml` + `maburplay.toml` + the menu's `/etc/maburgs.menu` (S00config); old files backed up | on; opt out with `/etc/mabur.keep` / `/config/keep-config` | gs13 flew NACK and phase lock off from a config saved under an older image. Counterpart: every hand edit made under an older image is reset (backup kept) |
| Code defaults = bundle defaults where an old file falls through (phase lock, sched_cap 16, NACK, narrow_20, hop confirm 1000, width_step) | parity test per loader | a missing key no longer means an older behaviour; the long-standing tuning keys keep their code values (listed in the tests) |
| Channel set `[36, 100, 116, 132]`, `channel = "auto"` (hop on) | both bundles | 100-124, 132, 144 clean at 80 on the 10-24 tours; 36 had foreign Wi-Fi at the operator's site. The in-flight auto hop across four members at full rate is unflown |
| 10 MHz bottom rung (`[link.narrow10]`) | on (off with `link.static_mcs`) | bench: 10/10 down, 9/9 up, 15-20 ms. Reach gain unmeasured; half the air of MCS0/20 |
| Drone `[[encoder.rung]]` mcs 0 / bw 10: 500 kb/s | on | without it the 10 MHz rung ran ~1 Mb/s, double MCS0/20's cap |
| `radio.spur_warn`: log the 8812EU stall channels in the set or pin (153 161 169 177, 173 at 40/80) | on, warn only | bench 10-24; 177 predicted, untested |
| `radio.spur_ext`: devourer's 5880 MHz notch (177@20, 173+177@40) | off | not a vendor setting; untested on air; the vendor notch did not stop the stall on 153/161/169 |
| GS menu in the Ascent layout (mock-up v5): tabs, Hop switch, channel cells, Bandwidth cell | on | same three settings as gs13; rendered on the host only |

**Status 2026-10-24 (drone 2 on d13 + d14's maburd, gs13; garage walks on ch 132).**

| Item | Evidence | State |
|---|---|---|
| stutter on drone 2 | run A climbed through /40 to /80 with no stall; the walks saw no `latency` step-downs (`demotes_latency` 0 in all four) | the 40 MHz stall did not reproduce on drone 2; drone 1 (the stalling unit) is boot-looping, awaiting a serial console |
| top-rung cap | 50000 kbps: 5-8 queue-full sheds to 30 fps per 3-4 min walk, all on 4/80, frames p90 100-107 kB, queue wait max 33-36 ms; 40000 kbps: 0 sheds in 5.3 min, queue max 22 ms, median bitrate unchanged (33 vs 34 Mb/s), operator saw no softer picture. One walk per setting; scene and light not controlled | bundle default now 40000 (835f0a00) |
| player timing | the three scheduling keys (`vsync_lock`, `sched_cap_ms`, `regulate_ms`) cut player drops from ~80/min to ~21/min (6/min in calm stretches) at +8 ms player hold; `phase_lock` on top held lock most of a walk and cut the hold back by ~6 ms, but that walk dropped more frames (48/min, few calm seconds to judge by) | operator prefers phase lock on; the gs bundle already defaults all four on |
| fast fall | fired once in a walk: 6 -> 1 at 84 % pre-FEC loss, the player dropped 2 frames there | works; one event |
| 0 hop at 80 | `tools/bench/hop80.sh` (width stepping off, GS pin + maburgs restart per step): 4/4 hops 132 <-> 36 landed on the right centre (138 / 42), FastSetChannel at 80 MHz 15-30 ms, link back 2-4 s after each GS restart; 132 then held /80 100 % of 60 s, 36 only 37 % and 68 % (foreign 802.11 there, GS p90 190 frames/s, bursts to 8000/s; loss-driven step-downs, drone queue <= 7 ms). Each hop came right after link formation, not at the top rung under load | the old blocker passes on the bench; the in-flight hop at /80 is the auto-hop step's job |
| channels at 80 | pinned by hand: 144 reaches /80 on centre 138 with no failed width switch; 153 stalls at 20 MHz as well as 40 (drone queue 100-460 ms, 860 queue drops, 12 failed USB sends, 18 `latency` step-downs, no foreign frames, GS reads raised energy; 144 in the same sitting: queue max 13 ms); 169: ~70 % of frames CRC-fail on both GS cards at bench range, never in session | 153 is a reproducible stall on drone 2: carrier-sense A/B (`no_edcca` vs `no_primary`) pending; drop 169 |
| 10 MHz rung | `tools/bench/n10cycle.sh`, drone 2, ch 132, bench, 180 s: 10/10 moves to MCS0/10 made it and 9/9 back, 0 cancels, 0 rescues on either end, drone switch 17-20 ms down and 15-17.5 ms up, 0 s without the drone linked. Two stays at 10 lasted 15-24 s against a 5 s clean bar, so some windows at 10 were not clean (pre-FEC loss not yet inspected) | the switching works between two 8812EUs at bench range; the range gain is untested (needs an edge-of-range run with the bundle values) |
| OSD at 10 MHz | the GS bar read `0/20` on the 10 MHz rung (the player took the frozen ladder rung over `link.op`); fixed in the player, `link.op` wins when its width is 10 (tests `narrow_10_op_wins_over_the_frozen_bottom_rung`, `non_narrow_op_bw_does_not_override_ctl`) | in mabur, next GS build |
| hop sets | a set mixing both sides of the 40 MHz pair grid (e.g. 36 with 48) is refused by both config loaders; hops stay within one side | documented in the tool |
| freeze channels (8812EU) | drone 2, pinned or toured at 80 MHz, carrier sense on: the radio stops taking frames (USB hand-off 40-170 ms, queue drops, failed sends, `latency` step-downs) on 153, 161, 169 (the 5760/5800/5840 MHz spike inside the 20 MHz half the drone sends in) and 173 (5880 inside its 40 MHz pair, no devourer spur-table entry above 169). Carrier sense off in either half or both did not help on 173. Predicted before testing and confirmed: 157 clean, 161 freezes. Clean on the hop80 tours: 100, 104, 108, 112, 116, 120, 124, 132, 144 (100 % /80, no step-downs); 149 clean but loses frames at 80; 128 no freeze but ~2 % loss, 13 loss step-downs (one run); the weaker 5520/5600 table spikes (104, 120) do not freeze it | next build: keep 153/161/169/177 (and 173 unless the table extension rescues it) out of hop sets on an 8822E, behind a switch; extend the spur table to 175@40 / 177@20 behind a switch and retest 173 |

**Status 2026-10-23 (bench only, nothing flown since gs10/d11).**

| Item | Evidence so far | State |
|---|---|---|
| 13 OSD "/80" | shown on the d11-d13 width benches | done |
| switch breakdown (d12) | found the cause: drone thread scheduling, not USB (docs/bw80.md) | done; the `set:` line stays |
| 14 drone width steps | every switch on the right centre, `wsw_fail=0`, d11-d13 (~20 switches, ch 132, 40 <-> 80) | drone side passes on the bench; the GS cards' drop to 20 on the 20 rungs not yet seen in a log |
| switch speed | d13 `switch_rt_prio = 60`: 14-17 ms (was 79-135); + `lean_width`: 7.8-8.5 ms drone, 11-13 ms GS cards, 0 readback misses | lean switching works on both ends (operator, 2026-10-23); open: 20 MHz and spur channels |
| stutter | gs12 + d13 bench logs, ch 132, three 4/20 -> 3/40 tries: the drone's radio held 40 MHz frames 60-300 ms on an air the GS read ~70 % idle with no foreign frames; the GS received 5-6 Mb/s at a 13.8 Mb/s setting; loss demote 1.1-2.2 s later; queue overflow at the demote; congestion shed 6 s of 30 fps each (13.5 s once). Not the switch boost (encode time flat at 7-8 ms, no drone width switch). The 20 Oct garage run (d11/gs10, same channel) carried 3/40 at 1.5 ms. Suspects: carrier sense on the 40 MHz pair's upper half (136), near-field bench (-30 dBm both ways), or this run's settings. d14 + gs13 add `radio.carrier_sense`, `link.shed_max_level` (drone) and `link.promote_lat_guard_ms` (GS), all at the old behaviour by default | cause open; d14/gs13 A/B |
| 9 GS menu | gs10/gs11: stick read wrong (bias), then a crash on open; both fixed in gs12 | done: operator confirmed every part working on gs12 (2026-10-23) |
| 0 hop at 80 | gs10 test doc steps 4-5 not yet run | untested (the original blocker) |
| 7, 15, 4 | the garage run (gs10 step 7) not yet run | untested |
| 5, 8, 10, bottom-rung fps | not run | untested |
| 2 maburcal | built in gs8/d8 | not bench-checked |
| 80 MHz any primary, channels above 165, spur fast path, VHT power diffs, ch 149 at 80 | only primary 132 (the block's lowest) has run at 80 | untested |
| fast fall | gs12 + d13 bench: a deep partial fade walked 8 -> 0 one rung per step at 28-70 % pre-FEC loss; `link.fast_fall_pre` (off) jumps to the rung that fits (docs/link-adaptation.md) | in gs13, off, untested |
| 3 drone CPU headroom | operator: cpu0 ~83 % busy | open |
| 6 8812CU fix | Wyvern drone only | ported in d16, untested on a Wyvern |

**gs10 + d11 (built 2026-10-20, none of it flown).** Every new behaviour has
its own switch and logs what it does; the test doc lists the switches.

| Item | State in gs10 / d11 | Switch (default) |
|---|---|---|
| 0 hop at 80 MHz | full channel set (batched) for a hop at 80 or a 40 MHz pair-side change, both ends | `radio.fast_hop_at_80` (false) |
| 5 walksnail `.srt` | built | player `dvr.osd_file` |
| 7 auto channel mode | post-FEC loss rule, scout paused on fast rungs / better card | `hop.verdict.sustained_post_fec`, `hop.scout_fast_rungs`, `hop.scout_better_margin_db` |
| 8 recorder off cpu0 | built | drone `record.core`, `record.low_priority` |
| 9 GS menu | minimal: hop on/off, pin, Bandwidth Normal/Wide; Apply restarts maburgs | player `[input.menu]` (RunCam pins) |
| 10 10 MHz rung | built, GS state machine + drone rescue | `[link.narrow10] enable` (false) |
| 14 drone width steps | drone home 40, widens per rung (FastSetChannel, batched); GS cards to 20 on 20 rungs | drone `radio.width_step` (true), GS `radio.narrow_20` (true) |
| 15 NACK + bottom-rung FEC | MCS0/20 1.0/0.75, MCS1/20 0.75/0.5, NACK on | `[link.nack] enable`, ladder overheads |
| proposed: VHT power diffs | devourer: VHT 1SS takes the HT diffs | (always) |
| proposed: spur fast path | devourer batched set covers spur channels | `radio.batched_tune` (true) |
| proposed: 80 MHz any primary | devourer + mabur grid | channel set rules |
| proposed: channels above 165 | grid to 233 (devourer's tune limit) | channel set |
| proposed: bottom-rung look | per-rung encoder fps | `[[encoder.rung]] fps` (0 = off) |
| proposed: channel 149 at 80 | not done (a bench run, not code) | -- |

**d12 + gs11 (data build).** No behaviour change by default: every width
switch and full-set hop logs devourer's per-set time breakdown
(docs/bw80.md), and the lean width switch is in, off.

| Item | State | Switch (default) |
|---|---|---|
| switch breakdown | `set:` line after each width switch / full-set hop, both ends | (always) |
| lean width switch | devourer learns each width's full set, then writes only the difference; readback check, full set on any doubt | `radio.lean_width` (false), `radio.lean_verify` (true) |

## 0. BLOCKER for Hop on at 80 MHz: drone stops hearing the GS after hops (found 2026-10-18, gs8 + d8)

Evidence (bench, d8 + gs8, defaults: width 80, channels [36, 132], Hop on):
the drone took two GS hop orders (`retune 36 -> 132 (hop)`, then
`132 -> 36 (hop)`), so it decoded RCFs at both ends of a FastRetune. Then
the GS ordered epoch 4 to 132, logged `verify_pass` there, and stayed in
session (state=0) while the drone sat in RENDEZVOUS for minutes: its
telemetry read `radio.rx own=0 foreign=64..174 crcfail=0`, `rcf age 65535`
-- its receiver works, but not one GS frame. GS kept receiving video and
telemetry. Pinned (GS `channel = 36`, drone `channels = [36]`, no hops):
`state=2` steady, lp=0, encoder ~8 Mb/s. So the 80 MHz link itself works;
the hop path breaks it.

Prime suspect: devourer FastRetune at 80 MHz on the 8822E, never exercised
before (the 2026-10-17 bench and linkbench stayed on one channel;
tests/run_hop_validation.sh is 20 MHz). The fit: after a fast hop back to
36 the drone believes it is on 36, but if its radio is left partly tuned
to the 132 block (or the RX side is), the GS hears the drone on 132
(hence verify_pass) while the drone hears nothing (own=0), and the epoch-4
order never lands, so no `retune 36 -> 132` is logged. Not proven.

Test before fixing (bench, 5 min): GS `channel = 132` (pinned), drone
`channels = [36, 132]`: the drone parks on 36, the GS finds it there and
orders ONE hop to 132. Check drone `state` / GS `drone.radio.rx.own` after
it. Then devourer `ReadTunedCentral()` on the drone after each hop (expect
42 / 138) -- needs a debug verb or a log line in retune_now_.

Likely fix if confirmed (small, both ends): at 80 MHz use the full
`SetMonitorChannel` for a channel move instead of `FastRetune` (drone
`retune_now_`; GS `RadioFrontend::retune` while a card is wide). Costs
~90 ms per hop instead of ~2-5 ms; hops are rare. The devourer fix (fast
path at 80) can follow.

Until fixed: fly 80 MHz with Hop off (pinned channel).

Diagnosis build (d9): maburd logs `radio at central N, want M` and the
FastRetune time after every retune, re-reads it every 5 s (`rfc=` /
`rf_bad=` on the stats line, a `rf check: ... MISMATCH` line on a new wrong
value), and the GS logs each card's real centre with `MABUR_HOP_DEBUG=1`.
The test steps are in the gs8 + d8 test doc's "Hop and channel checks".
Hops into or out of an 8822E spur block (149/100/116/52 at 80 MHz) always
take devourer's full path, so a 132 <-> 149 hop is the control: if that
works while 36 <-> 132 fails, the fast path is the fault.

Ruled out by the operator (2026-10-18): switching the DRONE's RF width
around a hop (hop at 40, widen after). Each 40 <-> 80 switch is a full
retune, a pause on every ladder step in and out of 80. The drone stays at
its configured width; the fix has to make the 80 MHz hop itself sound.
Revisited 2026-10-19: acceptable once the width switch is fast (item 14,
which hops only at 40 and so makes this item moot); still ruled out with
the full-path switch. Until item 14 lands, candidates in order: (a) the missing piece of the lean hop at 80, once the
readout names it; (b) the chip firmware's own channel switch (H2C 0x1D)
at 80 -- devourer gates it to 20/40 today, the vendor driver's 80 MHz
support is unchecked; (c) the full path at 80 MHz hops only (never on
ladder steps), costing what the 132 <-> 149 test measures, once per hop.

## 1. GS: spread the per-packet work off the core thread

Evidence (bench 2026-10-12, d4 drone + gs4 GS, GS pinned at MCS5/40 with
the flight FEC pair 0.5/0.25, drone `max_kbps` 35000, low power off):
GS `fec` p50 swung 16–540 ms and climbed steadily on each channel until a
hop flushed it. Per-thread CPU over 30 s (6000 ticks = one core):

| side | busiest threads (% of one core) | cores busy |
|---|---|---|
| drone, 4 USB senders | mbr-hot 25, mbr-fecw 19, venc 8, txw 8, usb 4 × 7 | cpu0 83, cpu1 35 |
| drone, 8 USB senders | same; usb 8 × 3.7 | cpu0 83, cpu1 38 |
| GS `maburgs` | **one thread 95–97**, two at 17, rest ≤ 5 | 59–69 / 46–53 / 48–52 / 45–49 |
| GS `maburplay` | 41.5 (+ mpp 7.6) | — |

The drone has headroom and more USB senders changed nothing; one GS thread
(the core loop, `gs/src/main.cpp` `while (!g_stop)`) is saturated while
three of the RK3566's four cores sit half idle. Flight 2026-10-12 showed the
same signature milder (`fec` 35–44 ms at 35 Mb/s, 9 ms at 25) because the
ladder kept dropping to the 25 Mb/s rung. Caveat: one bench session, two
readings per point, and the hot thread was not yet identified by TID.

Why it is one thread: both cards' RX threads push every raw body into
`BodyQueue`; the core loop runs `sbi_unpack` (sub-block CRC16 + split +
copies) on EVERY copy, and only then does `SwDecoder::add_symbol` drop the
second card's copy as known — the per-byte work is done twice, serially.

Plan (GS only, no wire or drone change):
1. Profile the core path on the host replay (`maburgs --dry-run --in`, two virtual
   cards, ~35 Mb/s) to rank unpack/CRC vs FEC vs assembly.
2. Split 1: run `sbi_unpack` on each card's own RX thread and hand the core
   pre-checked symbols; the duplicate becomes a set lookup.
3. Only if needed: FEC repair on a worker (as the drone's `FecWorker`), then
   frame assembly/output on its own thread behind a queue.

Bench gate: the GS CPU probe at 35 Mb/s shows the busiest thread well under
80 %, `fec` flat, no hops. Until it ships, fly MCS5/40 at 25–30 Mb/s.

Status (2026-10-12): the host replay profile put ~80 % of the core path's
instructions in `gf::lincomb` reducing repairs that taught nothing (fully
known windows, and the second card's copy), and most of the rest in
`crc16_ccitt`. Committed: the repair skip (6e5e297; replay user time
3.22 -> 1.14 s, AU output byte-identical) and split 1 (bdb5142). The host GF
path is scalar where the GS's is NEON, so neither share transfers as is: a
GS-side profile of old / fix / split1 static aarch64 builds
(`tools/bench/pcsample`, `symbolize_bin.py`) decides whether step 3 is
needed. No GS image until that bench says so.

GS bench 2026-10-13 on efficient-link-nack-gs5 (cabcf43), 35 Mb/s MCS5/40:
the core thread fell from 95-97 % (pegged, backlog growing) to 84-85 %,
the two RX threads rose 17 -> 31 % each (split 1 doing its job), and with
a still scene `fec` held 9-10 ms p50 at 35 Mb/s (the 25 Mb/s level). The
same 85 % with motion in front of the camera (83.7 vs 84.6 %): GS load
follows bitrate, not scene content. pcsample of the gs5-equivalent build
(30 s, 25k samples): memory alloc/free ~23 %, std::map tree ops ~23 %
(SwDecoder known_/rows_, FrameStream chunk maps), kernel ~14 %, FEC
decoder logic 7 %, S1LossWindow::sample 6 % (re-sums its deque per
call), memcpy 4.5 %, slice_assembler find_codes 3.5 % (byte-wise
start-code scan). Next step if more GS headroom is wanted (50 Mb/s at
80 MHz needs it): ring-indexed symbol storage instead of std::map +
per-symbol vectors, pooled body buffers, running sums in S1LossWindow,
memchr-based start-code scan.

Status 2026-10-13 (3b1d509, GS image gs6): that list is done, except
pooled body buffers. Changes:
- Ring-indexed symbol store in SwDecoder.
- Fragments moved, not copied, decoder -> FrameStream, with a chunk table
  in place of the per-fragment std::map.
- An O(1) repair-dedup index with an exact fallback.
- S1LossWindow running sums.
- memchr start-code scan.

Results on the host replay (20 s at 35 Mb/s, 2 cards):
- AU output and stats are byte-identical to gs5 at 0/7/15 % drop.
- Core-thread instructions (excluding the RX-thread unpack): 2.29 G ->
  1.39 G (-39 %).
- The aarch64 static build gives the same output under qemu.

Counter-evidence: x86 instruction counts, not RK3566 time. The bench
gate is the GS CPU probe at 35 Mb/s on gs6. If the 84-85 % falls in
proportion it would land near 55 %, but allocator and cache effects can
move that either way.

Item 4 (80 MHz, 50 Mb/s) depends on this: at 50 Mb/s the gs5 core thread
would need ~120 % of a core.

## 2. maburcal: stop calibrating rates to full power

**Done in gs8 / d8 (2026-10-17), not yet bench-checked:** changes 1-3
below. A no-dip row goes out undetermined and the drone keeps it at its
pre-calibration power (from `power_mode = "none"`: the 8822E stock shape,
`drone/src/power_plan.h`); the pass bar is 99 % with 50 coarse frames per
cell (coarse ~43 s, was ~30 s); the noise-cell rule forgives at most 2 of
50 lost. Change 4 (EVM) is not done: the sweep frames still carry none.
Counterpart: at a 99 % bar a few frames of random loss end a run early, so
walls can come out low (under-power, the safe direction). And a calibrated
table leaves the VHT (80 MHz) rates at MCS7's level -- see docs/bw80.md.

Evidence (flight 2026-10-12, d4 drone + gs4 GS, calibrated on the bench the
same morning): the calibration wrote `rate_walls_rel = [63, 63, 63, 63, 40,
21, 23, 17]` and switched `power_mode` to `"offset"`. In flight the GS
measured EVM −10.5 dB at MCS1/2 and −13.5 dB at MCS3, flat across SNR 25–45
dB on both cards (the transmitter distorting, not the receivers overloading).
Flight 0027 at default power (`power_mode = "none"`) had −16.5 / −18.0 /
−19.5 dB at the same rates. MCS3 test packets lost 10 % (15 of 26 probe
episodes failed), so the ladder never left MCS2/20. Rolled back with
`/etc/mabur.toml.pre-cal`.

Cause, in `gs/src/cal_analysis.h`: a power level passes at 90 % delivered
(`CalThresholds::deliver_pct`), so a rate losing ~10 % at full power reads
as "no dip" and parks at the rail (`kRailRel`). The 2026-10-10 noise-cell
rule (forgive one 75–89 % coarse cell when the next two are back at 90 %)
also helps a row climb through the band where compression starts.

Changes:
1. A rate with no dip keeps its pre-calibration power instead of moving to
   the rail.
2. Raise the pass bar to what the ladder's probe gate accepts (~99 %), with
   enough frames per cell to measure it (longer run than 75 s).
3. Revert or narrow the noise-cell rule so it cannot forgive cells on the
   way up.
4. Check whether sweep frames now carry EVM (the flight probe bodies do;
   `docs/calibration.md` says the sweep frames carried none when it was
   tried) and reject any level where EVM falls sharply.

Bench-check before shipping: re-run on the same pair and compare EVM per
rate against `power_mode = "none"`.

## 3. Drone: CPU headroom for 40+ Mb/s

Evidence (bench 2026-10-12, Test A: 35 Mb/s at MCS5/40, SoC at its stock
800 MHz): cpu0 83 % busy, cpu1 35–40 %. cpu0 carries everything but the
producer: mbr-fecw 19, mbr-usb 4 × 7.3 (8 senders: 8 × 3.7, the same
total), venc-enc 8, mbr-txw 8, maburd 8, mbr-msp 3, the rest kernel/SDK;
cpu1 carries mbr-hot alone (25). Extrapolating the per-Mb/s part puts cpu0
at 100 % near 42–45 Mb/s -- an estimate, not measured. The operator keeps
the SoC at 800 MHz (no overclock), so the levers are placement and code.

Levers, cheapest first:
1. Rebalance the cores. The placement (`drone/src/main.cpp` kHotCore /
   kRestCore, dq-spike findings §19, 2026-09-01) predates the 2026-09-22
   frame-end-join deletion that took mbr-hot from ~70 % to ~20–25 % of its
   core; its own comment says to revisit it. Move mbr-fecw (or two USB
   senders) to cpu1: on paper both cores land near 60 % at 35 Mb/s. Bench
   it first with `taskset` by thread name, no build, watching drone `dq`
   and GS `fec` for the producer-preemption cost §19 measured.
   Since dac43df (drone d5) it is config, not taskset: `fec.worker_core =
   "hot"` and/or `radio.tx_threads_hot = 2` in /etc/mabur.toml, restart
   maburd; the startup line in /tmp/mabur.log prints the placement. Both
   default to the old policy.
2. Fewer USB transfers. The 8822E parses at most 3 descriptors per bulk
   transfer (devourer `TxAggPlan.h`, HalMAC BLK_DESC_NUM), and with
   `fec.feed_batch = 1` the senders often carry fewer. Read the batch mix
   from the drone's `usb_urb` gauge (`/tmp/mabur.log`), then A/B
   `feed_batch = 3`. Counterpart: 7a4faec went to `feed_batch = 1` because
   grouped bodies make bigger loss units (a lost aggregate took 12–16 enh
   symbols, past what 0.25 overhead repairs).
3. Cheaper repair building: `gf::lincomb` runs ~9.4 ns/B on the A7
   (bitrate-ceiling findings, lever 2); a two-rows-per-pass NEON kernel is
   the next term for mbr-fecw. Drone only, wire unchanged.
4. Less FEC on the top rung (the trim the flight logs are deciding): fewer
   repairs to build, fewer bodies to send, less air.
5. Check which core takes the USB controller's interrupt
   (`/proc/interrupts`); if cpu0, move it with `smp_affinity`.
6. Last: an async bulk-OUT data path for Jaguar3 in devourer (one thread,
   N transfers in flight) instead of N blocking senders. Larger change;
   devourer keeps J3 sends synchronous on purpose (bring-up NAK backoff),
   so data path only, after bring-up, with a bench A/B.

Status 2026-10-13 (2ed0441, drone image d6):
- Code cut on the hot thread (cpu1): memchr start-code scan and
  slicing-by-8 CRC16. Host dry-run: -59 % of its non-FEC instructions;
  the scans use 8x fewer on real encoder frames; same output.
- Three placement/idle knobs, all defaulting to the old behaviour:
  `fec.worker_core`, `radio.tx_threads_hot` and `fec.worker_spin`.
  `fec.worker_spin` is new lever 7: at 35 Mb/s repairs arrive ~70 us
  apart mid-frame against a ~50-100 us spin budget, so mbr-fecw's 19 % on
  cpu0 is probably mostly spinning (an estimate from rates, not a
  measurement). `worker_spin = 0` trades the spin for a futex wake per
  repair.

Counter-evidence: host instruction counts, not A7 time. The hot-thread
cut lands on cpu1, which already had room, so on its own it lowers
latency (dq) more than it frees cpu0. cpu0 only gains through the knobs:
bench each one against the drone CPU probe.

Bench 2026-10-13 (d6 + gs6, 35 Mb/s, MCS5/40, ch 64, 8 USB senders):

| layout | cpu0 | cpu1 | txq | e2e p50 | fec p50 |
|---|---|---|---|---|---|
| defaults | 81.0 | 28.0 | 4-5 ms | 39-42 | 7-8 |
| worker_spin = 0 | 80.7 | 26.1 | - | - | - |
| worker_core = "hot" | 72.1 | 41.5 | - | - | - |
| tx_threads_hot = 2 | 75.5 | 34.5 | - | - | - |
| worker_core hot + tx_threads_hot = 4 | 60.0 | 61.9 | 7-17 ms, rising | 38-41 | 8-9 |

- d6's code cut works: mbr-hot 25 -> 17.2 %.
- The spin estimate was wrong: with worker_spin = 0, mbr-fecw stays at 18 %.
  It is real work, not waiting.
- Moving work to cpu1 also makes mbr-txw and maburd use more (8 -> 11,
  6.5 -> 10.9), and total CPU rises (avg 54.5 -> 61 %).
- The balanced layout costs the TX queue: with motion in front of the
  camera, txq jumps to 15-17 ms and e2e to 70-80 ms, with no loss. At
  defaults, txq holds 4-6 ms and e2e 37-38 / 54 under the same motion.
  Big motion frames hit the video thread and the senders on cpu1 at the
  same moment, so keep USB senders off cpu1. Defaults stay.
- For 40+ Mb/s, try worker_core = "hot" alone; its txq is unmeasured.
- GS gs6: busiest maburgs thread 61.7 % (gs5 84-85, gs4 95-97).

Counter-evidence: 30 s readings, one bench session, 4-6 status lines per
layout.

Bench gate: step test 35 / 40 / 45 / 50 Mb/s at MCS5/40 with item 1 in,
drone and GS CPU probes, GS `fec` flat. 50 Mb/s also needs item 4 for the
air: at 40 MHz it is ~85 % of what MCS5 delivers.

## 4. 80 MHz top rung

**Built in gs8 / d8 (2026-10-17), unflown:** MCS3/80 and MCS4/80 rungs,
GS cards widen only for them (`docs/bw80.md`). Bench:
`docs/findings/2026-10-17-bw80-bench.md`.

Plan, constraints and go/no-go measurements: `docs/bw80-research-2026-10-12.md`.
First step is `linkbench --bw 80` plus a bench drone build carrying it; flight
code only after the bench says go. Blocked on items 1 and 3: the GS core
thread already saturates at 35 Mb/s, and the drone's cpu0 is the next wall.

## 5. Raw-recording `.srt` that walksnail-osd-tool renders

walksnail-osd-tool parses only Walksnail's exact subtitle line
(`Signal:N CH:N FlightTime:N SBat:N.NV GBat:N.NV Delay:Nms Bitrate:N.NMbps
Distance:Nm`, `backend/src/srt/frame.rs` upstream) and silently skips
anything else, so our `.srt` showed nothing. Write `record-NNNN.srt` in that
format (Signal 0–4 from link quality, CH = our channel, FlightTime =
seconds since the recording started, Delay = latency, Bitrate = bitrate;
SBat, GBat and Distance 0 — the GS has no battery or GPS feed) and keep
today's detailed line (MCS/width, RSSI, loss, VTX temp) in
`record-NNNN.link.srt` for VLC. GS only (`gs/player/src/osd_recorder.*`).

Related, not a code item: the tool also mis-renders our recordings'
frame rate (it decodes at the rate of the file's start, 30 fps while
disarmed). The workaround is converting to constant 60 fps with ffmpeg
before loading.

## 6. Gilang's RTL8812CU 40 MHz TX fix, for a Wyvern drone build (untested)

**Ported in d16** (devourer bcf0b86, floor 0x35 on the 8812CU image by
default). Still untested on a Wyvern: the flash and 40/80 MHz test steps
are the operator's Wyvern test doc (2026-10-27).

The Wyvern air unit's RTL8812CU (8822C die) stalls on 40 MHz injection.
Gilang's fix is in gilankpam/devourer master (`7c10751`, `ccb45ce`,
`3153975`, `3919a35`; write-up `docs/experiments/8822c-ht40-tx-stall.md`):
DISDATAFB=1 on the 8822C's 40/80 MHz frames, and a DIG/IGI floor (0x26) on
the C die while tuned wide. Drone-side only: the GS's 8812EU cards are
untouched, and his doc says a ground station never arms it.

- Does not cherry-pick cleanly onto our devourer branch (his master carries
  other Jaguar3 TX changes ours lacks; the first commit conflicts in
  `src/jaguar3/RtlJaguar3Device.cpp`). Port the two pieces by hand.
- His caveat: the IGI floor costs the CU an estimated 4–8 dB of idle-channel
  RX sensitivity while tuned wide (unmeasured). On the drone that is the
  uplink (RCF and NACK reception).
- Untested by us; needs a Wyvern bench run at 40 MHz before a flight.

## 7. Auto channel mode: stop costing the link at high rates

Evidence: on the 2026-10-13 bench (gs5, 35 Mb/s, MCS5/40) the channel was
pinned (`channel = 64`) and 4.5 min stayed clean -- `fec` 9-10 ms p50, drone
`txq` 4-11 ms, loss 0-0.9 %, EVM -25 to -27 dB -- including movement in
front of the camera. The operator saw the movement-related latency only
with `channel = "auto"`. Not yet A/B'd under equal conditions.

Two auto-only behaviours plausibly cause it:
1. **False hops.** The sustained-loss rule (`[hop.verdict] sustained_*`,
   0.5 % mean over 10 s at SNR >= 20 dB) fires on the link's own loss at
   35 Mb/s: flight 2026-10-12 hopped 112 -> 64 at 122.8 s with zero
   foreign traffic, own pre-FEC loss 0.34 % mean at 35 Mb/s against
   0.04-0.09 % at 25. FEC repaired all of it. Each hop costs ~130 ms of
   video, and the drone's `txq` read 70 ms at a bench hop.
2. **In-session scouting.** Two-card auto mode starts the in-flight scout
   (`channel_core.cpp` step_drains_), which takes a card off the link
   channel for ~7.5-8 ms dwells (flight 2026-10-12: 172 + 364 dwells in
   ~5 min). The cards are not equal: card 1 lost ~3x what card 0 did over
   that session (mean 2.6 % vs 0.9 %, p90 7.3 vs 4.2), so a dwell by the
   better card leaves the link on the worse one.

Changes:
1. The sustained-loss verdict counts only loss that cost video (residual
   after FEC / abandoned), not loss the repair data covered.
2. Pause the in-session scout while on the fast rungs (or whenever the
   link's FEC margin is thin); scout freely at low rates and while the link
   is down.
3. When it does scout, send the card with the worse recent loss / SNR and
   keep the better one on the link.

Bench gate: auto vs pinned at 35 Mb/s, 3 min each, same setup: `fec` p99,
loss, hop count and dwell count must match within noise. GS only.

## 8. Drone: onboard recorder off cpu0 (pinned 2026-10-17)

Question from the operator: will recording on the drone fit beside 50 Mb/s
live video? Today the recorder threads (`mbr-rec`, `mbr-recdrain`) inherit
the main thread's cpu0 pin, the core the USB senders and FEC worker
already load to an estimated 80-85 % at 50 Mb/s (unmeasured with the
camera running). The re-encode is the SoC's hardware encoder; the CPU part
is the copy and the SD writes: after the 2026-09-26 drain rewrite ~2 % of
a core user time plus ~7 % sys in the writer, kernel SD writeback and
iowait (`docs/findings/2026-09-26-vtx-recorder-bench.md`, 40 Mb/s record).

Changes:
1. `record.core = "rest" | "hot"`, default `"rest"` (today's layout).
2. Both recorder threads at the lowest priority (SCHED_IDLE or nice 19)
   on whichever core, so the video packer always preempts them and a
   short CPU costs recorded frames, not the live link.

Risk: the 2026-10-13 bench (item 3's table) put the USB senders on cpu1
and txq went from 4-6 ms to 15-17 ms under motion, because big motion
frames hit the packer and the senders at once. The recorder is off the
live path and light, but it copies those same frames at the same moment,
and its SD writes run partly in the kernel where the packer cannot always
preempt them.

Bench gate: first the d8 test doc's optional step 4 (record to SD while
pinned at MCS4/80 50 Mb/s, drone cpuprobe): if cpu0 has room, this item
can wait. Otherwise A/B "rest" vs "hot" at 50 Mb/s with motion: cpu0,
cpu1, txq, e2e, and recorded-frame drops.

## 9. GS on-screen menu (agreed 2026-10-10 for a later build)

Operator's spec: model the look on the Caddx Ascent goggles menu, simple,
driven by the RunCam's 5-way stick. Camera items only change resolution and
frame rate, offering what the auto-detected sensor can do and greying out
the rest (IMX415: no 1080p120; IMX335: everything open). Everything
granular stays out of the menu and is set over ssh via the GS's open AP.

Design mock-up (v5, 2026-10-17, on the Ascent layout below):
https://claude.ai/artifact/5AtztQm49YgZR5PNwLD2CR

Operator decisions 2026-10-17:
- **Bandwidth: Normal / Wide** replaces the Ascent's Smooth / High Quality /
  Long Range presets. Normal stops the ladder at MCS4/40 (25 Mb/s); Wide
  re-enables the 80 MHz rungs (MCS3/80, MCS4/80, up to 50 Mb/s). Both keep
  automatic width switching (20/40, plus 80 on Wide). Implementation is
  cheap: Normal = the ladder without its 80 MHz rungs, as
  `webgs::drop_80mhz_rungs` already does for the web GS; cards then never
  widen (gs/src/width_policy.h).
- **Channel hopping switch**, default on. In v5 it sits on the Channel tab
  (where the Ascent has its Hop switch). On = `radio.channel = "auto"`
  (boot pick + in-flight hop); Off = pinned to the channel the operator
  presses.
- **Spectrum tab**, after tipoman9/Spectrum
  (https://github.com/tipoman9/Spectrum). Its `8812eu.py` reads the vendor
  kernel driver's `/proc/net/rtl88x2eu/<if>/chan_info` (quality,
  availability, utilization, Wi-Fi vs interference utilization) after a
  passive scan. devourer reads the same counters itself (busy airtime /
  `clm`, `nhm_env` for non-Wi-Fi energy, `ArmChannelBusy`), so the GS can
  sweep 36-165 with the spare card while the link flies on the other one,
  show Wi-Fi vs other signals per channel and a verdict per 80 MHz block
  (40 MHz pair on Normal), and add or remove a block from the channel set.

Reference: the Caddx Ascent VRX Quick Start Guide V1.0 (operator-supplied
PDF, 2026-10-17; not committed). Its screens differ from mock-up v4, which
used a left sidebar and an orange highlight:
- Top tab bar: Channel | Settings | Playback; the open tab is light grey.
  SD card icon + free space top right, a red dot while recording.
- Settings: a title row ("Settings <"), a row of sub-tabs (Camera |
  Display | Record Set | Device), then a 3-column grid of cells, each
  "Label  value" with up/down chevrons: the value changes in place, no
  sub-page. Selection is a white outline on dark grey cells over black.
- Top level holds the everyday items: Transmit Power, Resolution
  (720p / 1080p only), Frame Rate (60 fps), Bandwidth (Auto / 10 / 20),
  Standby Mode (lower power while disarmed: our [low_power]), Preference
  (Smooth / High Quality / Long Range presets), Battery Warning, Language.
  The sub-tabs hold the detail.
- Channel: one row of channel cells, each with coloured signal bars
  (green / yellow / orange) and its frequency range; the current one light
  grey, selection a white outline; "Hop" toggle and "Refresh" top right.
- Bottom bar on the live screen: VTX volts, VRX volts, bitrate, latency,
  distance, a status message, channel + signal bars.
- 5-way stick scrolls and confirms; Back returns; Record starts/stops.

Open questions from the mock-up (the guide answers 1 and leans on 2-4):
1. ~~Does it match the Ascent?~~ No: redo the mock-up on the layout above.
2. Which resolutions to list? The Ascent offers 720p and 1080p only for
   live video. Above 1080p the IMX415 drops to 30 fps and the live picture
   lagged badly on the bench, so 1440p and 4K probably stay off.
3. Should the drone SD copy follow the live size and frame rate? The Ascent
   gives the recording its own resolution under Record Set.
4. Genlock's name: the Ascent's "Smooth" is a link preset, which our
   Bandwidth switch now replaces; genlock stays out of the menu (ssh).

Decided on v5 (2026-10-17):
5. Hop stays on the Channel tab only.
6. Spectrum keeps its own tab, and its results colour the Channel tab's
   signal bars (same thresholds and colours as its verdicts: Clear green,
   Fair yellow, Busy red), so a busy 36 shows red there; the breakdown
   stays on Spectrum.
7. Channel boxes show whole 80 MHz blocks on Normal too: other pilots may
   fly 80 MHz alongside, and their signal covers the whole block.
8. **Spectrum steers the hop.** Today the in-flight hop ranks
   `radio.channels` members from the spare card's in-flight dwells
   (gs/src/hop_ranker.h: energy, decoded foreign frames, NHM busy) and holds
   when no candidate qualifies. Add the last Spectrum scan as prior
   evidence per member (aged out, then overtaken by in-flight visits),
   weight Wi-Fi occupancy above other energy (routers stay put), and never
   hop to a member the evidence rates Busy: hold instead. Goal: indoors the
   link does not drop onto 36-48, where most routers sit. Counterpart: the
   scan is taken where the GS stands, which suits the downlink it receives,
   but up high the drone hears more routers than the GS does; the in-flight
   dwells are what catch that, and backlog item 7 pauses them on the fast
   rungs.

## 10. 10 MHz bottom rung, for penetration (agreed 2026-10-17, later)

A new lowest rung below MCS0/20: MCS0 at 10 MHz narrowband, under both
Bandwidth settings, for getting through walls and trees at the edge.
devourer already does 5/10 MHz on the 8812EU (Jaguar3 narrowband,
`FastSetBandwidth` for a cheap 20 <-> 10 switch). Needs: a 10 MHz rung in the
ladder and profile byte, the GS cards following it (like the 80 MHz width
policy, in the other direction), and a bench check of reach vs MCS0/20.
Counterpart: half the airtime capacity of MCS0/20 (about 3 Mb/s nominal),
so the 500 kb/s floor still fits but re-sends get tighter; and 10 MHz is
more sensitive to frequency offset between the two radios.

## 11. GS: channel-health reads off the core thread (Gilang's stall fix, agreed 2026-10-18; MERGED 522c3fd6, ships with the next image)

Evidence (bench 2026-10-18, gs8 + d8 pinned at MCS4/80, test doc step 5):
the `au_tail` gauge (last body's RX stamp to the AU's close on the core
thread, 5 s windows) read a wait of 8 ms or more in 20 of 24 windows, worst
28.3 ms. With `hop.window_ms` 150 -> 2000 the operator reported the stall
gone (run B's numbers not recorded). Same signature as Gilang's
(gilankpam/mabur `demand-refresh`,
`docs/findings/2026-10-17-maburgs-core-stall.md`): every channel-health
window, `ChannelCore::step_hop_edge_and_window_` reads each card's NHM
busy, energy and re-arms NHM on the core thread, taking devourer's
`_reg_mu`, which the card's `coex_runtime_loop` holds 10-26 ms every 2 s.

Fix: his `WindowSampler` -- a per-card sampler thread publishing a
snapshot the core thread reads without blocking, plus a per-card
device-use lock ordering it against teardown, bursts and dwells
(`demand-refresh` e352ce81..b6493915, 2026-10-17), on his master since
2026-10-18 (PR #85, master 5d642c0d). Port by merging his master; our
`channel_core.{h,cpp}` and
`radio_frontend` have diverged (80 MHz width jobs), so expect conflicts
there. His numbers: 0.131 -> 0.019 stalls/s and queue-wait p99.9 11.7 ->
6.0 ms with the window at 2000 ms. *Against it:* the residual 0.02/s is
the USB I/O itself, which the sampler moves but does not remove; his
result is his build on a Radxa. Gate: the new image, same pin (MCS4/80)
and scene, shows at most ~3 of 24 five-second windows with an RX-queue wait
of 8 ms or more. The new image no longer prints the `au_tail` gauge
`stall.sh` reads (Gilang dropped it); the same wait is per AU in `au.log`
(aulog 7: column 17 `t_last`, 18 `t_drain`, so `$18 - $17`), so the test
doc's step 5 needs an au.log version of the script for that image.

## 12. Gilang's phase lock in place of our genlock (agreed 2026-10-18; MERGED 522c3fd6, ours retired, ships with the next image)

Evidence: his bench (Radxa, session 0148) unlocked e2e p50/p90/p99
40.6/48.1/51.0 ms -> locked steady 35.4/36.3/37.0; Orange Pi 33.2/35.7/37.4;
one flight (0150) 41.3/42.7/44.2 against 46-47 p50 unlocked, judder
seconds 9 % against 14-32 %. Ours, flown twice: phase error p50 1.6 ms,
within 2 ms 60-77 % of steered seconds, and never measured as e2e, so the
two are not compared like for like. *Against his:* never-shown frames did
not improve (0.34/s against 0.33), one flight, and his bench 35.4 ms is
his latency allowance, not the lock.

What it brings: capture-time placement once locked (frames released by
capture time, so arrival jitter stops moving the display), slope-fit
acquisition (locked in 7-16 s), wait/acq/lock/oor states, and the drone's
boot sensor trim (`sensor_cal`, already on his master da0bc70 since
2026-10-14). Cost: `RC_VERSION` 16 (`Rcf::snr_off`) is a flag day for the
drone, the GS and the hosted web GS together; conflicts with our genlock in
`frame_regulator`, maburplay `main.cpp` and the drone's sensor writer (our
`star6e_controls_apply_sensor_mfps` / `genlock_trim.h` against his boot trim
plus offset). Merging his master also brings his Orange Pi GS work
(v4l2req decode, colortrans CTM). On his master since 2026-10-18 (PR #85,
master 5d642c0d), merged into ours as 522c3fd6 (31 files resolved), and our
genlock removed in the commit after it: T_GENLOCK/CAP_GENLOCK off the wire,
the drone's sensor_mfps path and debug verb gone, old `[genlock]` /
`display.genlock` keys still load (one stderr line) so a kept config boots.
Flag day: RC_VERSION 16, so the next GS and drone images go out together.
Also arrives with the merge: demand refresh (`venc.gop_s` 0, the GS asks
for an IDR on damage; our record-start keyframe ask gives way to his
`refresh dvr`), reg.log/frame.log, and `display.chain_budget` 0 /
`vsync_lead_ms` 5. Gate: on the bench, `reg.log` shows `lock=lock` within
~20 s of video and stays there; flightreport's PHASE LOCK section reads it.
Flash both ends to fresh defaults, as for gs8/d8 (drone `sysupgrade -n`, GS
config files deleted): the code defaults keep `phase_lock`, `sched_cap_ms`
and demand refresh OFF, so a config kept from gs8/d8 (which has none of
those keys, and `gop_s` 0.5) would run without them.

## 13. Player OSD shows 80 MHz rungs as "/80" (done in code, ships with the next GS image)

Bench 2026-10-18: the bar's MCS cell read "4/40" while MCS4 flew at 80 MHz
(the width was clamped to 20..40). Fixed in 0c27b8d5 with a test; display
only, the link itself was at 80.

## 14. Drone steps its own width 80 <-> 40 with a fast switch; hops only at 40 (agreed 2026-10-19)

Why: the drone radio sits at 80 for the whole session, so its receiver
hears the GS's 20 MHz control frames worse than it would at 40: ~1-1.5 dB
on the GS cards (bench 2026-10-17, up to ~3 dB on one card; the drone
itself not measured). That is the link whose 3 s silence drops the drone
into failsafe at MCS0/20. Video on the 20/40 rungs gains ~0: the GS cards
already sit at 40 there, and devourer's 8822E TX power has no tuned-width
term (TX quality from an 80-tuned radio is unmeasured). Operator garage
walk, 2026-10-19: the link fell to MCS0/20 where
Gilang's all-40 build holds MCS0/40. That is a 4-6 dB gap; 80 MHz explains
at most ~1.5 dB of it, so gate on the A/B first.

Gate: the gs8 + d8 test doc's "Drone width checks" W3/W4 (drone at 80 vs
40, same garage spot, failsafe seconds + time per rung). Build only if the
drone at 40 holds a higher low rung or spends less time in failsafe.

Parts:

a. **devourer: a fast 40 <-> 80 width switch on the 8822E** (same block),
   lean like `FastRetune`: RF18 centre + BW bits, RF 0x1a RXBB, BB
   BW/primary, TX DFIR, AGC table, BB reset, no recalibration. Or the chip
   firmware's channel switch (H2C 0x1D) with bw = 80, which devourer gates
   to 20/40 today. Validate: register parity against the full path (like
   `tests/hop_parity_check.sh` / `tests/fast_bw_parity.sh`), on-air dead
   air, and delivery at 80 after a fast widen vs a full tune (the skipped
   IQK is the risk). Estimate 2-5 ms typical: `FastRetune` dead air
   measured 2.75 ms median / 7.1 ms max (8822B), ~2.3 ms (8822C); mabur's
   GS cards timed `FastRetune` calls at 1.9-12 ms with one 44.7 ms. None
   of that is a width change, none is on the drone's host (SSC338Q, 76-80
   us per USB control transfer).
b. **Drone: home width 40**, widen to 80 only for the 80 rungs and 80
   probes, back to 40 after a hold (as the GS's 3 s). Switch right after a
   frame's burst ends, so the dead air lands in idle air: one frame delayed
   by up to the switch time, only when the ladder crosses 40/80.
   Coordination stays loose (a wide receiver hears narrow frames): going
   up, one GS card widens first (already does for probes), then the drone;
   going down, the drone first, the GS cards after their hold.
c. **Hops only at 40.** A hop ordered on an 80 rung steps to 40 first,
   hops, then the ladder climbs back. Item 0's 80 MHz hop path is then
   never used. 80 MHz exists only on 36 and 132 (devourer puts the 80 MHz
   primary on a block's lowest channel; 52/100/116/149 blocks carry an
   8822E spur and take the 65-91 ms full path), so on an escape pair
   (140+144, 44+48, 124+128, ...) the ladder tops out at MCS4/40.
d. **GS only, independent, no pause: cards narrow to 20 on the 20 rungs.**
   ~0.5-1 dB on video there (SNR readout -0.8 / -1.1 dB tuned 40 vs 20,
   near its ceiling; an earlier read 0.2-0.5 dB). The 20 -> 40 probe then
   widens one card first, as the 80 probe does.

Counterpart: none of it is built. Skipping recalibration may cost EVM at
80. The drone's switch may be slower than the GS's. Hops at 40 were benched
once (2026-09-15, before the 40/80 rungs) and never flown. With today's
full-path switch (65-91 ms on the GS cards) the plan is a 4-5 frame pause
per 40/80 crossing at 60 fps, which the operator ruled out.

## 15. GS defaults: NACK on, heavier FEC on the two bottom rungs (agreed 2026-10-20)

`gs/bundle/maburgs.default.toml`, config only:

- `[link.nack] enable = true` (today `false`, "off until flown"). The drone
  needs no change: it answers whenever asked.
- MCS0/20: `overhead_base = 1.0`, `overhead_enh = 0.75` (today 0.5 / 0.25;
  the operator picked 1.0 / 0.75 over 1.5 / 1.0 on 2026-10-20).
- MCS1/20: `overhead_base = 0.75`, `overhead_enh = 0.5` (today 0.5 / 0.25).

Evidence (operator garage walk 2026-10-20, gs8 + d8, ch 132, one walk):
the glitches were loss at the edge of range (median 117 ms / worst 200 ms
and 22 of 60 frames at the worst second, all of it waiting on FEC).
At MCS0/20 the FEC report's non-stale episodes would all have survived at
1.0 / 0.75; at 0.5 / 0.25, 2 of 5 base and 1 of 3 enh failed. NACK was off,
so no re-sends ran; arq.log shadow estimated it would have saved ~1 episode.

Costs and limits:
- MCS0/20 video is capped at 500 kb/s, so its overhead takes spare air,
  not picture: air ~13 % today -> ~18 % at 1.0 / 0.75 (~22 % had it been
  1.5 / 1.0; estimates from that log's `air_pct`). MCS1/20 has no cap, so its video drops ~15 % (the drone keeps
  the rung's airtime fixed; estimate from the bitrate formula).
- The 32-symbol repair window, not overhead, caps the largest burst FEC can
  rebuild: about 32o/(1+o) symbols -- 11 at 0.5, 16 at 1.0, 19 at 1.5, 21
  at 2.0 (an estimate assuming a clean channel around the burst). The
  garage's biggest holes (45-69 symbols) are past any overhead; those need a
  stronger link (item 10) or a longer window on the bottom rung (a drone
  change, more delay there).
- NACK needs the uplink: at the garage's worst seconds the drone heard 0-2
  RCF/s, so requests could not reach it. Re-sends are capped at 5 % of the
  rung's air (`[nack] air_pct`). Never flown with it on.

Operator is trying both by hand on gs8 first (after the W3/W4 runs).
Built into gs10 as the bundle default (2026-10-20).

## 16. Width/MCS choice beyond fixed rungs (agreed 2026-10-27, later)

Today each rung's width is fixed (20 MHz at the bottom and middle, 40/80
only at the top), and that shape came from measuring this exact trade.
Equal-rate pairs, range bench 2026-09-24 (`docs/findings/2026-09-23-bw40-sweep.md`)
and 2026-10-17 (`docs/findings/2026-10-17-bw80-bench.md`): 40/MCS1 vs
20/MCS3 and 40/MCS2 vs 20/MCS4 a wash (+-1.5 dB); 40/MCS3 beats 20/MCS5 by
1-1.6 dB; 40/MCS4 reaches as far as 20/MCS6; MCS4/80 reaches ~2-2.5 dB
further than MCS5/40; 40/MCS0 reaches 4-6 dB less than 20/MCS0.
Counterpart: one location, edge delivery wobbling +-5-10 % between cycles,
and the 80 MHz result is one run inside the delivery noise floor.

Where a smarter chooser could win is interference on part of a wide
block (a neighbour network, a spur, the 40 MHz stall in one 20 MHz
slice): there a narrow, higher-MCS rung can beat a wide, lower-MCS one.
Raised by BlackFox (SNR targets as weights, noise-floor penalties) and
the operator (test the alternative before switching). Three steps, each
behind a switch, logged, defaulting to today's choice:

1. **Data only.** flightreport tabulates, per rung, the SNR and EVM at
   every probe outcome and promote/demote (width-normalised), so each
   flight adds to our own SNR-target table. No link change.
2. **A second candidate where widths compete.** E.g. a 20/MCS5 rung beside
   40/MCS3, with the probe stream alternating between them: same probe
   airtime (1-2.7 %), half the samples each, so a slower decision.
3. **Steer away from wide rungs when the rest of the block is busy or
   noisy**, from what the GS already measures per channel (scan energy,
   the hop evidence bits), read per 20 MHz slice.

Not part of it: the uplink stays fixed at MCS0/20 LDPC+STBC (command-sized
frames gain nothing from a faster rate). The uplink risk is the drone's
receiver following the downlink width (and the wide-TX gain floor), which
the floor field tests measure. NACK rides the uplink, so it cannot cover a
bad uplink.

Counterpart: in clean air the measured gain is <= 1.5 dB at the mid
rates, and steps 2-3 add decisions and probe time; they pay mainly in
crowded air. The chip's SNR readout is coarse, differs per card and tops
out near 31-34 dB on our bench, so it can gate a probe but not replace
the probe's measured loss.

## 17. Hardware-timed uplink slot (Tipo Man's slot protocol; agreed 2026-12-06, later)

Tipo Man's protocol, shared in the dev chat with his own bench numbers, a
devourer PR to follow:
- The drone's chip opens a quiet uplink slot on a fixed grid: its beacon
  timer with a TBTT hold (`0x540`) every 49 TU, about 2 % of airtime. The
  hold is the longest packet + 400 µs, so it grows at low MCS.
- The GS fits that grid's period and phase from the chip timestamps of
  the video it receives (`tsfl`).
- The GS hands each report to its card ~0.2 ms early. The card's carrier
  sense holds it until the air is quiet; VO AIFS 30 / CW 0 (`0x500`) wins
  the slot over other stations; a 1 ms packet lifetime (`0x4C0`, enabled
  in `0x426`) drops a report that missed it rather than firing it later.
- The drone runs with carrier sense off.

Reported: reports delivered 95.9-100 %, and no throughput cost from the
slot below 96 % of capacity (72 runs, MCS0-3 at 20 MHz, 400-1400 B
packets, no aggregation, synthetic 60 fps video, one channel, close range
at -38...-41 dBm, not flown).

How it differs from our listen window (`docs/feedback-repair-rollout.md`
phases 3/3b, parked 2026-10-09):
- The hold is the chip's, on a fixed grid, not a software hold after a
  modelled burst end.
- The GS's 4-7 ms reaction time stops mattering, and a missed slot never
  becomes a random-phase blast.

What it cannot change: the listen window showed that uplink loss at range
is signal strength, not collisions (RCF heard 89 % vs 88 %), and a quiet
slot does not make the uplink stronger.

The case for it is capacity and self-inflicted loss, not uplink
reliability:
1. Raise the airtime budget (0.6 today, kept low so `RcfSlotter` finds
   idle) for more video bitrate per rung.
2. No more slot-timeout or NACK blasts on the GS cards
   (`docs/tx-rx-timing.md` gaps 1, 3, 5).
3. Drone CCA off without keying up into our own RCFs (the coupling behind
   `docs/findings/2026-09-23-cca-on.md`).

Fits badly as-is:
- NACK needs faster turnaround than one slot per ~50 ms. More slots cost
  airtime; or keep NACK out of the slot.
- A-MPDU aggregates (up to 6 x 1405 B) make the hold per-rung and long at
  the low rungs.
- Video that meets the hold waits up to its length.
- Drone CCA off steps on other 5 GHz users. UK/EU rules expect
  listen-before-talk; the operator's call.

Already in devourer:
- per-frame `tsfl` timestamps;
- damaged-frame pass-up (`DEVOURER_RX_KEEP_CORRUPTED`);
- beacon/TBTT control on the 8812EU;
- the 8812EU MAC init already writes `0x540`, `0x500` and `0x426`, so
  making them runtime settings is small;
- per-packet hardware queue (`TxMode::hw_queue`, from the turnaround
  bench).

Missing:
- in devourer, the lifetime deadline applied to injected VO frames (his
  patch P4);
- in mabur, the GS grid tracker and the drone's per-rung hold.

When picked up:
1. Take his devourer PR.
2. Put RCF in the slot behind a switch, off by default; NACK unchanged.
3. Bench at 60 / 90 / 96 % airtime, slot on vs today's slotter: video
   bitrate, e2e latency (a fuller frame period means later frames), RCF
   delivery, video loss per GS card.
4. Then drone CCA off, and range.

## 18. RTL8731BU / RTL8733B LDPC (parked 2026-12-06: maybe, a long time later)

Operator asked whether devourer lets the RTL8731BU use LDPC. It does not:
devourer's RTL8733B backend forces BCC and refuses LDPC, STBC, SGI, VHT and
80 MHz (`devourer/docs/rtl8733b.md` "Advertised capability"). Realtek's own
2023 HAL declares TX-LDPC but not RX-LDPC, and on devourer's bench raw HT TX
only became reliable after the chip's global HT/VHT LDPC enable bits were
cleared. So the card cannot decode LDPC (no use as a GS card on our LDPC
link), and as a drone radio it would fly BCC, about 3 dB short of LDPC at
the same MCS (devourer's measured LDPC gain), and mabur would need a BCC
path for its video and control frames.

Whether its TX LDPC can be made to work is untested, not disproven. If ever
picked up: an RTL8731BU, an independent known-good receiver (8812AU or
8812EU) decoding its frames, re-enable the LDPC bits on TX only, and check
the receiver's decoded coding (`rx.txhit` ldpc) and delivery against BCC at
MCS0-7. Not scheduled.

## 19. GS: combine corrupt copies of a sub-block across cards (agreed 2026-12-22, later)

What is there today: maburgs keeps CRC-failed bodies (`rx.keep_corrupted`),
and `UepDecoder` feeds every sub-block whose own CRC16 passes into the one
sliding-window decoder, from whichever card heard it
(`common/src/uep_decoder.cpp`). So a sub-block that is good on any card is
already used: selection combining per sub-block. What is lost is a sub-block
that is bad on **every** card.

The change: hold a CRC-failed sub-block briefly (both cards hear the same
frame within µs) and try to rebuild it from the copies:

1. **3 or more copies** (a third GS card, or a relay): bitwise majority,
   then the CRC16. One try per sub-block.
2. **2 copies:** where they differ in at most N bits, try the 2^N
   combinations against the CRC16.

Evidence: none measured. `docs/findings/2026-12-22-wifi-sdr-and-fixed-phy-mac.md`
§2 names it as the cheapest software-only gain left on the RTL8812EU. It needs
decorrelated cards (spaced apart, or different antennas), or both copies carry
the same errors.

Counterpart: CRC16 accepts a wrong sub-block with probability ~1/65536 per
try, and a wrong symbol fed to the FEC decoder corrupts its output, so the
2-copy search needs a small cap on N (and its false-accept rate stated) or a
second check. Holding the copy adds per-sub-block memory and CPU on the GS
core thread. The gain may be small if both cards usually fail on the same
sub-blocks.

Steps:
1. **Data only.** Log, per sub-block, which cards heard it and which had it
   good; count the sub-blocks bad on every card that heard them, and the
   bits that differ between copies. That count is the ceiling of the gain.
   Replay over flight logs.
2. Only if that ceiling is worth it: the 3-copy vote behind a switch, then
   the 2-copy search with a capped N.
3. Bench: two and three spaced cards, at the bottom rungs, delivered video
   with the switch on vs off.

## Proposed, not yet agreed

Gaps found while building gs8 / d8. Ask before scheduling.

- **VHT rates in the calibrated power table.** Done since d11: with
  `power_mode = "offset"` devourer gives VHT 1SS MCS0-7 the HT MCS0-7 diffs
  and MCS8/9 MCS7's (`devourer/src/TxPower.h`), so the 80 MHz rungs are
  shaped like the 20/40 ones and no longer fly 3-4 dB under stock. Still
  open: maburcal measures its walls on HT frames only, so a VHT frame's own
  wall is unmeasured (a cal-sweep and cal-wire change, not scheduled).
- **Channel 149 at 80 MHz.** The 149-161 block is non-DFS but carries an
  8812EU spur at 155 (notched). A 5-minute bench run on 149 before adding
  it to the default set `[36, 132]`.
- **devourer: fast hops and width switches on the 8822E spur channels**
  (operator asked 2026-10-19). Today devourer refuses every fast path into
  or out of a spur channel (80 MHz blocks 52, 100, 116, 149, 165; 40 MHz
  pairs 52+56, 100+104, 116+120, 149+153, 157+161, 165+169; 20 MHz 153,
  161, 169), because only the full path (65-91 ms) programs the notch + CSI
  mask (`spur_eliminate_8822e`). Fix: cache that per-channel spur state and
  replay it in the lean path like the rest of the compose cache; validate
  with full-vs-fast register parity into and out of each spur channel.
  It is ~25-40 BB register writes: est. +1-2 ms per switch batched like
  the rest of the fast path (~5 ms one by one on the drone), unmeasured.
  Counterpart: whether the 8822E firmware adds its own notch there is
  uncharacterized, and the notch itself may cost capacity (the 149+153
  bench deficit, cause unconfirmed). Makes the DFS blocks 52/100/116 and
  149 usable for hops and item 14's width switch.
- **devourer: 80 MHz primary anywhere in the block** (operator asked
  2026-10-19). `central_and_pri()` hardcodes the 80 MHz primary to the
  block's lowest 20, so the 80 MHz rungs exist only on 36, 52, 100, 116,
  132, 149. Fix: the right primary code per slot (the vendor's
  `get_pri_ch_id`), plus mabur's `vht80_block_lowest` / `tuned_central`
  and the 40-in-80 DATA_SC. Then an escape pair inside a clean block
  (44+48, 140+144) keeps the 80 MHz rungs. Validate against the vendor
  kernel's register state and with on-air decode by a third card.
- **Channels above 165** (operator 2026-10-19: DFS and any channel are
  their call). devourer's 8822E path tunes up to ch 253 (5000 + 5 x ch
  MHz); TX+RX smoke-tested at ch 180 (5900 MHz), near-field, with the 8822E
  receiving only. Above 177 TX power and per-channel constants are copied
  from ch 177 (uncalibrated), the vendor spur table stops at 177
  (uncharacterized, not clean), and the front end is built for <= 5.925
  GHz. From ~ch 191 (5955 MHz) Wi-Fi 6E devices may share the air. 169 /
  165+169 / the 165-177 block carry a spur; 173, 177 and 173+177 do not.
  mabur's grid (`ht40_offset`, `vht80_block_lowest`) stops at 161/149, so
  40/80 above 165 is a mabur change too. Bench first: TX power vs ch 132,
  delivery at the same spot, and a scout of each candidate.
- **A better-looking bottom rung.** MCS0/20 flies 1080p60 at 500 kb/s:
  robust but very blocky. A lower resolution or frame rate there would
  look better; costs a keyframe on every switch into or out of it.

