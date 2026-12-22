# PHY-status hunt on the ground station (experiment)

Branch `claude/physts-hunt-experiment` only. It is not in the mainline
images.

The question: does the 8812EU report anything per frame that moves
**before** frames start failing, and that RSSI does not already carry? If
something does, the ladder could step down a few frames earlier. The
background is in `docs/findings/2026-12-13-link-plan-tdma-polarisation-fades.md`
("a hidden per-frame quality metric"). devourer's side, with the page
layouts and the statistics, is `docs/physts-hunt.md` in devourer.

**Status:** built and host-tested only. Nothing here has run on gs26 yet,
and there is no result yet, good or bad.

## What it does

`[physts_hunt]` in `maburgs.toml`, off by default:

- One card (`card`, default 1) reports a different PHY-status page (`page`,
  default `auto:0x1e`, which rotates pages 1-4). The other card stays on
  page 1, the normal one, and gives the baseline on the same frames.
- Every drone frame on every card, checksum (FCS) failures included, gets one
  line in `physts.log` in the debug-log session folder. That is next to
  ctl.log, on the same clock.
- The hunt card's SNR/EVM is held from its last page-1 or page-4 frame, so
  the ladder and the card picker don't read the other pages as a dead card.
  On a fixed page 2, 3 or 5 there are no page-1 frames, so that card's SNR
  freezes for the session. Use `auto:0x1e` or page 4 for anything but a
  pinned-rung test.
- The drone is not touched: no new drone build, and no protocol change.

It needs `[debug_log] enable = true`. Without it, maburgs warns at start
and logs nothing. The log costs roughly 10 MB per card per minute and stops
at `max_mb` (1024 by default) for each run.

## Install on gs26

Build with devourer's mainline (`claude/wifi-fpv-link-architecture-1bms9l`,
which has the page switch) checked out next to mabur:

```bash
git -C ../devourer checkout claude/wifi-fpv-link-architecture-1bms9l && git -C ../devourer pull
```

```bash
git checkout claude/physts-hunt-experiment && bash tools/build-arm64.sh
```

```bash
gs/bundle/install.sh root@<gs>
```

The installer keeps the previous binary as `/usr/local/bin/maburgs.prev`.
It never touches an existing config, so add this to `/config/maburgs.toml`
by hand:

```toml
[debug_log]
enable = true

[physts_hunt]
enable = true
card   = 1
page   = "auto:0x1e"
max_mb = 1024
```

Check that it is on after the restart:

```bash
ssh root@<gs> 'grep physts_hunt /tmp/maburgs.log'
```

To go back, set `enable = false` (or delete the section, since the mainline
binary rejects unknown keys), then reinstall the mainline build.

## Sessions

1. **Page check (any short session).** Split the log (below) and read the
   page counts for card 1. If pages 1-4 each show about a quarter, the
   rotation works and `auto:0x1e` covers everything. If nearly every frame
   shows one page, rotation does not apply to these frames. Then run fixed
   pages instead: `page = "4"`, then `"2"`, one session each.
2. **Ground walk or drive, rung pinned.** This gives the most losses per
   minute. Set `[link] static_mcs = 3` and `static_bw = 20`, put the drone
   on a stand, and take the GS away slowly until the video breaks up, then
   come back just as slowly. The 5-80 % loss stretch is where the
   information is, so spend time there.
3. **Normal flights** with the adaptive ladder left on. There are fewer losses
   per rung, but leaving it on costs nothing. Never fly a pinned rung at
   range: the link cannot step down.

A few hundred FCS-bad frames on the hunt card, per page, is the least worth
reading.

## Reading a log

Copy `physts.log` and that session's `ctl.log` off the GS, then:

```bash
python3 tools/physts_gs_split.py physts.log -o split/
```

```bash
python3 ../devourer/tools/physts_hunt.py split/physts-card1.jsonl --rate 15
```

```bash
python3 ../devourer/tools/physts_hunt.py split/physts-card0.jsonl --rate 15
```

`--rate 15` is MCS3 (devourer rate code 12 + MCS). Run one rung at a time on
adaptive flights. The split prints frames, FCS-bad counts and page counts
per card. The column that matters is `prec.strat`: it asks whether the field
predicts a loss in the next few frames *beyond what RSSI says*. A field is
worth something only if it:

- scores well away from 0.5 there;
- does so again in a second session;
- beats card 0's `snr_a` / `evm_a`.

Card 0 has a different antenna, so it is a near baseline, not an exact one.

## Caveats

- In-flight scouting takes the spare card off channel ~5 ms in every 333 ms.
  Its frames during a visit are not logged, which leaves small gaps in that
  card's sequence. If the hunt card is the one that scouts, set
  `card` to the other one.
- The page 2-4 field names are the vendor's layouts read by hand. The raw
  `p<page>.b<n>` columns are there in case a field is mislabelled.
- A frame lost so badly that the chip never saw a preamble leaves no line.
  The hunt can only find warnings in frames that were at least detected.
