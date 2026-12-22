# wifi-sdr on the RTL8812EU, and "fixed PHY + programmable MAC"

**Status:** research only, nothing built or measured by us. The link it
compares against is described in `docs/link-adaptation.md`; the plan it feeds
is `docs/findings/2026-12-13-link-plan-tdma-polarisation-fades.md`.

**Questions:**

1. Can snokvist's `wifi-sdr` (Realtek 88x2 dongles as raw-IQ receivers) give
   mabur a better link on the hardware we already fly (RTL8812EU both ends)?
2. A community discussion described the AR9201 (Avatar) and AR8030 as not
   SDRs: a fixed-function OFDM PHY with a programmable MAC on an RTOS. Can
   mabur be "that" rather than an SDR?

**Sources read** (public, shallow clone, 2026-12-22):

- `snokvist/wifi-sdr`: `README.md`, `FINDINGS.md` §3 (firmware images and the
  embedded CPU), `notes/tx-feasibility.md`, PR #13 (RTL8812EU support).
- The screenshot of the discussion (user-supplied). Its claims about the
  Artosyn chips are second-hand and unverified here.

## 1. What wifi-sdr is

- The 8822B/C/E baseband has a logic-analyser (LA) tap that writes 12-bit ADC
  samples into a ring in the TX-FIFO SRAM. wifi-sdr keeps that ring running
  and loads its own small MIPS16e2 program onto the chip's embedded CPU (RAM
  only). That program ships each 64 KiB bank to the host over USB bulk-IN.
  Bring-up (firmware, RF, tuning) is devourer.
- **RTL8812EU (`0bda:a81a`):** USB 2, continuous IQ at **2.5 and 5 MS/s**,
  gapped (snapshots with ~1.5 ms holes, spectrum only) up to 40 MS/s, paths
  A + B. It runs the 8822C code unchanged; 20 s at 5 MS/s with zero faults.
  The gain step is assumed equal to the 8822C's, not re-measured. The board
  has no 2.4 GHz front end. All numbers: two bench units, one host.
- Front ends: SoapySDR (gqrx, SDR++, GNU Radio), rtl_tcp, a browser build,
  recorders, and the `wsdr-studio` desktop app (receive only).

## 2. Why it does not make the video link stronger

1. **No custom transmit on Realtek.** `notes/tx-feasibility.md`: the TX FIFO
   is 802.11 packet memory feeding the fixed PHY chain (scrambler, FEC,
   interleaver, mapper, IFFT); there is no DAC playback path. The drone keeps
   sending ordinary 802.11 frames. The only IQ transmitter in the repo is an
   MT7922 M.2 PCIe card (low power, a few fixed channels, ≤5.85 MS/s):
   not air-unit hardware.
2. **A card in SDR mode is not a Wi-Fi receiver.** Streaming pins the gain,
   turns OFDM carrier sense off, replaces the vendor firmware on the chip CPU
   (`FINDINGS.md`: "`Cpu8822b::load` halts the CPU and overwrites IMEM"), and
   uses the TX FIFO as the sample ring. It cannot decode packets at the same
   time.
3. **5 MS/s is too slow for our rungs.** A 20 MHz channel needs 20 MS/s
   continuous; the 8812EU on USB 2 cannot. Only a 5 MHz channel fits.

**The one link-gain idea, and why it waits:** a 5 MHz bottom rung, both GS
cards streaming IQ (4 antennas), soft MRC in software, then a software 802.11
decoder (e.g. gr-ieee802-11). That is the soft combining the silicon cannot do,
perhaps a few dB over today's best-card selection (unmeasured). Against it:
~1-1.5 Mb/s of video, a large software project, heavy GS CPU, cards that stop
decoding normally, and the open 5 MHz CFO limit on this chip at 5 GHz.
Cross-card corrupt-copy combining (bitwise vote over CRC-failed bodies from
several cards, `DEVOURER_RX_KEEP_CORRUPTED`) is far cheaper and comes first.

## 3. Where it is useful to mabur without new hardware

1. **Spectrum survey** at a field or bando with a spare 8812EU: clean channel
   choice, and non-802.11 interference that frame counters miss.
2. **Drone TX bench checks:** narrowband spectrum shape, 5 W PA compression,
   and the CFO that limits a 5 MHz rung.
3. **Fade measurement:** two-path IQ at 5 MS/s shows fade depth and timing
   (the 20-100 ms nulls) directly; input for the fast step-down design.
4. **Polarisation check:** per-path power with RHCP on one port and LHCP on
   the other, before trusting the 2SS antenna layout.

## 4. "Fixed PHY + programmable MAC": mabur is already that shape

The discussion's model of the Artosyn chips is a fixed-function OFDM PHY plus
a MAC on an RTOS that can be changed. The RTL8812EU + mabur has the same
split:

| Layer | Artosyn (as described) | mabur today |
|---|---|---|
| PHY | fixed OFDM (WiMAX-like), training sequence fixed | fixed 802.11 OFDM in Realtek silicon; preamble, MCS set and coding fixed |
| PHY knobs | register changes | register changes via devourer: 5/10 MHz clocking, 5080-6165 MHz tuning, LDPC/STBC per packet, gain/IGI, CCA gates, TX power per packet |
| MAC | RTOS on the chip | `maburd` / `maburgs` on the host, raw injection through devourer: ladder, UEP, FEC, NACK, RCF feedback, TDMA uplink slot (branch) |

So the "not quite an SDR" route is the one we are on. What is left to move:

1. **More PHY registers.** Keep mining devourer for knobs that matter to the
   bottom rung (5 MHz, gain/AGC behaviour in fades). Cheap, measurable.
2. **More MAC on the host.** Everything in the 2026-12-13 plan (fast
   step-down on per-frame FCS, a slot per video frame, FEC + NACK, the
   attitude brace). Our MAC timing is a few ms over USB, which is fine at a
   16.7 ms frame cadence.
3. **MAC on the chip's own CPU** (the true RTOS analogue). wifi-sdr shows it is
   possible: no signature on the host firmware-download path, and custom
   MIPS16e2 code runs on the 8822B/C/E CPU, which can read RX SRAM, write TX
   SRAM and read a µs counter (0x568). No one has had that CPU send or resend
   a frame. The payoff is small:
   - **Slot edges:** the MAC hardware already holds TX at TBTT, and host
     submit-to-air is ~16 µs RMS floor (devourer `docs/scheduled-mac.md`);
     its ~2 ms p99 tail is CSMA deferral, which drone CCA off removes. Our
     slots are multi-ms.
   - **NACK:** not faster. The GS sends it; its delay is GS-side detection
     (settle 4-24 ms) plus uplink airtime, decided by mabur on the GS host.
   - **Rate fallback:** the drone broadcasts, so its chip has no per-frame
     ACK, hence no loss signal of its own; the decision needs GS feedback,
     which crosses the air anyway. Skipping the USB hop saves ~1-2 ms of a
     loop of tens of ms.
   - **802.11 ACK:** a new MAC does not fix its costs. The ACK is sent by MAC
     hardware 16 µs after the frame (far too fast for this CPU), its wait is
     an 8-bit µs hardware register (~30 km ceiling), only one GS card can
     answer, and it is blind to FEC (`2026-10-05-fec-nack-spike.md`).
     ACK without those costs is a delayed, selective request from the GS
     host: mabur's NACK.

   Against it: it replaces or must patch the vendor firmware, losing what that
   firmware does for us (the coex handshake sustained 5 GHz TX on Jaguar3
   depends on today, with no knowledge of how a replaced firmware behaves;
   TX reports via C2H; the firmware hop); on the 8822C/E most code sits in EMEM
   and reset/exceptions belong to mask ROM, so patching is reverse-engineering
   work. Not worth starting unless a benched TDMA slot shows host timing is
   the limit.

   *Corrected the same day:* the first version said an on-chip MAC "would
   give µs timing (slot edges, an immediate NACK, a rate fallback without a
   host round trip)". The first is not needed, the second is wrong (the
   NACK's delay is on the GS), the third saves only the USB hop.

**What we cannot match:** the 802.11 PHY itself. The preamble and training
sequence are fixed, the lowest mode is MCS0 BPSK 1/2 (no lower code rates
except HE ER/DCM on Kestrel chips), and there is no soft combining of
retransmissions. The bottom-rung sensitivity gap to purpose-built FPV PHYs is
real and only hardware (PA, antenna gain, height, diversity) closes it on our
radios. That gap has not been measured by us.

## 5. Next steps (none started)

1. Backlog candidate: cross-card corrupt-copy combining (§2).
2. Bench, using a spare 8812EU with wifi-sdr: TX spectrum + CFO at 5 MHz, and
   an RHCP/LHCP per-path power check (§3).
3. On-chip MAC: no work until the TDMA slot has been benched.
