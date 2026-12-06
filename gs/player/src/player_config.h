#ifndef MABUR_PLAYER_CONFIG_H_
#define MABUR_PLAYER_CONFIG_H_

#include <string>
#include <vector>

namespace maburplay {

struct DvrCfg {
  // Begin recording as soon as parameters arrive. NOT "the DVR exists":
  // the DVR is always available, and autostart:false is a live, armed
  // player waiting for a press on the input.rec button. There is
  // deliberately no config kill switch -- autostart:false with no button
  // configured is a player that never records, by a simpler route.
  bool autostart = true;
  std::string dir = "/media/dvr";
  // Free space (MiB) the recorder leaves on dvr.dir's card: under it the
  // recording stops (OSD "REC FULL") and will not start. The debug logs
  // share the card -- GS session 0047's recording filled it 50 s after
  // arming, and every log larger than a few KB stopped with it.
  int reserve_mb = 512;
  int fragment_ms = 1000;
  // "raw"    — remux the received AUs untouched (byte-exact, the default).
  // "burned" — transcode with the MSP OSD composited in by the encoder.
  std::string mode = "raw";
  // Raw mode only (2026-10-10, osd_recorder.h): write the flight
  // controller's OSD next to the video as a Walksnail-format .osd, plus an
  // .srt link summary, same folder and name, for walksnail-osd-tool.
  bool osd_file = true;
  std::string osd_fc = "BTFL";  // .osd header firmware tag: BTFL, INAV or ARDU
  // Raw mode: continue in a new file when the drone arms or disarms, so each
  // file has one frame rate. Off since gs17: the d18 drone keeps its frame
  // rate in low power (low_power.fps = 0), so a recording is one file at one
  // rate. Turn it on for a drone whose low_power.fps lowers the rate.
  bool split_at_arm = false;
  // One folder per recording (gs18): dir/record-NNNN/ holds record-NNNN.mp4
  // and its .osd/.srt/.ass. false = all files side by side in dir, as
  // before gs18. Either way the numbering carries on from the card.
  bool folders = true;
  struct BurnedCfg {
    int bitrate_kbps = 12000;
    // Record every N-th screen refresh: 1 = the panel's rate, 2 = half of
    // it, ... up to 10.
    int every = 1;
    // Recording's picture size; 0x0 = the decoded (drone-sent) size, no
    // scaling. Both dimensions even, W in 320-4096, H in 240-2304.
    int size_w = 0;
    int size_h = 0;
  } burned;
  // Where the record button records:
  // "gs" = this GS's DVR only, "vtx" = the drone's SD card only, "both".
  std::string target = "gs";
};

// MSP DisplayPort OSD. `port` must match maburgs' msp.out.port -- separate
// daemons, separate config files, so this pairing is a deploy-time
// invariant neither binary can validate on its own.
struct OsdCfg {
  // On by default, like the shipped maburplay.default.toml: a config file
  // that lost its [osd] sections (a FAT /config damaged by a power cut
  // truncated one to 0 bytes, 2026-10-17) must not silently drop the OSD.
  bool enable = true;
  int port = 14560;
  std::string font = "/usr/local/share/mabur/font_btfl.mfont";
  std::string scale = "sharp";  // "sharp" | "fill"
  // Blank the OSD after this much silence; 0 = never. MUST stay several
  // multiples of the drone's msp.update_rate_hz period (default 1 Hz = one
  // snapshot per second, so 5000 = 5 missed snapshots): at ~2x the period a
  // SINGLE dropped snapshot blanks the whole overlay and the next one
  // repaints it, which reads as a strobe rather than as staleness.
  int stale_ms = 5000;

  // GS link-status overlay. Independent of the MSP OSD above: either may be
  // enabled alone, and a GS-only configuration is the natural one for an
  // aircraft with no MSP-capable FC.
  //
  // `port` must equal one of maburgs' stats.out ports -- separate daemons,
  // separate config files, so this pairing is a deploy-time invariant
  // neither binary can validate on its own, exactly like osd.port <->
  // msp.out.port. The 10 s silence warning is the mitigation.
  struct GsCfg {
    bool enable = true;   // same reason as OsdCfg::enable
    int port = 8302;
    std::string font = "/usr/local/share/mabur/gs_osd.gfont";
    // Dim (never blank) after this much sideport silence. 3000 = 6 missed
    // samples at the 500 ms sideport cadence.
    int stale_ms = 3000;
  } gs;
};

// GPIO buttons. One button, one job: toggle the DVR.
struct InputCfg {
  struct RecCfg {
    // False when the config has no input.rec block at all, which is the
    // shipped default -- a ground station with no button wired.
    bool configured = false;
    // Header pin number, resolved to a gpiochip + line offset at startup
    // by matching the kernel's line names (PIN_<n> / GPIO<n> / <n>). The
    // Radxa ZERO 3 names its 40-pin header lines PIN_7..PIN_40 across
    // gpiochip1/3/4.
    int pin = 0;
    // Defaults describe a button between the pin and GND with the kernel's
    // internal pull-up: the line is requested ACTIVE_LOW so "pressed"
    // reads 1. Overridable because goggle builds differ and a silently
    // inverted button is a miserable bug to chase.
    bool active_low = true;
    std::string bias = "pull-up";  // "pull-up" | "pull-down" | "none" | "disable" (rec_button.h)
  } rec;
  // The 5-way stick for the GS menu (backlog item 9, gs_menu_model.h).
  // False when the config has no input.menu block: no menu. Header pin
  // numbers like rec.pin; the RunCam WiFiLink's stick (PixelPilot_rk's
  // map) is up 16, down 18, left 13, right 38, centre 11, active high,
  // bias left as the board set it ("none"; gs10 disabled it instead, and
  // the stick did not work).
  struct MenuCfg {
    bool configured = false;
    int up = 0, down = 0, left = 0, right = 0, center = 0;
    bool active_low = false;
    std::string bias = "none";
    std::string gs_config = "/etc/maburgs.toml";   // where the channel set is read from
  } menu;
};

struct DisplayCfg {
  // Phase-aware release delay for decoded frames (frame_regulator.h):
  // present at floor(pts) + regulate_ms instead of on arrival. 0 = off
  // (present the instant decode finishes, the pre-regulator behavior).
  // With vsync_lock this is the FALLBACK rule, used while the vblank
  // estimator is cold or stale.
  int regulate_ms = 12;
  // Servo release to next_vblank - vsync_lead_ms instead of the fixed
  // hold. The lead covers the release thread's wake lateness and the
  // present-path submission cost.
  bool vsync_lock = true;
  // Default 5 (docs/findings/2026-10-17-vsync-lead-sweep.md): the lead
  // covers the release lateness (reg.log rlate=), the present path (p99
  // 0.8 ms with the framebuffer cache) and the kernel's ~1 ms latch
  // deadline. It is the one lead: recording runs under it too. Every ms
  // is a ms of glass latency on every frame.
  int vsync_lead_ms = 5;
  // Frames a sequential-slot chain may run before the regulator cuts it
  // with one dropped frame (frame_regulator.h chain_cuts). 0 = unbounded,
  // no chain cut at all: the default, and the bundle's. On a clean link the
  // refresh-start frame misses its release in about half of each
  // sensor/panel beat cycle, and a budget then turns every miss into a
  // repeat plus a drop; with no cut the stream runs one refresh late
  // through that phase and nothing is dropped (+12.5 ms e2e p50, judder
  // seconds 73 % -> 14 %; docs/findings/2026-10-15-regulator-chain-cuts.md).
  int chain_budget = 0;
  // Capture-time scheduling (frame_regulator.h place_by_capture), servo
  // mode only: a frame's vblank follows its capture time plus an adaptive
  // allowance (p99 - p1 of recent frame lateness + 1 ms), capped at this
  // many ms, instead of following its arrival. Late-tail frames within the
  // allowance keep their slot, so the clean-link repeat/skip judder in the
  // phases where frames arrive near the latch goes away, at up to one extra
  // refresh of latency in those phases. 0 = off (arrival-based servo).
  // 16 in code and bundle alike (gs14), used while the phase lock holds.
  int sched_cap_ms = 16;
  // Keep burst-late frames out of the lateness window that sets the
  // allowance (burst_filter.h): a frame more than this many ms later than
  // the median of the last ~2 s of frames is shown as usual but not counted.
  // A burst then no longer lifts the allowance (and with it every frame's
  // slot) for the ~10 s it stays in the window. 0 = count every complete
  // frame. 8 in code and bundle alike.
  int burst_exclude_ms = 8;

  // Phase lock (phase_lock.h): steer the drone's sensor rate so every
  // frame's capture-time slot sits phase_margin_ms before its release, and
  // place frames by capture time only while that holds. Needs vsync_lock,
  // sched_cap_ms > 0 and regulate_ms > 0. On in code and bundle alike
  // (gs14); a file without the key gets it on only when those three hold,
  // so an old file with sched_cap_ms = 0 still loads (lock off).
  bool phase_lock = true;
  // Target gap between a frame's capture-time slot and its release, ms.
  // Smaller is lower latency but lets allowance changes push frames across
  // the edge into the next refresh.
  int phase_margin_ms = 4;
  // Catch-up: how fast the lock may move the phase back after an allowance
  // step or a link disturbance, mfps of camera rate on top of its centre
  // (60 = 1 ms of phase per second at ~60 fps). While the phase sits a few ms
  // off, frames run one refresh late, so this sets how long such a stretch
  // lasts. 120 (2 ms/s) in code and bundle alike; 60 is the slower slew the
  // lock acquired with before. The display actuator still clamps the total
  // offset at trim_max_ppm.
  int phase_catchup_mfps = 120;
  // Use that catch-up slew while still locked too, as soon as the error passes
  // 1 ms; false = the locked lock corrects at ~1/3 ms per second until 2 s of
  // > 3 ms error drop it back to acquiring. On in code and bundle alike.
  bool phase_catchup_locked = true;
  // What the phase lock moves (docs/phase-lock.md "Display actuator"):
  // "display" (the default since gs23, code and bundle) = this GS's HDMI
  // pixel clock (RK3566 HPLL fractional trim, hdmi_trim.h), with snr_off
  // held at 0 so the camera runs on its own boot trim; "sensor" = the
  // drone's camera rate, through RCF snr_off (the only actuator before
  // gs22). "display" engages at start and on every display hotplug, on an
  // RK3566 at a 148.5 MHz mode (1080p60/50; HPLL at 148.5 MHz, or 74.25 MHz
  // on a half-rate 4:2:0 link) or a 74.25 MHz one (720p60/50), whose PLL
  // reads as the kernel or a previous run left it, and on a sink not in
  // trim_skip_sinks; anything else logs why and steers the sensor instead.
  // A camera mode whose ceiling is its nominal rate (Crop 60, 1728x972@100)
  // cannot be steered faster; the display can follow it.
  std::string phase_actuator = "display";
  // The display trim's bound, ppm of the pixel clock (2000 = 0.2 %, 120
  // mfps of camera rate at 60 Hz). 2000 since gs23: a bench lock against
  // Crop 60 needed -1050 ppm, past gs22's 1000. Avatar Goggles X ran
  // -70..-300 ppm steady at 60 Hz with no blank; at 100 Hz they blanked
  // after excursions of -1000..-1800 ppm (cause unknown). A saturated trim
  // is logged and fed back to the lock (no wind-up).
  int trim_max_ppm = 2000;
  // Sinks the display trim leaves alone (the sensor steer runs for them),
  // each matched against the EDID monitor name or id ("MFR-PPPP") that
  // maburplay logs as "display sink:", ignoring case. For a display that
  // blanks or flickers under the trim; the GS cannot see that itself.
  std::vector<std::string> trim_skip_sinks;
  // SCHED_FIFO priority of the release thread (release_loop.h), the thread
  // that hands each frame to the display at its release time; real-time
  // so a busy CPU cannot make it wake late. 0 = ordinary scheduling. A
  // refused request (no CAP_SYS_NICE) is logged and the thread runs at
  // normal priority.
  int rt_priority = 10;
};

// GS-side reverse of the drone's ColorTrans sensor tuning (docs/colortrans.md).
// One knob. The transform's constants are compiled in (colortrans.cpp,
// kColorTrans3); retuning is a rebuild. Default off so a config without the
// block boots unchanged.
struct ColorTransCfg {
  bool enable = false;
};

// [decoder]. stream = true hands a split
// picture to MPP slice by slice while maburgs still receives it (rkvdec2
// stream mode); false submits every AU whole, the non-streamed path. A/B and
// kill switch. Needs the stream-mode GS image (docs/slices.md); anywhere
// else the decoder's probe refuses and maburplay submits whole AUs anyway.
struct DecoderCfg {
  bool stream = true;
};

struct Config {
  std::string ring_path = "/dev/shm/mabur-au";
  std::string socket = "/run/mabur-au.sock";
  std::string backend = "mpp";            // "mpp" | "v4l2req" | "null"
  std::string screen_mode = "1920x1080@60";
  DvrCfg dvr;
  OsdCfg osd;
  InputCfg input;
  DisplayCfg display;
  ColorTransCfg colortrans;
  DecoderCfg decoder;
};

Config load_config(const std::string& path,
                   std::vector<std::string>* defaulted = nullptr);  // strict; throws like maburgs

// Which decoders this binary carries (main.cpp fills it from the build's
// MABUR_PLAYER_MPP / MABUR_PLAYER_V4L2REQ). A host build has neither.
struct BuildCaps {
  bool mpp = false;
  bool v4l2req = false;
};

// "" when `c` can run on a build with `caps`; otherwise a one-line reason
// for the operator. A config error, like an unknown key: main exits 2.
std::string unsupported_on_build(const Config& c, const BuildCaps& caps);

}  // namespace maburplay

#endif  // MABUR_PLAYER_CONFIG_H_
