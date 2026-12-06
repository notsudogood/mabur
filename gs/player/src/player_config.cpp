#include "player_config.h"

#include <cstdio>
#include <fstream>
#include <cstdio>
#include <stdexcept>

#include "mabur/toml.h"
#include "mode_pick.h"

namespace maburplay {
namespace {

namespace toml = mabur::toml;   // maburgs/maburplay are not inside mabur
using mabur::toml::Value;

// Set for the duration of load_config; collects keys that fell back to their
// struct default. Not reentrant, which is fine: it is called once at boot.
std::vector<std::string>* g_defaulted = nullptr;

std::string to_text(bool v) { return v ? "true" : "false"; }
std::string to_text(const std::string& v) { return v; }
template <typename T>
std::string to_text(const T& v) { return std::to_string(v); }

void note_default(const std::string& prefix, const char* key,
                  const std::string& value) {
  if (g_defaulted == nullptr) return;
  g_defaulted->push_back((prefix.empty() ? std::string(key)
                                         : prefix + "." + key) + "=" + value);
}

std::string g_file;      // set by load_config, "" outside it
// Line of the LAST key read, not necessarily the key currently being
// validated: a cross-key check runs after both keys have been read, so it
// reports whichever key assign_if_present touched last, not necessarily the
// one actually at fault. Known, accepted limitation (see
// drone/src/config.cpp for the full rationale).
int g_line = 0;

[[noreturn]] void fail(const std::string& field, const std::string& why) {
  std::string where = "config: ";
  if (!g_file.empty() && g_line > 0)
    where += g_file + ":" + std::to_string(g_line) + ": ";
  throw std::runtime_error(where + field + ": " + why);
}

void check_keys(const Value& o, const std::string& where,
                std::initializer_list<const char*> allowed) {
  for (auto it = o.begin(); it != o.end(); ++it) {
    const std::string& k = it.key();
    bool ok = false;
    for (const char* a : allowed)
      if (k == a) { ok = true; break; }
    if (!ok) fail(where.empty() ? k : where + "." + k, "unknown key");
  }
}

long get_int(const Value& o, const char* key, long dflt, long lo, long hi,
             const std::string& where) {
  if (!o.contains(key)) { note_default(where, key, to_text(dflt)); return dflt; }
  g_line = o[key].line();
  if (!o[key].is_number_integer()) fail(where + "." + key, "not an integer");
  const long v = o[key].get<long>();
  if (v < lo || v > hi) fail(where + "." + key, "out of range");
  return v;
}

std::string get_str(const Value& o, const char* key, const std::string& dflt,
                    const std::string& where) {
  if (!o.contains(key)) { note_default(where, key, dflt); return dflt; }
  g_line = o[key].line();
  if (!o[key].is_string()) fail(where + "." + key, "not a string");
  return o[key].get<std::string>();
}

// New: bools went through inline `if (o.contains(...))` blocks, which meant a
// missing bool could not be reported. Same shape as the others now.
bool get_bool(const Value& o, const char* key, bool dflt,
              const std::string& where) {
  if (!o.contains(key)) { note_default(where, key, to_text(dflt)); return dflt; }
  g_line = o[key].line();
  if (!o[key].is_boolean()) fail(where + "." + key, "not a boolean");
  return o[key].get<bool>();
}
}  // namespace

Config load_config(const std::string& path, std::vector<std::string>* defaulted) {
  Value j;
  try {
    j = toml::parse_toml_file(path);
  } catch (const toml::Error& e) {
    throw std::runtime_error(std::string("config: ") + e.what());
  }
  g_defaulted = defaulted;
  g_file = path;
  struct Clear {
    ~Clear() { g_defaulted = nullptr; g_file.clear(); g_line = 0; }
  } clear_on_exit;

  for (const char* sec : {"dvr", "osd", "input", "display", "colortrans", "decoder"})
    if (!j.contains(sec)) note_default("", sec, "(section absent)");

  check_keys(j, "",
             {"ring_path", "socket", "backend", "screen_mode", "dvr", "osd",
              "input", "display", "colortrans", "decoder"});
  Config c;

  c.ring_path = get_str(j, "ring_path", "/dev/shm/mabur-au", "");
  c.socket = get_str(j, "socket", "/run/mabur-au.sock", "");
  c.backend = get_str(j, "backend", "mpp", "");

  if (c.backend != "mpp" && c.backend != "v4l2req" && c.backend != "null") {
    fail("backend", "must be \"mpp\", \"v4l2req\" or \"null\"");
  }

  c.screen_mode = get_str(j, "screen_mode", "1920x1080@60", "");
  if (!parse_screen_want(c.screen_mode).ok)
    fail("screen_mode", "must be WIDTHxHEIGHT@RATE, e.g. 1920x1080@60 or 1920x1080@59.94");

  if (j.contains("dvr")) {
    const Value& r = j["dvr"];
    check_keys(r, "dvr", {"autostart", "dir", "reserve_mb", "fragment_ms", "mode", "target",
                          "burned", "osd_file", "osd_fc", "split_at_arm", "folders"});
    c.dvr.osd_file = get_bool(r, "osd_file", c.dvr.osd_file, "dvr");
    c.dvr.folders = get_bool(r, "folders", c.dvr.folders, "dvr");
    c.dvr.split_at_arm = get_bool(r, "split_at_arm", c.dvr.split_at_arm, "dvr");
    c.dvr.osd_fc = get_str(r, "osd_fc", "BTFL", "dvr");
    if (c.dvr.osd_fc != "BTFL" && c.dvr.osd_fc != "INAV" && c.dvr.osd_fc != "ARDU")
      fail("dvr.osd_fc", "must be \"BTFL\", \"INAV\" or \"ARDU\"");
    c.dvr.autostart = get_bool(r, "autostart", c.dvr.autostart, "dvr");
    c.dvr.dir = get_str(r, "dir", "/media/dvr", "dvr");
    c.dvr.reserve_mb = static_cast<int>(get_int(r, "reserve_mb", 512, 64, 65536, "dvr"));
    c.dvr.fragment_ms = static_cast<int>(get_int(r, "fragment_ms", 1000, 100, 10000, "dvr"));
    c.dvr.mode = get_str(r, "mode", "raw", "dvr");
    if (c.dvr.mode != "raw" && c.dvr.mode != "burned")
      fail("dvr.mode", "must be \"raw\" or \"burned\"");
    c.dvr.target = get_str(r, "target", "gs", "dvr");
    if (c.dvr.target != "gs" && c.dvr.target != "vtx" && c.dvr.target != "both")
      fail("dvr.target", "must be \"gs\", \"vtx\" or \"both\"");
    if (r.contains("burned")) {
      const Value& b = r["burned"];
      check_keys(b, "dvr.burned", {"bitrate_kbps", "every", "size", "fps_cap"});
      // fps_cap: replaced by every/size. Still accepted, so a file written
      // by gs15 or older (which shipped it) loads; it does nothing.
      if (b.contains("fps_cap"))
        std::fprintf(stderr,
                     "maburplay: config: dvr.burned.fps_cap is retired -- dvr.burned.every "
                     "sets the recorded rate now; the key is ignored\n");
      c.dvr.burned.bitrate_kbps =
          static_cast<int>(get_int(b, "bitrate_kbps", 12000, 500, 100000, "dvr.burned"));
      c.dvr.burned.every =
          static_cast<int>(get_int(b, "every", 1, 1, 10, "dvr.burned"));
      const std::string size = get_str(b, "size", "", "dvr.burned");
      if (size.empty()) {
        c.dvr.burned.size_w = 0;
        c.dvr.burned.size_h = 0;
      } else {
        int w = 0, h = 0, n = 0;
        if (std::sscanf(size.c_str(), "%dx%d%n", &w, &h, &n) != 2 ||
            static_cast<size_t>(n) != size.size() ||
            w % 2 != 0 || h % 2 != 0 ||
            w < 320 || w > 4096 || h < 240 || h > 2304) {
          fail("dvr.burned.size",
               "WxH, both even, 320-4096 x 240-2304, or \"\" for the decoded size");
        }
        c.dvr.burned.size_w = w;
        c.dvr.burned.size_h = h;
      }
    } else {
      // Whole sub-table absent: one line, same style as a missing top-level
      // section, rather than two separate per-key lines the operator would
      // have to mentally group back together.
      note_default("dvr", "burned", "(section absent)");
    }
  }

  if (j.contains("osd")) {
    const Value& o = j["osd"];
    check_keys(o, "osd", {"enable", "port", "font", "scale", "stale_ms", "gs"});
    c.osd.enable = get_bool(o, "enable", c.osd.enable, "osd");
    c.osd.port = static_cast<int>(get_int(o, "port", 14560, 1, 65535, "osd"));
    c.osd.font = get_str(o, "font", c.osd.font, "osd");
    c.osd.scale = get_str(o, "scale", "sharp", "osd");
    if (c.osd.scale != "sharp" && c.osd.scale != "fill")
      fail("osd.scale", "must be \"sharp\" or \"fill\"");
    // Default mirrors OsdCfg::stale_ms (see player_config.h for why 5000).
    c.osd.stale_ms = static_cast<int>(get_int(o, "stale_ms", 5000, 0, 60000, "osd"));

    if (o.contains("gs")) {
      const Value& g = o["gs"];
      // style: the second GS layout is gone, but a /config/maburplay.toml
      // saved before that still names it, and refusing to boot on it left
      // the screen on the splash after an image upgrade (2026-10-17).
      // Accepted and ignored, with a line saying so.
      check_keys(g, "osd.gs", {"enable", "port", "font", "stale_ms", "style"});
      if (g.contains("style"))
        std::fprintf(stderr, "maburplay: config: osd.gs.style is no longer used (one GS layout); "
                             "ignored -- delete the line\n");
      c.osd.gs.enable = get_bool(g, "enable", c.osd.gs.enable, "osd.gs");
      c.osd.gs.port = static_cast<int>(get_int(g, "port", c.osd.gs.port, 1, 65535, "osd.gs"));
      c.osd.gs.font = get_str(g, "font", c.osd.gs.font, "osd.gs");
      // Default mirrors OsdCfg::GsCfg::stale_ms (see player_config.h).
      c.osd.gs.stale_ms =
          static_cast<int>(get_int(g, "stale_ms", c.osd.gs.stale_ms, 0, 60000, "osd.gs"));
    } else {
      // Whole sub-table absent: one line, same style as a missing top-level
      // section, rather than four separate per-key lines the operator would
      // have to mentally group back together.
      note_default("osd", "gs", "(section absent)");
    }
  }

  if (j.contains("input")) {
    const Value& in = j["input"];
    check_keys(in, "input", {"rec", "menu"});
    if (in.contains("rec")) {
      const Value& rc = in["rec"];
      check_keys(rc, "input.rec", {"pin", "active_low", "bias"});
      // Required, not defaulted: a rec block with no pin is a typo, and
      // defaulting it would silently claim some unrelated line.
      if (!rc.contains("pin")) fail("input.rec.pin", "required");
      // Upper bound is generous on purpose: header pins run to 40 on this
      // board, but a GPIO<n>-naming kernel can go far higher.
      c.input.rec.pin = static_cast<int>(get_int(rc, "pin", 0, 1, 512, "input.rec"));
      c.input.rec.active_low = get_bool(rc, "active_low", c.input.rec.active_low, "input.rec");
      c.input.rec.bias = get_str(rc, "bias", "pull-up", "input.rec");
      if (c.input.rec.bias != "pull-up" && c.input.rec.bias != "pull-down" &&
          c.input.rec.bias != "none" && c.input.rec.bias != "disable") {
        fail("input.rec.bias", "must be \"pull-up\", \"pull-down\", \"none\" or \"disable\"");
      }
      c.input.rec.configured = true;
    } else {
      // Whole sub-table absent: one line, same style as a missing top-level
      // section, rather than three separate per-key lines the operator would
      // have to mentally group back together.
      note_default("input", "rec", "(section absent)");
    }
    if (in.contains("menu")) {
      const Value& mc = in["menu"];
      check_keys(mc, "input.menu",
                 {"up", "down", "left", "right", "center", "active_low", "bias", "gs_config"});
      auto& m = c.input.menu;
      for (const char* k : {"up", "down", "left", "right", "center"})
        if (!mc.contains(k)) fail(std::string("input.menu.") + k, "required");
      m.up = static_cast<int>(get_int(mc, "up", 0, 1, 512, "input.menu"));
      m.down = static_cast<int>(get_int(mc, "down", 0, 1, 512, "input.menu"));
      m.left = static_cast<int>(get_int(mc, "left", 0, 1, 512, "input.menu"));
      m.right = static_cast<int>(get_int(mc, "right", 0, 1, 512, "input.menu"));
      m.center = static_cast<int>(get_int(mc, "center", 0, 1, 512, "input.menu"));
      m.active_low = get_bool(mc, "active_low", m.active_low, "input.menu");
      m.bias = get_str(mc, "bias", "none", "input.menu");
      if (m.bias != "pull-up" && m.bias != "pull-down" && m.bias != "none" && m.bias != "disable")
        fail("input.menu.bias", "must be \"pull-up\", \"pull-down\", \"none\" or \"disable\"");
      m.gs_config = get_str(mc, "gs_config", m.gs_config, "input.menu");
      m.configured = true;
    } else {
      note_default("input", "menu", "(section absent)");
    }
  }

  if (j.contains("display")) {
    const Value& d = j["display"];
    check_keys(d, "display",
               {"regulate_ms", "vsync_lock", "vsync_lead_ms", "chain_budget", "sched_cap_ms",
                "phase_lock", "phase_margin_ms", "phase_catchup_mfps",
                "phase_catchup_locked", "burst_exclude_ms", "rt_priority",
                "phase_actuator", "trim_max_ppm", "trim_skip_sinks",
                "rec_vsync_lead_ms", "genlock", "genlock_miss_pct"});
    c.display.regulate_ms =
        static_cast<int>(get_int(d, "regulate_ms", 12, 0, 100, "display"));
    c.display.vsync_lock = get_bool(d, "vsync_lock", c.display.vsync_lock, "display");
    c.display.vsync_lead_ms = static_cast<int>(
        get_int(d, "vsync_lead_ms", c.display.vsync_lead_ms, 1, 10, "display"));
    c.display.chain_budget =
        static_cast<int>(get_int(d, "chain_budget", 0, 0, 60, "display"));
    c.display.sched_cap_ms =
        static_cast<int>(get_int(d, "sched_cap_ms", c.display.sched_cap_ms, 0, 50, "display"));
    // Absent: on only where it can run, so a file from before gs14 that set
    // sched_cap_ms = 0 (or vsync_lock = false) loads with the lock off
    // rather than failing the check below. Present: as written, checked.
    c.display.phase_lock = get_bool(
        d, "phase_lock",
        c.display.vsync_lock && c.display.sched_cap_ms > 0 && c.display.regulate_ms > 0,
        "display");
    c.display.phase_margin_ms =
        static_cast<int>(get_int(d, "phase_margin_ms", 4, 1, 10, "display"));
    c.display.phase_catchup_mfps = static_cast<int>(get_int(
        d, "phase_catchup_mfps", c.display.phase_catchup_mfps, 20, 240, "display"));
    c.display.phase_catchup_locked =
        get_bool(d, "phase_catchup_locked", c.display.phase_catchup_locked, "display");
    c.display.burst_exclude_ms = static_cast<int>(
        get_int(d, "burst_exclude_ms", c.display.burst_exclude_ms, 0, 50, "display"));
    c.display.rt_priority =
        static_cast<int>(get_int(d, "rt_priority", c.display.rt_priority, 0, 50, "display"));
    c.display.phase_actuator =
        get_str(d, "phase_actuator", c.display.phase_actuator, "display");
    if (c.display.phase_actuator != "sensor" && c.display.phase_actuator != "display")
      fail("display.phase_actuator", "must be \"sensor\" or \"display\"");
    c.display.trim_max_ppm = static_cast<int>(
        get_int(d, "trim_max_ppm", c.display.trim_max_ppm, 50, 3000, "display"));
    if (d.contains("trim_skip_sinks")) {
      g_line = d["trim_skip_sinks"].line();
      if (!d["trim_skip_sinks"].is_array()) fail("display.trim_skip_sinks", "not an array");
      int i = 0;
      for (const Value& v : d["trim_skip_sinks"]) {
        const std::string where = "display.trim_skip_sinks[" + std::to_string(i++) + "]";
        if (v.line() > 0) g_line = v.line();
        if (!v.is_string() || v.get<std::string>().empty()) fail(where, "not a non-empty string");
        c.display.trim_skip_sinks.push_back(v.get<std::string>());
      }
    } else {
      note_default("display", "trim_skip_sinks", "[]");
    }
    // genlock / genlock_miss_pct: our older camera steering, retired
    // 2026-10-18 for phase_lock. rec_vsync_lead_ms: the recording-time
    // release lead, retired with the release thread (its lead covers
    // recording too). Still accepted, so a config written before then
    // loads; they do nothing.
    if (d.contains("genlock") || d.contains("genlock_miss_pct"))
      std::fprintf(stderr,
                   "maburplay: config: display.genlock is retired -- phase_lock steers the "
                   "camera now; the key is ignored and can be deleted\n");
    if (d.contains("rec_vsync_lead_ms"))
      std::fprintf(stderr,
                   "maburplay: config: display.rec_vsync_lead_ms is retired -- the release "
                   "thread's vsync_lead_ms covers recording; the key is ignored\n");
  }

  if (c.display.phase_lock &&
      (!c.display.vsync_lock || c.display.sched_cap_ms <= 0 || c.display.regulate_ms <= 0))
    fail("display.phase_lock",
         "needs display.vsync_lock = true, sched_cap_ms > 0 and regulate_ms > 0");

  if (j.contains("colortrans")) {
    const Value& ct = j["colortrans"];
    check_keys(ct, "colortrans", {"enable"});
    c.colortrans.enable = get_bool(ct, "enable", c.colortrans.enable, "colortrans");
  }

  if (j.contains("decoder")) {
    const Value& dc = j["decoder"];
    check_keys(dc, "decoder", {"stream"});
    c.decoder.stream = get_bool(dc, "stream", c.decoder.stream, "decoder");
  }

  return c;
}

namespace {

// "null" is always built in; name the hardware decoder(s) alongside it so
// the operator knows what to put in the config instead of guessing from
// the board.
std::string available_backends(const BuildCaps& caps) {
  std::string s = "null";
  if (caps.mpp) s += ", mpp";
  if (caps.v4l2req) s += ", v4l2req";
  return s;
}

}  // namespace

std::string unsupported_on_build(const Config& c, const BuildCaps& caps) {
  std::vector<std::string> problems;
  if (c.backend == "mpp" && !caps.mpp)
    problems.push_back("backend \"mpp\" is not in this build (Rockchip MPP decoder); "
                       "this build has: " + available_backends(caps));
  if (c.backend == "v4l2req" && !caps.v4l2req)
    problems.push_back("backend \"v4l2req\" is not in this build (V4L2-request decoder); "
                       "this build has: " + available_backends(caps));
  // Burned recording re-encodes on the MPP encoder. The null backend
  // never produces a frame, so there it is inert rather than wrong.
  if (c.dvr.mode == "burned" && c.backend != "null" && !caps.mpp)
    problems.push_back("dvr.mode \"burned\" needs the MPP encoder; this build has none -- "
                       "set dvr.mode = \"raw\"");
  std::string out;
  for (size_t i = 0; i < problems.size(); ++i) {
    if (i) out += "; ";
    out += problems[i];
  }
  return out;
}

}  // namespace maburplay
