#include "config.h"

#include "camera_modes.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>

#include "mabur/toml.h"
#include "mabur/sbi.h"
#include "mabur/sw_wire.h"
#include "mabur/rc_proto.h"
#include "mabur/ht40.h"

namespace mabur {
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
// validated: a cross-key check (e.g. "up_util >= down_util") runs after both
// keys have been read, so it reports whichever key assign_if_present touched
// last, not necessarily the one actually at fault. This is a known, accepted
// limitation, not a bug to "fix": the field NAME in a fail() call is always
// the right one, so the operator is never misdirected about WHICH key is
// bad — only the cited line can be off by a key when two interacting keys
// disagree.
int g_line = 0;

[[noreturn]] void fail(const std::string& field, const std::string& why) {
  std::string where = "config: ";
  if (!g_file.empty() && g_line > 0)
    where += g_file + ":" + std::to_string(g_line) + ": ";
  throw std::runtime_error(where + field + ": " + why);
}

// Rejects any key in `j` (a TOML table) that isn't in `known`. `prefix` is
// the dotted field-path prefix used in the error message (e.g. "fec").
void check_known_keys(const Value& j, const std::vector<std::string>& known,
                       const std::string& prefix) {
  if (!j.is_object()) return;
  for (auto it = j.begin(); it != j.end(); ++it) {
    const std::string& key = it.key();
    if (std::find(known.begin(), known.end(), key) == known.end()) {
      std::string field = prefix.empty() ? key : prefix + "." + key;
      fail(field, "unknown key");
    }
  }
}

template <typename T>
void assign_if_present(const Value& j, const char* key, T& out,
                       const std::string& prefix = "") {
  if (!j.contains(key)) {
    note_default(prefix, key, to_text(out));
    return;
  }
  try {
    g_line = j.at(key).line();
    out = j.at(key).get<T>();
  } catch (const toml::Error& e) {
    std::string field = prefix.empty() ? key : prefix + "." + key;
    fail(field, "wrong type");
  }
}

void parse_radio(const Value& j, RadioCfg& r) {
  check_known_keys(j, {"usb_vid", "usb_pid", "channels", "width",
                        "power_mode", "tx_threads", "tx_threads_hot", "rate_walls_rel",
                        "legacy_wall_rel", "wall_margin_db", "ldpc", "width_step",
                        "home_width", "width_hold_ms", "fast_hop_at_80", "batched_tune",
                        "lean_width", "lean_verify", "switch_rt_prio", "narrow_rescue_ms",
                        "carrier_sense", "spur_warn", "spur_ext", "wide_igi_floor",
                        "igi_floor_auto", "narrow_unlinked"},
                   "radio");
  assign_if_present(j, "usb_vid", r.usb_vid, "radio");
  assign_if_present(j, "usb_pid", r.usb_pid, "radio");
  assign_if_present(j, "width", r.width, "radio");
  if (r.width != 20 && r.width != 40 && r.width != 80)
    fail("radio.width", "must be 20, 40 or 80 (80 = tuned VHT80, any 20 of the block the primary)");
  assign_if_present(j, "home_width", r.home_width, "radio");
  // Absent: on wherever it can run and does something. A d8-d10 file at
  // width = 20 has no width_step key: nothing to step to there.
  if (!j.contains("width_step")) r.width_step = r.width_step && r.home_width < r.width;
  assign_if_present(j, "width_step", r.width_step, "radio");
  assign_if_present(j, "width_hold_ms", r.width_hold_ms, "radio");
  assign_if_present(j, "narrow_unlinked", r.narrow_unlinked, "radio");
  assign_if_present(j, "fast_hop_at_80", r.fast_hop_at_80, "radio");
  assign_if_present(j, "batched_tune", r.batched_tune, "radio");
  assign_if_present(j, "lean_width", r.lean_width, "radio");
  assign_if_present(j, "lean_verify", r.lean_verify, "radio");
  assign_if_present(j, "spur_warn", r.spur_warn, "radio");
  assign_if_present(j, "spur_ext", r.spur_ext, "radio");
  assign_if_present(j, "wide_igi_floor", r.wide_igi_floor, "radio");
  if (r.wide_igi_floor < -1 || r.wide_igi_floor > 127)
    fail("radio.wide_igi_floor", "must be -1 (the image's default), 0 (off) or 1..127");
  assign_if_present(j, "igi_floor_auto", r.igi_floor_auto, "radio");
  assign_if_present(j, "switch_rt_prio", r.switch_rt_prio, "radio");
  if (r.switch_rt_prio < 0 || r.switch_rt_prio > 89)
    fail("radio.switch_rt_prio", "must be 0 (off) to 89 (SCHED_FIFO priority; the encoder runs at 50)");
  assign_if_present(j, "carrier_sense", r.carrier_sense, "radio");
  if (r.carrier_sense != "on" && r.carrier_sense != "off" &&
      r.carrier_sense != "no_edcca" && r.carrier_sense != "no_primary")
    fail("radio.carrier_sense", "must be \"on\", \"off\", \"no_edcca\" or \"no_primary\"");
  assign_if_present(j, "narrow_rescue_ms", r.narrow_rescue_ms, "radio");
  if (r.narrow_rescue_ms < 0 || r.narrow_rescue_ms > 10000)
    fail("radio.narrow_rescue_ms", "must be in [0,10000]");
  if (r.home_width != 20 && r.home_width != 40)
    fail("radio.home_width", "must be 20 or 40");
  if (r.width_step && r.home_width > r.width)
    fail("radio.home_width", "must not be wider than radio.width");
  if (r.width_hold_ms < 0 || r.width_hold_ms > 60000)
    fail("radio.width_hold_ms", "must be in [0,60000]");
  if (j.contains("channels")) {
    const Value& a = j["channels"];
    if (!a.is_array()) fail("radio.channels", "not an array");
    r.channels.clear();
    for (const Value& v : a) {
      if (!v.is_number_integer()) fail("radio.channels", "not an integer");
      const long ch = v.get<int64_t>();
      if (ch < 1 || ch > mabur::kMaxChannel)
        fail("radio.channels", "must be in [1," + std::to_string(mabur::kMaxChannel) + "]");
      r.channels.push_back(static_cast<uint8_t>(ch));
    }
  } else {
    note_default("radio", "channels", "[40, 64, 112, 144]");
  }
  if (auto e = mabur::channel_set_issue(r.channels, r.width, "radio.channels"))
    fail(e->field, e->why);
  assign_if_present(j, "ldpc", r.ldpc, "radio");
  assign_if_present(j, "power_mode", r.power_mode, "radio");
  assign_if_present(j, "tx_threads", r.tx_threads, "radio");
  assign_if_present(j, "tx_threads_hot", r.tx_threads_hot, "radio");

  bool rate_walls_rel_present = j.contains("rate_walls_rel");
  if (rate_walls_rel_present) {
    auto& arr = j.at("rate_walls_rel");
    g_line = arr.line();
    if (!arr.is_array() || arr.size() != 8)
      fail("radio.rate_walls_rel", "must be an array of 8 ints");
    try {
      for (size_t i = 0; i < 8; ++i)
        r.rate_walls_rel[i] = arr.at(i).get<int>();
    } catch (const toml::Error&) {
      fail("radio.rate_walls_rel", "wrong type");
    }
  }
  if (!rate_walls_rel_present) note_default("radio", "rate_walls_rel", "(unit defaults)");
  assign_if_present(j, "legacy_wall_rel", r.legacy_wall_rel, "radio");
  assign_if_present(j, "wall_margin_db", r.wall_margin_db, "radio");

  if (r.tx_threads < 1 || r.tx_threads > 8)
    fail("radio.tx_threads", "must be in [1,8]");
  if (r.tx_threads_hot < 0 || r.tx_threads_hot > r.tx_threads)
    fail("radio.tx_threads_hot", "must be in [0, radio.tx_threads]");
  if (r.power_mode != "offset" && r.power_mode != "none")
    fail("radio.power_mode", "must be \"offset\" or \"none\"");

  if (r.power_mode == "offset" && !rate_walls_rel_present)
    fail("radio.rate_walls_rel", "required when power_mode = \"offset\"");

  // Relative walls live in the 7-bit two's complement diff field [-64,63].
  // Outside it the value would wrap on air.
  for (size_t i = 0; i < r.rate_walls_rel.size(); ++i) {
    const int v = r.rate_walls_rel[i];
    if (v < rc::kRelMin || v > rc::kRelMax)
      fail("radio.rate_walls_rel",
           "[" + std::to_string(i) + "] = " + std::to_string(v) +
               " is outside the 7-bit hardware field range [-64,63]");
  }
  if (r.legacy_wall_rel < rc::kRelMin || r.legacy_wall_rel > rc::kRelMax)
    fail("radio.legacy_wall_rel", "must be in [-64,63]");
  if (r.wall_margin_db < 0.0 || r.wall_margin_db > 6.0)
    fail("radio.wall_margin_db", "must be in [0,6]");

  if (r.power_mode == "offset") {
    const int m = static_cast<int>(std::lround(r.wall_margin_db * 4.0));
    for (size_t i = 0; i < r.rate_walls_rel.size(); ++i) {
      if (r.rate_walls_rel[i] - m < rc::kRelMin)
        fail("radio.rate_walls_rel",
             "[" + std::to_string(i) + "] - wall_margin_db*4 = " +
                 std::to_string(r.rate_walls_rel[i] - m) +
                 " is below the hardware field floor -64");
    }
    if (r.legacy_wall_rel - m < rc::kRelMin)
      fail("radio.legacy_wall_rel", "minus wall_margin_db*4 is below -64");
  }
}

void parse_fec(const Value& j, FecCfg& f) {
  check_known_keys(j, {"symbol_size", "window", "blocks_per_body", "base_overhead", "flush_ms", "feed_batch", "worker_core", "worker_spin"}, "fec");
  if (j.contains("symbol_size")) {
    auto& s = j.at("symbol_size");
    g_line = s.line();
    if (s.is_array()) {
      if (s.size() != 2) fail("fec.symbol_size", "array must have 2 ints");
      try {
        for (size_t i = 0; i < 2; ++i) f.symbol_size[i] = s.at(i).get<int>();
      } catch (const toml::Error&) {
        fail("fec.symbol_size", "wrong type");
      }
    } else {
      int v = 0;
      try { v = s.get<int>(); } catch (const toml::Error&) {
        fail("fec.symbol_size", "wrong type");
      }
      f.symbol_size.fill(v);
    }
  } else {
    note_default("fec", "symbol_size", to_text(f.symbol_size[0]));
  }
  assign_if_present(j, "window", f.window, "fec");
  if (j.contains("blocks_per_body")) {
    auto& arr = j.at("blocks_per_body");
    g_line = arr.line();
    if (!arr.is_array() || arr.size() != 2) fail("fec.blocks_per_body", "must be an array of 2 ints");
    try {
      for (size_t i = 0; i < 2; ++i) f.blocks_per_body[i] = arr.at(i).get<int>();
    } catch (const toml::Error& e) {
      fail("fec.blocks_per_body", "wrong type");
    }
  } else {
    note_default("fec", "blocks_per_body", to_text(f.blocks_per_body[0]));
  }
  assign_if_present(j, "base_overhead", f.base_overhead, "fec");
  assign_if_present(j, "flush_ms", f.flush_ms, "fec");
  assign_if_present(j, "feed_batch", f.feed_batch, "fec");
  if (f.feed_batch < 0 || f.feed_batch > 8)
    fail("fec.feed_batch", "must be in [0,8] (0 = streaming push)");
  assign_if_present(j, "worker_core", f.worker_core, "fec");
  if (f.worker_core != "rest" && f.worker_core != "hot")
    fail("fec.worker_core", "must be \"rest\" or \"hot\"");
  assign_if_present(j, "worker_spin", f.worker_spin, "fec");
  if (f.worker_spin < 0 || f.worker_spin > 1000000)
    fail("fec.worker_spin", "must be in [0,1000000]");

  for (int s : f.symbol_size)
    if (s < 32 || s > 1500) fail("fec.symbol_size", "must be in [32,1500]");
  if (f.window < 2 || f.window > 255) fail("fec.window", "must be in [2,255]");
  for (int b : f.blocks_per_body)
    if (b < 1 || b > 255) fail("fec.blocks_per_body", "must be in [1,255]");
  for (size_t i = 0; i < 2; ++i) {
    const int body = f.blocks_per_body[i] *
                     (static_cast<int>(sw::kSwHeaderLen) + f.symbol_size[i]);
    if (body > kMaxBodyBytes)
      fail("fec", "layer body bytes exceed kMaxBodyBytes (" +
                      std::to_string(kMaxBodyBytes) + ")");
  }
  if (f.base_overhead < 0.1 || f.base_overhead > 2.0) fail("fec.base_overhead", "must be in [0.1,2.0]");
}

void parse_encoder(const Value& j, EncoderCfg& e) {
  check_known_keys(j,
                    {"bitrate_min_kbps", "bitrate_max_kbps", "airtime_budget",
                     "roi_threshold_kbps", "roi_qp_low", "roi_qp_normal", "rung"},
                    "encoder");
  assign_if_present(j, "bitrate_min_kbps", e.bitrate_min_kbps, "encoder");
  assign_if_present(j, "bitrate_max_kbps", e.bitrate_max_kbps, "encoder");
  assign_if_present(j, "airtime_budget", e.airtime_budget, "encoder");
  assign_if_present(j, "roi_threshold_kbps", e.roi_threshold_kbps, "encoder");
  assign_if_present(j, "roi_qp_low", e.roi_qp_low, "encoder");
  assign_if_present(j, "roi_qp_normal", e.roi_qp_normal, "encoder");

  if (e.bitrate_min_kbps < 100) fail("encoder.bitrate_min_kbps", "must be >= 100");
  if (e.bitrate_min_kbps >= e.bitrate_max_kbps)
    fail("encoder.bitrate_min_kbps", "must be < encoder.bitrate_max_kbps");
  if (e.airtime_budget <= 0.0 || e.airtime_budget > 1.0)
    fail("encoder.airtime_budget", "must be in (0,1]");
  if (e.roi_threshold_kbps < 0) fail("encoder.roi_threshold_kbps", "must be >= 0");

  // [[encoder.rung]] (2026-10-11): per-rung budget/ceiling, keyed by the
  // commanded rung's (mcs, bw). Read after the globals so the ceiling can be
  // checked against the floor it must stay above.
  e.rungs.clear();
  if (j.contains("rung")) {
    const Value& arr = j.at("rung");
    g_line = arr.line();
    if (!arr.is_array()) fail("encoder.rung", "must be [[encoder.rung]] tables");
    size_t i = 0;
    for (const Value& rj : arr) {
      const std::string where = "encoder.rung[" + std::to_string(i++) + "]";
      g_line = rj.line();
      if (!rj.is_object()) fail(where, "must be a table");
      check_known_keys(rj, {"mcs", "bw", "airtime_budget", "max_kbps", "fps"}, where);
      if (!rj.contains("mcs") || !rj.contains("bw")) fail(where, "needs both mcs and bw");
      EncoderRungCfg r;
      assign_if_present(rj, "mcs", r.mcs, where);
      assign_if_present(rj, "bw", r.bw, where);
      // Leaving either out is the point (it inherits the [encoder] value),
      // so an absent one is not reported as defaulted.
      if (rj.contains("airtime_budget"))
        assign_if_present(rj, "airtime_budget", r.airtime_budget, where);
      if (rj.contains("max_kbps")) assign_if_present(rj, "max_kbps", r.max_kbps, where);
      if (rj.contains("fps")) assign_if_present(rj, "fps", r.fps, where);
      if (r.fps != 0 && (r.fps < 5 || r.fps > 120)) fail(where + ".fps", "must be 0 or in [5,120]");
      if (r.mcs < 0 || r.mcs > 7) fail(where + ".mcs", "must be in [0,7]");
      if (r.bw != 10 && r.bw != 20 && r.bw != 40 && r.bw != 80)
        fail(where + ".bw", "must be 10, 20, 40 or 80");
      if (rj.contains("airtime_budget") && (r.airtime_budget <= 0.0 || r.airtime_budget > 1.0))
        fail(where + ".airtime_budget", "must be in (0,1]");
      if (rj.contains("max_kbps") &&
          (r.max_kbps <= e.bitrate_min_kbps || r.max_kbps > VENC_BITRATE_MAX_KBPS))
        fail(where + ".max_kbps",
             "must be above encoder.bitrate_min_kbps and at most " +
                 std::to_string(VENC_BITRATE_MAX_KBPS));
      if (!rj.contains("airtime_budget") && !rj.contains("max_kbps") && !rj.contains("fps"))
        fail(where, "sets none of airtime_budget, max_kbps, fps");
      if (e.rung_for(r.mcs, r.bw))
        fail(where, "duplicate entry for mcs " + std::to_string(r.mcs) + " / " +
                        std::to_string(r.bw) + " MHz");
      e.rungs.push_back(r);
    }
  }
}

// venc: boot-time encoder pipeline config -> VencCfg. The venc core is a pure
// mechanism with zero policy, so there is intentionally NO "bitrate" key here
// — it's simply absent from the known-key set below, so one lands on the
// ordinary unknown-key path like any other stale key (global constraint: no
// venc.bitrate ever).
// "WIDTHxHEIGHT" at j["size"], e.g. "1920x1080"; fails naming <section>.size.
void parse_wxh(const Value& j, const char* section, int& w, int& h) {
  std::string s;
  assign_if_present(j, "size", s, section);
  auto x = s.find('x');
  w = 0;
  h = 0;
  bool ok = x != std::string::npos && x > 0 && x + 1 < s.size();
  if (ok) {
    try {
      size_t wend = 0, hend = 0;
      w = std::stoi(s.substr(0, x), &wend);
      h = std::stoi(s.substr(x + 1), &hend);
      ok = wend == x && hend == s.size() - x - 1;
    } catch (const std::exception&) {
      ok = false;
    }
  }
  if (!ok || w <= 0 || h <= 0)
    fail(std::string(section) + ".size", "malformed, expected WIDTHxHEIGHT (e.g. \"1920x1080\")");
}

void parse_venc(const Value& j, VencSectionCfg& v) {
  check_known_keys(j,
                    {"sensor_bin", "size", "fps", "gop_s", "qp_delta",
                     "max_ipprop", "min_iqp", "superframe_p_pct",
                     "intra_refresh_frames", "intra_refresh_qp",
                     "ref_base", "ref_enhance", "ref_pred", "slices",
                     "roi", "ae_fps", "awb_fps", "snapshot_quality",
                     "debug_port", "sensor_crop"},
                    "venc");

  // Real compiled defaults, for accurate reporting only. Every branch below
  // reads into a local temp (or validates in place) before the struct field
  // is ever touched, so assign_if_present's own absent-branch never fires
  // for a key here -- report the actual compiled default explicitly instead
  // of letting a temp's zero-init sentinel masquerade as one (a bare
  // "venc.fps=0" would be a lie: the real default is 60).
  const VencSectionCfg kDef{};

  if (j.contains("sensor_bin")) {
    std::string s;
    assign_if_present(j, "sensor_bin", s, "venc");
    if (s.size() >= sizeof(v.core.sensor_bin))
      fail("venc.sensor_bin", "too long");
    std::snprintf(v.core.sensor_bin, sizeof(v.core.sensor_bin), "%s", s.c_str());
  } else {
    note_default("venc", "sensor_bin", "(required, no default)");
  }

  if (j.contains("size")) {
    int w = 0, h = 0;
    parse_wxh(j, "venc", w, h);
    v.core.width = static_cast<uint16_t>(w);
    v.core.height = static_cast<uint16_t>(h);
  } else {
    note_default("venc", "size",
                  to_text(kDef.core.width) + "x" + to_text(kDef.core.height));
  }

  if (j.contains("fps")) {
    int fps = 0;
    assign_if_present(j, "fps", fps, "venc");
    if (fps < 1 || fps > 120) fail("venc.fps", "must be in [1,120]");
    v.core.fps = static_cast<uint16_t>(fps);
  } else {
    note_default("venc", "fps", to_text(kDef.core.fps));
  }

  assign_if_present(j, "sensor_crop", v.core.sensor_crop, "venc");
  if (v.core.sensor_crop && v.core.fps > 60)
    fail("venc.sensor_crop", "the unbinned crop runs up to 60 fps: set venc.fps <= 60");

  if (j.contains("gop_s")) {
    assign_if_present(j, "gop_s", v.core.gop_s, "venc");
    if (v.core.gop_s != 0.0 && (v.core.gop_s < 0.5 || v.core.gop_s > 10.0))
      fail("venc.gop_s", "must be 0 (no periodic refresh) or in [0.5,10]");
  } else {
    note_default("venc", "gop_s", to_text(kDef.core.gop_s));
  }

  if (j.contains("qp_delta")) {
    int qp = 0;
    assign_if_present(j, "qp_delta", qp, "venc");
    if (qp < -12 || qp > 12) fail("venc.qp_delta", "must be in [-12,12]");
    v.core.qp_delta = static_cast<int8_t>(qp);
  } else {
    note_default("venc", "qp_delta", to_text(static_cast<int>(kDef.core.qp_delta)));
  }

  if (j.contains("max_ipprop")) {
    int prop = 0;
    assign_if_present(j, "max_ipprop", prop, "venc");
    if (prop < 0 || prop > 100) fail("venc.max_ipprop", "must be in [0,100]");
    v.core.max_ipprop = static_cast<uint8_t>(prop);
  } else {
    note_default("venc", "max_ipprop", to_text(static_cast<int>(kDef.core.max_ipprop)));
  }

  if (j.contains("min_iqp")) {
    int q = 0;
    assign_if_present(j, "min_iqp", q, "venc");
    if (q < 0 || q > 51) fail("venc.min_iqp", "must be in [0,51]");
    v.core.min_iqp = static_cast<uint8_t>(q);
  } else {
    note_default("venc", "min_iqp", to_text(static_cast<int>(kDef.core.min_iqp)));
  }

  if (j.contains("superframe_p_pct")) {
    int p = 0;
    assign_if_present(j, "superframe_p_pct", p, "venc");
    if (p != 0 && (p < 100 || p > 1000))
      fail("venc.superframe_p_pct", "must be 0 (off) or in [100,1000]");
    v.core.superframe_p_pct = static_cast<uint16_t>(p);
  } else {
    note_default("venc", "superframe_p_pct", to_text(kDef.core.superframe_p_pct));
  }

  // Error-resilience structure: five components, set individually (there is no
  // preset key). Each lands on an MI struct field verbatim, so the checks below
  // are the hardware's own limits, not policy -- except the sweep, a length in
  // frames whose rows per P-frame the pipeline derives from the encoded height
  // (venc_cfg_intra_rows), so it needs no venc.size-dependent bound. 255: the
  // 8-bit GDR cycle counter.
  if (j.contains("intra_refresh_frames")) {
    int frames = 0;
    assign_if_present(j, "intra_refresh_frames", frames, "venc");
    if (frames < 0 || frames > 255)
      fail("venc.intra_refresh_frames", "must be 0 (off) or in [1,255]");
    v.core.intra_refresh_frames = static_cast<uint16_t>(frames);
  } else {
    note_default("venc", "intra_refresh_frames", to_text(kDef.core.intra_refresh_frames));
  }

  if (j.contains("intra_refresh_qp")) {
    int qp = 0;
    assign_if_present(j, "intra_refresh_qp", qp, "venc");
    if (qp < 1 || qp > 51) fail("venc.intra_refresh_qp", "must be in [1,51]");
    v.core.intra_refresh_qp = static_cast<uint8_t>(qp);
  } else {
    note_default("venc", "intra_refresh_qp", to_text(static_cast<int>(kDef.core.intra_refresh_qp)));
  }

  if (j.contains("ref_base")) {
    int base = 0;
    assign_if_present(j, "ref_base", base, "venc");
    if (base < 0 || base > 255)
      fail("venc.ref_base", "must be 0 (SVC-T off) or in [1,255]");
    v.core.ref_base = static_cast<uint8_t>(base);
  } else {
    note_default("venc", "ref_base", to_text(static_cast<int>(kDef.core.ref_base)));
  }

  if (j.contains("ref_enhance")) {
    int enh = 0;
    assign_if_present(j, "ref_enhance", enh, "venc");
    if (enh < 0 || enh > 255) fail("venc.ref_enhance", "must be in [0,255]");
    v.core.ref_enhance = static_cast<uint8_t>(enh);
  } else {
    note_default("venc", "ref_enhance", to_text(static_cast<int>(kDef.core.ref_enhance)));
  }

  assign_if_present(j, "ref_pred", v.core.ref_pred, "venc");

  // u32Enhance is a period (one non-referenced frame per enhance+1), so 0
  // has no meaning while SVC-T is on. The apply site used to paper over it
  // with `enhance ? enhance : 1`, silently running a structure the config
  // did not ask for. Checked after both keys are read so either order works.
  if (v.core.ref_base != 0 && v.core.ref_enhance == 0)
    fail("venc.ref_enhance", "must be >= 1 when venc.ref_base is nonzero");

  // H.265 row slices. Checked against the configured size, parsed above: the
  // encoder cuts whole 64-px CTU rows, so only some counts exist, and asking
  // for one that doesn't must fail boot rather than fly a different split.
  if (j.contains("slices")) {
    int n = 0;
    assign_if_present(j, "slices", n, "venc");
    const int rows = venc_cfg_ctb64_rows(static_cast<uint16_t>(v.core.height));
    const bool ok = n == 1 || (n >= 2 && n <= rows &&
                               venc_cfg_slice_rows(static_cast<uint16_t>(v.core.height),
                                                   static_cast<uint8_t>(n)) != 0);
    if (!ok) {
      std::string legal = "1";
      for (int c = 2; c <= rows; ++c)
        if (venc_cfg_slice_rows(static_cast<uint16_t>(v.core.height), static_cast<uint8_t>(c)))
          legal += ", " + std::to_string(c);
      fail("venc.slices", "must be one of " + legal + " at " +
                              std::to_string(v.core.height) +
                              " lines (the encoder cuts whole 64-px CTU rows)");
    }
    v.core.slices = static_cast<uint8_t>(n);
  } else {
    note_default("venc", "slices", to_text(static_cast<int>(kDef.core.slices)));
  }

  if (j.contains("roi")) {
    const Value& r = j.at("roi");
    check_known_keys(r, {"enabled", "steps", "center"}, "venc.roi");
    assign_if_present(r, "enabled", v.core.roi_enabled, "venc.roi");
    if (r.contains("steps")) {
      int steps = 0;
      assign_if_present(r, "steps", steps, "venc.roi");
      if (steps < 1 || steps > 4) fail("venc.roi.steps", "must be in [1,4]");
      v.core.roi_steps = static_cast<uint8_t>(steps);
    } else {
      note_default("venc.roi", "steps", to_text(static_cast<int>(kDef.core.roi_steps)));
    }
    if (r.contains("center")) {
      assign_if_present(r, "center", v.core.roi_center, "venc.roi");
      if (v.core.roi_center < 0.0 || v.core.roi_center > 1.0)
        fail("venc.roi.center", "must be in [0,1]");
    } else {
      note_default("venc.roi", "center", to_text(kDef.core.roi_center));
    }
  } else {
    // Whole sub-table absent: one line, same style as a missing top-level
    // section, rather than three separate per-key lines the operator would
    // have to mentally group back together.
    note_default("venc", "roi", "(section absent)");
  }

  // Range-checked BEFORE the uint16 cast: unchecked, ae_fps -1 wrapped to
  // 65535 and 0 sailed through as "run the ISP loop at no rate at all",
  // both of which reach the MI ISP as a legal-looking value and misbehave
  // on hardware rather than failing boot.
  if (j.contains("ae_fps")) {
    int v_ae = 0;
    assign_if_present(j, "ae_fps", v_ae, "venc");
    if (v_ae < 1 || v_ae > 60) fail("venc.ae_fps", "must be in [1,60]");
    v.core.ae_fps = static_cast<uint16_t>(v_ae);
  } else {
    note_default("venc", "ae_fps", to_text(kDef.core.ae_fps));
  }
  if (j.contains("awb_fps")) {
    int v_awb = 0;
    assign_if_present(j, "awb_fps", v_awb, "venc");
    if (v_awb < 1 || v_awb > 60) fail("venc.awb_fps", "must be in [1,60]");
    v.core.awb_fps = static_cast<uint16_t>(v_awb);
  } else {
    note_default("venc", "awb_fps", to_text(kDef.core.awb_fps));
  }

  if (j.contains("snapshot_quality")) {
    int q = 0;
    assign_if_present(j, "snapshot_quality", q, "venc");
    if (q < 1 || q > 100) fail("venc.snapshot_quality", "must be in [1,100]");
    v.core.snapshot_quality = static_cast<uint8_t>(q);
  } else {
    note_default("venc", "snapshot_quality", to_text(static_cast<int>(kDef.core.snapshot_quality)));
  }

  if (j.contains("debug_port")) {
    assign_if_present(j, "debug_port", v.debug_port, "venc");
    if (v.debug_port < 1024 || v.debug_port > 65535)
      fail("venc.debug_port", "must be in [1024,65535]");
  } else {
    note_default("venc", "debug_port", to_text(kDef.debug_port));
  }

  // sensor_bin is the ONE venc key with no default (venc_cfg_defaults()
  // seeds every other field, see venc_cfg.c): it names a device-specific
  // ISP calibration blob, and guessing one gets you a booted encoder
  // producing garbage colour rather than an honest boot failure. Checked
  // LAST so a config that is wrong in several ways still reports the more
  // specific key first.
  if (v.core.sensor_bin[0] == '\0') fail("venc.sensor_bin", "is required");
}

void parse_link(const Value& j, LinkCfg& l) {
  check_known_keys(j, {"failsafe_ms", "rendezvous_ms", "tick_ms",
                       "rc_drain_ms", "move_confirm_ms", "key_file", "shed_max_level",
                       "shed_quick_ms"}, "link");
  assign_if_present(j, "failsafe_ms", l.failsafe_ms, "link");
  assign_if_present(j, "rendezvous_ms", l.rendezvous_ms, "link");
  assign_if_present(j, "move_confirm_ms", l.move_confirm_ms, "link");
  assign_if_present(j, "tick_ms", l.tick_ms, "link");
  assign_if_present(j, "rc_drain_ms", l.rc_drain_ms, "link");
  assign_if_present(j, "key_file", l.key_file, "link");
  assign_if_present(j, "shed_max_level", l.shed_max_level, "link");
  if (l.shed_max_level < 1 || l.shed_max_level > 3)
    fail("link.shed_max_level", "must be in [1,3]");
  assign_if_present(j, "shed_quick_ms", l.shed_quick_ms, "link");
  if (l.shed_quick_ms != 0 && (l.shed_quick_ms < 100 || l.shed_quick_ms > 2000))
    fail("link.shed_quick_ms", "must be 0 (off) or in [100,2000]");

  if (l.move_confirm_ms < 200 || l.move_confirm_ms > 30000)
    fail("link.move_confirm_ms", "must be in [200,30000]");
  // tick_ms is the agent loop's housekeeping deadline (TickGate). Unbounded
  // it was merely a hot spin at 0; behind the gate a non-positive value casts
  // to a ~1.8e19 ms period and the gate fires once at startup and never
  // again — no failsafe transition, no rendezvous fallback, no congestion
  // guard, no watchdog, no telemetry, and nothing logged to say so. Same
  // [1,1000] idiom as rc_drain_ms below.
  if (l.tick_ms < 1 || l.tick_ms > 1000)
    fail("link.tick_ms", "must be in [1,1000]");
  if (l.rc_drain_ms < 1 || l.rc_drain_ms > 1000)
    fail("link.rc_drain_ms", "must be in [1,1000]");
  // The drain period is the loop's WAKE interval and tick_ms the deadline
  // behind it, so a drain slower than the tick silently retimes every per-tick
  // job to rc_drain_ms (TickGate then fires on every wake). Equality is the
  // legacy single-cadence loop and stays legal.
  if (l.rc_drain_ms > l.tick_ms)
    fail("link.rc_drain_ms", "must be <= link.tick_ms");

  try {
    const auto kl = mabur::load_key_file(l.key_file);
    l.key = kl.key;
    l.key_is_default = kl.is_default;
    l.key_source = kl.source;
  } catch (const std::runtime_error& e) {
    fail("link.key_file", e.what());
  }
}

void parse_msp(const Value& j, MspCfg& m) {
  check_known_keys(j, {"enable", "serial", "baud", "update_rate_hz",
                        "symbol_size", "window", "overhead"}, "msp");
  assign_if_present(j, "enable", m.enable, "msp");
  assign_if_present(j, "serial", m.serial, "msp");
  assign_if_present(j, "baud", m.baud, "msp");
  assign_if_present(j, "update_rate_hz", m.update_rate_hz, "msp");
  assign_if_present(j, "symbol_size", m.symbol_size, "msp");
  assign_if_present(j, "window", m.window, "msp");
  assign_if_present(j, "overhead", m.overhead, "msp");

  if (m.update_rate_hz <= 0) fail("msp.update_rate_hz", "must be > 0");
  if (m.symbol_size < 16 || m.symbol_size > 2048)
    fail("msp.symbol_size", "must be in [16,2048]");
  if (m.window < 2 || m.window > 255) fail("msp.window", "must be in [2,255]");
  if (m.overhead < 0.0 || m.overhead > 4.0) fail("msp.overhead", "must be in [0,4]");
  if (m.baud <= 0) fail("msp.baud", "must be > 0");
}

void parse_low_power(const Value& j, LowPowerCfg& lp) {
  check_known_keys(j, {"enable", "bitrate_kbps", "fps", "stale_ms"}, "low_power");
  assign_if_present(j, "enable", lp.enable, "low_power");
  assign_if_present(j, "bitrate_kbps", lp.bitrate_kbps, "low_power");
  assign_if_present(j, "fps", lp.fps, "low_power");
  assign_if_present(j, "stale_ms", lp.stale_ms, "low_power");
  if (lp.stale_ms < 100 || lp.stale_ms > 60000)
    fail("low_power.stale_ms", "must be in [100,60000]");
}

void parse_record(const Value& j, RecordCfg& r) {
  check_known_keys(j, {"enable", "dir", "bitrate_kbps", "fps", "min_free_mb", "size", "core",
                       "low_priority"}, "record");
  if (j.contains("size"))
    parse_wxh(j, "record", r.width, r.height);
  else
    note_default("record", "size", "(venc.size)");
  assign_if_present(j, "enable", r.enable, "record");
  assign_if_present(j, "dir", r.dir, "record");
  assign_if_present(j, "bitrate_kbps", r.bitrate_kbps, "record");
  assign_if_present(j, "fps", r.fps, "record");
  assign_if_present(j, "min_free_mb", r.min_free_mb, "record");
  assign_if_present(j, "core", r.core, "record");
  assign_if_present(j, "low_priority", r.low_priority, "record");
  if (r.core != "rest" && r.core != "hot") fail("record.core", "must be \"rest\" or \"hot\"");
  if (r.bitrate_kbps < 2000 || r.bitrate_kbps > 80000)
    fail("record.bitrate_kbps", "must be in [2000,80000]");
  if (r.dir.empty() || r.dir[0] != '/') fail("record.dir", "must be an absolute path");
  // The recorder matches record.dir against /proc/mounts' mount point,
  // which never ends in '/': "/mnt/sd/" would read NotMounted forever.
  while (r.dir.size() > 1 && r.dir.back() == '/') r.dir.pop_back();
  if (r.min_free_mb < 0 || r.min_free_mb > 1000000)
    fail("record.min_free_mb", "must be in [0,1000000]");
}

// [genlock] is retired (2026-10-18): the GS phase lock steers the sensor
// through the RCF, on the boot trim, with no drone switch. An old file that
// still carries the section loads, with one line saying it does nothing.
void note_genlock_retired() {
  std::fprintf(stderr,
               "config: [genlock] is retired -- the ground station's phase lock steers the "
               "camera now; the section is ignored and can be deleted\n");
}

void parse_slot(const Value& j, SlotDroneCfg& c) {
  check_known_keys(j, {"enable", "interval_tu", "setup_us", "hold_us", "margin_us", "report_s"}, "slot");
  assign_if_present(j, "enable", c.enable, "slot");
  assign_if_present(j, "interval_tu", c.interval_tu, "slot");
  assign_if_present(j, "setup_us", c.setup_us, "slot");
  assign_if_present(j, "hold_us", c.hold_us, "slot");
  assign_if_present(j, "margin_us", c.margin_us, "slot");
  assign_if_present(j, "report_s", c.report_s, "slot");
  if (c.interval_tu < 10 || c.interval_tu > 1000) fail("slot.interval_tu", "must be 10..1000");
  if (c.setup_us < 0 || c.setup_us > 480) fail("slot.setup_us", "must be 0..480");
  if (c.hold_us < 0 || c.hold_us > 131000) fail("slot.hold_us", "must be 0..131000");
  if (c.margin_us < 0 || c.margin_us > 20000) fail("slot.margin_us", "must be 0..20000");
  if (c.report_s < 0) fail("slot.report_s", "must be >= 0");
}

void parse_nack(const Value& j, NackDroneCfg& n) {
  check_known_keys(j, {"ring_ms", "air_pct", "burst_ms", "queue", "enh"}, "nack");
  assign_if_present(j, "enh", n.enh, "nack");
  assign_if_present(j, "ring_ms", n.ring_ms, "nack");
  assign_if_present(j, "air_pct", n.air_pct, "nack");
  assign_if_present(j, "burst_ms", n.burst_ms, "nack");
  assign_if_present(j, "queue", n.queue, "nack");
  if (n.queue != "vo" && n.queue != "video") fail("nack.queue", "must be \"vo\" or \"video\"");
  if (n.ring_ms < 50 || n.ring_ms > 1000) fail("nack.ring_ms", "must be in [50,1000]");
  if (n.air_pct < 0 || n.air_pct > 50) fail("nack.air_pct", "must be in [0,50]");
  if (n.burst_ms < 1 || n.burst_ms > 200) fail("nack.burst_ms", "must be in [1,200]");
}

void parse_ampdu(const Value& j, AmpduCfg& a) {
  check_known_keys(j, {"max_num", "max_time", "min_mcs_20", "min_mcs_40", "min_mcs_80"}, "ampdu");
  assign_if_present(j, "max_num", a.max_num, "ampdu");
  assign_if_present(j, "max_time", a.max_time, "ampdu");
  assign_if_present(j, "min_mcs_20", a.min_mcs_20, "ampdu");
  assign_if_present(j, "min_mcs_40", a.min_mcs_40, "ampdu");
  assign_if_present(j, "min_mcs_80", a.min_mcs_80, "ampdu");
  if (a.min_mcs_20 < 0 || a.min_mcs_20 > 7)
    fail("ampdu.min_mcs_20", "must be an HT MCS in [0,7] (0 = aggregate at every 20 MHz rung)");
  if (a.min_mcs_40 < 0 || a.min_mcs_40 > 7)
    fail("ampdu.min_mcs_40", "must be an HT MCS in [0,7] (0 = aggregate at every 40 MHz rung)");
  if (a.min_mcs_80 < 0 || a.min_mcs_80 > 7)
    fail("ampdu.min_mcs_80", "must be a VHT MCS in [0,7] (0 = aggregate at every 80 MHz rung)");
  if (a.max_num < 0 || a.max_num > 31)
    fail("ampdu.max_num", "must be in [0,31] (5-bit MAX_AGG_NUM; 0 = off)");
  if (a.max_time < 0 || a.max_time > 255)
    fail("ampdu.max_time", "must be in [0,255] (raw 0x455 register value)");
  if (a.max_time >= 1 && a.max_time <= 8)
    fail("ampdu.max_time",
         "1..8 is the 0x455 register cliff (silently disables aggregation); "
         "use 0 for the chip default or >= 9");
}

void parse_air_clock(const Value& j, AirClockCfg& a) {
  check_known_keys(j, {"shed_ms", "efficiency_20", "efficiency_40", "efficiency_80", "body_us"},
                   "air_clock");
  assign_if_present(j, "shed_ms", a.shed_ms, "air_clock");
  auto parse_eff = [&](const char* key, std::array<double, 8>& out) {
    if (!j.contains(key)) return;
    const std::string field = std::string("air_clock.") + key;
    auto& arr = j.at(key);
    g_line = arr.line();
    if (!arr.is_array() || arr.size() != 8)
      fail(field, "must be an array of 8 fractions (HT mcs0..7)");
    try {
      for (size_t i = 0; i < 8; ++i) out[i] = arr.at(i).get<double>();
    } catch (const toml::Error&) {
      fail(field, "wrong type");
    }
    for (double e : out)
      if (e <= 0.0 || e > 1.0) fail(field, "every entry must be in (0,1]");
  };
  parse_eff("efficiency_20", a.efficiency_20);
  parse_eff("efficiency_40", a.efficiency_40);
  parse_eff("efficiency_80", a.efficiency_80);
  assign_if_present(j, "body_us", a.body_us, "air_clock");
  if (a.shed_ms < 0 || a.shed_ms > 60000)
    fail("air_clock.shed_ms", "must be in [0,60000] (0 = observe only)");
  if (a.body_us < 0) fail("air_clock.body_us", "must be >= 0");
}

}  // namespace

std::array<UepLayerCfg, 2> Config::uep_layers() const {
  std::array<UepLayerCfg, 2> layers;
  for (int sid = 0; sid < 2; ++sid) {
    layers[static_cast<size_t>(sid)].fec = SwConfig{
        fec.symbol_size[static_cast<size_t>(sid)], fec.window, fec.base_overhead};
    layers[static_cast<size_t>(sid)].blocks_per_body =
        fec.blocks_per_body[static_cast<size_t>(sid)];
  }
  return layers;
}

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

  static const char* kSections[] = {"radio", "fec", "encoder", "venc",
                                    "link", "msp", "ampdu", "air_clock", "low_power", "record",
                                    "nack"};
  check_known_keys(j, {"radio", "fec", "encoder", "venc", "link", "msp", "ampdu", "air_clock", "low_power", "record", "genlock", "nack", "slot"}, "");

  // A whole missing section means none of its keys are visited below, so
  // report the section itself. Dropping a [table] while hand-transcribing is
  // exactly the mistake this line exists to catch.
  for (const char* sec : kSections)
    if (!j.contains(sec)) note_default("", sec, "(section absent)");

  Config cfg;
  if (j.contains("radio")) parse_radio(j.at("radio"), cfg.radio);
  if (j.contains("fec")) parse_fec(j.at("fec"), cfg.fec);
  if (j.contains("encoder")) parse_encoder(j.at("encoder"), cfg.encoder);
  if (j.contains("venc")) parse_venc(j.at("venc"), cfg.venc);
  // A config with no [link] table at all must still resolve the pairing
  // key (to the compiled-in default), so this section is parsed
  // unconditionally rather than gated on j.contains("link") like the rest.
  parse_link(j.contains("link") ? j.at("link") : Value(), cfg.link);
  if (j.contains("msp")) parse_msp(j.at("msp"), cfg.msp);
  if (j.contains("ampdu")) parse_ampdu(j.at("ampdu"), cfg.ampdu);
  if (j.contains("air_clock")) parse_air_clock(j.at("air_clock"), cfg.air_clock);
  if (j.contains("low_power")) parse_low_power(j.at("low_power"), cfg.low_power);
  if (j.contains("record")) parse_record(j.at("record"), cfg.record);
  if (j.contains("genlock")) note_genlock_retired();
  if (j.contains("nack")) parse_nack(j.at("nack"), cfg.nack);
  if (j.contains("slot")) parse_slot(j.at("slot"), cfg.slot);

  // Cross-section checks, only when the mode is on: a disabled mode's
  // values are irrelevant and the minimal configs the tests load (msp off,
  // encoder struct floor 2000) must keep loading.
  if (cfg.low_power.enable) {
    if (!cfg.msp.enable)
      fail("low_power.enable", "needs msp.enable (arm state comes from the FC over MSP)");
    if (cfg.low_power.fps < 0 || cfg.low_power.fps > static_cast<int>(cfg.venc.core.fps))
      fail("low_power.fps", "must be 0 (keep venc.fps) or in [1, venc.fps]");
    if (cfg.low_power.bitrate_kbps < cfg.encoder.bitrate_min_kbps ||
        cfg.low_power.bitrate_kbps > cfg.encoder.bitrate_max_kbps)
      fail("low_power.bitrate_kbps",
           "must be within [encoder.bitrate_min_kbps, encoder.bitrate_max_kbps]");
  }

  if (cfg.record.enable &&
      (cfg.record.fps < 1 || cfg.record.fps > static_cast<int>(cfg.venc.core.fps)))
    fail("record.fps", "must be in [1, venc.fps]");

  if (cfg.record.enable && cfg.record.width > 0) {
    const int rw = cfg.record.width, rh = cfg.record.height;
    const int vw = cfg.venc.core.width, vh = cfg.venc.core.height;
    // Both VPE ports scale the one capture window, which keeps venc.size's
    // aspect: another aspect would come out stretched.
    if (static_cast<long>(rw) * vh != static_cast<long>(vw) * rh)
      fail("record.size", "must have venc.size's aspect ratio");
    if (rw % 2 || rh % 2 || rw < 320 || rh < 180 || rw > 3840 || rh > 2160)
      fail("record.size", "must be even and within 320x180..3840x2160");
    // Above 1080p only the sensor's 3840x2160 mode can feed it
    // (camera_mode_for in drone/venc/camera_modes.c), and that caps the link too.
    if ((rw > 1920 || rh > 1080) && cfg.venc.core.fps > 30)
      fail("record.size", "above 1920x1080 needs the 30 fps sensor mode: set venc.fps <= 30");
    if ((rw > 1920 || rh > 1080) && cfg.venc.core.sensor_crop)
      fail("record.size", "above 1920x1080 needs the 4K sensor mode, not venc.sensor_crop's crop");
  }

  // venc.fps (and a 4K recording) selects the sensor mode; the VPE only
  // scales that mode down, so venc.size must keep its aspect ratio and fit
  // inside it (docs/camera-modes.md).
  {
    const bool rec = cfg.record.enable && cfg.record.width > 0;
    const CameraMode m = camera_mode_pick(cfg.venc.core.fps, rec ? cfg.record.width : 0,
                                          rec ? cfg.record.height : 0, cfg.venc.core.sensor_crop);
    if (!camera_mode_size_ok(m, cfg.venc.core.width, cfg.venc.core.height))
      fail("venc.size", to_text(cfg.venc.core.width) + "x" + to_text(cfg.venc.core.height) +
                            " does not fit the " + to_text(m.w) + "x" + to_text(m.h) +
                            " sensor mode used at " + to_text(cfg.venc.core.fps) +
                            " fps (same aspect ratio, no larger)");
  }

  return cfg;
}

}  // namespace mabur
