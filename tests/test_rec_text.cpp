#include <string>
#include <utility>

#include "gs_layer.h"
#include "mtest.h"

using maburplay::RecState;
using maburplay::rec_text;
namespace tok = maburplay::tok;

namespace {
const std::string kDot = "\xE2\x97\x8F";
RecState gs(RecState::Kind k, int s = 0) {
  RecState r; r.kind = k; r.elapsed_s = s; return r;
}
}  // namespace

TEST(gs_only_is_byte_identical_to_before_the_vtx_recorder) {
  CHECK(rec_text(gs(RecState::Kind::kArmed)).text.empty());
  auto t = rec_text(gs(RecState::Kind::kRecording, 767));
  CHECK(t.text == kDot + " REC 12:47");
  CHECK(t.rgb == tok::kTextPrimary);
  CHECK(t.aux == 1);
  t = rec_text(gs(RecState::Kind::kFault));
  CHECK(t.text == kDot + " REC FAULT");
  CHECK(t.rgb == tok::kStatusCaution);
  CHECK(t.aux == 0);
}

TEST(both_recording_names_both) {
  auto r = gs(RecState::Kind::kRecording, 83);
  r.vtx = RecState::Vtx::kRecording; r.vtx_elapsed_s = 80;
  auto t = rec_text(r);
  CHECK(t.text == kDot + " REC GS+VTX 01:23");   // the GS clock wins
  CHECK(t.rgb == tok::kTextPrimary);
}

TEST(vtx_only_recording) {
  auto r = gs(RecState::Kind::kArmed);
  r.gs_target = false;
  r.vtx = RecState::Vtx::kRecording; r.vtx_elapsed_s = 5;
  CHECK(rec_text(r).text == kDot + " REC VTX 00:05");
}

TEST(gs_recording_vtx_problem_shows_both) {
  auto r = gs(RecState::Kind::kRecording, 61);
  r.vtx = RecState::Vtx::kNoCard;
  auto t = rec_text(r);
  CHECK(t.text == kDot + " REC GS 01:01 VTX NO CARD");
  CHECK(t.rgb == tok::kStatusCaution);
  CHECK(t.aux == 1);
}

TEST(vtx_problems_alone) {
  auto r = gs(RecState::Kind::kArmed);
  r.gs_target = false;
  const std::pair<RecState::Vtx, const char*> cases[] = {
      {RecState::Vtx::kWait, "VTX WAIT"}, {RecState::Vtx::kNoCard, "VTX NO CARD"},
      {RecState::Vtx::kFull, "VTX FULL"}, {RecState::Vtx::kFault, "VTX FAULT"},
      {RecState::Vtx::kOff, "VTX OFF"}};
  for (auto& c : cases) {
    r.vtx = c.first;
    CHECK(rec_text(r).text == kDot + " REC " + c.second);
    CHECK(rec_text(r).rgb == tok::kStatusCaution);
  }
}

TEST(gs_fault_with_vtx_recording) {
  auto r = gs(RecState::Kind::kFault);
  r.vtx = RecState::Vtx::kRecording; r.vtx_elapsed_s = 9;
  CHECK(rec_text(r).text == kDot + " REC VTX 00:09 GS FAULT");
}

TEST(worst_case_is_at_least_as_long_as_any_state) {
  auto r = gs(RecState::Kind::kFault);
  r.vtx = RecState::Vtx::kNoCard;
  CHECK(rec_text(r).text.size() <= std::string(maburplay::kRecWorst).size());
  r = gs(RecState::Kind::kRecording, 5999);
  r.vtx = RecState::Vtx::kNoCard;
  CHECK(rec_text(r).text.size() <= std::string(maburplay::kRecWorst).size());
}

TEST(parse_rec_target_takes_exactly_the_three_dvr_target_values) {
  using maburplay::RecTarget;
  RecTarget t = RecTarget::kBoth;
  CHECK(maburplay::parse_rec_target("gs", &t) && t == RecTarget::kGs);
  CHECK(maburplay::parse_rec_target("vtx", &t) && t == RecTarget::kVtx);
  CHECK(maburplay::parse_rec_target("both", &t) && t == RecTarget::kBoth);
  CHECK(!maburplay::parse_rec_target("GS", &t));
  CHECK(!maburplay::parse_rec_target("", &t));
  CHECK(std::string(maburplay::rec_worst(RecTarget::kGs)) == kDot + " REC FAULT 999G");
  CHECK(std::string(maburplay::rec_worst(RecTarget::kBoth)) == maburplay::kRecWorst);
}

// ---- free space on the GS card (GS session 0047: "REC FAULT" was a full
// card, and nothing on screen said so)
TEST(free_space_formats_in_four_glyphs_at_most) {
  using maburplay::fmt_free_gib;
  CHECK(fmt_free_gib(-1.0).empty());
  CHECK(fmt_free_gib(0.0) == "0.0G");
  CHECK(fmt_free_gib(0.96) == "0.9G");   // truncated: never rounds up past the reserve
  CHECK(fmt_free_gib(3.27) == "3.2G");
  CHECK(fmt_free_gib(9.99) == "9.9G");
  CHECK(fmt_free_gib(10.0) == "10G");
  CHECK(fmt_free_gib(118.7) == "118G");
  CHECK(fmt_free_gib(5000.0) == "999G");
}

TEST(gs_recording_shows_free_space_after_the_clock) {
  auto r = gs(RecState::Kind::kRecording, 767);
  r.free_gib = 3.2;
  auto t = rec_text(r);
  CHECK(t.text == kDot + " REC 12:47 3.2G");
  CHECK(t.rgb == tok::kTextPrimary);
  CHECK(t.aux == 1);
  r.free_gib = -1.0;   // unknown: exactly the field before free space existed
  CHECK(rec_text(r).text == kDot + " REC 12:47");
}

// A FAULT that is not the card says how much room there is, so the two
// are never confused.
TEST(gs_fault_shows_free_space) {
  auto r = gs(RecState::Kind::kFault);
  r.free_gib = 41.0;
  CHECK(rec_text(r).text == kDot + " REC FAULT 41G");
  CHECK(rec_text(r).rgb == tok::kStatusCaution);
}

TEST(gs_full_reads_full_in_caution) {
  auto r = gs(RecState::Kind::kFull);
  r.free_gib = 0.4;
  auto t = rec_text(r);
  CHECK(t.text == kDot + " REC FULL");
  CHECK(t.rgb == tok::kStatusCaution);
  CHECK(t.aux == 0);
  r.vtx = RecState::Vtx::kRecording; r.vtx_elapsed_s = 9;
  CHECK(rec_text(r).text == kDot + " REC VTX 00:09 GS FULL");
}

TEST(free_space_is_the_gs_cards_only) {
  auto r = gs(RecState::Kind::kArmed);
  r.gs_target = false;
  r.free_gib = 3.2;
  r.vtx = RecState::Vtx::kRecording; r.vtx_elapsed_s = 5;
  CHECK(rec_text(r).text == kDot + " REC VTX 00:05");
  r = gs(RecState::Kind::kRecording, 61);
  r.free_gib = 3.2;
  r.vtx = RecState::Vtx::kNoCard;
  CHECK(rec_text(r).text == kDot + " REC GS 01:01 3.2G VTX NO CARD");
}

TEST(worst_case_covers_free_space) {
  using maburplay::RecTarget;
  for (double gib : {0.4, 9.9, 999.0}) {
    auto r = gs(RecState::Kind::kFault);
    r.free_gib = gib;
    CHECK(rec_text(r).text.size() <= std::string(maburplay::rec_worst(RecTarget::kGs)).size());
    r = gs(RecState::Kind::kRecording, 5999);
    r.free_gib = gib;
    CHECK(rec_text(r).text.size() <= std::string(maburplay::rec_worst(RecTarget::kGs)).size());
    r.vtx = RecState::Vtx::kNoCard;
    CHECK(rec_text(r).text.size() <= std::string(maburplay::kRecWorst).size());
    r = gs(RecState::Kind::kFault);
    r.free_gib = gib;
    r.vtx = RecState::Vtx::kNoCard;
    CHECK(rec_text(r).text.size() <= std::string(maburplay::kRecWorst).size());
  }
}

MTEST_MAIN
