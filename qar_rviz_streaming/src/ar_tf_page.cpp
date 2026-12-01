// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_tf_page.hpp"

#include <algorithm>
#include <utility>

#include "qar_ui_model/type_description.hpp"

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

namespace qar_rviz_streaming
{
namespace ar_tf
{

bool parse_row_id(const std::string & id, const char * prefix, std::size_t & out_slot)
{
  return ar_control::parse_slot_id(id, prefix, kRowSlots, out_slot);
}

}  // namespace ar_tf

namespace
{

namespace widgets = qar_ui_model::widgets;
using qar_ui_model::ChoiceOption;
using qar_ui_model::PatchEntry;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;

/// The window in which a press on a slot whose frame just changed is refused, seconds.
constexpr double kSlotGuardS = 0.5;
/// How long a selected frame that TF does not know is kept after the first TF data, seconds.
constexpr double kUnknownFrameWaitS = 10.0;
/// How often a new frame or a new parent may change the rows, seconds.
constexpr double kStructureEveryS = 1.0;
/// The characters of a row's title at indent 0; every indent level takes 2.5 of them away.
constexpr int kTitleChars = 34;
constexpr int kTitleCharsMin = 12;
/// The captions of the two rows of a transform.
constexpr const char * kCaptionTranslation = "Translation";
constexpr const char * kCaptionRotation = "Rotation";
constexpr const char * kCaptionDistance = "Distance";

Widget text_line(const std::string & id, const std::string & path)
{
  return widgets::label(id, "").with_label_binding(path).with_compact();
}

/// A line of the readout in the colour and size of the text of the page (the captions are small
/// and muted).
Widget bright_line(const std::string & id, const std::string & path)
{
  return widgets::label(id, "").with_label_binding(path);
}

Widget value_line(const std::string & id, const std::string & prefix)
{
  Widget line = widgets::value(id, prefix, "");
  line.with_label_binding(prefix + "_label").with_compact();
  return line;
}

Widget press(const std::string & id, const char * text, const char * action)
{
  return widgets::button(id, text, action).with_compact();
}

Widget make_row_slot(std::size_t slot)
{
  Widget row = widgets::row(std::string(ar_tf::kIdRowPrefix) + std::to_string(slot));
  row.with_visible_binding(ar_tf::row_path(slot, "show"))
  .with_indent_binding(ar_tf::row_path(slot, "indent"));
  row.add(press(std::string(ar_tf::kIdExpPrefix) + std::to_string(slot), "", ar_tf::kActionExpand)
    .with_label_binding(ar_tf::row_path(slot, "exp"))
    .with_enabled_binding(ar_tf::row_path(slot, "has_children"))
    .with_weight(1));
  row.add(press(std::string(ar_tf::kIdSelPrefix) + std::to_string(slot), "", ar_tf::kActionSelect)
    .with_label_binding(ar_tf::row_path(slot, "title"))
    .with_detail_binding(ar_tf::row_path(slot, "tag"))
    .with_active_binding(ar_tf::row_path(slot, "mark"))
    .with_weight(8));
  return row;
}

Widget make_rotation_choice(const char * id)
{
  Widget rot = widgets::choice(
    id, ar_tf::kPathRot, "Rotation",
    {ChoiceOption{"RPY", UiValue("rpy")}, ChoiceOption{"Quaternion", UiValue("quat")}});
  rot.with_compact().with_action(ar_tf::kActionRot).with_weight(5);
  return rot;
}

/// A value line of the readout: caption and text on one line, shown while @p name `_show` says so.
Widget readout_value(const std::string & id, const char * name, int weight)
{
  const std::string base = ar_tf::readout_path(name);
  Widget line = value_line(id, base);
  line.with_visible_binding(base + "_show");
  if (weight > 0) {
    line.with_weight(weight);
  }
  return line;
}

/// A labelled row of the readout: the caption in a column of its own, then the text.
Widget labelled_row(
  const std::string & id, const char * caption, const std::string & path, const std::string & show)
{
  Widget row = widgets::row(id);
  row.with_visible_binding(show);
  row.add(widgets::label(id + "_cap", caption).with_compact().with_weight(3));
  row.add(bright_line(id + "_val", path).with_weight(8));
  return row;
}

/// The two labelled rows of a transform (`Translation`, `Rotation`) and the line that stands for
/// them when there is no transform, for the block of @p name.
void add_pose_rows(Widget & column, const std::string & id, const char * name)
{
  const std::string base = ar_tf::readout_path(name);
  column.add(labelled_row(id + "_t", kCaptionTranslation, base + "_t", base + "_pose_show"));
  column.add(labelled_row(id + "_r", kCaptionRotation, base + "_r", base + "_pose_show"));
  column.add(bright_line(id + "_msg", base + "_msg").with_visible_binding(base + "_msg_show"));
}

/// The heading of a block: @p title, and at its right the note of a transform that is not current.
Widget block_heading(const std::string & id, Widget title, const char * name)
{
  const std::string base = ar_tf::readout_path(name);
  Widget row = widgets::row(id);
  row.with_visible_binding(base + "_show");
  row.add(std::move(title));
  row.add(text_line(id + "_note", base + "_note").with_weight(3));
  return row;
}

std::string printable(const std::string & text)
{
  std::string out;
  for (const char c : text) {
    if (out.size() >= 24) {
      out += "...";
      break;
    }
    out += (c >= 0x20 && c < 0x7f) ? c : '?';
  }
  return out;
}

std::string cut_left(const std::string & text, std::size_t chars)
{
  if (text.size() <= chars || chars < 4) {
    return text;
  }
  return "..." + text.substr(text.size() - (chars - 3));
}

/// The text of a tree row: the letter of its mark, the depth beyond the deepest indent, the name
/// cut at the left, and the number of frames below it while it is closed.
std::string row_title(const TfRow & row, const std::string & mark)
{
  std::string prefix;
  if (mark == "a") {
    prefix += "A  ";
  } else if (mark == "b") {
    prefix += "B  ";
  }
  if (row.depth > kTfMaxIndent) {
    prefix += std::to_string(row.depth) + "> ";
  }
  std::string suffix;
  if (row.has_children && !row.expanded) {
    suffix = " (" + std::to_string(row.below) + ")";
  }
  const int chars = std::max(
    kTitleCharsMin, kTitleChars - (row.indent * 5) / 2);
  const int room = chars - static_cast<int>(prefix.size() + suffix.size());
  return prefix + cut_left(row.frame, static_cast<std::size_t>(std::max(room, 8))) + suffix;
}

std::vector<std::string> with_self(const TfTreeModel & model, const std::string & frame)
{
  std::vector<std::string> out{frame};
  for (const std::string & up : model.ancestors(frame)) {
    out.push_back(up);
  }
  return out;
}

/// The frames whose transforms lie between @p a and @p b (each up to the first frame both
/// stand below, that one excluded). Empty when they are in different trees.
std::vector<std::string> frames_between(
  const TfTreeModel & model, const std::string & a, const std::string & b)
{
  const std::vector<std::string> chain_a = with_self(model, a);
  const std::set<std::string> in_a(chain_a.begin(), chain_a.end());
  std::vector<std::string> out;
  std::string common;
  for (const std::string & f : with_self(model, b)) {
    if (in_a.count(f) != 0) {
      common = f;
      break;
    }
    out.push_back(f);
  }
  if (common.empty()) {
    return {};
  }
  for (const std::string & f : chain_a) {
    if (f == common) {
      break;
    }
    out.push_back(f);
  }
  return out;
}

/// The largest age among the stale frames of @p frames, or -1 when none is stale.
double stale_age_of(
  const TfTreeModel & model, const std::vector<std::string> & frames, double now_s)
{
  double worst = -1.0;
  for (const std::string & f : frames) {
    const TfFrameInfo * info = model.find(f);
    if (info != nullptr && tf_is_stale(*info, now_s)) {
      worst = std::max(worst, tf_age_s(*info, now_s));
    }
  }
  return worst;
}

/// One block of the readout: a heading and, under it, the translation and the rotation of one
/// transform, or one line of text that says why there are none.
struct Block
{
  bool show = false;
  std::string label;
  std::string note;        ///< `last known, 12 s old` while a frame on the way is stale
  bool pose_show = false;
  std::string translation;
  std::string rotation;
  std::string msg;
};

/// Fills the numbers of @p block from @p result.
void put_pose(Block & block, const TfLookupResult & result, TfRotation rotation, double stale_age)
{
  if (!result.ok) {
    block.msg = "no transform: " + printable(result.reason);
    return;
  }
  block.pose_show = true;
  block.translation = tf_format_translation(result.pose);
  block.rotation = tf_format_rotation(result.pose, rotation);
  if (stale_age > 0.0) {
    block.note = tf_format_last_known(stale_age);
  }
}

/// Every string and flag of the readout; the paths are filled from it.
struct Readout
{
  std::string head;
  std::string tag;
  Block parent;
  bool l1_show = false;
  std::string l1_label, l1;
  Block root;
  Block rel;
  bool dist_show = false;
  std::string dist, dist_time;
};

Readout build_readout(
  const TfTreeModel & model, TfMode mode, TfRotation rotation, const std::string & a,
  const std::string & b, const TfLookupFn & lookup, double now_s)
{
  Readout out;
  const auto look = [&](const std::string & target, const std::string & source) {
      return lookup ? lookup(target, source) : TfLookupResult{};
    };
  if (mode == TfMode::One) {
    if (a.empty()) {
      out.head = kTfTextSelectFrame;
      return out;
    }
    out.head = "A  " + a;
    const TfFrameInfo * info = model.find(a);
    if (info == nullptr) {
      out.l1_show = true;
      out.l1_label = "Not in the TF tree";
      return out;
    }
    out.tag = tf_age_tag(*info, now_s);
    const std::string root = model.root_of(a);
    if (!info->parent.empty()) {
      out.parent.show = true;
      out.parent.label = "To parent (" + info->parent + ")";
      put_pose(out.parent, look(info->parent, a), rotation, stale_age_of(model, {a}, now_s));
    } else {
      out.l1_show = true;
      out.l1_label = "To parent";
      out.l1 = kTfTextRoot;
    }
    out.root.show = true;
    out.root.label = "To root (" + root + ")";
    if (root == a) {
      TfLookupResult identity;
      identity.ok = true;
      put_pose(out.root, identity, rotation, -1.0);
    } else {
      put_pose(
        out.root, look(root, a), rotation, stale_age_of(model, with_self(model, a), now_s));
    }
    return out;
  }
  // Two frames.
  if (a.empty()) {
    out.head = kTfTextSelectFrame;
    return out;
  }
  out.head = "A  " + a;
  out.rel.show = true;
  if (b.empty()) {
    out.rel.label = kTfTextSelectSecond;
    return out;
  }
  out.head += "  ->  B  " + b;
  if (!model.contains(a) || !model.contains(b)) {
    out.rel.label = "A frame is not in the TF tree";
    return out;
  }
  if (model.root_of(a) != model.root_of(b)) {
    out.rel.label = tf_text_not_connected(a, b);
    return out;
  }
  const TfLookupResult relative = look(a, b);
  const double stale = stale_age_of(model, frames_between(model, a, b), now_s);
  out.rel.label = "B seen from A";
  put_pose(out.rel, relative, rotation, stale);
  if (relative.ok) {
    out.dist_show = true;
    out.dist = tf_format_length(relative.pose);
    out.dist_time = tf_format_common_time(relative);
  }
  return out;
}

}  // namespace

const char * to_string(TfMode mode)
{
  return mode == TfMode::Two ? "two" : "one";
}

const char * to_string(TfCommandKind kind)
{
  switch (kind) {
    case TfCommandKind::SetMode: return "set_mode";
    case TfCommandKind::SetList: return "set_list";
    case TfCommandKind::Expand: return "expand";
    case TfCommandKind::Select: return "select";
    case TfCommandKind::PageStep: return "page_step";
    case TfCommandKind::Collapse: return "collapse";
    case TfCommandKind::ShowA: return "show_a";
    case TfCommandKind::Parent: return "parent";
    case TfCommandKind::Swap: return "swap";
    case TfCommandKind::Clear: return "clear";
    case TfCommandKind::SetRotation: return "set_rotation";
    case TfCommandKind::None: break;
  }
  return "none";
}

Widget make_tf_section()
{
  Widget section = widgets::column(ar_tf::kIdSection);

  Widget mode = widgets::choice(
    ar_tf::kIdMode, ar_tf::kPathMode, "Mode",
    {ChoiceOption{"One frame", UiValue("one")}, ChoiceOption{"Two frames", UiValue("two")}});
  mode.with_compact().with_action(ar_tf::kActionMode).with_weight(5);
  Widget list = widgets::choice(
    ar_tf::kIdList, ar_tf::kPathList, "List",
    {ChoiceOption{"Tree", UiValue("tree")}, ChoiceOption{"A-Z", UiValue("az")}});
  list.with_compact().with_action(ar_tf::kActionList).with_weight(3);
  Widget mode_row = widgets::row("tf_mode_row");
  mode_row.add(std::move(mode)).add(std::move(list));
  section.add(std::move(mode_row));

  Widget tree = widgets::column("tf_tree");
  tree.add(widgets::label("tf_empty", kTfTextNoData).with_compact()
    .with_visible_binding(ar_tf::kPathEmptyShow));
  tree.add(widgets::label("tf_empty_detail", kTfTextNoDataDetail).with_compact()
    .with_visible_binding(ar_tf::kPathEmptyShow));
  for (std::size_t slot = 0; slot < ar_tf::kRowSlots; ++slot) {
    tree.add(make_row_slot(slot));
  }
  section.add(std::move(tree));

  Widget pager = widgets::row("tf_pager");
  pager.add(press(ar_tf::kIdUp, "^", ar_tf::kActionPage).with_enabled_binding(ar_tf::kPathUpOn)
    .with_weight(5));
  pager.add(text_line(ar_tf::kIdPageText, ar_tf::kPathPageText).with_weight(6));
  pager.add(press(ar_tf::kIdDown, "v", ar_tf::kActionPage)
    .with_enabled_binding(ar_tf::kPathDownOn).with_weight(5));
  pager.add(press(ar_tf::kIdCollapse, "Collapse all", ar_tf::kActionCollapse).with_weight(8));
  pager.add(press(ar_tf::kIdShowA, "Show A", ar_tf::kActionShowA).with_weight(6));
  section.add(std::move(pager));

  Widget readout = widgets::column("tf_readout");

  // The names of the frames, the age of the first one and, in one-frame mode, the rotation choice.
  Widget head_row = widgets::row("tf_ro_head_row");
  head_row.add(bright_line(ar_tf::kIdRoHead, ar_tf::readout_path("head")).with_weight(5));
  head_row.add(text_line(ar_tf::kIdRoTag, ar_tf::readout_path("tag"))
    .with_visible_binding(ar_tf::kPathOne).with_weight(2));
  head_row.add(text_line(ar_tf::kIdRoNote, ar_tf::readout_path("note"))
    .with_visible_binding(ar_tf::readout_path("note_show")).with_weight(4));
  head_row.add(make_rotation_choice(ar_tf::kIdRot).with_visible_binding(ar_tf::kPathOne)
    .with_weight(8));
  readout.add(std::move(head_row));

  // Two-frame mode: the buttons of the pair and the rotation choice on a row of their own.
  Widget pair_row = widgets::row("tf_ro_pair_row");
  pair_row.with_visible_binding(ar_tf::kPathTwo);
  pair_row.add(press(ar_tf::kIdSwap, "Swap", ar_tf::kActionSwap).with_weight(3));
  pair_row.add(press(ar_tf::kIdClear, "Clear", ar_tf::kActionClear).with_weight(3));
  pair_row.add(make_rotation_choice(ar_tf::kIdRotTwo).with_weight(8));
  readout.add(std::move(pair_row));

  // One frame: the transform to the parent (the name of the parent is a button that selects it),
  // or the line that says the frame is a root, then the transform to the root.
  readout.add(block_heading(
      "tf_ro_parent_head",
      press(ar_tf::kIdRoParent, "", ar_tf::kActionParent)
      .with_label_binding(ar_tf::readout_path("parent_label")).with_weight(7),
      "parent"));
  add_pose_rows(readout, "tf_ro_parent", "parent");
  readout.add(readout_value(ar_tf::kIdRoL1, "l1", 0));
  readout.add(block_heading(
      ar_tf::kIdRoL2, bright_line("tf_ro_root_title", ar_tf::readout_path("root_label"))
      .with_weight(7), "root"));
  add_pose_rows(readout, "tf_ro_root", "root");

  // Two frames: B seen from A, and the distance.
  readout.add(block_heading(
      ar_tf::kIdRoRel, bright_line("tf_ro_rel_title", ar_tf::readout_path("rel_label"))
      .with_weight(7), "rel"));
  add_pose_rows(readout, "tf_ro_rel", "rel");
  Widget dist_row = widgets::row(ar_tf::kIdRoDist);
  dist_row.with_visible_binding(ar_tf::readout_path("dist_show"));
  dist_row.add(widgets::label("tf_ro_dist_cap", kCaptionDistance).with_compact().with_weight(3));
  dist_row.add(bright_line("tf_ro_dist_val", ar_tf::readout_path("dist")).with_weight(3));
  dist_row.add(text_line("tf_ro_dist_time", ar_tf::readout_path("dist_time")).with_weight(5));
  readout.add(std::move(dist_row));

  section.add(std::move(readout));
  return section;
}

UiValue make_tf_initial_document()
{
  ArTfViewState state;
  state.document(TfSnapshot{}, TfLookupFn{}, 0.0);
  return state.full_document();
}

bool is_tf_control(const std::string & id)
{
  std::size_t slot = 0;
  if (ar_tf::parse_row_id(id, ar_tf::kIdExpPrefix, slot) ||
    ar_tf::parse_row_id(id, ar_tf::kIdSelPrefix, slot))
  {
    return true;
  }
  for (const char * known : {ar_tf::kIdMode, ar_tf::kIdList, ar_tf::kIdUp, ar_tf::kIdDown,
      ar_tf::kIdCollapse, ar_tf::kIdShowA, ar_tf::kIdSwap, ar_tf::kIdClear, ar_tf::kIdRoParent,
      ar_tf::kIdRot, ar_tf::kIdRotTwo})
  {
    if (id == known) {
      return true;
    }
  }
  return false;
}

TfRouting route_tf_event(const qar_ui_model::ControlBody & control)
{
  TfRouting routing;
  const auto refuse = [&routing](std::string text) {
      routing.ok = false;
      routing.error = std::move(text);
      return routing;
    };
  if (control.control.empty()) {
    return refuse("control event names no widget");
  }
  const std::string & id = control.control;
  TfCommand command;
  const char * declared = nullptr;
  std::size_t slot = 0;
  if (ar_tf::parse_row_id(id, ar_tf::kIdExpPrefix, slot)) {
    command.kind = TfCommandKind::Expand;
    command.slot = slot;
    declared = ar_tf::kActionExpand;
  } else if (ar_tf::parse_row_id(id, ar_tf::kIdSelPrefix, slot)) {
    command.kind = TfCommandKind::Select;
    command.slot = slot;
    declared = ar_tf::kActionSelect;
  } else if (id == ar_tf::kIdMode) {
    command.kind = TfCommandKind::SetMode;
    declared = ar_tf::kActionMode;
  } else if (id == ar_tf::kIdList) {
    command.kind = TfCommandKind::SetList;
    declared = ar_tf::kActionList;
  } else if (id == ar_tf::kIdUp || id == ar_tf::kIdDown) {
    command.kind = TfCommandKind::PageStep;
    command.step = id == ar_tf::kIdUp ? -1 : 1;
    declared = ar_tf::kActionPage;
  } else if (id == ar_tf::kIdCollapse) {
    command.kind = TfCommandKind::Collapse;
    declared = ar_tf::kActionCollapse;
  } else if (id == ar_tf::kIdShowA) {
    command.kind = TfCommandKind::ShowA;
    declared = ar_tf::kActionShowA;
  } else if (id == ar_tf::kIdRoParent) {
    command.kind = TfCommandKind::Parent;
    declared = ar_tf::kActionParent;
  } else if (id == ar_tf::kIdSwap) {
    command.kind = TfCommandKind::Swap;
    declared = ar_tf::kActionSwap;
  } else if (id == ar_tf::kIdClear) {
    command.kind = TfCommandKind::Clear;
    declared = ar_tf::kActionClear;
  } else if (id == ar_tf::kIdRot || id == ar_tf::kIdRotTwo) {
    command.kind = TfCommandKind::SetRotation;
    declared = ar_tf::kActionRot;
  } else {
    return refuse("unknown control '" + printable(id) + "'");
  }
  if (!control.action.empty() && control.action != declared) {
    return refuse(
      "control '" + id + "' declares action '" + declared + "' but the event named '" +
      printable(control.action) + "'");
  }
  const std::string word = control.value.is_string() ? control.value.as_string() : std::string();
  switch (command.kind) {
    case TfCommandKind::SetMode:
      if (word == "one") {
        command.mode = TfMode::One;
      } else if (word == "two") {
        command.mode = TfMode::Two;
      } else {
        return refuse("not a TF mode: '" + printable(word) + "'");
      }
      break;
    case TfCommandKind::SetList:
      if (word == "tree") {
        command.list = TfList::Tree;
      } else if (word == "az") {
        command.list = TfList::AZ;
      } else {
        return refuse("not a TF list: '" + printable(word) + "'");
      }
      break;
    case TfCommandKind::SetRotation:
      if (word == "rpy") {
        command.rotation = TfRotation::Rpy;
      } else if (word == "quat") {
        command.rotation = TfRotation::Quaternion;
      } else {
        return refuse("not a rotation form: '" + printable(word) + "'");
      }
      break;
    default:
      break;
  }
  routing.ok = true;
  routing.command = command;
  return routing;
}

void ArTfViewState::restore(
  TfMode mode, TfList list, TfRotation rotation, const std::string & a, const std::string & b)
{
  mode_ = mode;
  list_ = list;
  rotation_ = rotation;
  a_ = tf_normalize_name(a);
  b_ = mode == TfMode::Two ? tf_normalize_name(b) : std::string();
  offset_ = 0;
  dirty_ = true;
}

void ArTfViewState::clamp_offset()
{
  const std::size_t n = rows_.size();
  if (list_ == TfList::AZ) {
    const std::size_t last = n > 0 ? ((n - 1) / kTfPageRows) * kTfPageRows : 0;
    offset_ = std::min((offset_ / kTfPageRows) * kTfPageRows, last);
  } else {
    offset_ = std::min(offset_, n > kTfPageRows ? n - kTfPageRows : std::size_t(0));
  }
}

void ArTfViewState::rebuild_rows()
{
  rows_ = tf_rows(structure_, list_, toggled_, 0.0);
  clamp_offset();
}

void ArTfViewState::toggle(const std::string & frame)
{
  if (toggled_.erase(frame) == 0) {
    toggled_.insert(frame);
  }
}

void ArTfViewState::collapse_all()
{
  // A frame stands the other way round than the tree opens when it is in `toggled_`: the frames
  // that open expanded are toggled (closed), every other frame is not (closed by default).
  // The rows that follow are made from the frames of the last call (the next document() adopts
  // them at once), so that one set is taken here: a frame that changed its parent between two
  // calls reads closed, not open.
  if (live_.frame_count() > 0) {
    structure_ = live_;
    structure_version_ = live_.structure_version();
    structure_valid_ = true;
  }
  toggled_.clear();
  for (const std::string & name : structure_.names()) {
    if (structure_.depth_of(name) < kTfOpenDepth && !structure_.children(name).empty()) {
      toggled_.insert(name);
    }
  }
}

void ArTfViewState::show_frame(const std::string & frame)
{
  if (list_ == TfList::Tree) {
    for (const std::string & up : structure_.ancestors(frame)) {
      if (!tf_is_expanded(structure_, up, toggled_)) {
        toggle(up);
      }
    }
  }
  rebuild_rows();
  for (std::size_t i = 0; i < rows_.size(); ++i) {
    if (rows_[i].frame == frame) {
      offset_ = list_ == TfList::AZ ? i : (i > 0 ? i - 1 : 0);
      clamp_offset();
      return;
    }
  }
}

TfApplyResult ArTfViewState::apply(const TfCommand & command, double now_s)
{
  TfApplyResult result;
  const auto refuse = [&result](const char * why) {
      result.ok = false;
      result.refusal = why;
      return result;
    };
  const auto row_frame = [&](std::size_t slot, std::string & out) -> const char * {
      if (slot >= ar_tf::kRowSlots || offset_ + slot >= rows_.size()) {
        return "No frame in that row";
      }
      if (slots_[slot].changed_s >= 0.0 && now_s - slots_[slot].changed_s < kSlotGuardS) {
        return ar_control::kRefusalListChanged;
      }
      out = rows_[offset_ + slot].frame;
      return nullptr;
    };
  switch (command.kind) {
    case TfCommandKind::SetMode:
      mode_ = command.mode;
      if (mode_ == TfMode::One) {
        b_.clear();
      }
      return result;
    case TfCommandKind::SetList:
      if (command.list != list_) {
        list_ = command.list;
        offset_ = 0;
        rebuild_rows();
        if (!a_.empty()) {
          show_frame(a_);
        }
        dirty_ = true;
      }
      return result;
    case TfCommandKind::SetRotation:
      rotation_ = command.rotation;
      return result;
    case TfCommandKind::Expand: {
      std::string frame;
      if (const char * why = row_frame(command.slot, frame)) {
        return refuse(why);
      }
      if (!rows_[offset_ + command.slot].has_children) {
        return refuse("No frames below it");
      }
      toggle(frame);
      rebuild_rows();
      dirty_ = true;
      return result;
    }
    case TfCommandKind::Select: {
      std::string frame;
      if (const char * why = row_frame(command.slot, frame)) {
        return refuse(why);
      }
      if (mode_ == TfMode::One) {
        a_ = (a_ == frame) ? std::string() : frame;
      } else if (frame == a_) {
        a_.clear();
      } else if (frame == b_) {
        b_.clear();
      } else if (a_.empty()) {
        a_ = frame;
      } else {
        b_ = frame;
      }
      return result;
    }
    case TfCommandKind::PageStep: {
      const std::size_t step = list_ == TfList::AZ ? kTfPageRows : kTfTreeStep;
      if (command.step < 0) {
        offset_ = offset_ > step ? offset_ - step : 0;
      } else if (command.step > 0) {
        offset_ += step;
      }
      clamp_offset();
      return result;
    }
    case TfCommandKind::Collapse:
      collapse_all();
      offset_ = 0;
      rebuild_rows();
      dirty_ = true;
      return result;
    case TfCommandKind::ShowA:
      if (a_.empty()) {
        return refuse(kTfTextSelectFrame);
      }
      show_frame(a_);
      dirty_ = true;
      return result;
    case TfCommandKind::Parent: {
      if (mode_ != TfMode::One) {
        return refuse("Parent is for one frame");
      }
      const TfFrameInfo * info = a_.empty() ? nullptr : live_.find(a_);
      if (info == nullptr) {
        return refuse(kTfTextSelectFrame);
      }
      if (info->parent.empty()) {
        return refuse(kTfTextRoot);
      }
      a_ = info->parent;
      return result;
    }
    case TfCommandKind::Swap:
      if (mode_ != TfMode::Two) {
        return refuse("Swap is for two frames");
      }
      std::swap(a_, b_);
      return result;
    case TfCommandKind::Clear:
      a_.clear();
      b_.clear();
      return result;
    case TfCommandKind::None:
      break;
  }
  return refuse("Nothing to do");
}

std::vector<PatchEntry> ArTfViewState::resync_patch() const
{
  std::vector<PatchEntry> patch;
  if (published_once_) {
    patch.push_back(PatchEntry{std::string(), document_});
  }
  return patch;
}

std::vector<PatchEntry> ArTfViewState::document(
  const TfSnapshot & snapshot, const TfLookupFn & lookup, double now_s)
{
  live_ = snapshot.model;
  total_frames_ = std::max(snapshot.total_frames, live_.frame_count());
  if (first_data_s_ < 0.0 && live_.frame_count() > 0) {
    first_data_s_ = now_s;
  }
  if (first_data_s_ >= 0.0 && now_s - first_data_s_ >= kUnknownFrameWaitS) {
    if (!a_.empty() && !live_.contains(a_)) {
      a_.clear();
    }
    if (!b_.empty() && !live_.contains(b_)) {
      b_.clear();
    }
  }
  const bool new_structure = !structure_valid_ || live_.structure_version() != structure_version_;
  if (!structure_valid_ || dirty_ ||
    (new_structure && (structure_.frame_count() == 0 ||
    now_s - structure_applied_s_ >= kStructureEveryS)))
  {
    structure_ = live_;
    structure_version_ = live_.structure_version();
    structure_applied_s_ = now_s;
    structure_valid_ = true;
    dirty_ = false;
    rebuild_rows();
  }

  std::vector<PatchEntry> leaves;
  const auto put = [&leaves](std::string path, UiValue value) {
      leaves.push_back(PatchEntry{std::move(path), std::move(value)});
    };
  put(ar_tf::kPathMode, to_string(mode_));
  put(ar_tf::kPathOne, mode_ == TfMode::One);
  put(ar_tf::kPathTwo, mode_ == TfMode::Two);
  put(ar_tf::kPathList, to_string(list_));
  put(ar_tf::kPathRot, to_string(rotation_));
  put(ar_tf::kPathEmptyShow, structure_.frame_count() == 0);

  const std::size_t n = rows_.size();
  for (std::size_t slot = 0; slot < ar_tf::kRowSlots; ++slot) {
    const std::size_t index = offset_ + slot;
    const bool shown = index < n;
    TfRow row;
    std::string mark;
    if (shown) {
      row = rows_[index];
      const TfFrameInfo * info = live_.find(row.frame);
      row.tag = info != nullptr ? tf_age_tag(*info, now_s) : std::string();
      row.stale = info != nullptr && tf_is_stale(*info, now_s);
      if (row.frame == a_) {
        mark = "a";
      } else if (mode_ == TfMode::Two && row.frame == b_) {
        mark = "b";
      }
    }
    const std::string shown_frame = shown ? row.frame : std::string();
    if (!published_once_) {
      slots_[slot].frame = shown_frame;
    } else if (slots_[slot].frame != shown_frame) {
      slots_[slot].frame = shown_frame;
      slots_[slot].changed_s = now_s;
    }
    put(ar_tf::row_path(slot, "show"), shown);
    put(ar_tf::row_path(slot, "title"), shown ? row_title(row, mark) : std::string());
    put(ar_tf::row_path(slot, "tag"), row.tag);
    put(ar_tf::row_path(slot, "mark"), mark.empty() ? UiValue(false) : UiValue(mark));
    put(ar_tf::row_path(slot, "indent"), shown ? row.indent : 0);
    put(ar_tf::row_path(slot, "exp"),
      row.has_children ? std::string(row.expanded ? "v" : ">") : std::string());
    put(ar_tf::row_path(slot, "has_children"), row.has_children);
    put(ar_tf::row_path(slot, "stale"), row.stale);
  }

  std::string page_text;
  if (n > 0) {
    const std::size_t to = std::min(offset_ + kTfPageRows, n);
    if (list_ == TfList::AZ) {
      page_text = std::string(1, rows_[offset_].frame[0]) + " - " +
        std::string(1, rows_[to - 1].frame[0]) + ", " + std::to_string(offset_ / kTfPageRows + 1) +
        " of " + std::to_string((n + kTfPageRows - 1) / kTfPageRows);
    } else {
      page_text = std::to_string(offset_ + 1) + "-" + std::to_string(to) + " of " +
        std::to_string(n);
    }
  }
  put(ar_tf::kPathPageText, page_text);
  put(ar_tf::kPathUpOn, offset_ > 0);
  put(ar_tf::kPathDownOn, offset_ + kTfPageRows < n);

  const Readout ro = build_readout(live_, mode_, rotation_, a_, b_, lookup, now_s);
  put(ar_tf::readout_path("head"), ro.head);
  put(ar_tf::readout_path("tag"), ro.tag);
  const bool truncated = mode_ == TfMode::One && total_frames_ > live_.frame_count();
  put(ar_tf::readout_path("note"),
    truncated ? tf_text_showing(live_.frame_count(), total_frames_) : std::string());
  put(ar_tf::readout_path("note_show"), truncated);
  const auto put_block = [&put](const char * name, const Block & block) {
      const std::string base = ar_tf::readout_path(name);
      put(base + "_show", block.show);
      put(base + "_label", block.label);
      put(base + "_note", block.note);
      put(base + "_pose_show", block.pose_show);
      put(base + "_t", block.translation);
      put(base + "_r", block.rotation);
      put(base + "_msg_show", !block.msg.empty());
      put(base + "_msg", block.msg);
    };
  put_block("parent", ro.parent);
  put(ar_tf::readout_path("l1_show"), ro.l1_show);
  put(ar_tf::readout_path("l1_label"), ro.l1_label);
  put(ar_tf::readout_path("l1"), ro.l1);
  put_block("root", ro.root);
  put_block("rel", ro.rel);
  put(ar_tf::readout_path("dist_show"), ro.dist_show);
  put(ar_tf::readout_path("dist"), ro.dist);
  put(ar_tf::readout_path("dist_time"), ro.dist_time);

  // The new document, and the leaves whose value differs from the document of the last call.
  UiValue next = UiValue::object();
  std::vector<PatchEntry> changed;
  for (PatchEntry & leaf : leaves) {
    qar_ui_model::FieldPath path;
    std::string error;
    if (!qar_ui_model::FieldPath::parse(leaf.path, path, error)) {
      continue;
    }
    const UiValue * previous =
      published_once_ ? qar_ui_model::get_path(document_, path) : nullptr;
    if (previous == nullptr || *previous != leaf.value) {
      changed.push_back(leaf);
    }
    qar_ui_model::set_path(next, path, std::move(leaf.value), error);
  }
  document_ = std::move(next);
  published_once_ = true;
  return changed;
}

}  // namespace qar_rviz_streaming
