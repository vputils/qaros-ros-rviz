// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TF_PAGE_HPP_
#define QAR_RVIZ_STREAMING__AR_TF_PAGE_HPP_

/// @file ar_tf_page.hpp
/// @brief The TF tree section of the Topics panel: its widgets, the view the people share (mode,
/// list, selected frames, expanded frames, page) and the data document it shows. Pure: standard
/// library and qar_ui_model, no ROS client library, no session, no clock of its own.
///
/// ## The section
///
/// @ref make_tf_section is one column of a mode row (`One frame` / `Two frames`, `Tree` /
/// `A-Z`), five rows of the tree, the pager row and the readout. Ids start with `tf_`, the
/// document paths with `tf.`, the action ids with `tf.`. The page is fixed when it is served and
/// only the document changes, so a row is a slot: the document says whether it is shown, what
/// it says and which mark (`a`, `b` or none) it carries.
///
/// ## The document
///
/// | Path | Value |
/// |---|---|
/// | `tf.mode`, `tf.one`, `tf.two` | "one" or "two"; the two flags of it |
/// | `tf.list`, `tf.rot` | "tree" or "az"; "rpy" or "quat" |
/// | `tf.empty_show` | no frame is known: the page says `No TF data` |
/// | `tf.page_text`, `tf.up_on`, `tf.down_on` | `1-5 of 23` (A-Z: `g - l, 3 of 9`), the arrows |
/// | `tf.r<i>.show` `.title` `.tag` `.mark` `.indent` `.exp` `.has_children` `.stale` | row i |
/// | `tf.ro.head`, `tf.ro.tag`, `tf.ro.note`, `tf.ro.note_show` | the first line of the readout |
/// | `tf.ro.<block>_show`, `_label`, `_note` | the heading (`To parent (base_link)`) and its note |
/// | `tf.ro.<block>_pose_show`, `_t`, `_r` | the rows `Translation` and `Rotation` and their text |
/// | `tf.ro.<block>_msg_show`, `_msg` | the line that says why the block has no numbers |
/// | `tf.ro.l1_show`, `.l1_label`, `.l1` | the line that stands where the parent block would |
/// | `tf.ro.dist_show`, `.dist`, `.dist_time` | the row `Distance`: `1.118 m` and the common time |
///
/// The blocks are `parent` (`To parent (base_link)`, a button that selects the parent), `root`
/// (`To root (map)`) and `rel` (`B seen from A`; its label also carries the texts that stand in
/// for it, such as `Select the second frame`). Every transform is two rows, one per caption:
/// `Translation  x 1.000  y 0.000  z 0.500 m` and `Rotation  R 0.0  P 0.0  Y 45.0 deg` (or the
/// quaternion).
///
/// ## What is applied when
///
/// A command changes the view and the next @ref ArTfViewState::document shows it at once. A new
/// frame or a new parent is applied to the rows at most once a second, so rows do not jump under
/// the pointer; the ages and the readout are refreshed on every call (the host calls it 5 times
/// a second). A selected frame that TF does not know waits for 10 seconds after the first TF
/// data and is then dropped.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include "qar_ui_model/ui_model.hpp"
#include "qar_ui_model/ui_protocol.hpp"
#include "qar_ui_model/ui_value.hpp"

#include "qar_rviz_streaming/tf_readout.hpp"
#include "qar_rviz_streaming/tf_tree_model.hpp"

namespace qar_rviz_streaming
{
namespace ar_tf
{

// Action ids.
constexpr const char * kActionMode = "tf.mode";
constexpr const char * kActionList = "tf.list";
constexpr const char * kActionExpand = "tf.expand";
constexpr const char * kActionSelect = "tf.select";
constexpr const char * kActionPage = "tf.page";
constexpr const char * kActionCollapse = "tf.collapse";
constexpr const char * kActionShowA = "tf.show_a";
constexpr const char * kActionParent = "tf.parent";
constexpr const char * kActionSwap = "tf.swap";
constexpr const char * kActionClear = "tf.clear";
constexpr const char * kActionRot = "tf.rot";

// Widget ids.
constexpr const char * kIdSection = "tf_section";
constexpr const char * kIdMode = "tf_mode";
constexpr const char * kIdList = "tf_list";
constexpr const char * kIdUp = "tf_up";
constexpr const char * kIdDown = "tf_down";
constexpr const char * kIdPageText = "tf_page_text";
constexpr const char * kIdCollapse = "tf_collapse";
constexpr const char * kIdShowA = "tf_show_a";
constexpr const char * kIdRoHead = "tf_ro_head";
constexpr const char * kIdRoTag = "tf_ro_tag";
constexpr const char * kIdRoNote = "tf_ro_note";
constexpr const char * kIdSwap = "tf_swap";
constexpr const char * kIdClear = "tf_clear";
constexpr const char * kIdRoParent = "tf_ro_parent";
constexpr const char * kIdRoL1 = "tf_ro_l1";
constexpr const char * kIdRoL2 = "tf_ro_l2";
constexpr const char * kIdRoRel = "tf_ro_l3";
constexpr const char * kIdRoDist = "tf_ro_dist";
constexpr const char * kIdRot = "tf_rot";        ///< the rotation choice of the one-frame readout
constexpr const char * kIdRotTwo = "tf_rot2";    ///< the same choice in the two-frame readout
constexpr const char * kIdRowPrefix = "tf_row_";  ///< + slot: the row
constexpr const char * kIdExpPrefix = "tf_exp_";  ///< + slot: its expander
constexpr const char * kIdSelPrefix = "tf_sel_";  ///< + slot: its frame button

constexpr std::size_t kRowSlots = kTfPageRows;

// Paths into the data document.
constexpr const char * kPathMode = "tf.mode";
constexpr const char * kPathList = "tf.list";
constexpr const char * kPathRot = "tf.rot";
constexpr const char * kPathOne = "tf.one";
constexpr const char * kPathTwo = "tf.two";
constexpr const char * kPathEmptyShow = "tf.empty_show";
constexpr const char * kPathPageText = "tf.page_text";
constexpr const char * kPathUpOn = "tf.up_on";
constexpr const char * kPathDownOn = "tf.down_on";

/// "tf.r<slot>.<field>"; the fields are show, title, tag, mark, indent, exp, has_children and
/// stale.
inline std::string row_path(std::size_t slot, const char * field)
{
  return "tf.r" + std::to_string(slot) + "." + field;
}

/// "tf.ro.<field>"
inline std::string readout_path(const char * field)
{
  return std::string("tf.ro.") + field;
}

/// Reads the slot out of @p prefix + digits (a decimal number below @ref kRowSlots).
bool parse_row_id(const std::string & id, const char * prefix, std::size_t & out_slot);

}  // namespace ar_tf

/// The section. Its widgets validate without a schema.
qar_ui_model::Widget make_tf_section();

/// The document of a section that has not heard of any frame: one frame, the tree, RPY, no row.
qar_ui_model::UiValue make_tf_initial_document();

enum class TfMode : std::uint8_t { One = 0, Two };
/// "one", "two"
const char * to_string(TfMode mode);

enum class TfCommandKind : std::uint8_t
{
  None = 0,
  SetMode,      ///< One frame or Two frames
  SetList,      ///< Tree or A-Z
  Expand,       ///< open or close the frame of a row
  Select,       ///< select the frame of a row (A, or B in two-frame mode)
  PageStep,     ///< the previous or the next rows
  Collapse,     ///< close every frame of the tree: only the roots stay in the list
  ShowA,        ///< page to the selected frame
  Parent,       ///< select the parent of the selected frame
  Swap,         ///< exchange A and B
  Clear,        ///< clear A and B
  SetRotation   ///< RPY or Quaternion
};
/// "none", "set_mode", "set_list", "expand", "select", "page_step", "collapse", "show_a",
/// "parent", "swap", "clear", "set_rotation"
const char * to_string(TfCommandKind kind);

struct TfCommand
{
  TfCommandKind kind = TfCommandKind::None;
  TfMode mode = TfMode::One;                ///< SetMode
  TfList list = TfList::Tree;               ///< SetList
  TfRotation rotation = TfRotation::Rpy;    ///< SetRotation
  std::size_t slot = 0;                     ///< Expand, Select
  int step = 0;                             ///< PageStep: -1 or +1
};

struct TfRouting
{
  bool ok = false;
  std::string error;     ///< verbatim into PanelSession::ack(event, false, error)
  TfCommand command;     ///< valid when ok
};

/// @brief Checks widget id, declared action and value of one control event of the section.
/// Refusals: "control event names no widget", "unknown control '<id>'", "control '<id>' declares
/// action '<a>' but the event named '<b>'", "not a TF mode: '<v>'", "not a TF list: '<v>'", "not
/// a rotation form: '<v>'" and "not a page step: '<v>'". A frame that names no action is read as
/// the declared one.
TfRouting route_tf_event(const qar_ui_model::ControlBody & control);

/// True when @p id is a widget of the section that has an action.
bool is_tf_control(const std::string & id);

/// One lookup of a transform: the pose of @p source in @p target (`tf2_echo <target> <source>`).
using TfLookupFn =
  std::function<TfLookupResult(const std::string & target, const std::string & source)>;

/// How a command ended.
struct TfApplyResult
{
  bool ok = true;
  std::string refusal;   ///< why the command did nothing; empty when ok
};

/// @brief The view of the TF section: one object for everybody who looks at it.
class ArTfViewState
{
public:
  /// Applies one command to the view. Rows and slots are those of the last
  /// @ref document call; a press on a slot whose frame changed less than 500 ms before @p now_s
  /// is refused with ar_control::kRefusalListChanged.
  TfApplyResult apply(const TfCommand & command, double now_s);

  /// @brief Takes the snapshot and the view into the document and returns the paths whose value
  /// changed since the last call; the first call returns every path. @p lookup is called at
  /// most twice, for the selected frames only.
  std::vector<qar_ui_model::PatchEntry> document(
    const TfSnapshot & snapshot, const TfLookupFn & lookup, double now_s);

  /// One entry with the empty path that replaces the page's whole document; empty before the
  /// first call of @ref document.
  std::vector<qar_ui_model::PatchEntry> resync_patch() const;
  const qar_ui_model::UiValue & full_document() const { return document_; }

  TfMode mode() const { return mode_; }
  TfList list() const { return list_; }
  TfRotation rotation() const { return rotation_; }
  const std::string & frame_a() const { return a_; }
  const std::string & frame_b() const { return b_; }
  /// The first visible row of the list.
  std::size_t first_row() const { return offset_; }

  /// Sets the view from a saved layout (names of frames, not rows). B is dropped in one-frame
  /// mode. Nothing is checked against TF: an unknown frame waits and is dropped by @ref document.
  void restore(
    TfMode mode, TfList list, TfRotation rotation, const std::string & a, const std::string & b);

private:
  struct SlotMemory
  {
    std::string frame;
    double changed_s = -1.0;
  };

  void rebuild_rows();
  void clamp_offset();
  void show_frame(const std::string & frame);
  void toggle(const std::string & frame);
  /// Closes every frame of the tree, the ones that open expanded and the ones that were opened.
  void collapse_all();

  TfMode mode_ = TfMode::One;
  TfList list_ = TfList::Tree;
  TfRotation rotation_ = TfRotation::Rpy;
  std::string a_;
  std::string b_;
  std::set<std::string> toggled_;
  std::size_t offset_ = 0;

  TfTreeModel live_;                 ///< the model of the last call
  std::size_t total_frames_ = 0;
  TfTreeModel structure_;            ///< the model the rows were made from
  std::uint64_t structure_version_ = 0;
  double structure_applied_s_ = -1.0;
  bool structure_valid_ = false;
  bool dirty_ = false;
  std::vector<TfRow> rows_;          ///< every row of the list
  double first_data_s_ = -1.0;

  SlotMemory slots_[ar_tf::kRowSlots];
  qar_ui_model::UiValue document_;
  bool published_once_ = false;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TF_PAGE_HPP_
