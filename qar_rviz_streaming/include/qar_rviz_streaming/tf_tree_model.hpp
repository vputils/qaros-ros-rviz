// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__TF_TREE_MODEL_HPP_
#define QAR_RVIZ_STREAMING__TF_TREE_MODEL_HPP_

/// @file tf_tree_model.hpp
/// @brief The tree of coordinate frames that results from everything published on `/tf` and
/// `/tf_static`, and the rows the page lists from it. Pure: standard library only, no ROS client
/// library, no GUI toolkit, no clock of its own (the caller passes the time).
///
/// ## What the model keeps
///
/// One @ref TfFrameInfo per frame name: its parent, whether its transform ever arrived on
/// `/tf` (a dynamic frame) or only on `/tf_static`, the stamp and the arrival time of its newest
/// transform and how many transforms arrived. A name that only appears as a parent is a frame
/// too; it has no transform of its own (count 0) and is a root of its tree unless a later
/// transform gives it a parent. A TF buffer does not forget a frame, and neither does the model.
/// A transform that names another parent for a known frame moves the frame and keeps its record.
/// A transform that would make a frame its own ancestor is ignored.
///
/// ## Names
///
/// A leading '/' is dropped (tf2 does the same). Names are ordered ignoring ASCII case, then by
/// their bytes, so the tree and the A-Z list read the same on every machine.
///
/// ## Rows
///
/// @ref tf_rows lists the rows the page may show, all of them; the view pages them. The tree
/// opens to depth 2: roots and their children are expanded, everything deeper is collapsed; a
/// frame whose name is in the `toggled` set stands the other way round.

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace qar_rviz_streaming
{

/// One transform as the bridge reads it from a `TransformStamped`: the pose of `child` in
/// `parent`.
struct TfTransformRecord
{
  std::string parent;
  std::string child;
  double tx = 0.0, ty = 0.0, tz = 0.0;
  double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
  std::int64_t stamp_ns = 0;   ///< header stamp
  bool is_static = false;      ///< arrived on /tf_static
  double received_s = 0.0;     ///< arrival, seconds of the caller's steady clock
};

struct TfFrameInfo
{
  std::string name;
  std::string parent;          ///< empty for a root
  bool is_static = false;      ///< transforms arrived, and only on /tf_static
  bool ever_dynamic = false;   ///< a transform arrived on /tf
  std::int64_t last_stamp_ns = 0;
  double last_received_s = 0.0;
  std::uint64_t count = 0;     ///< transforms of this frame (0 = known only as a parent)
};

/// Orders frame names ignoring ASCII case, then by bytes.
struct TfNameLess
{
  bool operator()(const std::string & a, const std::string & b) const;
};

/// A leading '/' removed.
std::string tf_normalize_name(const std::string & name);

class TfTreeModel
{
public:
  /// Records one transform. Returns false (and changes nothing) for an empty name, a frame that
  /// is its own parent and a parent that would be a descendant of the frame.
  bool apply(const TfTransformRecord & record);

  std::size_t frame_count() const { return frames_.size(); }
  /// Rises with every new frame and every changed parent, never with a transform that only
  /// refreshes a known one.
  std::uint64_t structure_version() const { return structure_version_; }

  bool contains(const std::string & frame) const;
  /// nullptr for an unknown name.
  const TfFrameInfo * find(const std::string & frame) const;

  /// The frames without a parent, in name order.
  std::vector<std::string> roots() const;
  /// The children of @p frame in name order; empty for a leaf and for an unknown name.
  std::vector<std::string> children(const std::string & frame) const;
  /// Every frame in name order.
  std::vector<std::string> names() const;
  /// The root of the tree of @p frame (the frame itself for a root); empty for an unknown name.
  std::string root_of(const std::string & frame) const;
  /// The parent first, the root last; empty for a root and for an unknown name.
  std::vector<std::string> ancestors(const std::string & frame) const;
  /// How many frames stand below @p frame.
  std::size_t descendant_count(const std::string & frame) const;
  /// 0 for a root; -1 for an unknown name.
  int depth_of(const std::string & frame) const;
  /// True when @p ancestor is on the way from @p frame to its root.
  bool is_ancestor(const std::string & ancestor, const std::string & frame) const;

  /// A copy with at most @p max_frames frames, taken tree by tree level by level (roots in name
  /// order, then their children, ...), so every kept frame keeps its parent. The version is that
  /// of this model.
  TfTreeModel limited(std::size_t max_frames) const;

private:
  struct Node
  {
    TfFrameInfo info;
    std::set<std::string, TfNameLess> children;
  };

  std::map<std::string, Node, TfNameLess> frames_;
  std::uint64_t structure_version_ = 0;
};

/// What the bridge hands the page: a copy of the model and the numbers around it.
struct TfSnapshot
{
  TfTreeModel model;               ///< at most the requested number of frames
  std::size_t total_frames = 0;    ///< frames of the bridge, beyond the copy included
  double now_s = 0.0;              ///< the clock of TfFrameInfo::last_received_s when copied
  std::uint64_t transforms = 0;    ///< transforms received since the bridge started
};

/// The frames the page lists: at most this many (the readout names the rest).
constexpr std::size_t kTfMaxFrames = 256;
/// The tree rows the page shows at once, and how far `^` and `v` move.
constexpr std::size_t kTfPageRows = 5;
constexpr std::size_t kTfTreeStep = 4;
/// Roots and frames below depth kTfOpenDepth are collapsed when the tree opens.
constexpr int kTfOpenDepth = 2;
/// The deepest indent; a deeper frame keeps it and shows its depth in front of its name.
constexpr int kTfMaxIndent = 6;
/// An age above this is shown in the tag (seconds); above kTfStaleS the frame is stale.
constexpr double kTfAgeShownS = 1.0;
constexpr double kTfStaleS = 3.0;

/// The age of the newest transform of a frame that has one and is not static; negative for any
/// other frame.
double tf_age_s(const TfFrameInfo & frame, double now_s);
/// True for a dynamic frame whose newest transform is older than @ref kTfStaleS.
bool tf_is_stale(const TfFrameInfo & frame, double now_s);
/// "static" for a frame that only ever arrived on /tf_static, "stale 12 s" (whole seconds) above
/// 3 s, the age with one decimal ("1.4 s") above 1 s, otherwise empty. A frame without a
/// transform of its own has no tag.
std::string tf_age_tag(const TfFrameInfo & frame, double now_s);

struct TfRow
{
  std::string frame;
  int depth = 0;
  int indent = 0;              ///< depth, at most kTfMaxIndent (0 in the A-Z list)
  bool has_children = false;   ///< the tree shows an expander (never in the A-Z list)
  bool expanded = false;
  std::size_t below = 0;       ///< frames below it
  std::string tag;             ///< tf_age_tag
  bool stale = false;
};

enum class TfList : std::uint8_t { Tree = 0, AZ };
/// "tree", "az"
const char * to_string(TfList list);

/// The rows of the list: the Tree depth-first in name order, the roots one after the other, a
/// frame's children only while it is expanded; the A-Z list every frame by name.
/// @p toggled holds the frames that stand the other way round than the tree opens (see above).
std::vector<TfRow> tf_rows(
  const TfTreeModel & model, TfList list, const std::set<std::string> & toggled, double now_s);

/// True when @p frame is expanded in the tree: a frame with children that is open by default and
/// not toggled, or closed by default and toggled.
bool tf_is_expanded(
  const TfTreeModel & model, const std::string & frame, const std::set<std::string> & toggled);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__TF_TREE_MODEL_HPP_
