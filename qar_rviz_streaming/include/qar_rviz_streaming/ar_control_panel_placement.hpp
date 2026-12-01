// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_PLACEMENT_HPP_
#define QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_PLACEMENT_HPP_

/// @file ar_control_panel_placement.hpp
/// @brief Where the AR control panel goes and for whom it is created. Pure: no GUI toolkit and no
/// ROS client library.
///
/// ## The pose
///
/// A render sender bound to an app volume reports the two eye poses of every frame in app
/// content space. @ref head_from_eye_poses turns them into the head position (the midpoint of
/// the eyes) and the gaze (the left eye's forward axis) in room space, through the live scene
/// placement. @ref place_in_front_of then puts the panel `distance_m` ahead of the head along
/// the gaze flattened onto the horizontal plane, `right_m` to the right of it, and its top edge
/// `top_below_eyes_m` below the eyes. The panel is turned about the vertical axis only, so that
/// it stands upright, and it faces the head.
///
/// ## The orientation convention
///
/// The pose of a QarOS panel is the midpoint of its top edge. In panel space +X runs along the
/// top edge to the viewer's left, +Y runs up and the front normal is -Z, pointing at the
/// viewer. A panel that faces a viewer therefore has its local -Z axis along the horizontal
/// direction from the panel to the viewer. A pose with the identity orientation shows its front
/// to a viewer that stands on its negative-Z side.
///
/// @ref ControlPanelPlacementParams::flip_facing turns the yaw by 180 degrees. It exists for
/// the case that a panel shows its back in a headset: the host reads it from a variable, so
/// the fix needs a restart and no rebuild.
///
/// ## The policy
///
/// @ref ControlPanelPlacementPolicy decides, from the peers that have a render stream, when an
/// instance of the panel is created and for whom. It makes no QarOS call itself.
///
///  * Per-peer mode (the default): every peer that has a render stream gets its own instance,
///    visible to that peer only, when its first eye poses are known. A session without a peer
///    has no instance.
///  * Shared mode: ONE instance, visible to every peer, is created at the first eye poses of
///    any peer and placed in front of that peer. When `pose_wait_s` pass after the session
///    started without a pose, it is created at @ref fallback_control_panel_pose instead. Later
///    peers get nothing more.
///
/// In both modes an instance key is created at most once per session and nothing is ever moved.
/// An instance of a peer whose stream closes is reported as hidden and, when the stream
/// returns, as shown again.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "qar_ar_core/qar_streaming_c.hpp"   // QarPose, QarVector3, QarPeerId
#include "qar_ar_core/spatial_frames.hpp"    // ScenePlacement, scene_*_to_room

namespace qar_rviz_streaming
{

struct ControlPanelPlacementParams
{
  float distance_m = 1.0f;         ///< ahead of the head, along the flattened gaze
  float right_m = 0.35f;           ///< to the right of the gaze
  float top_below_eyes_m = 0.10f;  ///< the top edge of the panel is this far below the eyes
  bool flip_facing = false;        ///< turn the yaw by 180 degrees
};

/// The default height of the top edge of the fallback pose, in metres.
constexpr float kFallbackControlPanelTopM = 1.5f;

/// ## The circle of the Topics panel and the pop-outs
///
/// The panels of the Topics group stand on the circle round the head of the anchor person, each
/// turned to face the head: the same placement as the control panel with the distance and the
/// offset to the right taken from the azimuth. The control panel itself stays at distance 1.0 and
/// offset 0.35, which is the circle's radius at 19 degrees.
constexpr double kLayoutRadiusM = 1.06;
constexpr double kLayoutTopBelowEyesM = 0.10;
/// The step between neighbouring panels when there is no head pose, in metres: the panel width
/// of 0.55 m and a gap.
constexpr float kFallbackLayoutStepM = 0.63f;

/// The parameters of @ref place_in_front_of for a panel at @p azimuth_deg (positive = to the right
/// of the gaze) on the circle of radius @p radius_m: the distance ahead is `radius cos(azimuth)`,
/// the offset to the right `radius sin(azimuth)`.
ControlPanelPlacementParams circle_params(
  double azimuth_deg, double radius_m = kLayoutRadiusM,
  double top_below_eyes_m = kLayoutTopBelowEyesM);

/// One place of the circle.
struct ArLayoutSlot
{
  const char * name;     ///< "topics", "ring1" .. "ring4"
  double azimuth_deg;
};

/// The five places in the order Topics panel, pop-out 1, 2, 3, 4: azimuths -30, -62, 52, -94, 84.
const std::array<ArLayoutSlot, 5> & ar_layout_slots();

/// The pose of place @p slot (an index of @ref ar_layout_slots; another index gives the first)
/// when no head pose is known: the fallback pose of the control panel moved along x in steps of
/// @ref kFallbackLayoutStepM, the Topics panel one step to the left of it, then pop-outs 1 and 3
/// two and three steps to the left, pop-outs 2 and 4 one and two steps to the right. Not rotated.
QarPose fallback_layout_pose(std::size_t slot, float top_y = kFallbackControlPanelTopM);

/// ## The places of the pop-outs
///
/// A pop-out stands in the plane of the Topics panel: the same orientation and height, shifted
/// along the panel's own +X axis, which runs along the top edge to the left of a viewer who faces
/// the panel (see the orientation convention above). Step k (1 .. @ref kPopoutSteps) is k times
/// the width of the Topics panel plus @ref kPopoutGapM to the left of it.
/// One step for every pop-out panel the ring can hold.
constexpr int kPopoutSteps = 12;
constexpr float kPopoutGapM = 0.05f;

/// The sign of the direction in which the pop-outs are laid, along the +X axis of the Topics
/// panel's space: +1 is +X, -1 is -X. With a viewer position the pop-outs lie on the viewer's left
/// as it faces the panel: when the panel's -Z axis points at the viewer (dot product of -Z in room
/// space and the vector from the panel to the viewer is positive) the left is +X, otherwise the
/// panel is turned half a turn and the left is -X. Without a viewer the left is +X, as the
/// orientation convention above says.
double popout_left_sign(const QarPose & topics_pose, const std::optional<QarVector3> & viewer);

/// The step a pop-out takes when the steps in @p occupied_steps (numbers 1 .. kPopoutSteps) are
/// taken by pop-outs on show: one more than the left-most of them, and when that would exceed
/// @ref kPopoutSteps the first free step counting from the Topics panel. With no free step, the
/// last one.
int popout_step(const std::vector<int> & occupied_steps);

/// @brief The pose of the pop-out that takes the step @ref popout_step chooses for
/// @p occupied_steps, in the plane of a Topics panel at @p topics_pose of size @p topics_size.
/// @p viewer is the position of the head the pop-outs are laid out for (see
/// @ref popout_left_sign); @p left_sign receives the sign that was used.
/// @param[out] chosen_step The step, when not null.
QarPose popout_place(
  const QarPose & topics_pose, const QarGuiPanelSize & topics_size,
  const std::vector<int> & occupied_steps, int * chosen_step = nullptr,
  const std::optional<QarVector3> & viewer = std::nullopt, double * left_sign = nullptr);

/// ## A panel beside another one, as a head sees it
///
/// The panels of the Topics group stand side by side on the horizontal circle round the head of
/// the person who asked for them, each turned to face that head. "Left" is the head's left: the
/// direction `up x (reference - head)`, whatever the axes of the reference panel are.
enum class BesideSide : std::uint8_t { Left = 0, Right };

/// The gap between two panels that stand side by side, in metres.
constexpr double kBesideGapM = 0.05;

/// @brief The pose of a panel of width @p width_m that stands beside @p reference, a panel of
/// width @p reference_width_m, on the circle round @p head that passes through the top centre of
/// the reference.
///
/// The new panel's top centre is turned `(reference_width / 2 + gap + width / 2) / r` radians
/// round the head to the head's @p side, where r is the horizontal distance of the reference's top
/// centre from the head (the turn is at most a quarter circle); its top edge is level with the
/// reference's; it stands upright and faces the head (its -Z axis points at the head, as
/// @ref place_in_front_of makes it). The ground rule (keep_above_ground) is left to the caller.
/// @return false (and @p out unchanged) for a number that is not finite, a width that is not
/// positive and a head within 5 cm of the reference's vertical axis.
bool place_beside(
  const QarVector3 & head, const QarPose & reference, double reference_width_m, double width_m,
  BesideSide side, QarPose & out, double gap_m = kBesideGapM);

/// @brief The angle in degrees, round the vertical axis through @p head, from the direction to
/// @p from to the direction to @p to; positive when @p to is on the head's left of @p from. 0 for
/// a number that is not finite or a point on the head's axis.
double left_angle_deg(const QarVector3 & head, const QarVector3 & from, const QarVector3 & to);

/// The yaw of a pose that is turned about the vertical axis only, in degrees from -180 to 180;
/// for the log.
double yaw_degrees(const QarPose & pose);

/// ## Who pressed
///
/// The person a pop-out is placed for is found from three kinds of evidence, in this order: a
/// gesture on the panel shortly before the press, a gaze that points at the panel, the nearest
/// head.
enum class PresserSource : std::uint8_t { None = 0, Gesture, Gaze, Nearest };
/// "none", "gesture", "gaze", "nearest"
const char * to_string(PresserSource source);

/// How long before the press a gesture still counts: 600 ms.
constexpr double kPresserGestureWindowS = 0.6;
/// A gaze that makes an angle smaller than this with the direction to the panel points at it.
constexpr double kPresserGazeLimitDeg = 35.0;

struct PresserCandidate
{
  QarPeerId peer{};
  QarVector3 head{};                       ///< room space
  std::optional<QarVector3> gaze;          ///< room space, a direction; none when unknown
  std::optional<double> last_gesture_s;    ///< when its newest gesture on the panel was made
};

struct PresserChoice
{
  int index = -1;                          ///< into the candidates, or -1 when there is none
  PresserSource source = PresserSource::None;
};

/// @brief The candidate that pressed a button of the panel at @p panel (room space) at
/// @p event_s: the one whose newest gesture lies within @ref kPresserGestureWindowS before the
/// event (the newest of them); else the one whose gaze makes the smallest angle with the direction
/// to the panel, below @ref kPresserGazeLimitDeg; else the nearest head. A candidate whose head is
/// not finite is never chosen.
PresserChoice choose_presser(
  const std::vector<PresserCandidate> & candidates, const QarVector3 & panel, double event_s);

/// The pose of the instance that is created without a pose: (0.7, @p top_y, -1.2), identity
/// orientation. With the default @p top_y the top edge is at a fixed height of the room.
QarPose fallback_control_panel_pose(float top_y = kFallbackControlPanelTopM);

/// @brief Head position and gaze in room space from the two eye poses of a frame.
///
/// The head is the midpoint of the eye positions, the gaze is the left eye's orientation
/// applied to (0, 0, -1); both are mapped from app content space to room space with
/// @p placement.
/// @return false for a pose with a non-finite number or a null orientation.
bool head_from_eye_poses(
  const QarPose & left_eye, const QarPose & right_eye,
  const qar_ar_core::ScenePlacement & placement,
  QarVector3 & out_head_room, QarVector3 & out_gaze_room);

/// @brief The pose of the panel for a viewer at @p head_room looking along @p gaze_room.
///
/// Yaw only; QarOS panel space (top-centre origin, -Z is the front normal and points at the
/// viewer).
/// @return false for a null or non-finite gaze and for a gaze within about 5 degrees of
/// vertical, which has no horizontal direction to place the panel along.
bool place_in_front_of(
  const QarVector3 & head_room, const QarVector3 & gaze_room,
  const ControlPanelPlacementParams & params, QarPose & out_pose);

/// One peer that has a render stream. @ref has_pose says that its eye poses are known and that
/// @ref place_in_front_of gave a pose for them, which is @ref panel_pose; it stays false while
/// the poses are unknown or the gaze is too steep to place a panel along.
struct ControlPanelPeer
{
  QarPeerId peer{};
  bool has_pose = false;
  QarPose panel_pose{};
};

/// Undecided until @ref ControlPanelPlacementPolicy::session_started, then the mode of the
/// constructor.
enum class ControlPanelMode : std::uint8_t { Undecided = 0, PerPeer, Shared };
const char * to_string(ControlPanelMode mode);  ///< "undecided", "per_peer", "shared"

/// The key of the one instance of the shared mode.
constexpr const char * kSharedControlPanelKey = "everybody";

struct ControlPanelInstanceRequest
{
  std::string instance_key;   ///< "everybody" or "peer:<32 hex>"
  bool everybody = false;     ///< UrlPanelDesc::visible_to_peers stays empty
  QarPeerId peer{};           ///< the peer the instance is for; in shared mode the peer in front
                              ///< of which it is placed (all zero when it is not placed by a pose)
  QarPose pose{};
};

struct ControlPanelVisibilityChange
{
  std::string instance_key;
  bool visible = true;
};

class ControlPanelPlacementPolicy
{
public:
  /// @param pose_wait_s Shared mode: how long after session_started the instance waits for a
  /// pose before it is created at the fallback pose. Not used in per-peer mode.
  /// @param per_peer true = one instance per peer, false = one shared instance.
  explicit ControlPanelPlacementPolicy(double pose_wait_s = 20.0, bool per_peer = true);

  /// The session is up. A second call is ignored. Before it, tick() creates nothing.
  void session_started(double now_s);

  /// Instances to create now; each key at most once per session.
  std::vector<ControlPanelInstanceRequest> tick(
    double now_s, const std::vector<ControlPanelPeer> & peers_with_streams);

  /// Per-peer instances whose peer left (hide) or came back (show) since the last call.
  std::vector<ControlPanelVisibilityChange> take_visibility_changes();

  ControlPanelMode mode() const { return mode_; }

  /// The height of the top edge of the pose an instance gets when it has no pose of a viewer:
  /// kFallbackControlPanelTopM until a caller says otherwise (for example the RViz ground plus
  /// that height). Read when the instance is created.
  void set_fallback_top_y(float top_y) { fallback_top_y_ = top_y; }
  float fallback_top_y() const { return fallback_top_y_; }

private:
  double pose_wait_s_;
  float fallback_top_y_ = kFallbackControlPanelTopM;
  bool per_peer_;
  bool started_ = false;
  double started_at_s_ = 0.0;
  ControlPanelMode mode_ = ControlPanelMode::Undecided;
  std::vector<std::string> created_;   ///< instance keys created so far
  std::vector<std::string> present_;   ///< keys of the peers that had a stream at the last tick
  std::vector<ControlPanelVisibilityChange> changes_;
};

/// "peer:" followed by the 32 lower-case hex digits of the peer id.
std::string control_panel_instance_key(const QarPeerId & peer);

/// Whether the AR panels of a peer stay shown when its 3D stream is gone. While the 3D senders
/// are held for a restarting Hub process (@p senders_held_for_hub) the list of targets is the one
/// of the Hub that ended, so the peer is presumed to come back with the new Hub; its panels stay.
/// Otherwise @p target_online_and_served decides: the target is online and served.
bool target_stays_for_panels(bool senders_held_for_hub, bool target_online_and_served);

/// @brief The peers whose 3D stream is being made again while their target stays online.
///
/// A stream closes for two reasons: the target left, or only the 3D sender was closed (the
/// runtime reported the stream closed, or the sender was recycled) and a new one is made at once.
/// The AR panels of a peer stay shown in the second case: the target is still there and served.
/// The panel lists such a peer next to the peers that have a stream, so the placement policy sees
/// it as present and hides nothing. A peer is dropped when its stream is open again or its target
/// has gone.
class RemadeStreamPeers
{
public:
  /// A stream of @p peer closed. @p target_stays: its target is still online and served.
  void stream_closed(const QarPeerId & peer, bool target_stays);

  /// A stream of @p peer is open.
  void stream_opened(const QarPeerId & peer);

  /// Drops every peer for which @p target_stays returns false.
  template<typename Predicate>
  void keep_if_target_stays(Predicate target_stays)
  {
    peers_.erase(
      std::remove_if(
        peers_.begin(), peers_.end(),
        [&target_stays](const QarPeerId & peer) {return !target_stays(peer);}),
      peers_.end());
  }

  /// The peers whose stream is being made again.
  const std::vector<QarPeerId> & peers() const {return peers_;}

  void clear() {peers_.clear();}

private:
  std::vector<QarPeerId> peers_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_PLACEMENT_HPP_
