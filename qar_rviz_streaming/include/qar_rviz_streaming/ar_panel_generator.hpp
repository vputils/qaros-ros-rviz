// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_PANEL_GENERATOR_HPP_
#define QAR_RVIZ_STREAMING__AR_PANEL_GENERATOR_HPP_

/// @file ar_panel_generator.hpp
/// @brief Schema -> `UiModel`: the seam between an introspected ROS type and the
/// AR panel that shows and drives it.
///
/// **This is where the semantic templates plug in.** The panel never builds a
/// widget tree itself: it fills a @ref PanelGenerationRequest and hands it to a
/// @ref PanelTemplateRegistry, which picks the best-scoring @ref IPanelTemplate
/// and falls back to @ref GenericFormTemplate — the straightforward
/// field-by-field form. A semantic template ("this is a Twist, give it
/// a joystick"; "this is a BatteryState, give it a gauge") is an
/// `IPanelTemplate` registered ahead of the fallback (ar_semantic_templates.hpp),
/// and nothing else changes: the action ids, the document layout and the
/// control routing are all fixed here, so a template only decides LAYOUT.
///
/// Pure C++17 + `qar_ui_model`. No Qt, no rclcpp — the generation rules are the
/// part with the edge cases, so they are unit-tested without a graph.

#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_model.hpp"

#include "qar_rviz_streaming/ar_ros_entity.hpp"

namespace qar_rviz_streaming
{

/// @brief The action ids every template emits and @ref ArControlRouter maps.
///
/// A control event carries an opaque action string; making that string a small
/// closed vocabulary (rather than "whatever the widget id was") is what lets the
/// router be a pure function of (model, schema, event) and lets a semantic
/// template stay layout-only.
namespace ar_actions
{
constexpr const char * kSetField = "ros.set";        ///< Stage one field of the outbound message.
constexpr const char * kPublish = "ros.publish";     ///< Publish the staged message to the topic.
constexpr const char * kCall = "ros.call";           ///< Call the service with the staged request.
constexpr const char * kSendGoal = "ros.send_goal";  ///< Send the staged goal.
constexpr const char * kCancelGoal = "ros.cancel_goal";  ///< Cancel the goal in flight.

/// @brief Open this Image/CompressedImage topic as its own streamed AR video
/// panel. The first HOST-side action: it performs no ROS operation (no
/// publish, no call, no goal), carries no payload and lives in the `ar.`
/// namespace rather than `ros.` precisely to flag that difference at a
/// glance. `ArControlRouter::route` accepts it only for a topic entity whose
/// type is `sensor_msgs/msg/Image` or `sensor_msgs/msg/CompressedImage`; the
/// host executes it in `QarStreamingPanel::openVideoPanel`. See
/// docs/ARCHITECTURE.md, "Video pipeline".
constexpr const char * kOpenVideo = "ar.open_video";

/// @brief One timed motion of a velocity topic from a direction button of the page. The button
/// carries its own direction word (see @ref ar_jog) as its payload and `ArControlRouter::route`
/// accepts only that word, for a Topic page, from a Button that declares this action. The router
/// stages nothing; the host builds the message from the draft and the speed row and times the
/// motion.
constexpr const char * kJog = "ros.jog";
}  // namespace ar_actions

/// @brief The direction words of a jog button (its payload and the `value` the router returns).
/// Forward and strafe-left are positive on `linear.x` and `linear.y`, turn-left is positive on
/// `angular.z`; back, strafe-right and turn-right are the negatives. A curve is forward at the
/// forward speed with half the turn rate on `angular.z` (left positive).
namespace ar_jog
{
constexpr const char * kForward = "forward";
constexpr const char * kBack = "back";
constexpr const char * kTurnLeft = "turn_left";
constexpr const char * kTurnRight = "turn_right";
constexpr const char * kStrafeLeft = "strafe_left";
constexpr const char * kStrafeRight = "strafe_right";
constexpr const char * kCurveLeft = "curve_left";
constexpr const char * kCurveRight = "curve_right";
}  // namespace ar_jog

/// @brief True for one of the eight direction words of @ref ar_jog.
bool is_jog_direction(std::string_view word);

/// @brief One row of the speed table of a jog pad: the speeds that a direction button sends.
struct JogSpeed
{
  std::string name;   ///< The page option word: "slow", "normal" or "fast".
  std::string label;  ///< What the chip says.
  double forward = 0.0;  ///< m/s on `linear.x` for forward and back.
  double strafe = 0.0;   ///< m/s on `linear.y` for strafe left and right.
  double turn = 0.0;     ///< rad/s on `angular.z` for turn left and right.
};

/// @brief The speed table of a page that has a jog pad; empty for every other page.
struct JogTable
{
  /// Where the Twist stands in the draft: "" for a Twist, "twist" for a TwistStamped.
  std::string prefix;
  /// The row used while the document holds no valid word (a page starts on it).
  std::string default_speed;
  std::vector<JogSpeed> speeds;

  bool empty() const { return speeds.empty(); }
  /// The row called @p name, or nullptr.
  const JogSpeed * find(std::string_view name) const;
  /// The row called @p name, else the default row, else the first one; nullptr when empty.
  const JogSpeed * find_or_default(std::string_view name) const;
};

/// @brief Top-level keys of a panel's single data document.
///
/// A panel binds against ONE document (docs/ARCHITECTURE.md,
/// "Data and control flow"), so a service's request and response — and an
/// action's goal, feedback, result and status — are sections of one synthetic
/// root. `draft`/`request`/`goal` are the only writable ones; everything else
/// is what ROS told us.
namespace ar_doc
{
constexpr const char * kMessage = "msg";     ///< Topic: the latest received message.
constexpr const char * kDraft = "draft";     ///< Topic: the message being composed.
constexpr const char * kRequest = "request";
constexpr const char * kResponse = "response";
constexpr const char * kGoal = "goal";
constexpr const char * kFeedback = "feedback";
constexpr const char * kResult = "result";
constexpr const char * kStatus = "status";   ///< Action: goal status as text.
/// What the host offers a page to choose from (not a ROS message, never written by a page):
/// `options.frames` is the array of frame names that a frame picker lists. The section exists
/// for a writable topic, a service and an action whose message has a frame field, and for a page
/// whose template declares a message that the page sends by itself.
constexpr const char * kOptions = "options";
constexpr const char * kFrames = "frames";   ///< Member of kOptions.
/// Member of kOptions, a bool: the switch of the message that the page sends by itself. The one
/// member of kOptions that a page writes (see @ref is_page_option_binding).
constexpr const char * kAutoSend = "auto_send";
/// Member of kOptions, a string: the speed word of the jog pad ("slow", "normal" or "fast"; empty
/// until the first pick). Written by a Choice of the page; the page does not persist it.
constexpr const char * kJogSpeed = "jog_speed";
}  // namespace ar_doc

/// @brief True for the document sections a control event may write.
bool is_writable_document_section(std::string_view key);

/// @brief True for the bindings outside those sections that a control event may write:
/// `options.auto_send`, the switch of the page for the message it sends by itself, and
/// `options.jog_speed`, the speed word of its jog pad.
bool is_page_option_binding(std::string_view binding);

/// @brief `frame_id`, `child_frame_id` or a name ending in `_frame_id`. The one test of the page
/// generator and of the write rule (inline: the rule is compiled without the generator).
inline bool is_frame_field_name(std::string_view name)
{
  constexpr std::string_view kSuffix = "frame_id";
  return name.size() >= kSuffix.size() &&
         name.compare(name.size() - kSuffix.size(), kSuffix.size(), kSuffix) == 0 &&
         (name.size() == kSuffix.size() || name[name.size() - kSuffix.size() - 1] == '_');
}

/// @brief True when @p message holds a string frame field, nested messages included (to the
/// depth the panel generator lays out).
bool has_frame_field(const qar_ui_model::MessageDescription & message);

/// @brief True when the only member of @p message is the one that rosidl adds to a message
/// without fields. Such a message carries nothing: sending it is the event.
bool is_placeholder_message(const qar_ui_model::MessageDescription & message);

/// @brief How one number is set from AR without a keyboard: a slider with - and + buttons.
struct NumberSpec
{
  double min = 0.0;
  double max = 1.0;
  double step = 1.0;
  bool integer = false;
  int precision = 0;
};

/// @brief The range of a number field of the kind @p kind: the whole range of an 8-bit kind, -1000
/// to 1000 (0 to 1000 unsigned) for the wider integers, -100 to 100 in steps of 0.1 for floats.
NumberSpec keyboard_free_number_spec(qar_ui_model::FieldKind kind);

/// @brief Positions in metres, angles in degrees, and fractions of one. Templates that know
/// better than the kind use these.
constexpr NumberSpec kSpecPosition{-20.0, 20.0, 0.05, false, 2};
constexpr NumberSpec kSpecAngleDeg{-180.0, 180.0, 5.0, false, 0};
constexpr NumberSpec kSpecFraction{0.0, 1.0, 0.05, false, 2};

/// @brief The spec of a field: the kind's, replaced by the field's own documented range (and
/// step). A range of more than kMaxSliderSteps steps gets a coarser step.
NumberSpec keyboard_free_number_spec(const qar_ui_model::FieldDescription & field);

/// @brief The most steps one slider has over its range.
constexpr double kMaxSliderSteps = 4000.0;

/// @brief A slider with - and + buttons and no field, set up from @p spec; the widget edits its
/// binding with the action `ros.set`. A kind that holds integers marks the widget integer.
qar_ui_model::Widget keyboard_free_number_widget(
  const std::string & id, const std::string & binding, const std::string & label,
  const NumberSpec & spec);

/// @brief Everything a template needs to lay out one entity.
struct PanelGenerationRequest
{
  RosEntityRef entity;

  /// Filled per kind by the caller from `qar_ros_ui::introspect_*`.
  qar_ui_model::MessageDescriptionPtr message;  ///< Topic.
  qar_ui_model::ServiceDescription service;     ///< Service.
  qar_ui_model::ActionDescription action;       ///< Action.

  /// Topic only: also generate the publish form. Off by default — a
  /// `publish:/cmd_vel` control is a robot command, and the operator opts in.
  bool writable = false;

  /// The label of the page-top switch for a message that the page sends by itself; empty = the
  /// page has none. The registry sets it from the selected template (see
  /// @ref IPanelTemplate::auto_send_label) before the schema and the page are made; a caller that
  /// makes the schema itself sets it the same way.
  std::string auto_send_label;

  /// The speed table of the jog pad; empty = the page has none. The registry sets it from the
  /// selected template (see @ref IPanelTemplate::jog_table) like @ref auto_send_label.
  JogTable jog;

  /// Caps on the generated tree. A 900-field message must not become a 900-widget
  /// page in a headset; what does not fit is reachable through a JSON inspector.
  std::size_t max_fields = 48;
  std::size_t max_depth = 4;

  /// The description the generated widgets are laid out from, per kind.
  const qar_ui_model::MessageDescription * primary() const;
  bool valid(std::string & out_error) const;
};

struct PanelGenerationResult
{
  bool ok = false;
  std::string error;
  std::string template_name;
  qar_ui_model::UiModel model;
  /// Synthetic description of the whole data document — one Message field per
  /// section. `validate(model, schema)` and @ref ArControlRouter both use it, so
  /// a binding that does not resolve fails here rather than in a headset.
  qar_ui_model::MessageDescriptionPtr document_schema;
  /// The page has the switch at its top for a message that it sends by itself (the document then
  /// holds `options.auto_send`); empty when it has none.
  std::string auto_send_label;
  /// The speed table of the page's jog pad (the document then holds `options.jog_speed`); empty
  /// when the page has no pad.
  JogTable jog;
  /// Problems from `qar_ui_model::validate`; Errors make @ref ok false.
  std::vector<qar_ui_model::UiProblem> problems;
};

/// @brief The synthetic root description of a request's data document.
/// Public because tests and the router need exactly what the generator used.
qar_ui_model::MessageDescriptionPtr make_document_schema(const PanelGenerationRequest & request);

/// @brief A layout strategy. The semantic templates implement it.
class IPanelTemplate
{
public:
  virtual ~IPanelTemplate() = default;

  /// Stable identifier recorded in the model's metadata and the exposure list.
  virtual std::string name() const = 0;

  /// How well this template fits @p request. <= 0 means "does not apply"; the
  /// registry picks the highest score and, on a tie, the earliest registered.
  /// The generic fallback scores 1, so any specific template beats it.
  virtual int match(const PanelGenerationRequest & request) const = 0;

  /// The label of the switch at the top of the page for a message that the host sends by itself
  /// when the page goes away; empty (the default) = the page sends none. Asked once per page,
  /// after the template is selected; a read-only page and a page of a service or an action
  /// answer empty.
  virtual std::string auto_send_label(const PanelGenerationRequest & request) const
  {
    (void)request;
    return {};
  }

  /// The speed table of the jog pad that the page of a writable topic carries; empty (the
  /// default) = no pad. Asked once per page, after the template is selected, like
  /// @ref auto_send_label.
  virtual JogTable jog_table(const PanelGenerationRequest & request) const
  {
    (void)request;
    return {};
  }

  /// Build the widget tree. @p schema is @ref make_document_schema's output for
  /// the same request, so a template never has to re-derive it.
  virtual bool build(
    const PanelGenerationRequest & request,
    const qar_ui_model::MessageDescription & schema,
    qar_ui_model::UiModel & out_model,
    std::string & out_error) const = 0;
};

/// @brief The generic template: one widget per field, read-only unless the
/// section is writable. Arrays become a JSON inspector rather than a guessed
/// table — deciding that `ranges[]` is a chart and `poses[]` is a table is
/// exactly the semantic judgement the semantic templates own.
class GenericFormTemplate : public IPanelTemplate
{
public:
  std::string name() const override { return "generic-form"; }
  int match(const PanelGenerationRequest & request) const override;
  bool build(
    const PanelGenerationRequest & request,
    const qar_ui_model::MessageDescription & schema,
    qar_ui_model::UiModel & out_model,
    std::string & out_error) const override;
};

/// @brief Picks a template and validates what it produced.
class PanelTemplateRegistry
{
public:
  /// Registers @ref GenericFormTemplate as the fallback.
  PanelTemplateRegistry();

  /// Later registrations do NOT displace earlier ones on a score tie, so the
  /// fallback (score 1) can never win against a real template.
  void add(std::shared_ptr<IPanelTemplate> tmpl);

  const IPanelTemplate * select(const PanelGenerationRequest & request) const;
  std::vector<std::string> template_names() const;

  /// Build + validate. A model with an Error-severity problem is refused: the
  /// panel would fail at `WebPanelServer::add_panel` anyway, and failing here
  /// names the widget.
  PanelGenerationResult generate(const PanelGenerationRequest & request) const;

private:
  std::vector<std::shared_ptr<IPanelTemplate>> templates_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_PANEL_GENERATOR_HPP_
