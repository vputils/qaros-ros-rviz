// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_UI_MODEL__UI_MODEL_HPP_
#define QAR_UI_MODEL__UI_MODEL_HPP_

/// @file ui_model.hpp
/// @brief Declarative widget tree for one AR panel.
///
/// A panel is a tree of @ref Widget: containers (panel, section, row, column)
/// and leaves (displays and controls). Every leaf that shows or edits data
/// carries a BINDING — a dotted path (see type_description.hpp) into the
/// panel's single data document, a @ref UiValue that the server keeps current
/// over the wire protocol. Controls that do something carry an ACTION id, an
/// opaque string the server maps to a ROS publish / service call / action goal.
///
/// The model is deliberately one flat struct with a type tag rather than a
/// class hierarchy: it has to be serialized to JSON for the page's runtime,
/// diffed in tests, and built by generators that are easier to write
/// against fields than against virtual methods. @ref validate is what keeps a
/// fat struct honest — every type-specific rule lives there, and a generated
/// model that breaks one fails in a test, not in a headset.
///
/// Widget ids are stable, unique per panel and restricted to
/// `[A-Za-z_][A-Za-z0-9_.-]*`: they become DOM ids and wire identifiers.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_value.hpp"

namespace qar_ui_model
{

enum class WidgetType : std::uint8_t
{
  Panel = 0,     ///< Root only. label = title, description = subtitle.
  Section,       ///< Titled group.
  Row,           ///< Children laid out horizontally (wrapping).
  Column,        ///< Children laid out vertically.
  Label,         ///< Static text.
  ValueDisplay,  ///< Read-only scalar with unit and precision.
  NumberInput,   ///< Editable number: stepper buttons + keyboard field.
  TextInput,     ///< Editable string with an explicit send.
  Toggle,        ///< Editable bool.
  Slider,        ///< Editable number within [min, max].
  Choice,        ///< One of N values, shown as large segmented buttons.
  Button,        ///< Fires an action, optionally with a payload.
  Vector3,       ///< {x, y, z} display or input.
  Quaternion,    ///< {x, y, z, w} display or input, with roll/pitch/yaw.
  Table,         ///< Array of rows, paged.
  Gauge,         ///< Number within [min, max] as a bar, colored by rules.
  StatusLight,   ///< Value -> (level, text) via rules.
  TimeSeries,    ///< Scrolling line chart of a number.
  Image,         ///< Bound string URL (data: or http(s):).
  JsonInspector, ///< Pretty-printed subtree; empty binding = whole document.
  Animation,     ///< Pre-drawn SVG frames stepped by a timer. Carries data, no binding.
  Frame,         ///< An embedded page (iframe) whose address, readiness and wait text are bound.
  ListPicker     ///< Editable string chosen from a list that the document holds; no keyboard.
};

/// @brief Wire/CSS spelling: "panel", "section", ..., "json", "listpicker".
const char * to_string(WidgetType type);
bool widget_type_from_string(std::string_view text, WidgetType & out_type);

bool is_container(WidgetType type);  ///< Panel, Section, Row, Column
bool is_input(WidgetType type);      ///< The editable kinds.
bool is_bindable(WidgetType type);   ///< Everything but containers, Label, Animation and Frame.

enum class StatusLevel : std::uint8_t
{
  Neutral = 0,
  Ok,
  Warning,
  Error,
  Stale
};
const char * to_string(StatusLevel level);
bool status_level_from_string(std::string_view text, StatusLevel & out_level);

/// @brief One option of a Choice.
struct ChoiceOption
{
  std::string label;
  UiValue value;
};

/// @brief Maps a value to a status level. `equals` matches exactly (Null =
/// unused); otherwise a numeric value must satisfy min <= v <= max (each
/// optional). Rules are tried in order; the first match wins.
struct StatusRule
{
  UiValue equals;
  std::optional<double> min;
  std::optional<double> max;
  StatusLevel level = StatusLevel::Neutral;
  std::string text;  ///< Shown next to the light; empty = the value itself.
};

/// @brief One column of a Table. `path` is relative to the row element; empty
/// means the row value itself (an array of scalars).
struct TableColumn
{
  std::string header;
  std::string path;
  std::string unit;
  std::optional<int> precision;
};

enum class QuaternionDisplay : std::uint8_t
{
  Both = 0,    ///< x y z w and roll/pitch/yaw.
  Quaternion,
  Euler
};
const char * to_string(QuaternionDisplay display);
bool quaternion_display_from_string(std::string_view text, QuaternionDisplay & out);

/// @brief The drawing primitives of one @ref Animation frame, in a view box of
/// @ref kAnimationWidth x @ref kAnimationHeight.
enum class AnimationShapeKind : std::uint8_t
{
  Line = 0,  ///< coords: x1 y1 x2 y2
  Polyline,  ///< coords: x y pairs, 2 to 16 points
  Circle,    ///< coords: cx cy r
  Rect,      ///< coords: x y width height
  Text       ///< coords: x y; `text` is the string
};
/// "line", "polyline", "circle", "rect", "text"
const char * to_string(AnimationShapeKind kind);
bool animation_shape_kind_from_string(std::string_view text, AnimationShapeKind & out);

/// @brief The colour of a shape: a theme colour, never a value of its own.
enum class AnimationInk : std::uint8_t
{
  Ink = 0,  ///< the text colour
  Accent,
  Muted,
  A,        ///< the first of two compared things (the accent colour)
  B,        ///< the second of two compared things (the warning colour)
  Warn
};
/// "ink", "accent", "muted", "a", "b", "warn"
const char * to_string(AnimationInk ink);
bool animation_ink_from_string(std::string_view text, AnimationInk & out);

constexpr double kAnimationWidth = 400.0;   ///< view box of an Animation, design px
constexpr double kAnimationHeight = 224.0;
constexpr std::size_t kAnimationMaxFrames = 16;
constexpr std::size_t kAnimationMaxShapes = 16;     ///< per frame
constexpr std::size_t kAnimationMaxCaptionBytes = 80;
constexpr std::size_t kAnimationMaxTextBytes = 24;  ///< of one Text shape

struct AnimationShape
{
  AnimationShapeKind kind = AnimationShapeKind::Line;
  AnimationInk ink = AnimationInk::Ink;
  bool filled = false;  ///< Polyline, Circle, Rect: filled with the ink colour.
  std::vector<double> coords;
  std::string text;     ///< Text only.
};

struct AnimationFrame
{
  std::vector<AnimationShape> shapes;
  std::string caption;  ///< The step line shown while this frame is on.
};

struct Widget
{
  std::string id;
  WidgetType type = WidgetType::Label;
  std::string label;
  std::string description;  ///< Subtitle (Panel/Section) or help text (leaves).
  std::string binding;      ///< Dotted path into the data document. See is_bindable.
  /// The caption, or for a Button its text, taken from the data document once the path holds
  /// a string; until then `label` or the humanized binding is shown. Empty means static. Every
  /// widget that has a caption honours it, and so does Button. The JSON key is "labelBind".
  std::string label_binding;
  /// The widget is shown only while the path holds `true`, and starts hidden. Empty means
  /// always shown. Every widget type honours it, containers included. The JSON key is
  /// "showBind".
  std::string visible_binding;
  /// With a visibility binding: the widget is shown while the path holds exactly this scalar
  /// (a bool, a number or a string) instead of `true`. Null = the `true` rule. The JSON key is
  /// "showEq".
  UiValue visible_equals;
  /// A second line of small text under (or after) the caption, taken from the document once the
  /// path holds a string; Toggle, Button, Value and StatusLight. The JSON key is "detailBind".
  std::string detail_binding;
  /// Button, Toggle: the widget reads as selected while the path holds `true` (data-qar-active
  /// "1") or a short word (`a`, `b`: the two colours of a comparison); the word itself is the
  /// value of the attribute. The JSON key is "activeBind".
  std::string active_binding;
  /// Row, Button: the indent level 0..6 from the document (28 design px a level). The JSON key
  /// is "indentBind".
  std::string indent_binding;
  /// Button, Toggle, Choice: the widget is inert and dimmed while the path holds `false`. The JSON
  /// key is "enabledBind".
  std::string enabled_binding;
  std::string unit;
  std::optional<double> min;
  std::optional<double> max;
  std::optional<double> step;
  std::optional<int> precision;  ///< Decimals shown. Default: 3 for floats.
  bool editable = false;         ///< Honoured by is_input types only.
  std::string action;            ///< Sent with control events. Required for Button.
  UiValue payload;               ///< Button: sent as the event value.
  bool confirm = false;          ///< Button: press twice within a short window.
  bool integer = false;          ///< NumberInput/Slider: integer semantics.
  /// Toggle: the caption sits inside the switch, so the widget is one touch target high. Value:
  /// the caption and the readout share one line of small text. Button: one touch target high,
  /// without the line that acknowledges a press. Choice, StatusLight: no caption row. TimeSeries:
  /// no caption row, because a folding header above it carries the title. Other types ignore
  /// it. The JSON key is "compact".
  bool compact = false;
  /// Row: 2 or 3 children of equal width on one line (0 = wrap as before). The JSON key is
  /// "cols".
  int cols = 0;
  /// A child of a Row: its share, 1 to 8, of the width of the row, which then stays on one line
  /// and divides its width by the shares of its children (0 = no share; a child without one
  /// takes share 1 in such a row). The JSON key is "weight".
  int weight = 0;
  /// Column: at least this many touch-target rows high (1 to 6, the touch gap between them), even
  /// when every child is hidden, so that what stands below it does not move. The JSON key is
  /// "minRows".
  int min_rows = 0;
  /// Column, Section: the container is the one part of the page that pages inside its own box
  /// while the rest of the page stays fixed. At most one per page. The JSON key is "scrollHost".
  bool scroll_host = false;
  /// Frame: the path of the page to embed, from the document. Only an address of this server
  /// (`/p/<32 hex digits>/...`) is loaded; anything else leaves the frame on `about:blank`. The
  /// JSON key is "srcBind".
  std::string src_binding;
  /// Frame: the frame is shown while the path holds `true`; until then it is invisible and the
  /// waiting text stands over its area. Empty = ready as soon as it has an address. The JSON key
  /// is "readyBind".
  std::string ready_binding;
  /// Frame: the waiting text, from the document while the frame is not ready. The JSON key is
  /// "loadingBind".
  std::string loading_binding;
  /// Column, Row, Section: a notice block. "warn" draws a bar in the warning colour at the left
  /// edge; its first three children stand as title, line and hint. "pad" makes the buttons below
  /// it two touch targets high, with the glyph over the word (a direction pad). Empty = a plain
  /// container. The JSON key is "tone".
  std::string tone;
  /// Button: a glyph before the caption, one of `up`, `down`, `left`, `right`, `turn-left`,
  /// `turn-right` (drawn as an HTML entity) or `curve-left`, `curve-right` (a lightly curved
  /// forward arrow, drawn as an inline SVG in the colour of the text). No image file is loaded.
  /// Empty = none. The JSON key is "icon".
  std::string icon;
  /// Column, Section: the container opens and closes on a tap of a caret header that shows the
  /// label; "open" starts it unfolded, "closed" folded, empty = no header. The state lives in
  /// the page only. The JSON key is "collapse".
  std::string collapse;
  /// Animation: the frames, one group of shapes each, stepped by one timer of the page.
  std::vector<AnimationFrame> frames;
  int frame_ms = 250;       ///< Animation: how long one frame stands.
  int hold_last_ms = 500;   ///< Animation: how much longer the last frame stands.
  /// NumberInput, Vector3, Quaternion: false draws the value as a readout between the - and +
  /// buttons, with no field that could take focus and summon a keyboard. A Slider has no field
  /// either way. The JSON key is "typedEntry" and is written only when false.
  bool typed_entry = true;
  /// Vector3, Quaternion (editable): every component is a slider with - and + buttons and a
  /// readout instead of a stepper. A Vector3 uses min, max and step; a Quaternion offers roll,
  /// pitch and yaw from -180 to 180 degrees in steps of `step` (5 when absent). The JSON key is
  /// "sliderComponents".
  bool slider_components = false;
  /// ListPicker: the path of the array of strings the value is chosen from. The JSON key is
  /// "optionsBind".
  std::string options_binding;
  /// ListPicker: the line shown while the list is empty (default "Nothing to choose from") and
  /// the mark after a current value that the list does not hold (default "(not in list)"). The
  /// JSON keys are "emptyText" and "unlistedText".
  std::string empty_text;
  std::string unlisted_text;
  std::optional<std::size_t> max_length;   ///< TextInput.
  std::vector<ChoiceOption> choices;       ///< Choice.
  std::vector<TableColumn> columns;        ///< Table.
  std::size_t max_rows = 0;                ///< Table page size; 0 = theme default.
  std::vector<StatusRule> rules;           ///< StatusLight, Gauge.
  double window_seconds = 30.0;            ///< TimeSeries.
  std::size_t max_points = 600;            ///< TimeSeries.
  std::vector<std::string> components;     ///< Vector3; empty = x, y, z.
  QuaternionDisplay quaternion_display = QuaternionDisplay::Both;
  std::vector<Widget> children;            ///< Containers only.

  // Chainable setters, for generators and tests.
  Widget & with_binding(std::string path);
  Widget & with_label_binding(std::string path);
  Widget & with_visible_binding(std::string path);
  /// Visible while the path of @ref visible_binding holds @p value (see @ref visible_equals).
  Widget & with_visible_equals(UiValue value);
  Widget & with_detail_binding(std::string path);
  Widget & with_active_binding(std::string path);
  Widget & with_indent_binding(std::string path);
  Widget & with_enabled_binding(std::string path);
  Widget & with_cols(int count);
  Widget & with_weight(int share);
  Widget & with_min_rows(int rows);
  Widget & with_scroll_host(bool value = true);
  Widget & with_src_binding(std::string path);
  Widget & with_ready_binding(std::string path);
  Widget & with_loading_binding(std::string path);
  Widget & with_tone(std::string name);
  Widget & with_icon(std::string name);
  Widget & with_collapse(std::string state);
  Widget & with_label(std::string text);
  Widget & with_description(std::string text);
  Widget & with_unit(std::string text);
  Widget & with_range(double min_value, double max_value);
  Widget & with_step(double step_value);
  Widget & with_precision(int decimals);
  Widget & with_editable(bool value);
  Widget & with_action(std::string action_id);
  Widget & with_payload(UiValue value);
  Widget & with_confirm(bool value = true);
  Widget & with_integer(bool value = true);
  Widget & with_compact(bool value = true);
  Widget & with_typed_entry(bool value);
  Widget & with_slider_components(bool value = true);
  Widget & with_options_binding(std::string path);
  Widget & with_empty_text(std::string text);
  Widget & with_unlisted_text(std::string text);
  Widget & with_rule(StatusRule rule);
  Widget & with_choice(std::string label, UiValue value);
  Widget & with_column(TableColumn column);
  Widget & add(Widget child);

  /// label, else the humanized last binding segment, else the id.
  std::string display_label() const;
};

/// @brief Factories with the right defaults per type (inputs start editable).
namespace widgets
{
Widget panel(std::string id, std::string title);
Widget section(std::string id, std::string label);
Widget row(std::string id);
Widget column(std::string id);
Widget label(std::string id, std::string text);
Widget value(std::string id, std::string binding, std::string label = {});
Widget number(std::string id, std::string binding, std::string label = {});
Widget text_input(std::string id, std::string binding, std::string label = {});
Widget toggle(std::string id, std::string binding, std::string label = {});
Widget slider(std::string id, std::string binding, std::string label, double min, double max);
Widget choice(std::string id, std::string binding, std::string label, std::vector<ChoiceOption> options);
Widget button(std::string id, std::string label, std::string action);
Widget vector3(std::string id, std::string binding, std::string label = {});
Widget quaternion(std::string id, std::string binding, std::string label = {});
Widget table(std::string id, std::string binding, std::string label, std::vector<TableColumn> columns);
Widget gauge(std::string id, std::string binding, std::string label, double min, double max);
Widget status_light(std::string id, std::string binding, std::string label = {});
Widget time_series(std::string id, std::string binding, std::string label = {});
Widget image(std::string id, std::string binding, std::string label = {});
Widget json_inspector(std::string id, std::string binding = {});
Widget animation(std::string id, std::vector<AnimationFrame> frames);
/// An embedded page; @p src_binding is the path of its address in the data document.
Widget frame(std::string id, std::string title, std::string src_binding);
/// A string chosen from the array of strings at @p options_binding.
Widget list_picker(
  std::string id, std::string binding, std::string label, std::string options_binding);
}  // namespace widgets

/// @brief One panel: the widget tree plus the data it starts with.
struct UiModel
{
  /// Serialized-shape version, bumped when the JSON layout of this struct
  /// changes incompatibly. Independent of the wire protocol version.
  static constexpr int kModelVersion = 1;

  Widget root;            ///< Must be a Panel; the only Panel in the tree.
  UiValue initial_data;   ///< Rendered into the page so it is never blank. May be Null.
  UiValue metadata;       ///< Free-form: topic names, type names, generator info.

  const Widget * find(std::string_view id) const;
  Widget * find(std::string_view id);
};

/// @brief Widget traversal: depth-first, children in order.
using WidgetVisitor =
  std::function<WalkControl(const Widget & widget, const Widget * parent, std::size_t depth)>;
bool walk_widgets(const Widget & root, const WidgetVisitor & visitor);

/// @brief Ids are `[A-Za-z_][A-Za-z0-9_.-]*`, at most 128 bytes.
bool is_valid_widget_id(std::string_view id);

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

enum class ProblemSeverity
{
  Warning,  ///< Renders, but probably not what was meant.
  Error     ///< Refused by the renderer.
};
const char * to_string(ProblemSeverity severity);

struct UiProblem
{
  ProblemSeverity severity = ProblemSeverity::Error;
  std::string widget_id;  ///< Empty for model-level problems.
  std::string message;
};

/// @brief Every structural rule, plus binding/kind checks against @p schema
/// when one is given (the data document's description; nullptr = syntax only).
std::vector<UiProblem> validate(const UiModel & model, const MessageDescription * schema = nullptr);

/// @brief No Error-severity problems.
bool is_valid(const std::vector<UiProblem> & problems);

// ---------------------------------------------------------------------------
// Serialization (the shape the page runtime reads)
// ---------------------------------------------------------------------------

UiValue to_value(const Widget & widget);
UiValue to_value(const UiModel & model);
bool from_value(const UiValue & value, Widget & out_widget, std::string & out_error);
bool from_value(const UiValue & value, UiModel & out_model, std::string & out_error);

}  // namespace qar_ui_model

#endif  // QAR_UI_MODEL__UI_MODEL_HPP_
