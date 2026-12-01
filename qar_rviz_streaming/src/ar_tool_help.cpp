// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_tool_help.hpp"

#include <cmath>
#include <cstddef>
#include <utility>

namespace qar_rviz_streaming
{
namespace
{

using qar_ui_model::AnimationFrame;
using qar_ui_model::AnimationInk;
using qar_ui_model::AnimationShape;
using qar_ui_model::AnimationShapeKind;
using Ink = AnimationInk;
using Shapes = std::vector<AnimationShape>;

constexpr const char * kClassInteract = "rviz_default_plugins/Interact";
constexpr const char * kClassMoveCamera = "rviz_default_plugins/MoveCamera";
constexpr const char * kClassSelect = "rviz_default_plugins/Select";
constexpr const char * kClassFocusCamera = "rviz_default_plugins/FocusCamera";
constexpr const char * kClassMeasure = "rviz_default_plugins/Measure";
constexpr const char * kClassInitialPose = "rviz_default_plugins/SetInitialPose";
constexpr const char * kClassGoal = "rviz_default_plugins/SetGoal";
constexpr const char * kClassPoint = "rviz_default_plugins/PublishPoint";

// One frame stands half a second and the last one a second longer, so that the steps of a tool
// can be followed.
constexpr int kFrameMs = 500;
constexpr int kHoldLastMs = 1000;

// ---------------------------------------------------------------------------
// The text
// ---------------------------------------------------------------------------

std::vector<ToolHelpEntry> make_catalog()
{
  const std::vector<std::string> pick_steps = {
    "1. Choose Armed and aim the hand ray at the floor.",
    "2. Press at the spot of the pose and keep pressing.",
    "3. Drag: the arrow turns to the heading.",
    "4. Release, then press Confirm to publish the pose."};
  std::vector<ToolHelpEntry> catalog;
  catalog.push_back({kClassInteract, "interact", ToolKind::Help, {
      "Drags interactive markers (arrows and rings) in the RViz view with the mouse on the "
      "desktop.",
      "AR has no handles for them. To send a position, use Publish Point or 2D Goal Pose."}});
  catalog.push_back({kClassMoveCamera, "move", ToolKind::Help, {
      "Orbits, pans and zooms the RViz view with the mouse on the desktop.",
      "In the headset you are the camera: walk around the scene, grab it to move it and "
      "pinch to scale it.",
      "The view on the desktop does not change."}});
  catalog.push_back({kClassSelect, "select", ToolKind::Help, {
      "Selects objects in the RViz view with a click or a dragged rectangle of the mouse on "
      "the desktop.",
      "You cannot select from AR. Switch the Selection panel on in the Panels tab to read "
      "what is selected."}});
  catalog.push_back({kClassFocusCamera, "focus", ToolKind::Help, {
      "Click a point in the RViz view: it becomes the focal point and the desktop camera turns "
      "around it.",
      "It changes only the desktop view. In AR, step closer to what you want to see."}});
  catalog.push_back({kClassMeasure, "measure", ToolKind::Help, {
      "Measures a distance: click two points in the RViz view with the mouse on the desktop.",
      "From AR, open the TF tree and switch on Two frames to read the distance between two "
      "frames."}});
  catalog.push_back({kClassInitialPose, "pose", ToolKind::Controls, pick_steps});
  catalog.push_back({kClassGoal, "pose", ToolKind::Controls, pick_steps});
  catalog.push_back({kClassPoint, "point", ToolKind::Controls, {
      "1. Choose Armed and aim the hand ray at a place in the scene.",
      "2. Tap to mark the point.",
      "3. Check the point, then press Confirm to publish it."}});
  catalog.push_back({"", "still", ToolKind::Plugin, {
      "<name> is a tool of an RViz plugin. It works with the mouse on the desktop; AR has no "
      "controls for it."}});
  return catalog;
}

/// @p name, or its first 21 characters with "..." when it is longer than 24.
std::string cut_name(std::string_view name)
{
  constexpr std::size_t kMax = 24;
  std::string out;
  for (const char c : name) {
    const unsigned char u = static_cast<unsigned char>(c);
    out.push_back((u >= 0x20 && u < 0x7f) ? c : '?');
  }
  if (out.size() > kMax) {
    out = out.substr(0, kMax - 3) + "...";
  }
  return out;
}

// ---------------------------------------------------------------------------
// The pictures: small helpers that name a shape, then the frames of each animation
// ---------------------------------------------------------------------------

AnimationShape shape(AnimationShapeKind kind, std::vector<double> coords, Ink ink, bool filled)
{
  AnimationShape out;
  out.kind = kind;
  out.ink = ink;
  out.filled = filled;
  out.coords = std::move(coords);
  return out;
}

AnimationShape line(double x1, double y1, double x2, double y2, Ink ink = Ink::Ink)
{
  return shape(AnimationShapeKind::Line, {x1, y1, x2, y2}, ink, false);
}

AnimationShape circle(double cx, double cy, double r, Ink ink = Ink::Ink, bool filled = false)
{
  return shape(AnimationShapeKind::Circle, {cx, cy, r}, ink, filled);
}

AnimationShape box(double x, double y, double w, double h, Ink ink = Ink::Ink, bool filled = false)
{
  return shape(AnimationShapeKind::Rect, {x, y, w, h}, ink, filled);
}

AnimationShape poly(std::vector<double> points, Ink ink = Ink::Ink, bool filled = false)
{
  return shape(AnimationShapeKind::Polyline, std::move(points), ink, filled);
}

AnimationShape word(double x, double y, const char * text, Ink ink = Ink::Muted)
{
  AnimationShape out = shape(AnimationShapeKind::Text, {x, y}, ink, false);
  out.text = text;
  return out;
}

void append(Shapes & to, const Shapes & more)
{
  to.insert(to.end(), more.begin(), more.end());
}

AnimationFrame frame(Shapes shapes, const char * caption)
{
  AnimationFrame out;
  out.shapes = std::move(shapes);
  out.caption = caption;
  return out;
}

double rounded(double value)
{
  return static_cast<double>(std::lround(value));
}

/// The hand of the person: a circle and the wrist.
Shapes hand(double x, double y)
{
  return {circle(x, y, 9.0), line(x - 26.0, y + 12.0, x - 8.0, y + 4.0)};
}

/// The arrow from (x, y) at @p degrees (0 = right, positive = up) with the length @p length:
/// the shaft and the head.
Shapes arrow(double x, double y, double degrees, double length, Ink ink = Ink::Accent)
{
  constexpr double kPi = 3.14159265358979323846;
  const double a = degrees * kPi / 180.0;
  const double ux = std::cos(a);
  const double uy = -std::sin(a);
  const double ex = x + length * ux;
  const double ey = y + length * uy;
  const double hx = ex - 10.0 * ux;
  const double hy = ey - 10.0 * uy;
  return {
    line(x, y, rounded(ex), rounded(ey), ink),
    poly({rounded(hx - 6.0 * uy), rounded(hy + 6.0 * ux), rounded(ex), rounded(ey),
        rounded(hx + 6.0 * uy), rounded(hy - 6.0 * ux)}, ink)};
}

/// A desktop screen with its stand: the rectangle and two lines.
Shapes desktop(double x, double y, double w, double h)
{
  const double cx = x + w / 2.0;
  return {
    box(x, y, w, h, Ink::Muted),
    line(cx, y + h, cx, y + h + 12.0, Ink::Muted),
    line(cx - 36.0, y + h + 12.0, cx + 36.0, y + h + 12.0, Ink::Muted)};
}

/// The mouse pointer: a small arrow, filled.
AnimationShape cursor(double x, double y)
{
  return poly({x, y, x, y + 18.0, x + 12.0, y + 12.0, x, y}, Ink::Ink, true);
}

/// The button Confirm of the pick strip, drawn plain or highlighted.
Shapes confirm_button(bool highlighted)
{
  if (highlighted) {
    return {box(288.0, 188.0, 108.0, 32.0, Ink::Accent),
      box(292.0, 192.0, 100.0, 24.0, Ink::Accent), word(312.0, 209.0, "Confirm", Ink::Accent)};
  }
  return {box(292.0, 192.0, 100.0, 24.0, Ink::Muted), word(312.0, 209.0, "Confirm", Ink::Muted)};
}

/// A person on the floor line: head, body and legs, the feet at @p y.
Shapes figure(double x, double y)
{
  return {circle(x, y - 38.0, 7.0), line(x, y - 30.0, x, y - 12.0),
    line(x, y - 12.0, x - 6.0, y), line(x, y - 12.0, x + 6.0, y)};
}

// --- Publish Point ----------------------------------------------------------------------------

std::vector<AnimationFrame> point_frames()
{
  const double tx = 290.0;
  const double ty = 130.0;
  Shapes base = {box(230.0, 90.0, 120.0, 80.0, Ink::Muted), word(236.0, 84.0, "scene")};
  append(base, hand(50.0, 205.0));
  const auto with = [&base](Shapes extra) {
      Shapes out = base;
      append(out, extra);
      return out;
    };
  const Shapes dot = {circle(tx, ty, 6.0, Ink::A, true)};
  Shapes pressed = dot;
  pressed.push_back(line(50.0, 205.0, tx, ty, Ink::Warn));
  pressed.push_back(circle(tx, ty, 16.0, Ink::Warn));
  Shapes press_confirm = dot;
  press_confirm.push_back(line(50.0, 205.0, 342.0, 204.0, Ink::Warn));
  append(press_confirm, confirm_button(true));
  Shapes stays = dot;
  append(stays, confirm_button(true));
  Shapes done = dot;
  done.push_back(word(tx - 34.0, ty - 14.0, "published", Ink::Accent));
  append(done, confirm_button(false));
  return {
    frame(with({line(50.0, 205.0, 150.0, 110.0, Ink::Accent)}), "Aim at the place"),
    frame(with({line(50.0, 205.0, 250.0, 115.0, Ink::Accent)}), "Aim at the place"),
    frame(with({dot[0], line(50.0, 205.0, tx, ty, Ink::Accent)}), "Tap"),
    frame(with(pressed), "Tap"),
    frame(with(stays), "Check the point, then press Confirm"),
    frame(with(stays), "Check the point, then press Confirm"),
    frame(with(press_confirm), "Check the point, then press Confirm"),
    frame(with(done), "Check the point, then press Confirm")};
}

// --- 2D Goal Pose and 2D Pose Estimate ----------------------------------------------------------

std::vector<AnimationFrame> pose_frames()
{
  const double dx = 250.0;
  const double dy = 178.0;
  Shapes base = {
    poly({70.0, 150.0, 330.0, 150.0, 390.0, 205.0, 10.0, 205.0, 70.0, 150.0}, Ink::Muted),
    box(170.0, 168.0, 40.0, 22.0, Ink::Muted)};
  append(base, hand(40.0, 208.0));
  const auto with = [&base](Shapes extra) {
      Shapes out = base;
      append(out, extra);
      return out;
    };
  const Shapes dot = {circle(dx, dy, 7.0, Ink::A, true)};
  const auto dragged = [&](double degrees, double length) {
      Shapes out = dot;
      out.push_back(line(40.0, 208.0, dx, dy, Ink::Warn));
      append(out, arrow(dx, dy, degrees, length));
      return out;
    };
  Shapes pressed = dot;
  pressed.push_back(line(40.0, 208.0, dx, dy, Ink::Warn));
  Shapes released = dot;
  append(released, arrow(dx, dy, 50.0, 50.0));
  Shapes released_confirm = released;
  append(released_confirm, confirm_button(true));
  Shapes done = released;
  done.push_back(word(dx - 30.0, dy + 20.0, "published", Ink::Accent));
  append(done, confirm_button(false));
  return {
    frame(with({line(40.0, 208.0, 150.0, 152.0, Ink::Accent)}), "Aim at the floor"),
    frame(with({line(40.0, 208.0, dx, dy, Ink::Accent)}), "Aim at the floor"),
    frame(with(pressed), "Press"),
    frame(with(dragged(0.0, 22.0)), "Drag to set the heading"),
    frame(with(dragged(25.0, 40.0)), "Drag to set the heading"),
    frame(with(dragged(50.0, 50.0)), "Drag to set the heading"),
    frame(with(released_confirm), "Release, then press Confirm"),
    frame(with(done), "Release, then press Confirm")};
}

// --- Move Camera -------------------------------------------------------------------------------

std::vector<AnimationFrame> move_frames()
{
  std::vector<AnimationFrame> frames;
  const double walk[4][2] = {{110.0, 150.0}, {150.0, 200.0}, {250.0, 200.0}, {290.0, 150.0}};
  for (const auto & at : walk) {
    Shapes shapes = {box(170.0, 90.0, 60.0, 60.0, Ink::Ink),
      poly({110.0, 150.0, 150.0, 200.0, 250.0, 200.0, 290.0, 150.0}, Ink::Muted)};
    append(shapes, figure(at[0], at[1]));
    frames.push_back(frame(shapes, "Walk around the scene"));
  }
  const double sizes[4] = {60.0, 80.0, 100.0, 120.0};
  for (const double size : sizes) {
    const double w = size;
    const double h = rounded(size * 0.8);
    const double x = 200.0 - w / 2.0;
    const double y = 115.0 - h / 2.0;
    frames.push_back(frame({
        box(x, y, w, h, Ink::Ink),
        circle(x - 16.0, 115.0, 8.0, Ink::A, true), circle(x + w + 16.0, 115.0, 8.0, Ink::A, true),
        line(x - 44.0, 115.0, x - 30.0, 115.0, Ink::Accent),
        line(x + w + 30.0, 115.0, x + w + 44.0, 115.0, Ink::Accent)},
        "Grab the scene to move it, pinch to scale it"));
  }
  return frames;
}

// --- Interact ----------------------------------------------------------------------------------

std::vector<AnimationFrame> interact_frames()
{
  std::vector<AnimationFrame> frames;
  for (int k = 0; k < 4; ++k) {
    const double mx = 140.0 + 40.0 * k;
    Shapes shapes = desktop(50.0, 20.0, 300.0, 150.0);
    shapes.push_back(word(60.0, 40.0, "Desktop"));
    shapes.push_back(circle(mx, 100.0, 12.0, Ink::B, true));
    shapes.push_back(cursor(mx + 8.0, 106.0));
    frames.push_back(frame(shapes, "Markers are dragged with the mouse on the desktop"));
  }
  const auto ar = [](Shapes extra) {
      Shapes shapes = {line(20.0, 200.0, 380.0, 200.0, Ink::Muted), word(30.0, 40.0, "AR")};
      append(shapes, hand(50.0, 170.0));
      append(shapes, extra);
      return shapes;
    };
  const char * caption = "From AR, send a position with Publish Point";
  frames.push_back(frame(ar({line(50.0, 170.0, 150.0, 200.0, Ink::Accent)}), caption));
  frames.push_back(frame(ar({line(50.0, 170.0, 260.0, 200.0, Ink::Accent)}), caption));
  frames.push_back(frame(ar({line(50.0, 170.0, 260.0, 200.0, Ink::Warn),
        circle(260.0, 200.0, 14.0, Ink::Warn), circle(260.0, 200.0, 6.0, Ink::A, true)}), caption));
  frames.push_back(frame(ar({circle(260.0, 200.0, 6.0, Ink::A, true),
        word(236.0, 182.0, "point", Ink::Accent)}), caption));
  return frames;
}

// --- Select ------------------------------------------------------------------------------------

std::vector<AnimationFrame> select_frames()
{
  std::vector<AnimationFrame> frames;
  const double band[4][2] = {{30.0, 20.0}, {90.0, 50.0}, {200.0, 80.0}, {200.0, 80.0}};
  for (int k = 0; k < 4; ++k) {
    const Ink objects = k == 3 ? Ink::Accent : Ink::Ink;
    Shapes shapes = desktop(50.0, 20.0, 300.0, 150.0);
    shapes.push_back(box(110.0, 90.0, 50.0, 40.0, objects));
    shapes.push_back(circle(250.0, 110.0, 22.0, objects));
    shapes.push_back(box(90.0, 70.0, band[k][0], band[k][1], Ink::Accent));
    frames.push_back(frame(shapes, "Click or drag a rectangle on the desktop"));
  }
  const char * caption = "Read the selection in the Selection panel";
  for (int k = 0; k < 4; ++k) {
    Shapes shapes = {
      box(100.0, 20.0, 200.0, 180.0, Ink::Muted), word(114.0, 50.0, "Selection", Ink::Ink)};
    if (k >= 1) {
      shapes.push_back(word(114.0, 90.0, "object 1", Ink::Ink));
    }
    if (k >= 2) {
      shapes.push_back(word(114.0, 125.0, "object 2", Ink::Ink));
    }
    if (k >= 3) {
      shapes.push_back(poly({250.0, 84.0, 257.0, 92.0, 272.0, 74.0}, Ink::Accent));
      shapes.push_back(poly({250.0, 119.0, 257.0, 127.0, 272.0, 109.0}, Ink::Accent));
    }
    frames.push_back(frame(shapes, caption));
  }
  return frames;
}

// --- Focus Camera -------------------------------------------------------------------------------

std::vector<AnimationFrame> focus_frames()
{
  std::vector<AnimationFrame> frames;
  const double cross[4][2] = {{200.0, 95.0}, {200.0, 95.0}, {235.0, 108.0}, {270.0, 120.0}};
  for (int k = 0; k < 4; ++k) {
    Shapes shapes = desktop(50.0, 20.0, 300.0, 150.0);
    shapes.push_back(circle(270.0, 120.0, 14.0, k == 3 ? Ink::Accent : Ink::Ink));
    shapes.push_back(
      line(cross[k][0] - 14.0, cross[k][1], cross[k][0] + 14.0, cross[k][1], Ink::Accent));
    shapes.push_back(
      line(cross[k][0], cross[k][1] - 14.0, cross[k][0], cross[k][1] + 14.0, Ink::Accent));
    if (k >= 1) {
      shapes.push_back(cursor(276.0, 126.0));
    }
    frames.push_back(frame(shapes, "Click a point to focus the desktop view"));
  }
  const double steps[4] = {60.0, 100.0, 140.0, 180.0};
  const double radii[4] = {14.0, 20.0, 28.0, 38.0};
  for (int k = 0; k < 4; ++k) {
    Shapes shapes = {
      line(20.0, 200.0, 380.0, 200.0, Ink::Muted), circle(300.0, 200.0 - radii[k], radii[k])};
    append(shapes, figure(steps[k], 200.0));
    frames.push_back(frame(shapes, "Step closer to what you want to see"));
  }
  return frames;
}

// --- Measure -----------------------------------------------------------------------------------

std::vector<AnimationFrame> measure_frames()
{
  std::vector<AnimationFrame> frames;
  const auto screen = []() {
      Shapes shapes = desktop(50.0, 20.0, 300.0, 150.0);
      shapes.push_back(word(60.0, 40.0, "Desktop"));
      return shapes;
    };
  const char * desktop_caption = "Two clicks on the desktop";
  {
    Shapes shapes = screen();
    shapes.push_back(cursor(110.0, 110.0));
    frames.push_back(frame(shapes, desktop_caption));
  }
  {
    Shapes shapes = screen();
    shapes.push_back(circle(110.0, 110.0, 6.0, Ink::A, true));
    shapes.push_back(cursor(118.0, 118.0));
    frames.push_back(frame(shapes, desktop_caption));
  }
  {
    Shapes shapes = screen();
    shapes.push_back(circle(110.0, 110.0, 6.0, Ink::A, true));
    shapes.push_back(cursor(270.0, 80.0));
    frames.push_back(frame(shapes, desktop_caption));
  }
  {
    Shapes shapes = screen();
    shapes.push_back(circle(110.0, 110.0, 6.0, Ink::A, true));
    shapes.push_back(circle(270.0, 80.0, 6.0, Ink::B, true));
    shapes.push_back(line(110.0, 110.0, 270.0, 80.0, Ink::Accent));
    shapes.push_back(word(170.0, 84.0, "1.2 m", Ink::Accent));
    frames.push_back(frame(shapes, desktop_caption));
  }
  const char * tf_caption = "From AR: TF tree, Two frames, Distance";
  for (int k = 0; k < 4; ++k) {
    const Ink a = k >= 1 ? Ink::A : Ink::Ink;
    const Ink b = k >= 2 ? Ink::B : Ink::Ink;
    Shapes shapes = {
      box(160.0, 20.0, 80.0, 28.0, Ink::Ink), word(180.0, 40.0, "map", Ink::Ink),
      line(190.0, 48.0, 105.0, 110.0, Ink::Muted), line(210.0, 48.0, 295.0, 110.0, Ink::Muted),
      box(70.0, 110.0, 70.0, 28.0, a), word(96.0, 130.0, "A", a),
      box(260.0, 110.0, 70.0, 28.0, b), word(286.0, 130.0, "B", b)};
    if (k == 3) {
      shapes.push_back(line(140.0, 124.0, 260.0, 124.0, Ink::Accent));
      shapes.push_back(word(150.0, 180.0, "Distance 1.2 m", Ink::Accent));
    }
    frames.push_back(frame(shapes, tf_caption));
  }
  return frames;
}

// --- A tool of a plugin: one still picture -------------------------------------------------------

std::vector<AnimationFrame> still_frames()
{
  Shapes shapes = desktop(50.0, 20.0, 300.0, 150.0);
  shapes.push_back(word(60.0, 40.0, "Desktop"));
  shapes.push_back(cursor(180.0, 90.0));
  shapes.push_back(box(310.0, 150.0, 32.0, 48.0, Ink::Ink));
  shapes.push_back(line(310.0, 168.0, 342.0, 168.0, Ink::Ink));
  shapes.push_back(line(326.0, 150.0, 326.0, 168.0, Ink::Ink));
  return {frame(shapes, "This tool works with the mouse on the desktop")};
}

}  // namespace

const std::vector<ToolHelpEntry> & tool_help_catalog()
{
  static const std::vector<ToolHelpEntry> kCatalog = make_catalog();
  return kCatalog;
}

ToolKind tool_kind_for(std::string_view class_id)
{
  for (const ToolHelpEntry & entry : tool_help_catalog()) {
    if (!entry.class_id.empty() && entry.class_id == class_id) {
      return entry.kind;
    }
  }
  return ToolKind::Plugin;
}

bool pick_mode_for_tool(std::string_view class_id, ArPickMode & out)
{
  if (class_id == kClassPoint) {
    out = ArPickMode::Point;
  } else if (class_id == kClassGoal) {
    out = ArPickMode::NavGoal;
  } else if (class_id == kClassInitialPose) {
    out = ArPickMode::InitialPose;
  } else {
    return false;
  }
  return true;
}

std::string tool_class_for_pick_mode(ArPickMode mode)
{
  switch (mode) {
    case ArPickMode::Point:
      return kClassPoint;
    case ArPickMode::NavGoal:
      return kClassGoal;
    case ArPickMode::InitialPose:
      return kClassInitialPose;
    case ArPickMode::Off:
      break;
  }
  return std::string();
}

std::vector<std::string> tool_help_text(std::string_view class_id, std::string_view tool_name)
{
  for (const ToolHelpEntry & entry : tool_help_catalog()) {
    if (!entry.class_id.empty() && entry.class_id == class_id) {
      return entry.text;
    }
  }
  return {cut_name(tool_name) + " is a tool of an RViz plugin. It works with the mouse on the "
    "desktop; AR has no controls for it."};
}

std::string tool_animation_id_for(std::string_view class_id)
{
  for (const ToolHelpEntry & entry : tool_help_catalog()) {
    if (!entry.class_id.empty() && entry.class_id == class_id) {
      return entry.anim_id;
    }
  }
  return "still";
}

std::vector<std::string> tool_animation_ids()
{
  return {"point", "pose", "move", "interact", "select", "focus", "measure", "still"};
}

qar_ui_model::Widget make_tool_animation(std::string_view anim_id)
{
  std::vector<AnimationFrame> frames;
  if (anim_id == "point") {
    frames = point_frames();
  } else if (anim_id == "pose") {
    frames = pose_frames();
  } else if (anim_id == "move") {
    frames = move_frames();
  } else if (anim_id == "interact") {
    frames = interact_frames();
  } else if (anim_id == "select") {
    frames = select_frames();
  } else if (anim_id == "focus") {
    frames = focus_frames();
  } else if (anim_id == "measure") {
    frames = measure_frames();
  } else {
    anim_id = "still";
    frames = still_frames();
  }
  qar_ui_model::Widget animation =
    qar_ui_model::widgets::animation("cp_anim_" + std::string(anim_id), std::move(frames));
  animation.frame_ms = kFrameMs;
  animation.hold_last_ms = kHoldLastMs;
  return animation;
}

}  // namespace qar_rviz_streaming
