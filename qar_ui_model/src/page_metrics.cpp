// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_ui_model/page_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace qar_ui_model
{

namespace
{

/// One line of text at @p font_px, including `line-height: 1.4`.
double
line(double font_px)
{
  return font_px * kPageLineHeight;
}

/// A `.qar-widget` is a column with `gap: 8px`: N parts cost N-1 gaps.
double
stack(const ArTheme & theme, std::initializer_list<double> parts)
{
  double total = 0.0;
  std::size_t count = 0;
  for (double part : parts) {
    if (part <= 0.0) {
      continue;  // An absent part (no help text, no subtitle) costs no gap.
    }
    total += part;
    ++count;
  }
  if (count > 1) {
    total += static_cast<double>(count - 1) * static_cast<double>(theme.gap_tight_px);
  }
  return total;
}

/// `.qar-comp`: padded box holding a small name over a large value. Editable
/// components put a touch-target-high field where the readout would be.
double
component_height(const ArTheme & theme, bool editable)
{
  const double value = editable
    ? static_cast<double>(theme.touch_target_px)
    : line(static_cast<double>(theme.value_font_px));
  return 2.0 * static_cast<double>(theme.pad_micro_px) +
         line(static_cast<double>(theme.small_font_px)) +
         static_cast<double>(theme.gap_micro_px) + value;
}

/// `.qar-comp` of a component slider: its name, the readout, then a row of `-`, the range
/// and `+`.
double
slider_component_height(const ArTheme & theme)
{
  return 2.0 * static_cast<double>(theme.pad_micro_px) +
         line(static_cast<double>(theme.small_font_px)) +
         line(static_cast<double>(theme.value_font_px)) +
         2.0 * static_cast<double>(theme.gap_micro_px) +
         static_cast<double>(theme.touch_target_px);
}

/// @p count slider components, each as wide as the page: one under the other with the touch gap
/// between two.
double
stacked_components_height(const ArTheme & theme, double count)
{
  return count * slider_component_height(theme) +
         (count - 1.0) * static_cast<double>(theme.touch_gap_px);
}

/// The caption every leaf but Label carries.
double
caption_height(const ArTheme & theme)
{
  return line(static_cast<double>(theme.small_font_px));
}

double
help_height(const Widget & w, const ArTheme & theme)
{
  return w.description.empty() ? 0.0 : line(static_cast<double>(theme.small_font_px));
}

/// Children of a Column / Section body / Panel body: a vertical stack with
/// `gap: var(--qar-gap)` between siblings.
double
stacked_children(const Widget & w, const ArTheme & theme, std::size_t columns)
{
  double total = 0.0;
  std::size_t counted = 0;
  for (const Widget & child : w.children) {
    const double h = measure_widget_height(child, theme, columns);
    if (h <= 0.0) {
      continue;
    }
    total += h;
    ++counted;
  }
  if (counted > 1) {
    total += static_cast<double>(counted - 1) * static_cast<double>(theme.gap_px);
  }
  return total;
}

/// A Row is horizontal and wraps: its children share @p columns columns, and
/// each wrapped line is as tall as the tallest child in the row. With
/// `columns == 1` the row IS a column, which is what a narrow viewport gets.
double
row_height(const Widget & w, const ArTheme & theme, std::size_t columns)
{
  double tallest = 0.0;
  std::size_t counted = 0;
  bool weighted = false;
  for (const Widget & child : w.children) {
    tallest = std::max(tallest, measure_widget_height(child, theme, columns));
    weighted = weighted || child.weight > 0;
    ++counted;
  }
  if (counted == 0) {
    return 0.0;
  }
  // A row with equal columns keeps its 2 or 3 per line whatever the viewport allows, and a row
  // with weighted children stays on one line.
  const std::size_t per_line = w.cols != 0 ? static_cast<std::size_t>(w.cols)
    : weighted ? counted : columns;
  const std::size_t lines = (counted + per_line - 1) / per_line;
  return static_cast<double>(lines) * tallest +
         static_cast<double>(lines - 1) * static_cast<double>(theme.gap_px);
}

/// `.qar-panel`'s header: the title block (and subtitle) beside the connection
/// chip. They sit side by side, so the header is the taller of the two.
double
header_height(const Widget & panel, const ArTheme & theme)
{
  double heading = line(static_cast<double>(theme.title_font_px));
  if (!panel.description.empty()) {
    // `.qar-subtitle { margin: calc(var(--qar-gap-tight) / 2) 0 0 }`.
    heading += 0.5 * static_cast<double>(theme.gap_tight_px) +
      line(static_cast<double>(theme.small_font_px));
  }
  return std::max(heading, static_cast<double>(theme.chip_px));
}

/// The widest row in the tree, before the column cap.
void
scan(
  const Widget & w, std::size_t & widgets, std::size_t & sections, std::size_t & widest_row)
{
  switch (w.type) {
    case WidgetType::Panel:
      break;
    case WidgetType::Section:
      ++sections;
      break;
    case WidgetType::Row:
      widest_row = std::max(widest_row, w.children.size());
      break;
    case WidgetType::Column:
      break;
    default:
      ++widgets;
      break;
  }
  for (const Widget & child : w.children) {
    scan(child, widgets, sections, widest_row);
  }
}

bool
uses_sections(const Widget & w)
{
  if (w.type == WidgetType::Section) {
    return true;
  }
  for (const Widget & child : w.children) {
    if (uses_sections(child)) {
      return true;
    }
  }
  return false;
}

}  // namespace

double
measure_widget_height(const Widget & widget, const ArTheme & theme, std::size_t max_columns)
{
  const std::size_t columns = std::min(std::max<std::size_t>(max_columns, 1), kMaxRowColumns);
  const double small = line(static_cast<double>(theme.small_font_px));
  const double body = line(static_cast<double>(theme.base_font_px));
  const double value = line(static_cast<double>(theme.value_font_px));
  const double touch = static_cast<double>(theme.touch_target_px);
  const double cap = caption_height(theme);
  const double help = help_height(widget, theme);

  switch (widget.type) {
    case WidgetType::Panel: {
      // `padding: var(--qar-pad)` top and bottom, header, then the body. The
      // footer status line is `:empty { display: none }` at rest, so it is not
      // counted: it appears only while a message is showing.
      const double body_children = stacked_children(widget, theme, columns);
      double total = 2.0 * static_cast<double>(theme.padding_px) +
        header_height(widget, theme);
      if (body_children > 0.0) {
        total += static_cast<double>(theme.gap_px) + body_children;
      }
      return total;
    }
    case WidgetType::Section: {
      // A section that folds shows its body unless it starts closed, and its title is a touch
      // target high.
      const double children =
        widget.collapse == "closed" ? 0.0 : stacked_children(widget, theme, columns);
      double total = 2.0 * static_cast<double>(theme.padding_px);
      const double title = !widget.collapse.empty()
        ? std::max(touch, line(static_cast<double>(theme.heading_font_px)))
        : widget.label.empty() ? 0.0 : line(static_cast<double>(theme.heading_font_px));
      total += title;
      if (children > 0.0) {
        total += (title > 0.0 ? static_cast<double>(theme.gap_px) : 0.0) + children;
      }
      return total;
    }
    case WidgetType::Row:
      return row_height(widget, theme, columns);
    case WidgetType::Column: {
      if (!widget.collapse.empty()) {
        // The caret header, and the body unless the column starts closed.
        const double inside =
          widget.collapse == "closed" ? 0.0 : stacked_children(widget, theme, columns);
        return inside > 0.0 ? touch + static_cast<double>(theme.gap_px) + inside : touch;
      }
      if (widget.tone == "pad") {
        // The buttons of a pad are two touch targets high.
        double total = 0.0;
        std::size_t rows = 0;
        for (const Widget & child : widget.children) {
          const double h = std::max(measure_widget_height(child, theme, columns), 2.0 * touch);
          total += h;
          ++rows;
        }
        return rows > 1 ? total + static_cast<double>(rows - 1) * static_cast<double>(theme.gap_px)
                        : total;
      }
      // A column with minRows keeps the height of that many touch targets, children or not.
      const double children = stacked_children(widget, theme, columns);
      if (widget.min_rows > 0) {
        const double rows = static_cast<double>(widget.min_rows);
        return std::max(
          children, rows * touch + (rows - 1.0) * static_cast<double>(theme.touch_gap_px));
      }
      return children;
    }

    case WidgetType::Label:
      // No caption: the text IS the widget. A compact label is a line of small text.
      return widget.compact ? small : body;
    case WidgetType::ValueDisplay: {
      // A second line of small text (the detail binding) stands under the readout.
      const double second = widget.detail_binding.empty() ? 0.0 : small;
      // A compact readout shares one line of small text with its caption; its detail follows on
      // the same line.
      if (widget.compact) {
        return stack(theme, {small, help});
      }
      // `.qar-readout { min-height: calc(var(--qar-font-value) * 1.4) }`.
      return stack(theme, {cap, value, second, help});
    }
    case WidgetType::Toggle: {
      // A compact toggle carries its caption inside the switch: no caption row, and a detail
      // line stands inside the switch as well.
      if (widget.compact) {
        return stack(theme, {touch, help});
      }
      const double second = widget.detail_binding.empty() ? 0.0 : small;
      return stack(theme, {cap, second, touch, help});
    }
    case WidgetType::StatusLight:
      // A compact light has no caption row and is a chip high; a detail line stands inside it.
      if (widget.compact) {
        return stack(theme, {static_cast<double>(theme.chip_px), help});
      }
      return stack(theme, {cap, touch, help});
    case WidgetType::Choice:
      // A compact choice has no caption row.
      if (widget.compact) {
        return stack(theme, {touch, help});
      }
      return stack(theme, {cap, touch, help});
    case WidgetType::NumberInput:
    case WidgetType::TextInput:
    case WidgetType::Slider:
    case WidgetType::ListPicker:  // closed: the row of its three buttons
      // One touch-target-high control under its caption. Choice chips and
      // a plain Toggle carry their own label inside the control, not above
      // it, but both still render the caption row.
      return stack(theme, {cap, touch, help});
    case WidgetType::Button:
      // A compact button is one touch target high and has no acknowledgement line.
      if (widget.compact) {
        return stack(theme, {touch, help});
      }
      // `.qar-action { min-height: calc(var(--qar-touch) + 8px) }` plus the
      // acknowledgement line, which reserves `min-height: 1.4em` at all times.
      // `render_button` emits no caption row: the text is inside the button.
      return stack(theme, {touch + static_cast<double>(theme.gap_tight_px), small, help});
    case WidgetType::Vector3: {
      // `render_vector3` puts the unit on its own `.qar-readout` line BELOW the
      // component boxes whenever the widget carries one. Leaving it out made
      // every united vector measure a row short, and a panel sized a row short
      // is a panel that pages content the operator expected to see.
      const double unit_row = widget.unit.empty() ? 0.0 : small;
      const double count = widget.components.empty()
        ? 3.0 : static_cast<double>(widget.components.size());
      // A slider component takes the width of the page (`flex-basis:100%`), so the components
      // stand one under the other, `.qar-vector` apart by the touch gap.
      const double one = widget.editable && widget.slider_components
        ? stacked_components_height(theme, count)
        : component_height(theme, widget.editable);
      return stack(theme, {cap, one, unit_row, help});
    }
    case WidgetType::Quaternion: {
      const double one = component_height(theme, widget.editable);
      // The roll / pitch / yaw components are the ones that carry sliders: three rows.
      const double euler = widget.editable && widget.slider_components
        ? stacked_components_height(theme, 3.0)
        : one;
      const double rows =
        widget.quaternion_display == QuaternionDisplay::Both
        ? one + euler + static_cast<double>(theme.gap_px)
        : widget.quaternion_display == QuaternionDisplay::Euler ? euler : one;
      // Euler always carries its "degrees, roll-pitch-yaw (ZYX)" readout.
      const double unit_row =
        widget.quaternion_display == QuaternionDisplay::Quaternion ? 0.0 : small;
      return stack(theme, {cap, rows, unit_row, help});
    }
    case WidgetType::Table: {
      const std::size_t rows =
        widget.max_rows > 0 ? widget.max_rows : static_cast<std::size_t>(theme.table_page_rows);
      const double grid =
        static_cast<double>(rows + 1) * static_cast<double>(theme.table_row_px);
      return stack(theme, {cap, grid, touch, help});  // header + rows, then the pager.
    }
    case WidgetType::Gauge:
      return stack(theme, {cap, static_cast<double>(theme.dot_px), small, help});  // track, then the bounds row.
    case WidgetType::TimeSeries:
      // A compact chart has no caption row: a folding header above it carries the title.
      return stack(theme, {widget.compact ? 0.0 : cap, static_cast<double>(theme.chart_height_px),
          small, help});
    case WidgetType::Image:
      return stack(theme, {cap, static_cast<double>(theme.block_px), help});
    case WidgetType::JsonInspector:
      return stack(theme, {cap, kJsonInspectorBlocks * static_cast<double>(theme.block_px), help});
    case WidgetType::Animation:
      // The picture is 400 x 224 design px (`block_px` * 10/3 by 28/15), the step line under it
      // one line of body text.
      return stack(theme, {static_cast<double>(theme.block_px) * 28.0 / 15.0, body});
    case WidgetType::Frame:
      // The frame takes the rest of the page; four blocks stand for the room it asks for.
      return stack(theme, {4.0 * static_cast<double>(theme.block_px)});
  }
  return stack(theme, {cap, body, help});
}

PageMetrics
measure_page(const UiModel & model, const ArTheme & theme, std::size_t max_columns)
{
  PageMetrics out;
  scan(model.root, out.widget_count, out.section_count, out.widest_row);
  const std::size_t cap = std::min(std::max<std::size_t>(max_columns, 1), kMaxRowColumns);

  // --- Width ---------------------------------------------------------------
  // The comfortable text measure, and the widest row the CSS keeps on one
  // line; see the header for why 60 characters and why the column cap.
  const double measure =
    kComfortableLineChars * kAverageCharAdvanceEm * static_cast<double>(theme.base_font_px);
  const std::size_t columns = std::min(std::max<std::size_t>(out.widest_row, 1), cap);
  out.columns = columns;
  const double row_demand = static_cast<double>(columns) * static_cast<double>(theme.row_basis_px) +
    static_cast<double>(columns - 1) * static_cast<double>(theme.gap_px);
  double content = std::max(measure, row_demand);

  // Chrome around that column: the panel's own padding always, and one
  // section's padding when the model uses sections (the generated ones all do,
  // and sections never nest).
  content += 2.0 * static_cast<double>(theme.padding_px);
  if (uses_sections(model.root)) {
    content += 2.0 * static_cast<double>(theme.padding_px);
  }

  out.width_px = std::max(1.0, std::round(content));
  out.height_px = std::max(1.0, std::round(measure_widget_height(model.root, theme, cap)));
  out.aspect = out.width_px / out.height_px;
  return out;
}

}  // namespace qar_ui_model
