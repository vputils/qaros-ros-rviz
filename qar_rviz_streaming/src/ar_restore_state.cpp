// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_restore_state.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <utility>

#include "qar_rviz_streaming/ar_control_panel_placement.hpp"

namespace qar_rviz_streaming
{

namespace
{

constexpr std::size_t kMaxKeyBytes = 256;
constexpr std::size_t kMaxNameBytes = 256;
constexpr std::size_t kMaxTypeBytes = 128;

constexpr const char * kVersionField = "Version";
constexpr const char * kPanelsField = "Panels";
constexpr const char * kToolsField = "Tools";
constexpr const char * kWatchedField = "Watched Topics";
constexpr const char * kLayoutField = "Layout";
constexpr const char * kRingPlaceFields[kArRingPlaces] = {
  "Ring 1 Place", "Ring 2 Place", "Ring 3 Place", "Ring 4 Place"};
constexpr std::size_t kMaxFrameBytes = 128;

std::string trimmed(const std::string & text)
{
  const auto space = [](unsigned char c) { return std::isspace(c) != 0; };
  const auto first = std::find_if_not(text.begin(), text.end(), space);
  if (first == text.end()) {
    return std::string();
  }
  const auto last = std::find_if_not(text.rbegin(), text.rend(), space).base();
  return std::string(first, last);
}

std::string lowered(std::string text)
{
  for (char & c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

/// @p text for a sentence: control characters become spaces and a long text is cut.
std::string printable(const std::string & text)
{
  std::string out;
  for (const char c : text) {
    out.push_back(static_cast<unsigned char>(c) < 0x20 || c == 0x7f ? ' ' : c);
    if (out.size() >= 40) {
      out += "...";
      break;
    }
  }
  return out;
}

bool has_control(const std::string & text)
{
  return std::any_of(text.begin(), text.end(), [](char c) {
        return static_cast<unsigned char>(c) < 0x20 || c == 0x7f;
      });
}

bool has_space_or_control(const std::string & text)
{
  return std::any_of(text.begin(), text.end(), [](char c) {
        return static_cast<unsigned char>(c) <= 0x20 || c == 0x7f;
      });
}

bool parse_bool(const std::string & text, bool & out)
{
  const std::string word = lowered(trimmed(text));
  if (word == "true" || word == "1") {
    out = true;
    return true;
  }
  if (word == "false" || word == "0") {
    out = false;
    return true;
  }
  return false;
}

/// A whole number of digits only, from @p low to @p high.
bool parse_count(const std::string & text, int low, int high, int & out)
{
  const std::string word = trimmed(text);
  if (word.empty() || word.size() > 6 ||
    !std::all_of(word.begin(), word.end(), [](char c) {
        return std::isdigit(static_cast<unsigned char>(c)) != 0;
      }))
  {
    return false;
  }
  const int value = std::stoi(word);
  if (value < low || value > high) {
    return false;
  }
  out = value;
  return true;
}

/// Reads a plain decimal ("-62", "1.06", ".5") as a count of 10^-decimals, rounding half away
/// from zero on the digits of the text, so that no binary floating point and no locale decides.
bool parse_scaled(const std::string & text, int decimals, long long low, long long high,
  long long & out)
{
  if (text.empty() || text.size() > 12) {
    return false;
  }
  std::size_t i = 0;
  const bool negative = text[0] == '-';
  if (text[0] == '-' || text[0] == '+') {
    ++i;
  }
  std::string whole;
  std::string fraction;
  while (i < text.size() && std::isdigit(static_cast<unsigned char>(text[i])) != 0) {
    whole.push_back(text[i++]);
  }
  if (i < text.size() && text[i] == '.') {
    ++i;
    while (i < text.size() && std::isdigit(static_cast<unsigned char>(text[i])) != 0) {
      fraction.push_back(text[i++]);
    }
  }
  if (i != text.size() || (whole.empty() && fraction.empty())) {
    return false;
  }
  long long scale = 1;
  for (int d = 0; d < decimals; ++d) {
    scale *= 10;
  }
  long long value = 0;
  for (const char c : whole) {
    value = value * 10 + (c - '0');
  }
  value *= scale;
  long long unit = scale;
  for (std::size_t d = 0; d < fraction.size() && unit > 1; ++d) {
    unit /= 10;
    value += (fraction[d] - '0') * unit;
  }
  if (fraction.size() > static_cast<std::size_t>(decimals) &&
    fraction[static_cast<std::size_t>(decimals)] >= '5')
  {
    ++value;
  }
  if (negative) {
    value = -value;
  }
  if (value < low || value > high) {
    return false;
  }
  out = value;
  return true;
}

std::string format_scaled(long long value, int decimals)
{
  long long scale = 1;
  for (int d = 0; d < decimals; ++d) {
    scale *= 10;
  }
  std::string out = value < 0 ? "-" : "";
  const long long magnitude = value < 0 ? -value : value;
  out += std::to_string(magnitude / scale);
  if (decimals > 0) {
    const std::string fraction = std::to_string(magnitude % scale);
    out += '.';
    out.append(static_cast<std::size_t>(decimals) - fraction.size(), '0');
    out += fraction;
  }
  return out;
}

constexpr long long kAzimuthLow = -1800;     // tenths of a degree
constexpr long long kAzimuthHigh = 1800;
constexpr long long kTopLow = -100;          // centimetres
constexpr long long kTopHigh = 300;
constexpr long long kRadiusLow = 30;
constexpr long long kRadiusHigh = 500;

/// "<azimuth deg> <top below eyes m> <radius m>"; false for any other text.
bool parse_place(const std::string & text, ArPlace & out)
{
  std::vector<std::string> parts;
  std::string current;
  for (const char c : trimmed(text)) {
    if (std::isspace(static_cast<unsigned char>(c)) != 0) {
      if (!current.empty()) {
        parts.push_back(current);
        current.clear();
      }
    } else {
      current.push_back(c);
    }
  }
  if (!current.empty()) {
    parts.push_back(current);
  }
  long long azimuth = 0;
  long long top = 0;
  long long radius = 0;
  if (parts.size() != 3 || !parse_scaled(parts[0], 1, kAzimuthLow, kAzimuthHigh, azimuth) ||
    !parse_scaled(parts[1], 2, kTopLow, kTopHigh, top) ||
    !parse_scaled(parts[2], 2, kRadiusLow, kRadiusHigh, radius))
  {
    return false;
  }
  out.azimuth_deg = static_cast<double>(azimuth) / 10.0;
  out.top_below_eyes_m = static_cast<double>(top) / 100.0;
  out.radius_m = static_cast<double>(radius) / 100.0;
  return true;
}

std::string place_text(const ArPlace & place)
{
  return format_scaled(std::llround(place.azimuth_deg * 10.0), 1) + " " +
         format_scaled(std::llround(place.top_below_eyes_m * 100.0), 2) + " " +
         format_scaled(std::llround(place.radius_m * 100.0), 2);
}

/// @p place brought to the grid of the text; none when it is out of range.
std::optional<ArPlace> gridded_place(const ArPlace & place)
{
  ArPlace out;
  return parse_place(place_text(place), out) ? std::optional<ArPlace>(out) : std::nullopt;
}

bool usable_frame_name(const std::string & text)
{
  return !text.empty() && text.size() <= kMaxFrameBytes && !has_space_or_control(text);
}

template<std::size_t N>
bool word_listed(const std::string & word, const char * const (&words)[N])
{
  return std::any_of(std::begin(words), std::end(words), [&word](const char * candidate) {
        return word == candidate;
      });
}

/// The text of @p field in @p record: null when the record has no such field.
const std::string * field_of(const ConfigRecord & record, const char * field)
{
  const auto found = record.find(field);
  return found == record.end() ? nullptr : &found->second;
}

/// One sentence for each field of @p record that is not in @p known (none for a newer version:
/// its fields are not ours to judge).
void warn_unknown_fields(
  const ConfigRecord & record, std::initializer_list<const char *> known, const char * list,
  std::size_t index, bool newer, std::vector<std::string> & warnings)
{
  if (newer) {
    return;
  }
  for (const auto & entry : record) {
    const bool is_known = std::any_of(known.begin(), known.end(), [&entry](const char * name) {
          return entry.first == name;
        });
    if (!is_known) {
      warnings.push_back(
        std::string("AR State: ") + list + " record " + std::to_string(index) + ": field '" +
        printable(entry.first) + "' is not known and is ignored");
    }
  }
}

std::string skipped(const char * list, std::size_t index, const std::string & why)
{
  return std::string("AR State: ") + list + " record " + std::to_string(index) + " skipped: " +
         why;
}

void read_panels(
  const ArStateText & text, bool newer, ArRestorePlan & plan, std::vector<std::string> & warnings)
{
  std::size_t index = 0;
  for (const ConfigRecord & record : text.panels) {
    ++index;
    if (index > kArStateMaxRecords) {
      warnings.push_back(
        "AR State: more than " + std::to_string(kArStateMaxRecords) +
        " Panels records; the rest are ignored");
      break;
    }
    warn_unknown_fields(record, {"Key", "On", "Size"}, kPanelsField, index, newer, warnings);
    ArPanelState panel;
    const std::string * key = field_of(record, "Key");
    if (key == nullptr || trimmed(*key).empty()) {
      warnings.push_back(skipped(kPanelsField, index, "it has no Key"));
      continue;
    }
    panel.key = trimmed(*key);
    if (panel.key.size() > kMaxKeyBytes || has_control(panel.key)) {
      warnings.push_back(skipped(kPanelsField, index, "the Key is not usable"));
      continue;
    }
    if (!ar_state_panel_key(panel.key)) {
      warnings.push_back(
        skipped(kPanelsField, index, "'" + printable(panel.key) + "' is not an RViz panel"));
      continue;
    }
    if (const std::string * on = field_of(record, "On")) {
      if (!parse_bool(*on, panel.on)) {
        warnings.push_back(
          skipped(kPanelsField, index, "On '" + printable(*on) + "' is not true or false"));
        continue;
      }
    }
    if (const std::string * size = field_of(record, "Size")) {
      ArCopySize parsed = ArCopySize::Enlarged;
      if (!ar_copy_size_from_word(*size, parsed)) {
        warnings.push_back(
          skipped(
            kPanelsField, index, "Size '" + printable(*size) + "' is not enlarged or native"));
        continue;
      }
      panel.size = parsed;
    }
    if (find_ar_panel_state(plan, panel.key) != nullptr) {
      warnings.push_back(
        skipped(kPanelsField, index, "'" + printable(panel.key) + "' is listed before"));
      continue;
    }
    plan.panels.push_back(std::move(panel));
  }
}

void read_tools(
  const ArStateText & text, bool newer, ArRestorePlan & plan, std::vector<std::string> & warnings)
{
  std::size_t index = 0;
  for (const ConfigRecord & record : text.tools) {
    ++index;
    if (index > kArStateMaxRecords) {
      warnings.push_back(
        "AR State: more than " + std::to_string(kArStateMaxRecords) +
        " Tools records; the rest are ignored");
      break;
    }
    warn_unknown_fields(
      record, {"Kind", "Name", "Type", "Writable", "Shown", "Tab", "Pop Out", "Auto Send"},
      kToolsField, index, newer, warnings);
    ArToolState tool;
    const std::string * kind = field_of(record, "Kind");
    if (kind == nullptr || !ros_entity_kind_from_string(lowered(trimmed(*kind)), tool.kind)) {
      warnings.push_back(
        skipped(
          kToolsField, index,
          kind == nullptr ? std::string("it has no Kind")
          : "Kind '" + printable(*kind) + "' is not topic, service or action"));
      continue;
    }
    const std::string * name = field_of(record, "Name");
    const std::string * type = field_of(record, "Type");
    if (name == nullptr || trimmed(*name).empty() || type == nullptr || trimmed(*type).empty()) {
      warnings.push_back(skipped(kToolsField, index, "it has no Name or no Type"));
      continue;
    }
    tool.name = trimmed(*name);
    tool.type = trimmed(*type);
    if (tool.name.size() > kMaxNameBytes || has_space_or_control(tool.name) ||
      tool.type.size() > kMaxTypeBytes || has_space_or_control(tool.type) ||
      tool.type.find('/') == std::string::npos)
    {
      warnings.push_back(
        skipped(kToolsField, index, "'" + printable(tool.name) + "' has no usable Name or Type"));
      continue;
    }
    if (const std::string * writable = field_of(record, "Writable")) {
      if (!parse_bool(*writable, tool.writable)) {
        warnings.push_back(
          skipped(
            kToolsField, index, "Writable '" + printable(*writable) + "' is not true or false"));
        continue;
      }
    }
    if (const std::string * shown = field_of(record, "Shown")) {
      if (!parse_bool(*shown, tool.shown)) {
        warnings.push_back(
          skipped(kToolsField, index, "Shown '" + printable(*shown) + "' is not true or false"));
        continue;
      }
    }
    const bool listed = std::any_of(
      plan.tools.begin(), plan.tools.end(), [&tool](const ArToolState & other) {
        return other.kind == tool.kind && other.name == tool.name;
      });
    if (listed) {
      warnings.push_back(
        skipped(kToolsField, index, "'" + printable(tool.name) + "' is listed before"));
      continue;
    }
    const std::string where = std::string("AR State: ") + kToolsField + " record " +
      std::to_string(index) + ": ";
    if (const std::string * tab = field_of(record, "Tab")) {
      int position = 0;
      if (parse_count(*tab, 0, static_cast<int>(kArStateMaxRecords), position)) {
        tool.tab = position;
      } else {
        warnings.push_back(
          where + "Tab '" + printable(*tab) + "' is not a position from 0 to " +
          std::to_string(kArStateMaxRecords) + " and is ignored");
      }
    }
    if (const std::string * pop_out = field_of(record, "Pop Out")) {
      int slot = 0;
      if (!parse_count(*pop_out, 1, kArRingSlots, slot)) {
        warnings.push_back(
          where + "Pop Out '" + printable(*pop_out) + "' is not a slot from 1 to " +
          std::to_string(kArRingSlots) + " and is ignored");
      } else if (std::any_of(
          plan.tools.begin(), plan.tools.end(),
          [slot](const ArToolState & other) {return other.pop_out == slot;}))
      {
        warnings.push_back(
          where + "slot " + std::to_string(slot) + " holds another tool; this one stays in the "
          "strip");
      } else {
        tool.pop_out = slot;
      }
    }
    if (const std::string * auto_send = field_of(record, "Auto Send")) {
      bool value = true;
      if (parse_bool(*auto_send, value)) {
        tool.auto_send = value;
      } else {
        warnings.push_back(
          where + "Auto Send '" + printable(*auto_send) +
          "' is not true or false and is ignored");
      }
    }
    plan.tools.push_back(std::move(tool));
  }
}

void read_watched(
  const ArStateText & text, bool newer, ArRestorePlan & plan, std::vector<std::string> & warnings)
{
  std::size_t index = 0;
  for (const ConfigRecord & record : text.watched) {
    ++index;
    if (index > kArStateMaxRecords) {
      warnings.push_back(
        "AR State: more than " + std::to_string(kArStateMaxRecords) +
        " Watched Topics records; the rest are ignored");
      break;
    }
    warn_unknown_fields(record, {"Name", "Type"}, kWatchedField, index, newer, warnings);
    WatchedTopicState topic;
    const std::string * name = field_of(record, "Name");
    const std::string * type = field_of(record, "Type");
    if (name == nullptr || trimmed(*name).empty() || type == nullptr || trimmed(*type).empty()) {
      warnings.push_back(skipped(kWatchedField, index, "it has no Name or no Type"));
      continue;
    }
    topic.name = trimmed(*name);
    topic.type = trimmed(*type);
    if (topic.name.size() > kMaxNameBytes || has_space_or_control(topic.name) ||
      topic.type.size() > kMaxTypeBytes || has_space_or_control(topic.type))
    {
      warnings.push_back(
        skipped(
          kWatchedField, index, "'" + printable(topic.name) + "' has no usable Name or Type"));
      continue;
    }
    const bool listed = std::any_of(
      plan.watched.begin(), plan.watched.end(), [&topic](const WatchedTopicState & other) {
        return other.name == topic.name;
      });
    if (listed) {
      warnings.push_back(
        skipped(kWatchedField, index, "'" + printable(topic.name) + "' is listed before"));
      continue;
    }
    plan.watched.push_back(std::move(topic));
  }
}

/// Reads the fields of the one record of `Layout`; a value that is not acceptable gives one
/// sentence and leaves the default.
struct LayoutReader
{
  const ConfigRecord & record;
  std::vector<std::string> & warnings;

  void ignored(const char * field, const std::string & value, const std::string & what) const
  {
    warnings.push_back(
      std::string("AR State: Layout: ") + field + " '" + printable(value) + "' is not " + what +
      " and is ignored");
  }

  void read_bool(const char * field, bool & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      if (!parse_bool(*text, out)) {
        ignored(field, *text, "true or false");
      }
    }
  }

  template<std::size_t N>
  void read_word(const char * field, const char * const (&words)[N], std::string & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      const std::string word = lowered(trimmed(*text));
      if (word_listed(word, words)) {
        out = word;
        return;
      }
      std::string list;
      for (std::size_t i = 0; i < N; ++i) {
        list += (i == 0 ? "" : (i + 1 == N ? " or " : ", ")) + std::string(words[i]);
      }
      ignored(field, *text, list);
    }
  }

  void read_position(const char * field, std::optional<int> & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      int position = 0;
      if (parse_count(*text, 0, static_cast<int>(kArStateMaxRecords), position)) {
        out = position;
      } else {
        ignored(
          field, *text, "a position from 0 to " + std::to_string(kArStateMaxRecords));
      }
    }
  }

  void read_slot(const char * field, int & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      int slot = 0;
      if (parse_count(*text, 1, kArRingSlots, slot)) {
        out = slot;
      } else {
        ignored(field, *text, "a slot from 1 to " + std::to_string(kArRingSlots));
      }
    }
  }

  void read_frame(const char * field, std::string & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      const std::string frame = trimmed(*text);
      if (frame.empty()) {
        return;
      }
      if (usable_frame_name(frame)) {
        out = frame;
      } else {
        ignored(field, *text, "a frame name");
      }
    }
  }

  void read_place(const char * field, std::optional<ArPlace> & out) const
  {
    if (const std::string * text = field_of(record, field)) {
      ArPlace place;
      if (parse_place(*text, place)) {
        out = place;
      } else {
        ignored(field, *text, "'<azimuth> <top below eyes> <radius>' within range");
      }
    }
  }
};

/// The slot of the tool or the TF tree that @p slot is taken by, in @p plan.
bool ring_slot_taken(const ArRestorePlan & plan, int slot)
{
  return std::any_of(
    plan.tools.begin(), plan.tools.end(),
    [slot](const ArToolState & tool) {return tool.pop_out == slot;});
}

void read_layout(
  const ArStateText & text, bool newer, ArRestorePlan & plan, std::vector<std::string> & warnings)
{
  if (text.layout.empty()) {
    return;
  }
  if (text.layout.size() > 1) {
    warnings.push_back(
      "AR State: " + std::string(kLayoutField) + " has " + std::to_string(text.layout.size()) +
      " records; the first is used and the others are ignored");
  }
  const ConfigRecord & record = text.layout.front();
  warn_unknown_fields(
    record, {"Topics Shown", "Active Tab", "Main Tab", "Topics Filter", "Help View", "TF On",
      "TF Tab", "TF Pop Out", "TF Mode", "TF List", "TF Rotation", "TF A", "TF B", "Topics Place",
      "Ring 1 Place", "Ring 2 Place", "Ring 3 Place", "Ring 4 Place"},
    kLayoutField, 1, newer, warnings);
  const LayoutReader reader{record, warnings};
  ArLayoutState layout;
  reader.read_bool("Topics Shown", layout.topics_shown);
  if (const std::string * active = field_of(record, "Active Tab")) {
    const std::string word = trimmed(*active);
    ArTabRef tab;
    if (!word.empty()) {
      if (ar_tab_from_word(word, tab)) {
        layout.active_tab = word;
      } else {
        reader.ignored("Active Tab", *active, "tf or <kind>:<name>");
      }
    }
  }
  reader.read_word("Main Tab", layout_word::kMainTabs, layout.main_tab);
  reader.read_word("Topics Filter", layout_word::kFilters, layout.topics_filter);
  reader.read_word("Help View", layout_word::kHelpViews, layout.help_view);
  reader.read_bool("TF On", layout.tf_on);
  reader.read_position("TF Tab", layout.tf_tab);
  reader.read_slot("TF Pop Out", layout.tf_pop_out);
  reader.read_word("TF Mode", layout_word::kTfModes, layout.tf_mode);
  reader.read_word("TF List", layout_word::kTfLists, layout.tf_list);
  reader.read_word("TF Rotation", layout_word::kTfRotations, layout.tf_rotation);
  reader.read_frame("TF A", layout.tf_a);
  reader.read_frame("TF B", layout.tf_b);
  reader.read_place("Topics Place", layout.topics_place);
  for (int i = 0; i < kArRingPlaces; ++i) {
    reader.read_place(kRingPlaceFields[i], layout.ring_place[static_cast<std::size_t>(i)]);
  }
  if (!layout.tf_on &&
    (layout.tf_tab.has_value() || layout.tf_pop_out != 0 || !layout.tf_a.empty() ||
    !layout.tf_b.empty()))
  {
    warnings.push_back(
      "AR State: Layout: the TF fields (TF Tab, TF Pop Out, TF A, TF B) are ignored while TF On is "
      "false");
    layout.tf_tab.reset();
    layout.tf_pop_out = 0;
    layout.tf_a.clear();
    layout.tf_b.clear();
  }
  if (layout.tf_pop_out != 0 && ring_slot_taken(plan, layout.tf_pop_out)) {
    warnings.push_back(
      "AR State: Layout: TF Pop Out " + std::to_string(layout.tf_pop_out) +
      " is the slot of a tool; the TF tree stays in the strip");
    layout.tf_pop_out = 0;
  }
  plan.layout = std::move(layout);
}

const char * bool_text(bool value)
{
  return value ? "true" : "false";
}

/// The fields of @p record in the order of @p order, then any other.
ConfigNode record_node(const ConfigRecord & record, std::initializer_list<const char *> order)
{
  ConfigNode node;
  for (const char * field : order) {
    if (const std::string * text = field_of(record, field)) {
      node.set(field, ConfigNode::make_value(*text));
    }
  }
  for (const auto & entry : record) {
    if (node.find(entry.first) == nullptr) {
      node.set(entry.first, ConfigNode::make_value(entry.second));
    }
  }
  return node;
}

ConfigNode list_node(
  const std::vector<ConfigRecord> & records, std::initializer_list<const char *> order)
{
  ConfigNode node;
  node.kind = ConfigNode::Kind::List;
  for (const ConfigRecord & record : records) {
    node.list.push_back(record_node(record, order));
  }
  return node;
}

/// The records of the list under @p key of @p map; a child that is not a list is one sentence.
std::vector<ConfigRecord> read_records(
  const ConfigNode & map, const char * key, std::vector<std::string> & warnings)
{
  std::vector<ConfigRecord> records;
  const ConfigNode * list = map.find(key);
  if (list == nullptr || list->kind == ConfigNode::Kind::Empty) {
    return records;
  }
  if (list->kind != ConfigNode::Kind::List) {
    warnings.push_back(std::string("AR State: ") + key + " is not a list and is ignored");
    return records;
  }
  std::size_t index = 0;
  for (const ConfigNode & element : list->list) {
    ++index;
    if (element.kind != ConfigNode::Kind::Map) {
      warnings.push_back(
        std::string("AR State: ") + key + " record " + std::to_string(index) +
        " is not a map and is ignored");
      records.emplace_back();  // keeps the index of the later records right; it has no fields
      continue;
    }
    ConfigRecord record;
    for (std::size_t i = 0; i < element.map_keys.size(); ++i) {
      const ConfigNode & child = element.map_values[i];
      if (child.kind == ConfigNode::Kind::Value) {
        record[element.map_keys[i]] = child.value;
      } else if (child.kind != ConfigNode::Kind::Empty) {
        warnings.push_back(
          std::string("AR State: ") + key + " record " + std::to_string(index) + ": field '" +
          printable(element.map_keys[i]) + "' is not a plain value and is ignored");
      }
    }
    records.push_back(std::move(record));
  }
  return records;
}

}  // namespace

std::string ar_tab_word(const ArTabRef & tab)
{
  return tab.tf ? std::string(layout_word::kTfTab) : std::string(to_string(tab.kind)) + ":" +
         tab.name;
}

bool ar_tab_from_word(const std::string & text, ArTabRef & out)
{
  if (text == layout_word::kTfTab) {
    out = ArTabRef();
    out.tf = true;
    return true;
  }
  const std::size_t colon = text.find(':');
  RosEntityKind kind = RosEntityKind::Topic;
  if (colon == std::string::npos || !ros_entity_kind_from_string(text.substr(0, colon), kind)) {
    return false;
  }
  const std::string name = text.substr(colon + 1);
  if (name.empty() || name.size() > kMaxNameBytes || has_space_or_control(name)) {
    return false;
  }
  out = ArTabRef();
  out.kind = kind;
  out.name = name;
  return true;
}

ArPlace default_ar_place(int slot)
{
  const std::size_t at = slot >= 0 && slot <= kArRingPlaces ? static_cast<std::size_t>(slot) : 0;
  ArPlace place;
  place.azimuth_deg = ar_layout_slots()[at].azimuth_deg;
  place.top_below_eyes_m = kLayoutTopBelowEyesM;
  place.radius_m = kLayoutRadiusM;
  return place;
}

bool ar_state_panel_key(const std::string & key)
{
  return key == "qar_streaming_panel" || key == kArStateDisplaysKey ||
         (key.size() > 5 && key.compare(0, 5, "dock:") == 0);
}

ArRestorePlan parse_ar_state(const ArStateText & text, std::vector<std::string> & warnings)
{
  ArRestorePlan plan;
  bool newer = false;
  const std::string version = trimmed(text.version);
  if (!version.empty()) {
    const bool digits = std::all_of(version.begin(), version.end(), [](char c) {
          return std::isdigit(static_cast<unsigned char>(c)) != 0;
        });
    if (!digits || version.size() > 6) {
      warnings.push_back(
        "AR State: Version '" + printable(version) +
        "' is not a version number - reading the record as version 1");
    } else if (std::stoi(version) > kArStateVersion) {
      newer = true;
      warnings.push_back(
        "AR State: written by a newer plugin (version " + version +
        "); the fields that are known are read");
    }
  }
  read_panels(text, newer, plan, warnings);
  read_tools(text, newer, plan, warnings);
  read_watched(text, newer, plan, warnings);
  read_layout(text, newer, plan, warnings);
  // A record of version 1 (or with no usable version) has no strip: its tools are the tabs in
  // record order and the Topics panel is shown when one of them was.
  const bool older = version.empty() || !std::all_of(version.begin(), version.end(), [](char c) {
        return std::isdigit(static_cast<unsigned char>(c)) != 0;
      }) || version.size() > 6 || std::stoi(version) < kArStateVersion;
  if (older) {
    int position = 0;
    for (ArToolState & tool : plan.tools) {
      if (!tool.tab.has_value() && tool.pop_out == 0) {
        tool.tab = position++;
      }
    }
    if (!plan.layout.has_value() && !plan.tools.empty()) {
      ArLayoutState layout;
      layout.topics_shown = std::any_of(
        plan.tools.begin(), plan.tools.end(), [](const ArToolState & tool) {return tool.shown;});
      plan.layout = std::move(layout);
    }
  }
  return plan;
}

ArStateText make_ar_state(const ArRestorePlan & plan)
{
  ArStateText text;
  text.version = std::to_string(kArStateVersion);
  for (const ArPanelState & panel : plan.panels) {
    ConfigRecord record;
    record["Key"] = panel.key;
    record["On"] = bool_text(panel.on);
    if (panel.size.has_value()) {
      record["Size"] = to_string(*panel.size);
    }
    text.panels.push_back(std::move(record));
  }
  for (const ArToolState & tool : plan.tools) {
    ConfigRecord record;
    record["Kind"] = to_string(tool.kind);
    record["Name"] = tool.name;
    record["Type"] = tool.type;
    record["Writable"] = bool_text(tool.writable);
    record["Shown"] = bool_text(tool.shown);
    if (tool.tab.has_value()) {
      record["Tab"] = std::to_string(*tool.tab);
    }
    if (tool.pop_out > 0) {
      record["Pop Out"] = std::to_string(tool.pop_out);
    }
    if (tool.auto_send.has_value()) {
      record["Auto Send"] = bool_text(*tool.auto_send);
    }
    text.tools.push_back(std::move(record));
  }
  for (const WatchedTopicState & topic : plan.watched) {
    ConfigRecord record;
    record["Name"] = topic.name;
    record["Type"] = topic.type;
    text.watched.push_back(std::move(record));
  }
  if (plan.layout.has_value()) {
    const ArLayoutState & layout = *plan.layout;
    ConfigRecord record;
    record["Topics Shown"] = bool_text(layout.topics_shown);
    if (!layout.active_tab.empty()) {
      record["Active Tab"] = layout.active_tab;
    }
    record["Main Tab"] = layout.main_tab;
    record["Topics Filter"] = layout.topics_filter;
    record["Help View"] = layout.help_view;
    record["TF On"] = bool_text(layout.tf_on);
    if (layout.tf_tab.has_value()) {
      record["TF Tab"] = std::to_string(*layout.tf_tab);
    }
    if (layout.tf_pop_out > 0) {
      record["TF Pop Out"] = std::to_string(layout.tf_pop_out);
    }
    record["TF Mode"] = layout.tf_mode;
    record["TF List"] = layout.tf_list;
    record["TF Rotation"] = layout.tf_rotation;
    if (!layout.tf_a.empty()) {
      record["TF A"] = layout.tf_a;
    }
    if (!layout.tf_b.empty()) {
      record["TF B"] = layout.tf_b;
    }
    if (layout.topics_place.has_value()) {
      record["Topics Place"] = place_text(*layout.topics_place);
    }
    for (int i = 0; i < kArRingPlaces; ++i) {
      const auto & place = layout.ring_place[static_cast<std::size_t>(i)];
      if (place.has_value()) {
        record[kRingPlaceFields[i]] = place_text(*place);
      }
    }
    text.layout.push_back(std::move(record));
  }
  return text;
}

std::vector<ArPanelState> merge_ar_panels(
  const std::vector<ArPanelState> & base, const std::vector<ArPanelLive> & streams,
  const std::vector<std::string> & queued, const std::map<std::string, ArCopySize> & choices,
  bool displays_on_by_setting)
{
  std::vector<ArPanelState> panels = base;
  const auto entry_for = [&panels](const std::string & key) -> ArPanelState & {
      for (ArPanelState & panel : panels) {
        if (panel.key == key) {
          return panel;
        }
      }
      panels.push_back(ArPanelState{key, false, std::nullopt});
      return panels.back();
    };
  for (const ArPanelLive & stream : streams) {
    if (ar_state_panel_key(stream.key) && (stream.on || stream.key == kArStateDisplaysKey)) {
      entry_for(stream.key).on = stream.on;
    }
  }
  for (const std::string & key : queued) {
    if (ar_state_panel_key(key)) {
      entry_for(key).on = true;
    }
  }
  for (ArPanelState & panel : panels) {
    const auto choice = choices.find(panel.key);
    panel.size = choice == choices.end() ? std::nullopt
      : std::optional<ArCopySize>(choice->second);
  }
  for (const auto & choice : choices) {
    if (ar_state_panel_key(choice.first)) {
      entry_for(choice.first).size = choice.second;
    }
  }
  panels.erase(
    std::remove_if(
      panels.begin(), panels.end(),
      [displays_on_by_setting](const ArPanelState & panel) {
        if (panel.key == kArStateDisplaysKey) {
          return panel.on == displays_on_by_setting && !panel.size.has_value();
        }
        return !panel.on && !panel.size.has_value();
      }),
    panels.end());
  return panels;
}

const ArPanelState * find_ar_panel_state(const ArRestorePlan & plan, const std::string & key)
{
  for (const ArPanelState & panel : plan.panels) {
    if (panel.key == key) {
      return &panel;
    }
  }
  return nullptr;
}

std::vector<std::string> panels_to_start(
  const ArRestorePlan & plan, const std::vector<std::string> & already)
{
  std::vector<std::string> keys;
  for (const ArPanelState & panel : plan.panels) {
    if (!panel.on || panel.key == kArStateDisplaysKey) {
      continue;
    }
    const auto taken = [&panel](const std::string & key) { return key == panel.key; };
    if (std::any_of(already.begin(), already.end(), taken) ||
      std::any_of(keys.begin(), keys.end(), taken))
    {
      continue;
    }
    keys.push_back(panel.key);
  }
  return keys;
}

bool hidden_displays_starts(const ArRestorePlan & plan, bool setting_on)
{
  const ArPanelState * entry = find_ar_panel_state(plan, kArStateDisplaysKey);
  return entry != nullptr ? entry->on : setting_on;
}

namespace
{

/// @p word when it is one of @p words, else the first (the default).
template<std::size_t N>
std::string word_or_default(const std::string & word, const char * const (&words)[N])
{
  return word_listed(word, words) ? word : std::string(words[0]);
}

/// The place that goes into the record: none when it is out of range or is the circle slot.
std::optional<ArPlace> place_to_write(const std::optional<ArPlace> & place, int slot)
{
  if (!place.has_value()) {
    return std::nullopt;
  }
  const std::optional<ArPlace> gridded = gridded_place(*place);
  if (!gridded.has_value() || *gridded == default_ar_place(slot)) {
    return std::nullopt;
  }
  return gridded;
}

}  // namespace

void make_topics_layout(const ArTopicsLayoutInput & input, ArRestorePlan & plan)
{
  std::vector<ArToolState> tools = input.tools;
  for (ArToolState & tool : tools) {
    tool.tab.reset();
    tool.pop_out = 0;
  }
  const ArLayoutState & seed = input.layout;
  const auto tool_of = [&tools](const ArTabRef & ref) -> ArToolState * {
      for (ArToolState & tool : tools) {
        if (!ref.tf && tool.kind == ref.kind && tool.name == ref.name) {
          return &tool;
        }
      }
      return nullptr;
    };
  ArLayoutState layout = seed;
  layout.tf_tab.reset();
  layout.tf_pop_out = 0;
  bool tf_placed = false;
  // The ring first: a tab in a slot is not a tab of the strip, and the first slot of a tab wins.
  for (int i = 0; i < kArRingSlots; ++i) {
    const std::optional<ArTabRef> & held = input.ring[static_cast<std::size_t>(i)];
    if (!held.has_value()) {
      continue;
    }
    if (held->tf) {
      if (seed.tf_on && !tf_placed) {
        layout.tf_pop_out = i + 1;
        tf_placed = true;
      }
    } else if (ArToolState * tool = tool_of(*held)) {
      if (tool->pop_out == 0) {
        tool->pop_out = i + 1;
      }
    }
  }
  int position = 0;
  for (const ArTabRef & ref : input.strip) {
    if (ref.tf) {
      if (seed.tf_on && !tf_placed) {
        layout.tf_tab = position++;
        tf_placed = true;
      }
    } else if (ArToolState * tool = tool_of(ref)) {
      if (tool->pop_out == 0 && !tool->tab.has_value()) {
        tool->tab = position++;
      }
    }
  }
  for (ArToolState & tool : tools) {
    if (tool.pop_out == 0 && !tool.tab.has_value()) {
      tool.tab = position++;
    }
  }
  if (seed.tf_on && !tf_placed) {
    layout.tf_tab = position++;
  }
  layout.active_tab.clear();
  if (input.active.has_value() &&
    (input.active->tf ? seed.tf_on : tool_of(*input.active) != nullptr))
  {
    layout.active_tab = ar_tab_word(*input.active);
  }
  layout.main_tab = word_or_default(seed.main_tab, layout_word::kMainTabs);
  layout.topics_filter = word_or_default(seed.topics_filter, layout_word::kFilters);
  layout.help_view = word_or_default(seed.help_view, layout_word::kHelpViews);
  layout.tf_mode = word_or_default(seed.tf_mode, layout_word::kTfModes);
  layout.tf_list = word_or_default(seed.tf_list, layout_word::kTfLists);
  layout.tf_rotation = word_or_default(seed.tf_rotation, layout_word::kTfRotations);
  if (!seed.tf_on || !usable_frame_name(seed.tf_a)) {
    layout.tf_a.clear();
  }
  if (!seed.tf_on || !usable_frame_name(seed.tf_b)) {
    layout.tf_b.clear();
  }
  layout.topics_place = place_to_write(seed.topics_place, 0);
  for (int i = 0; i < kArRingPlaces; ++i) {
    const std::size_t at = static_cast<std::size_t>(i);
    layout.ring_place[at] = place_to_write(seed.ring_place[at], i + 1);
  }
  plan.tools = std::move(tools);
  plan.layout = std::move(layout);
}

ArTopicsLayoutResult apply_topics_layout(const ArRestorePlan & plan, const ArGraphHas & in_graph)
{
  ArTopicsLayoutResult result;
  result.layout = plan.layout.value_or(ArLayoutState());
  const ArLayoutState & layout = result.layout;

  struct Item
  {
    ArTabPlan tab;
    std::optional<int> position;
  };
  std::vector<Item> items;
  const auto sentence = [&result](const std::string & text) {
      result.warnings.push_back("AR State: " + text);
    };
  const auto to_ring = [&result](int slot, const ArTabPlan & tab) {
      if (slot < 1 || slot > kArRingSlots ||
        result.ring[static_cast<std::size_t>(slot - 1)].has_value())
      {
        return false;
      }
      result.ring[static_cast<std::size_t>(slot - 1)] = tab;
      return true;
    };
  for (std::size_t i = 0; i < plan.tools.size(); ++i) {
    const ArToolState & tool = plan.tools[i];
    ArTabPlan tab;
    tab.ref.kind = tool.kind;
    tab.ref.name = tool.name;
    tab.tool = i;
    tab.hidden = !tool.shown;
    tab.in_graph = !in_graph || in_graph(tool.kind, tool.name);
    if (!tab.in_graph) {
      result.missing.push_back(ar_tab_word(tab.ref));
    }
    if (tool.pop_out != 0 && !to_ring(tool.pop_out, tab)) {
      sentence(
        "'" + printable(tool.name) + "' cannot have slot " + std::to_string(tool.pop_out) +
        "; it stays in the strip");
    } else if (tool.pop_out != 0) {
      continue;
    }
    items.push_back({tab, tool.tab});
  }
  if (layout.tf_on) {
    ArTabPlan tab;
    tab.ref.tf = true;
    if (layout.tf_pop_out == 0 || !to_ring(layout.tf_pop_out, tab)) {
      if (layout.tf_pop_out != 0) {
        sentence("the TF tree cannot have slot " + std::to_string(layout.tf_pop_out) +
          "; it stays in the strip");
      }
      items.push_back({tab, layout.tf_tab});
    }
  }
  // The tabs with a position go in at that position, in the order of the positions (the order of
  // the record settles a tie); the others follow in record order.
  std::vector<std::size_t> explicit_order;
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (items[i].position.has_value()) {
      explicit_order.push_back(i);
    }
  }
  std::stable_sort(
    explicit_order.begin(), explicit_order.end(), [&items](std::size_t a, std::size_t b) {
      return *items[a].position < *items[b].position;
    });
  for (const std::size_t i : explicit_order) {
    const std::size_t at = std::min(
      static_cast<std::size_t>(*items[i].position), result.strip.size());
    result.strip.insert(result.strip.begin() + static_cast<std::ptrdiff_t>(at), items[i].tab);
  }
  for (const Item & item : items) {
    if (!item.position.has_value()) {
      result.strip.push_back(item.tab);
    }
  }
  const auto first_visible = [&result]() -> std::optional<std::size_t> {
      for (std::size_t i = 0; i < result.strip.size(); ++i) {
        if (!result.strip[i].hidden) {
          return i;
        }
      }
      return std::nullopt;
    };
  result.active = first_visible();
  ArTabRef wanted;
  if (!layout.active_tab.empty() && ar_tab_from_word(layout.active_tab, wanted)) {
    bool found = false;
    for (std::size_t i = 0; i < result.strip.size(); ++i) {
      if (result.strip[i].ref == wanted && !result.strip[i].hidden) {
        result.active = i;
        found = true;
        break;
      }
    }
    if (!found) {
      sentence(
        "Active Tab '" + printable(layout.active_tab) +
        "' is not a visible tab of the strip; the first tab is shown");
    }
  }
  return result;
}

const ConfigNode * ConfigNode::find(const std::string & key) const
{
  if (kind != Kind::Map) {
    return nullptr;
  }
  for (std::size_t i = 0; i < map_keys.size(); ++i) {
    if (map_keys[i] == key) {
      return &map_values[i];
    }
  }
  return nullptr;
}

void ConfigNode::set(const std::string & key, ConfigNode child)
{
  if (kind != Kind::Map) {
    *this = ConfigNode();
    kind = Kind::Map;
  }
  for (std::size_t i = 0; i < map_keys.size(); ++i) {
    if (map_keys[i] == key) {
      map_values[i] = std::move(child);
      return;
    }
  }
  map_keys.push_back(key);
  map_values.push_back(std::move(child));
}

ConfigNode ConfigNode::make_value(std::string text)
{
  ConfigNode node;
  node.kind = Kind::Value;
  node.value = std::move(text);
  return node;
}

std::optional<ArStateText> read_ar_state_text(
  const ConfigNode & panel_map, std::vector<std::string> & warnings)
{
  const ConfigNode * state = panel_map.find(kArStateKey);
  if (state == nullptr || state->kind == ConfigNode::Kind::Empty) {
    return std::nullopt;
  }
  if (state->kind != ConfigNode::Kind::Map) {
    warnings.push_back(std::string(kArStateKey) + " is not a map and is ignored");
    return std::nullopt;
  }
  ArStateText text;
  if (const ConfigNode * version = state->find(kVersionField)) {
    if (version->kind == ConfigNode::Kind::Value) {
      text.version = version->value;
    }
  }
  text.panels = read_records(*state, kPanelsField, warnings);
  text.tools = read_records(*state, kToolsField, warnings);
  text.watched = read_records(*state, kWatchedField, warnings);
  text.layout = read_records(*state, kLayoutField, warnings);
  return text;
}

void write_ar_state_text(ConfigNode & panel_map, const ArStateText & text)
{
  ConfigNode state;
  state.kind = ConfigNode::Kind::Map;
  state.set(kVersionField, ConfigNode::make_value(text.version));
  if (!text.panels.empty()) {
    state.set(kPanelsField, list_node(text.panels, {"Key", "On", "Size"}));
  }
  if (!text.tools.empty()) {
    state.set(
      kToolsField,
      list_node(
        text.tools, {"Kind", "Name", "Type", "Writable", "Shown", "Tab", "Pop Out", "Auto Send"}));
  }
  if (!text.layout.empty()) {
    state.set(
      kLayoutField,
      list_node(
        text.layout,
        {"Topics Shown", "Active Tab", "Main Tab", "Topics Filter", "Help View", "TF On", "TF Tab",
          "TF Pop Out", "TF Mode", "TF List", "TF Rotation", "TF A", "TF B", "Topics Place",
          "Ring 1 Place", "Ring 2 Place", "Ring 3 Place", "Ring 4 Place"}));
  }
  if (!text.watched.empty()) {
    state.set(kWatchedField, list_node(text.watched, {"Name", "Type"}));
  }
  panel_map.set(kArStateKey, std::move(state));
}

std::optional<ArStateText> load_ar_state_text(
  const ArStateConfigIo & io, std::vector<std::string> & warnings)
{
  if (!io.read) {
    return std::nullopt;
  }
  return read_ar_state_text(io.read(), warnings);
}

void store_ar_state_text(const ArStateConfigIo & io, const ArStateText & text)
{
  if (!io.read || !io.write) {
    return;
  }
  ConfigNode panel_map = io.read();
  write_ar_state_text(panel_map, text);
  io.write(panel_map);
}

}  // namespace qar_rviz_streaming
