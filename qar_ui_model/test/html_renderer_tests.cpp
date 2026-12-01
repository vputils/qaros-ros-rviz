// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The page is what the operator sees in the headset. These tests pin: the AR
// readability rules (target sizes, no hover, minimum text), determinism, that
// the page is self-contained, and — treated as a real requirement — that no
// string from a ROS graph can inject markup or script.

#include <gtest/gtest.h>

#include <regex>
#include <string>
#include <utility>
#include <vector>

#include "qar_ui_model/ar_theme.hpp"
#include "qar_ui_model/html_renderer.hpp"
#include "qar_ui_model/page_metrics.hpp"
#include "qar_ui_model/scroll_paging.hpp"
#include "qar_ui_model/ui_model.hpp"

using namespace qar_ui_model;  // NOLINT(build/namespaces): test readability

namespace
{

UiModel
sample_model()
{
  UiModel model;
  model.root = widgets::panel("demo", "Demo panel").with_description("/demo (demo_msgs/msg/Demo)")
    .add(widgets::section("s1", "Controls")
      .add(widgets::row("r1")
        .add(widgets::slider("speed", "speed", "Speed", 0.0, 2.0).with_step(0.1).with_unit("m/s")
          .with_action("publish"))
        .add(widgets::number("count", "count", "Count").with_integer().with_range(0, 10).with_action("set")))
      .add(widgets::toggle("enabled", "enabled", "Enabled").with_action("set"))
      .add(widgets::choice("mode", "mode", "Mode", {{"Auto", "auto"}, {"Manual", "manual"}}).with_action("set"))
      .add(widgets::text_input("name", "name", "Name").with_action("set"))
      .add(widgets::button("go", "Go", "call:/go").with_payload(UiValue::object().set("fast", true)))
      .add(widgets::button("stop", "Stop", "call:/stop").with_confirm()))
    .add(widgets::section("s2", "Readouts")
      .add(widgets::value("v", "speed", "Speed").with_unit("m/s").with_precision(2))
      .add(widgets::vector3("pos", "pose.position", "Position").with_editable(false).with_unit("m"))
      .add(widgets::vector3("vel", "vel", "Velocity"))
      .add(widgets::quaternion("q", "pose.orientation", "Orientation").with_editable(false))
      .add(widgets::quaternion("qe", "pose.orientation", "Set orientation"))
      .add(widgets::gauge("soc", "battery", "Battery", 0.0, 1.0))
      .add(widgets::status_light("st", "status", "Status")
        .with_rule(StatusRule{UiValue(0), std::nullopt, std::nullopt, StatusLevel::Ok, "OK"}))
      .add(widgets::time_series("ch", "speed", "Speed history"))
      .add(widgets::table("tb", "rows", "Rows", {{"Name", "name", "", std::nullopt}, {"Value", "value", "V", 2}}))
      .add(widgets::image("img", "image", "Camera"))
      .add(widgets::label("lbl", "Static text"))
      .add(widgets::json_inspector("raw")));
  model.initial_data = UiValue::object().set("speed", 1.25).set("count", 3).set("enabled", true)
    .set("name", "robot one");
  return model;
}

std::string
render(const UiModel & model, const HtmlRenderOptions & options = {})
{
  std::string html;
  std::vector<UiProblem> problems;
  const bool ok = render_html_page(model, options, html, problems);
  EXPECT_TRUE(ok);
  for (const UiProblem & p : problems) {
    if (p.severity == ProblemSeverity::Error) {
      ADD_FAILURE() << p.widget_id << ": " << p.message;
    }
  }
  return html;
}

std::size_t
count(const std::string & haystack, const std::string & needle)
{
  std::size_t n = 0;
  for (std::size_t pos = haystack.find(needle); pos != std::string::npos;
    pos = haystack.find(needle, pos + needle.size()))
  {
    ++n;
  }
  return n;
}

}  // namespace

// ---- theme ------------------------------------------------------------------

TEST(ArTheme, DefaultsMeetTheArReadabilityFloor)
{
  const ArTheme theme = ArTheme::dark();
  EXPECT_GE(theme.touch_target_px, 64);
  EXPECT_GE(theme.touch_gap_px, 12);
  EXPECT_GE(theme.small_font_px, 18);
  EXPECT_GE(theme.base_font_px, theme.small_font_px);
  EXPECT_GE(theme.value_font_px, theme.base_font_px);
  EXPECT_GE(theme.table_row_px, 48);
  std::string error;
  EXPECT_TRUE(theme.validate(error)) << error;
  EXPECT_TRUE(ArTheme::light().validate(error)) << error;
  EXPECT_EQ(theme.background, "#0F141A");  // dark-first
  EXPECT_NE(ArTheme::light().background, theme.background);
}

TEST(ArTheme, ScaledMultipliesSizesOnly)
{
  const ArTheme big = ArTheme::dark().scaled(1.5);
  EXPECT_EQ(big.touch_target_px, 96);
  EXPECT_EQ(big.base_font_px, 33);
  EXPECT_EQ(big.table_page_rows, ArTheme::dark().table_page_rows);
  EXPECT_EQ(big.accent, ArTheme::dark().accent);
  std::string error;
  EXPECT_TRUE(big.validate(error)) << error;
}

TEST(ArTheme, ValidateRejectsCssInjectionAndNonsense)
{
  std::string error;
  ArTheme theme;
  theme.accent = "red";
  EXPECT_FALSE(theme.validate(error));
  EXPECT_NE(error.find("accent"), std::string::npos);
  theme = ArTheme::dark();
  theme.background = "#000}body{display:none}";
  EXPECT_FALSE(theme.validate(error));
  theme = ArTheme::dark();
  theme.font_family = "x;}</style><script>";
  EXPECT_FALSE(theme.validate(error));
  theme = ArTheme::dark();
  theme.touch_target_px = 0;
  EXPECT_FALSE(theme.validate(error));
  theme = ArTheme::dark();
  theme.table_page_rows = -1;
  EXPECT_FALSE(theme.validate(error));
}

TEST(ThemeCss, EmitsVariablesAndNoHoverRules)
{
  const std::string css = render_theme_css(ArTheme::dark());
  EXPECT_NE(css.find(":root{--qar-font:22px;"), std::string::npos);
  EXPECT_NE(css.find("--qar-touch:64px;"), std::string::npos);
  EXPECT_NE(css.find("--qar-bg:#0F141A;"), std::string::npos);
  EXPECT_NE(css.find("min-height:var(--qar-touch)"), std::string::npos);
  EXPECT_EQ(css.find(":hover"), std::string::npos);  // a mid-air pointer has no reliable hover
  EXPECT_EQ(css.find("@import"), std::string::npos);
  EXPECT_EQ(css.find("url("), std::string::npos);
  EXPECT_EQ(render_theme_css(ArTheme::dark()), css);  // deterministic
  EXPECT_NE(render_theme_css(ArTheme::light()), css);
}

// ---- renderer ---------------------------------------------------------------

TEST(HtmlRenderer, ProducesASelfContainedPage)
{
  const std::string html = render(sample_model());
  EXPECT_EQ(html.rfind("<!DOCTYPE html>", 0), 0u);
  EXPECT_NE(html.find("<html lang=\"en\">"), std::string::npos);
  EXPECT_NE(html.find("<meta charset=\"utf-8\">"), std::string::npos);
  EXPECT_NE(html.find("name=\"viewport\""), std::string::npos);
  EXPECT_NE(html.find("Content-Security-Policy"), std::string::npos);
  EXPECT_NE(html.find("<title>Demo panel</title>"), std::string::npos);
  EXPECT_NE(html.find("<style>:root{"), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-config\""), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-model\""), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-data\""), std::string::npos);
  EXPECT_NE(html.find("qar-ui-runtime/1"), std::string::npos);
  EXPECT_NE(html.find("window.QarPanel"), std::string::npos);
  EXPECT_NE(html.find("</html>"), std::string::npos);
  // Nothing is fetched: no external script/style/font, no src= on anything but the runtime-fed img.
  EXPECT_EQ(html.find("<script src"), std::string::npos);
  EXPECT_EQ(html.find("<link"), std::string::npos);
  EXPECT_EQ(html.find("http://"), std::string::npos);
  EXPECT_EQ(html.find("https://"), std::string::npos);
  EXPECT_EQ(html.find("@import"), std::string::npos);
}

TEST(HtmlRenderer, IsDeterministic)
{
  const UiModel model = sample_model();
  const std::string a = render(model);
  const std::string b = render(model);
  EXPECT_EQ(a, b);
  EXPECT_EQ(render_widget_fragment(model.root), render_widget_fragment(model.root));
  EXPECT_EQ(runtime_javascript(), runtime_javascript());
}

TEST(HtmlRenderer, EveryWidgetAppearsOnceWithItsAttributesInOrder)
{
  const UiModel model = sample_model();
  const std::string html = render(model);
  std::vector<std::string> ids;
  walk_widgets(model.root, [&](const Widget & w, const Widget *, std::size_t) {
    ids.push_back(w.id);
    return WalkControl::Continue;
  });
  std::size_t previous = 0;
  for (const std::string & id : ids) {
    const std::string marker = "data-qar-id=\"" + id + "\"";
    EXPECT_EQ(count(html, marker), 1u) << id;
    const std::size_t at = html.find(marker);
    EXPECT_GT(at, previous) << id << " out of document order";  // rendered in walk order
    previous = at;
  }
  EXPECT_NE(html.find("data-qar-id=\"speed\" data-qar-type=\"slider\" data-qar-bind=\"speed\""),
    std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"pos\" data-qar-type=\"vector3\" data-qar-bind=\"pose.position\""),
    std::string::npos);
}

TEST(HtmlRenderer, ACompactToggleCarriesItsCaptionInsideTheSwitch)
{
  // No caption row above the switch; the title stands between the track and the state word.
  EXPECT_EQ(render_widget_fragment(widgets::toggle("t", "on", "Power").with_compact()),
    "<div class=\"qar-widget qar-toggle-widget\" data-qar-id=\"t\" data-qar-type=\"toggle\" "
    "data-qar-bind=\"on\">"
    "<button type=\"button\" class=\"qar-toggle\" role=\"switch\" aria-checked=\"false\" "
    "data-qar-role=\"toggle\">"
    "<span class=\"qar-toggle-track\"><span class=\"qar-toggle-knob\"></span></span>"
    "<span class=\"qar-toggle-title\">Power</span>"
    "<span class=\"qar-toggle-text\" data-qar-role=\"text\">&mdash;</span></button></div>");

  // A bound title carries the role the runtime looks for, and the title is escaped.
  const std::string bound = render_widget_fragment(
    widgets::toggle("t", "on", "A<b>").with_compact().with_label_binding("cap.t"));
  EXPECT_NE(bound.find("<span class=\"qar-toggle-title\" data-qar-role=\"caption\">A&lt;b&gt;"
      "</span>"), std::string::npos) << bound;
  EXPECT_EQ(bound.find("qar-caption"), std::string::npos);

  // A plain toggle keeps its caption row; the flag is the only difference.
  const std::string plain = render_widget_fragment(widgets::toggle("t", "on", "Power"));
  EXPECT_NE(plain.find("<div class=\"qar-caption\">Power</div>"), std::string::npos);
  EXPECT_EQ(plain.find("qar-toggle-title"), std::string::npos);

  // The switch is still the touch target: the same button, read-only toggles stay disabled.
  const Widget read_only = widgets::toggle("t", "on", "P").with_compact().with_editable(false);
  EXPECT_NE(render_widget_fragment(read_only).find("data-qar-role=\"toggle\" disabled>"),
    std::string::npos);
}

TEST(HtmlRenderer, ACompactValueSharesOneLine)
{
  EXPECT_EQ(render_widget_fragment(
      widgets::value("v", "more", "More topics:").with_compact().with_label_binding("cap.v")),
    "<div class=\"qar-widget qar-value qar-value-compact\" data-qar-id=\"v\" "
    "data-qar-type=\"value\" data-qar-bind=\"more\">"
    "<div class=\"qar-caption\" data-qar-role=\"caption\">More topics:</div>"
    "<div class=\"qar-readout\"><span class=\"qar-readout-value\" data-qar-role=\"value\">"
    "&mdash;</span></div></div>");
  EXPECT_EQ(render_widget_fragment(widgets::value("v", "more", "More")).find("value-compact"),
    std::string::npos);
}

TEST(HtmlRenderer, WidgetFragmentsAreStable)
{
  // Golden fragments for the small widgets: a change here is a change to the
  // page runtime's DOM contract and must be deliberate.
  EXPECT_EQ(render_widget_fragment(widgets::label("l", "Hello")),
    "<p class=\"qar-widget qar-label\" data-qar-id=\"l\" data-qar-type=\"label\">Hello</p>");
  EXPECT_EQ(render_widget_fragment(widgets::value("v", "speed", "Speed").with_unit("m/s")),
    "<div class=\"qar-widget qar-value\" data-qar-id=\"v\" data-qar-type=\"value\" data-qar-bind=\"speed\">"
    "<div class=\"qar-caption\">Speed</div><div class=\"qar-readout\">"
    "<span class=\"qar-readout-value\" data-qar-role=\"value\">&mdash;</span>"
    "<span class=\"qar-unit\">m/s</span></div></div>");
  EXPECT_EQ(render_widget_fragment(widgets::toggle("t", "on", "Power")),
    "<div class=\"qar-widget qar-toggle-widget\" data-qar-id=\"t\" data-qar-type=\"toggle\" data-qar-bind=\"on\">"
    "<div class=\"qar-caption\">Power</div>"
    "<button type=\"button\" class=\"qar-toggle\" role=\"switch\" aria-checked=\"false\" data-qar-role=\"toggle\">"
    "<span class=\"qar-toggle-track\"><span class=\"qar-toggle-knob\"></span></span>"
    "<span class=\"qar-toggle-text\" data-qar-role=\"text\">&mdash;</span></button></div>");
  EXPECT_EQ(render_widget_fragment(widgets::button("b", "Go", "call:/go").with_confirm()),
    "<div class=\"qar-widget qar-button-widget\" data-qar-id=\"b\" data-qar-type=\"button\">"
    "<button type=\"button\" class=\"qar-btn qar-action\" data-qar-role=\"button\" data-qar-action=\"call:/go\" "
    "data-qar-confirm=\"1\"><span data-qar-role=\"text\">Go</span></button>"
    "<div class=\"qar-ack\" data-qar-role=\"ack\"></div></div>");
  EXPECT_EQ(render_widget_fragment(widgets::row("r").add(widgets::label("a", "A")).add(widgets::label("b", "B"))),
    "<div class=\"qar-row\" data-qar-id=\"r\" data-qar-type=\"row\">"
    "<p class=\"qar-widget qar-label\" data-qar-id=\"a\" data-qar-type=\"label\">A</p>"
    "<p class=\"qar-widget qar-label\" data-qar-id=\"b\" data-qar-type=\"label\">B</p></div>");
}

TEST(HtmlRenderer, ControlsRenderTheirRolesAndRanges)
{
  const std::string html = render(sample_model());
  // Slider: readout + range input with min/max/step + big stepper buttons.
  EXPECT_NE(html.find("<input class=\"qar-range\" type=\"range\" data-qar-role=\"input\" min=\"0.0\" max=\"2.0\" step=\"0.1\">"),
    std::string::npos);
  EXPECT_GE(count(html, "data-qar-role=\"dec\""), 2u);
  // Integer number input uses a numeric keyboard hint.
  EXPECT_NE(html.find("inputmode=\"numeric\""), std::string::npos);
  EXPECT_NE(html.find("inputmode=\"decimal\""), std::string::npos);
  // Choice: radiogroup of large chips, one per option, indexed.
  EXPECT_NE(html.find("role=\"radiogroup\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-index=\"1\">Manual</button>"), std::string::npos);
  // Text input has an explicit Send.
  EXPECT_NE(html.find("data-qar-role=\"send\">Send</button>"), std::string::npos);
  // Read-only vector shows readouts, editable one shows steppers per component.
  EXPECT_NE(html.find("data-qar-role=\"value\" data-qar-component=\"z\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-role=\"input\" data-qar-component=\"z\""), std::string::npos);
  // Quaternion: raw components are never editable, Euler steppers are.
  EXPECT_NE(html.find("data-qar-role=\"input\" data-qar-component=\"yaw\""), std::string::npos);
  EXPECT_EQ(html.find("data-qar-role=\"input\" data-qar-component=\"w\""), std::string::npos);
  // Table header + empty body + pager; gauge bounds; chart svg; hidden img; json pre.
  EXPECT_NE(html.find("<th>Value <span class=\"qar-unit\">V</span></th>"), std::string::npos);
  EXPECT_NE(html.find("<tbody data-qar-role=\"rows\"></tbody>"), std::string::npos);
  EXPECT_NE(html.find("data-qar-role=\"pageinfo\""), std::string::npos);
  EXPECT_NE(html.find("<div class=\"qar-gauge-bounds\"><span>0.0</span><span>1.0</span></div>"), std::string::npos);
  EXPECT_NE(html.find("<polyline class=\"qar-chart-line\" data-qar-role=\"line\" points=\"\">"), std::string::npos);
  EXPECT_NE(html.find("<img class=\"qar-image\" data-qar-role=\"img\" alt=\"Camera\" hidden>"), std::string::npos);
  EXPECT_NE(html.find("<pre class=\"qar-json\" data-qar-role=\"json\"></pre>"), std::string::npos);
  EXPECT_NE(html.find("data-qar-level=\"stale\""), std::string::npos);  // status starts stale
  // Connection indicator and status line exist for the runtime to drive.
  EXPECT_NE(html.find("id=\"qar-connection\" data-qar-state=\"offline\""), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-status\""), std::string::npos);
}

TEST(HtmlRenderer, EscapesUntrustedStringsInTextAndAttributes)
{
  UiModel model;
  const std::string hostile_topic = "/cmd\"><script>alert('x')</script>";
  model.root = widgets::panel("p", "<b>Title</b> & co").with_description(hostile_topic)
    .add(widgets::section("s", "</section><img src=x onerror=alert(1)>")
      .add(widgets::value("v", "field", hostile_topic).with_unit("<u>"))
      .add(widgets::button("b", "Go", "act\" onclick=\"evil()"))
      .add(widgets::choice("c", "mode", "M", {{"<i>opt</i>", "x"}}))
      .add(widgets::table("t", "rows", "T", {{"<th>", "name", "\"", std::nullopt}}))
      .add(widgets::image("i", "img", "alt\"><script>"))
      .add(widgets::label("l", "<script>alert(1)</script>")));
  const std::string html = render(model);
  EXPECT_EQ(html.find("<script>alert"), std::string::npos);
  EXPECT_EQ(html.find("<img src=x"), std::string::npos);
  EXPECT_NE(html.find("&lt;/section&gt;&lt;img src=x onerror=alert(1)&gt;"), std::string::npos);
  EXPECT_EQ(html.find("<b>Title"), std::string::npos);
  EXPECT_EQ(html.find("<i>opt"), std::string::npos);
  EXPECT_EQ(html.find("<u>"), std::string::npos);
  EXPECT_EQ(html.find("onclick=\"evil"), std::string::npos);
  EXPECT_NE(html.find("&lt;b&gt;Title&lt;/b&gt; &amp; co"), std::string::npos);
  EXPECT_NE(html.find("data-qar-action=\"act&quot; onclick=&quot;evil()\""), std::string::npos);
  EXPECT_NE(html.find("alt=\"alt&quot;&gt;&lt;script&gt;\""), std::string::npos);
  EXPECT_NE(html.find("<title>&lt;b&gt;Title&lt;/b&gt; &amp; co</title>"), std::string::npos);
  // The model JSON block carries the same strings, html-safe escaped: no raw '<' in it.
  const std::size_t model_start = html.find("id=\"qar-model\">");
  const std::size_t model_end = html.find("</script>", model_start);
  ASSERT_NE(model_start, std::string::npos);
  const std::string model_json = html.substr(model_start, model_end - model_start);
  EXPECT_EQ(model_json.find('<'), std::string::npos);
  EXPECT_NE(model_json.find("\\u003cscript\\u003e"), std::string::npos);
}

TEST(HtmlRenderer, InitialDataCannotEndTheScriptElement)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::value("v", "s"));
  model.initial_data = UiValue::object().set("s", "</script><script>alert(1)</script>")
    .set("u", "\xE2\x80\xA8line sep");
  const std::string html = render(model);
  // Exactly the expected script elements: config, model, data, runtime.
  EXPECT_EQ(count(html, "</script>"), 4u);
  EXPECT_EQ(count(html, "<script"), 4u);
  EXPECT_NE(html.find("\\u003c/script\\u003e\\u003cscript\\u003ealert(1)\\u003c/script\\u003e"), std::string::npos);
  EXPECT_NE(html.find("\\u2028line sep"), std::string::npos);
}

TEST(HtmlRenderer, OptionsAreHonoured)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::value("v", "s"));
  HtmlRenderOptions options;
  options.websocket_url = "ws://robot.local:8765/ws/p";
  options.page_title = "Custom title";
  options.language = "cs";
  options.reconnect_ms = 500;
  options.stale_after_ms = 1234;
  options.ping_interval_ms = 4321;
  options.include_runtime = false;
  options.include_csp = false;
  options.theme = ArTheme::light().scaled(2.0);
  const std::string html = render(model, options);
  EXPECT_NE(html.find("<html lang=\"cs\">"), std::string::npos);
  EXPECT_NE(html.find("<title>Custom title</title>"), std::string::npos);
  EXPECT_NE(html.find("\"websocket_url\":\"ws://robot.local:8765/ws/p\""), std::string::npos);
  EXPECT_NE(html.find("\"reconnect_ms\":500"), std::string::npos);
  EXPECT_NE(html.find("\"stale_after_ms\":1234"), std::string::npos);
  EXPECT_NE(html.find("\"ping_interval_ms\":4321"), std::string::npos);
  EXPECT_NE(html.find("\"panel_id\":\"p\""), std::string::npos);
  EXPECT_NE(html.find("\"protocol_version\":1"), std::string::npos);
  EXPECT_NE(html.find("--qar-touch:128px;"), std::string::npos);
  EXPECT_NE(html.find("--qar-bg:#F4F6F8;"), std::string::npos);
  EXPECT_EQ(html.find("Content-Security-Policy"), std::string::npos);
  EXPECT_EQ(html.find("window.QarPanel"), std::string::npos);
  EXPECT_EQ(count(html, "<script"), 3u);  // config, model, data only
}

TEST(HtmlRenderer, RefusesAnInvalidModelOrTheme)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::button("b", "Go", ""));  // button without action
  std::string html;
  std::vector<UiProblem> problems;
  EXPECT_FALSE(render_html_page(model, HtmlRenderOptions{}, html, problems));
  EXPECT_TRUE(html.empty());
  EXPECT_FALSE(is_valid(problems));

  model.root = widgets::panel("p", "P").add(widgets::value("v", "s"));
  HtmlRenderOptions options;
  options.theme.text = "white";
  EXPECT_FALSE(render_html_page(model, options, html, problems));
  EXPECT_TRUE(html.empty());
  bool theme_problem = false;
  for (const UiProblem & p : problems) {
    theme_problem = theme_problem || p.message.find("theme") != std::string::npos;
  }
  EXPECT_TRUE(theme_problem);

  // Warnings alone do not stop rendering, and are reported.
  model.root = widgets::panel("p", "P").add(widgets::toggle("t", "flag"));  // editable, no action
  problems.clear();
  EXPECT_TRUE(render_html_page(model, HtmlRenderOptions{}, html, problems));
  EXPECT_FALSE(html.empty());
  EXPECT_FALSE(problems.empty());
  EXPECT_TRUE(is_valid(problems));
}

TEST(HtmlRenderer, RuntimeScriptKeepsItsPromises)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("'use strict'"), std::string::npos);
  EXPECT_NE(js.find("window.QarPanel"), std::string::npos);
  EXPECT_NE(js.find("applyUpdate"), std::string::npos);
  EXPECT_NE(js.find("handleMessage"), std::string::npos);
  EXPECT_NE(js.find("PROTOCOL_VERSION = 1"), std::string::npos);
  EXPECT_EQ(js.find("innerHTML"), std::string::npos);      // data never becomes markup
  EXPECT_EQ(js.find("</script"), std::string::npos);       // it lives inside one
  EXPECT_EQ(js.find("eval("), std::string::npos);
  EXPECT_EQ(js.find("document.write"), std::string::npos);
  EXPECT_EQ(js.find("=>"), std::string::npos);             // ES2015 function syntax only
  for (unsigned char c : js) {
    ASSERT_LT(c, 0x80u) << "runtime must be pure ASCII";
  }
}

// ---- the engine that actually has to run this --------------------------------
//
// The panels render in Ultralight 1.3 (WebKit 610.4.3, Safari 14 era), not in
// Chromium; docs/SDK_COMPATIBILITY.md ("The QarOS in-AR browser") has the
// evidence and the matrix. These pin what keeps a headset session diagnosable,
// and the two CSS fallbacks that version needs.

TEST(HtmlRenderer, CarriesABootDiagnosticTheRuntimeHides)
{
  const std::string html = render(sample_model());
  EXPECT_NE(html.find("id=\"qar-diag\""), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-diag-title\""), std::string::npos);
  EXPECT_NE(html.find("id=\"qar-diag-detail\""), std::string::npos);
  EXPECT_EQ(count(html, "qar-diag\" hidden"), 0u);  // visible until the script hides it
  EXPECT_NE(html.find("did not run"), std::string::npos);

  HtmlRenderOptions bare;
  bare.include_runtime = false;
  // No runtime, no promise to hide it again: do not show a message nothing clears.
  EXPECT_EQ(render(sample_model(), bare).find("id=\"qar-diag\""), std::string::npos);
}

TEST(HtmlRenderer, TheBootHidesTheDiagnosticBoxBeforeThePagerFirstMeasures)
{
  // While the box stands the page reads taller than its viewport and the rail would turn on for a
  // page that fits, so the box is hidden first and the pager is wired after it.
  const std::string js = runtime_javascript();
  const std::size_t hidden = js.find("diagBox.hidden = true;");
  const std::size_t wired = js.find("    wirePager();");
  ASSERT_NE(hidden, std::string::npos);
  ASSERT_NE(wired, std::string::npos);
  EXPECT_LT(hidden, wired);
  EXPECT_EQ(js.find("    wirePager();", wired + 1), std::string::npos);  // one call
  EXPECT_LT(wired, js.rfind("scheduleViewportReport('connect');"));
}

TEST(HtmlRenderer, RuntimeProbesTheCapabilitiesItNeeds)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("missingCapabilities"), std::string::npos);
  EXPECT_NE(js.find("WebSocket (live data and controls)"), std::string::npos);
  EXPECT_NE(js.find("CSS custom properties"), std::string::npos);
  EXPECT_NE(js.find("inline SVG"), std::string::npos);
  EXPECT_NE(js.find("qar-diag-detail"), std::string::npos);
  EXPECT_NE(js.find("probeFlexGap"), std::string::npos);
  EXPECT_NE(js.find("data-qar-nogap"), std::string::npos);
  // Nothing newer than the engine that has to run it.
  EXPECT_EQ(js.find("Number.isInteger"), std::string::npos);
  EXPECT_EQ(js.find("?."), std::string::npos);  // optional chaining
  EXPECT_EQ(js.find("??"), std::string::npos);  // nullish coalescing
  EXPECT_EQ(js.find("`"), std::string::npos);   // template literals
  EXPECT_EQ(js.find("const "), std::string::npos);
  EXPECT_EQ(js.find("let "), std::string::npos);
}

// ---- the status line at the foot of the page ---------------------------------
//
// The script cannot run in these tests, so they pin the text of the one function that writes the
// line: it is where an error is armed to clear itself and where a newer line cancels the clear.

TEST(HtmlRenderer, RuntimeClearsAnErrorStatusLineAfterSixSeconds)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("var STATUS_ERROR_CLEAR_MS = 6000;"), std::string::npos);
  EXPECT_NE(js.find("var statusClearTimer = null;"), std::string::npos);

  // The line is written in one place, so no message can bypass the timer.
  EXPECT_EQ(count(js, "getElementById('qar-status')"), 1u);
  const std::size_t begin = js.find("function setStatusLine(level, text) {");
  ASSERT_NE(begin, std::string::npos);
  const std::size_t end = js.find("/* ---- per-type refresh ---- */", begin);
  ASSERT_NE(end, std::string::npos);
  const std::string body = js.substr(begin, end - begin);

  // A newer line cancels the pending clear before it writes anything ...
  const std::size_t cancel = body.find("clearTimeout(statusClearTimer)");
  const std::size_t write_level = body.find("setAttr(el, 'data-qar-level', level || 'neutral')");
  const std::size_t write_text = body.find("setText(el, text || '')");
  ASSERT_NE(cancel, std::string::npos);
  ASSERT_NE(write_level, std::string::npos);
  ASSERT_NE(write_text, std::string::npos);
  EXPECT_LT(cancel, write_level);
  EXPECT_LT(cancel, write_text);

  // ... and only an error arms a new one, for the six seconds, once.
  const std::size_t only_errors = body.find("if (level === 'error')");
  const std::size_t arm = body.find("setTimeout(");
  ASSERT_NE(only_errors, std::string::npos);
  ASSERT_NE(arm, std::string::npos);
  EXPECT_LT(write_text, only_errors);
  EXPECT_LT(only_errors, arm);
  EXPECT_EQ(count(body, "setTimeout("), 1u);
  EXPECT_EQ(count(body, "clearTimeout("), 1u);
  EXPECT_NE(body.find("}, STATUS_ERROR_CLEAR_MS);", arm), std::string::npos);

  // When the timer fires the line is empty and neutral again, and the timer forgets itself.
  const std::size_t fired = body.find("function () {", arm);
  ASSERT_NE(fired, std::string::npos);
  const std::string handler = body.substr(fired);
  EXPECT_NE(handler.find("statusClearTimer = null;"), std::string::npos);
  EXPECT_NE(handler.find("setAttr(el, 'data-qar-level', 'neutral');"), std::string::npos);
  EXPECT_NE(handler.find("setText(el, '');"), std::string::npos);

  // ES5, for the engine of the in-AR browser.
  EXPECT_EQ(body.find("=>"), std::string::npos);
  EXPECT_EQ(body.find("let "), std::string::npos);
  EXPECT_EQ(body.find("const "), std::string::npos);
  EXPECT_EQ(body.find('`'), std::string::npos);
}

TEST(ThemeCss, CarriesTheFallbacksWebKit610Needs)
{
  const std::string css = render_theme_css(ArTheme::dark());
  EXPECT_NE(css.find(".qar-btn:focus,"), std::string::npos);     // :focus-visible is Safari 15.4
  EXPECT_NE(css.find(":focus-visible"), std::string::npos);      // kept for engines that have it
  EXPECT_NE(css.find("[data-qar-nogap] .qar-row>*"), std::string::npos);
  EXPECT_NE(css.find(".qar-pager[hidden]"), std::string::npos);  // author display beats the UA rule
  EXPECT_EQ(css.find(":has("), std::string::npos);               // Safari 15.4
  EXPECT_EQ(css.find("aspect-ratio"), std::string::npos);        // absent from WebKit 610
  EXPECT_EQ(css.find("backdrop-filter"), std::string::npos);
  EXPECT_EQ(render_theme_css(ArTheme::dark()), css);             // still deterministic
}

// ---- reaching what does not fit ---------------------------------------------
//
// The page is laid out into a viewport the runtime chooses, not one we declare
// (docs/SDK_COMPATIBILITY.md, "The QarOS in-AR browser"), so content past its
// fold is not rasterised at all and no panel size brings it back. It is
// reachable by CLICK. The QarOS SDK has a DRAG gesture, so the pager is a
// judgement about hitting a thin thumb in mid air rather than a constraint: the
// rail is click-only on purpose.
// See qar_ui_model/scroll_paging.hpp.

TEST(HtmlRenderer, CarriesAClickPagerForContentBelowTheFold)
{
  const std::string html = render(sample_model());
  EXPECT_NE(html.find("id=\"qar-scroll\""), std::string::npos);
  // One click each, and both ends reachable directly.
  EXPECT_NE(html.find("data-qar-role=\"scroll-up\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-role=\"scroll-down\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-role=\"scroll-top\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-role=\"scroll-bottom\""), std::string::npos);
  // Without a bar there is no other cue that more content exists.
  EXPECT_NE(html.find("id=\"qar-scroll-pos\""), std::string::npos);
  EXPECT_NE(html.find("aria-label=\"Page 1 of 1\""), std::string::npos);
  // Real buttons, at the theme's touch size, not decorations.
  EXPECT_EQ(count(html, "class=\"qar-btn qar-scroll-btn"), 4u);
  EXPECT_NE(render_theme_css(ArTheme::dark()).find(
      ".qar-scroll-btn{width:var(--qar-touch);min-width:var(--qar-touch);"
      "min-height:var(--qar-touch)"), std::string::npos);

  // Nothing drives it on a static page, so nothing offers it.
  HtmlRenderOptions bare;
  bare.include_runtime = false;
  EXPECT_EQ(render(sample_model(), bare).find("id=\"qar-scroll\""), std::string::npos);
}

TEST(HtmlRenderer, ThePagerIsPresentButQuietUntilThereIsOverflow)
{
  const std::string html = render(sample_model());
  // PRESENT in the markup — an operator cannot discover a control that is not
  // there, and a hand ray has no hover to reveal one with.
  EXPECT_NE(html.find("<nav class=\"qar-scroll\""), std::string::npos);
  // ...and hidden until the runtime has MEASURED overflow, so a desktop
  // browser where the wheel already works is not cluttered.
  EXPECT_NE(html.find("id=\"qar-scroll\" aria-label=\"Page through the panel\" hidden>"),
    std::string::npos);

  const std::string css = render_theme_css(ArTheme::dark());
  EXPECT_NE(css.find(".qar-scroll[hidden]"), std::string::npos);  // beats display:flex
  EXPECT_EQ(css.find(".qar-scroll:hover"), std::string::npos);    // never hover-revealed
  // Paged layout is opt-in, driven by an attribute the runtime sets only after
  // it has measured: a page that fits is laid out exactly as without a pager.
  EXPECT_NE(css.find("[data-qar-pager] .qar-panel{"), std::string::npos);
  EXPECT_NE(css.find("overflow-y:auto"), std::string::npos);
  // position:fixed is not on the evidenced list for WebKit 610; absolute is.
  EXPECT_EQ(css.find("position:fixed"), std::string::npos);
  EXPECT_NE(css.find(".qar-scroll{position:absolute"), std::string::npos);
}

TEST(HtmlRenderer, RuntimeMeasuresItsOwnViewportAndMirrorsThePagingRules)
{
  const std::string js = runtime_javascript();
  // The page is the only thing that knows the viewport it was given.
  EXPECT_NE(js.find("window.innerWidth"), std::string::npos);
  EXPECT_NE(js.find("window.innerHeight"), std::string::npos);
  EXPECT_NE(js.find("window.devicePixelRatio"), std::string::npos);
  EXPECT_NE(js.find("scrollWidth"), std::string::npos);
  EXPECT_NE(js.find("scrollHeight"), std::string::npos);
  EXPECT_NE(js.find("type: 'viewport'"), std::string::npos);
  EXPECT_NE(js.find("css_w"), std::string::npos);
  EXPECT_NE(js.find("css_h"), std::string::npos);
  // On connect and on resize, per the task and the protocol doc.
  EXPECT_NE(js.find("'resize', function"), std::string::npos);
  EXPECT_NE(js.find("scheduleViewportReport('connect')"), std::string::npos);
  EXPECT_NE(js.find("scheduleViewportReport('resize')"), std::string::npos);

  // The paging constants are the C++ ones; the two mirror each other.
  EXPECT_NE(js.find("OVERFLOW_TOLERANCE_PX = 4"), std::string::npos);
  EXPECT_NE(js.find("PAGER_EXIT_MARGIN_PX = 32"), std::string::npos);
  EXPECT_NE(js.find("PAGE_OVERLAP_FRACTION = 0.12"), std::string::npos);
  EXPECT_NE(js.find("MIN_PAGE_STEP_FRACTION = 0.5"), std::string::npos);
  EXPECT_DOUBLE_EQ(kOverflowTolerancePx, 4.0);
  EXPECT_DOUBLE_EQ(kPagerExitMarginPx, 32.0);
  EXPECT_DOUBLE_EQ(kPageOverlapFraction, 0.12);
  EXPECT_DOUBLE_EQ(kMinPageStepFraction, 0.5);

  // Click, and only click: the rail commits one complete jump per press, and
  // must not grow a drag affordance, although AR offers a drag gesture.
  EXPECT_NE(js.find("addEventListener('click'"), std::string::npos);
  EXPECT_EQ(js.find("mousedown"), std::string::npos);
  EXPECT_EQ(js.find("mousemove"), std::string::npos);
  EXPECT_EQ(js.find("pointerdown"), std::string::npos);
  EXPECT_EQ(js.find("mouseover"), std::string::npos);
}

// ---- fitting the page to the viewport it is given ---------------------------
//
// The QarOS runtime lays a website panel out in a fixed 500 x 500 CSS px box
// whatever metres we declare (measured; docs/SDK_COMPATIBILITY.md, "The QarOS
// in-AR browser"). A page drawn for 756 px does not overflow such a box, it
// SHRINKS into it, until the text collides — so the page scales its own theme
// down and the server grows the panel by the same factor in metres. See
// qar_ui_model/viewport_fit.hpp; these pin the half that ships in the page.

TEST(ThemeCss, TheRowBasisIsAThemeSizeSoTheFitCanScaleIt)
{
  const std::string css = render_theme_css(ArTheme::dark());
  // The flex basis is a custom property, not a literal 260px in the component
  // rules where nothing could reach it, for two reasons: the fit scales it with
  // the rest of the theme, and a single-column layout sets it to 100% so a row
  // cannot put two children side by side.
  EXPECT_NE(css.find("--qar-col:260px;"), std::string::npos);
  EXPECT_NE(
    css.find(".qar-row>*{flex-grow:1;flex-shrink:1;flex-basis:var(--qar-col);min-width:0}"),
    std::string::npos);
  EXPECT_EQ(css.find("260px;min-width:0"), std::string::npos) << "no literal left behind";
  // Longhands, not `flex: 1 1 var(--qar-col)`: var() inside a shorthand is the
  // shakier half of CSS Variables support on the engines this has to run on.
  EXPECT_EQ(css.find("flex:1 1 var("), std::string::npos);

  // It scales with everything else, which is the whole point.
  EXPECT_NE(render_theme_css(ArTheme::dark().scaled(0.5)).find("--qar-col:130px;"),
    std::string::npos);
}

TEST(HtmlRenderer, ThePageCarriesWhatItNeedsToFitItself)
{
  const std::string html = render(sample_model());
  // Everything the browser cannot measure for itself, measured here: how wide
  // this page wants to be at one, two and three columns, what the pager rail
  // costs the content column, and the theme's own pixel sizes.
  EXPECT_NE(html.find("\"fit\":{"), std::string::npos);
  EXPECT_NE(html.find("\"natural_w\":["), std::string::npos);
  EXPECT_NE(html.find("\"reserve_px\":112"), std::string::npos);
  EXPECT_NE(html.find("\"min_scale\":0.25"), std::string::npos);
  EXPECT_NE(html.find("\"max_scale\":1"), std::string::npos);
  EXPECT_NE(html.find("\"deadband\":0.02"), std::string::npos);
  // The variable list is the stylesheet's own, so a size added to the theme
  // cannot be forgotten by the half that scales it.
  EXPECT_NE(html.find("\"vars\":{\"--qar-font\":22,"), std::string::npos);
  EXPECT_NE(html.find("\"--qar-col\":260"), std::string::npos);
  EXPECT_NE(html.find("\"--qar-touch\":64"), std::string::npos);

  // Nothing runs on a static page, so nothing is promised to it.
  HtmlRenderOptions bare;
  bare.include_runtime = false;
  EXPECT_EQ(render(sample_model(), bare).find("\"fit\":{"), std::string::npos);
}

TEST(HtmlRenderer, RuntimeMirrorsTheFitRules)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("function applyFit("), std::string::npos);
  EXPECT_NE(js.find("function fitColumns("), std::string::npos);
  EXPECT_NE(js.find("function fitScale("), std::string::npos);
  EXPECT_NE(js.find("function fitQuantise("), std::string::npos);

  // The scale is the viewport over the page plus the rail — one division, the
  // same one qar_ui_model::theme_scale_for makes.
  EXPECT_NE(js.find("viewport / (naturalWidth + num(fitConfig.reserve_px))"), std::string::npos);
  // Snapped DOWN onto the whole-pixel body font (quantise_theme_scale), and
  // the per-size rounding mirrors ArTheme::scaled, floor of one pixel included.
  EXPECT_NE(js.find("Math.floor(baseFont * scale + 1e-9)"), std::string::npos);
  EXPECT_NE(js.find("Math.max(1, Math.round(num(vars[name]) * scale))"), std::string::npos);
  // One column means one child per line, whatever the basis rounds to.
  EXPECT_NE(js.find("setProperty('--qar-col', '100%')"), std::string::npos);

  // Applied before anything is registered or drawn, so the first paint is the
  // fitted one, and re-applied on resize BEFORE the pager is re-measured.
  EXPECT_NE(js.find("applyFit('boot');"), std::string::npos);
  EXPECT_NE(js.find("applyFit('resize'); updatePager();"), std::string::npos);
  // Exposed so a harness can drive it without a headset.
  EXPECT_NE(js.find("applyFit: applyFit"), std::string::npos);

  // Still nothing newer than the engine that has to run it.
  EXPECT_EQ(js.find("Object.assign"), std::string::npos);
  EXPECT_EQ(js.find("=>"), std::string::npos);
}

// ---- the optional primitives of the AR control pages ------------------------------------------

namespace
{

AnimationShape
anim_shape(
  AnimationShapeKind kind, std::vector<double> coords, AnimationInk ink = AnimationInk::Ink)
{
  AnimationShape out;
  out.kind = kind;
  out.ink = ink;
  out.coords = std::move(coords);
  return out;
}

Widget
tiny_animation()
{
  AnimationShape dot =
    anim_shape(AnimationShapeKind::Circle, {200.0, 112.5, 10.0}, AnimationInk::A);
  dot.filled = true;
  AnimationShape word = anim_shape(AnimationShapeKind::Text, {20.0, 30.0}, AnimationInk::Muted);
  word.text = "a<b";
  AnimationFrame first;
  first.shapes = {anim_shape(AnimationShapeKind::Line, {10.0, 200.0, 390.0, 200.0}), dot};
  first.caption = "Aim at the floor";
  AnimationFrame second;
  second.shapes = {anim_shape(AnimationShapeKind::Polyline, {20.0, 20.0, 60.0, 60.0}),
    anim_shape(AnimationShapeKind::Rect, {150.0, 100.0, 40.0, 20.0}, AnimationInk::B), word};
  second.caption = "Press & hold";
  return widgets::animation("anim", {first, second});
}

}  // namespace

TEST(Primitives, ARowKeepsItsColumnsAndItsWeights)
{
  EXPECT_EQ(render_widget_fragment(widgets::row("r").with_cols(2)),
    "<div class=\"qar-row\" data-qar-id=\"r\" data-qar-type=\"row\" data-qar-cols=\"2\"></div>");
  EXPECT_EQ(render_widget_fragment(widgets::row("r").add(widgets::label("a", "A").with_weight(3))
      .add(widgets::label("b", "B"))),
    "<div class=\"qar-row\" data-qar-id=\"r\" data-qar-type=\"row\" data-qar-weights=\"1\">"
    "<p class=\"qar-widget qar-label qar-w3\" data-qar-id=\"a\" data-qar-type=\"label\">A</p>"
    "<p class=\"qar-widget qar-label\" data-qar-id=\"b\" data-qar-type=\"label\">B</p></div>");
  // Without them a row is what it was.
  EXPECT_EQ(render_widget_fragment(widgets::row("r")),
    "<div class=\"qar-row\" data-qar-id=\"r\" data-qar-type=\"row\"></div>");
}

TEST(Primitives, ASecondLineStandsInTheSwitchTheButtonAndTheReadout)
{
  EXPECT_EQ(render_widget_fragment(
      widgets::toggle("t", "on", "Power").with_compact().with_detail_binding("t.detail")),
    "<div class=\"qar-widget qar-toggle-widget\" data-qar-id=\"t\" data-qar-type=\"toggle\" "
    "data-qar-bind=\"on\"><button type=\"button\" class=\"qar-toggle\" role=\"switch\" "
    "aria-checked=\"false\" data-qar-role=\"toggle\"><span class=\"qar-toggle-track\">"
    "<span class=\"qar-toggle-knob\"></span></span><span class=\"qar-toggle-lines\">"
    "<span class=\"qar-toggle-title\">Power</span><span class=\"qar-detail\" "
    "data-qar-role=\"detail\"></span></span><span class=\"qar-toggle-text\" "
    "data-qar-role=\"text\">&mdash;</span></button></div>");
  EXPECT_EQ(render_widget_fragment(
      widgets::button("b", "Open", "act").with_compact().with_detail_binding("b.detail")),
    "<div class=\"qar-widget qar-button-widget qar-button-compact\" data-qar-id=\"b\" "
    "data-qar-type=\"button\"><button type=\"button\" class=\"qar-btn qar-action\" "
    "data-qar-role=\"button\" data-qar-action=\"act\"><span class=\"qar-btn-lines\">"
    "<span data-qar-role=\"text\">Open</span><span class=\"qar-detail\" "
    "data-qar-role=\"detail\"></span></span></button></div>");
  const std::string value = render_widget_fragment(
    widgets::value("v", "a", "A").with_detail_binding("v.detail"));
  EXPECT_NE(value.find("&mdash;</span></div><span class=\"qar-detail\" data-qar-role=\"detail\">"
      "</span></div>"), std::string::npos) << value;
  // A plain toggle puts the line after its caption, above the switch.
  EXPECT_NE(render_widget_fragment(widgets::toggle("t", "on", "P").with_detail_binding("d"))
    .find("<div class=\"qar-caption\">P</div><span class=\"qar-detail\""), std::string::npos);
}

TEST(Primitives, ACompactChoiceAndStatusLightHaveNoCaptionRow)
{
  const std::string choice = render_widget_fragment(
    widgets::choice("c", "tab", "Tab", {{"A", "a"}, {"B", "b"}}).with_compact());
  EXPECT_EQ(choice.find("qar-caption"), std::string::npos);
  EXPECT_NE(choice.find("class=\"qar-widget qar-choice-widget qar-choice-compact\""),
    std::string::npos);
  const std::string light = render_widget_fragment(
    widgets::status_light("s", "x", "QarOS").with_compact().with_detail_binding("x.detail"));
  EXPECT_EQ(light.find("qar-caption"), std::string::npos);
  EXPECT_NE(light.find("&mdash;</span><span class=\"qar-detail\" data-qar-role=\"detail\">"
      "</span></div></div>"), std::string::npos) << light;
  // Without compact both keep the caption row they always had.
  EXPECT_NE(render_widget_fragment(widgets::choice("c", "tab", "Tab", {{"A", "a"}}))
    .find("<div class=\"qar-caption\">Tab</div>"), std::string::npos);
}

TEST(Primitives, AnAnimationIsOneGroupAndOneCaptionPerFrame)
{
  const std::string html = render_widget_fragment(tiny_animation());
  EXPECT_EQ(html.rfind("<div class=\"qar-widget qar-anim\" data-qar-id=\"anim\" "
      "data-qar-type=\"animation\" data-qar-frame-ms=\"250\" data-qar-hold-ms=\"500\">"
      "<svg class=\"qar-anim-svg\" viewBox=\"0 0 400 224\" data-qar-role=\"svg\" "
      "aria-hidden=\"true\"><g data-qar-frame=\"0\">", 0), 0u) << html;
  EXPECT_NE(html.find("<line class=\"qar-anim-ink\" x1=\"10\" y1=\"200\" x2=\"390\" y2=\"200\">"
      "</line>"), std::string::npos);
  EXPECT_NE(html.find("<circle class=\"qar-anim-a qar-anim-fill\" cx=\"200\" cy=\"112.5\" r=\"10\">"
      "</circle></g><g data-qar-frame=\"1\" style=\"display:none\">"), std::string::npos);
  EXPECT_NE(html.find("<polyline class=\"qar-anim-ink\" points=\"20,20 60,60\"></polyline>"),
    std::string::npos);
  EXPECT_NE(html.find("<rect class=\"qar-anim-b\" x=\"150\" y=\"100\" width=\"40\" height=\"20\">"
      "</rect>"), std::string::npos);
  // A text is escaped like any other string of the page.
  EXPECT_NE(html.find("<text class=\"qar-anim-muted\" x=\"20\" y=\"30\">a&lt;b</text></g></svg>"),
    std::string::npos);
  EXPECT_NE(html.find("<p class=\"qar-anim-caption\" data-qar-frame=\"0\">Aim at the floor</p>"
      "<p class=\"qar-anim-caption\" data-qar-frame=\"1\" style=\"display:none\">"
      "Press &amp; hold</p></div>"), std::string::npos);
  EXPECT_EQ(count(html, "<g "), 2u);
  EXPECT_EQ(count(html, "<p "), 2u);
}

TEST(Primitives, TheEmbeddedModelCarriesTheFrameCountNotThePictures)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::column("c").add(tiny_animation()));
  const std::string html = render(model);
  EXPECT_NE(html.find("\"nframes\":2"), std::string::npos);
  EXPECT_NE(html.find("\"frameMs\":250"), std::string::npos);
  EXPECT_EQ(html.find("\"frames\""), std::string::npos);
  // The pictures stand in the markup once and nowhere else.
  EXPECT_EQ(count(html, "<circle"), 1u);
  EXPECT_EQ(count(html, "cx=\"200\""), 1u);
  // The model that was rendered keeps them.
  EXPECT_EQ(model.root.children[0].children[0].frames.size(), 2u);
}

TEST(Primitives, TheOverlayChromeHasNoHeaderAndNoStatusLine)
{
  UiModel model;
  model.root = widgets::panel("p", "Title of the page").with_description("a subtitle")
    .add(widgets::label("l", "Row"));
  HtmlRenderOptions overlay;
  overlay.chrome = PageChrome::Overlay;
  const std::string html = render(model, overlay);
  // (The stylesheet names these classes; the markup must not use them.)
  EXPECT_EQ(html.find("class=\"qar-title\""), std::string::npos);
  EXPECT_EQ(html.find("class=\"qar-header\""), std::string::npos);
  EXPECT_EQ(html.find("class=\"qar-subtitle\""), std::string::npos);
  EXPECT_EQ(html.find("class=\"qar-footer\""), std::string::npos);
  EXPECT_EQ(html.find("id=\"qar-status\""), std::string::npos);
  EXPECT_NE(html.find("<main class=\"qar-panel qar-panel-overlay\" data-qar-id=\"p\" "
      "data-qar-type=\"panel\"><div class=\"qar-conn qar-conn-overlay\" id=\"qar-connection\" "
      "data-qar-state=\"offline\">"), std::string::npos);
  EXPECT_NE(html.find(
      "id=\"qar-connection-text\">Offline</span></div><div class=\"qar-panel-body\">"
      "<p class=\"qar-widget qar-label\""), std::string::npos);
  // The page chip the runtime fills is still there, once; the standard page is unchanged.
  EXPECT_EQ(count(html, "id=\"qar-connection\""), 1u);
  const std::string standard = render(model);
  EXPECT_NE(standard.find("<h1 class=\"qar-title\">Title of the page</h1>"), std::string::npos);
  EXPECT_NE(standard.find("id=\"qar-status\""), std::string::npos);
  EXPECT_EQ(standard.find("qar-panel-overlay"), std::string::npos);
}

TEST(Primitives, TheStylesheetOfThePrimitivesComesOnlyWithTheirUse)
{
  const std::string base_css = render_theme_css(ArTheme::dark());
  const std::string primitives = render_primitives_css(ArTheme::dark());
  EXPECT_FALSE(primitives.empty());
  EXPECT_LT(primitives.size(), 16000u);  // one string literal of the MSVC limit
  EXPECT_EQ(primitives.find("hover"), std::string::npos);
  EXPECT_EQ(render_primitives_css(ArTheme::dark()), primitives);  // deterministic
  for (const char * rule : {".qar-detail", "data-qar-cols=\"2\"", "data-qar-weights",
      "data-qar-active=\"1\"",
      "data-qar-active=\"b\"", "data-qar-indent=\"6\"", "data-qar-disabled=\"1\"",
      "data-qar-socket=\"offline\"", ".qar-panel-overlay", ".qar-scroll-host", ".qar-anim-svg",
      "data-qar-noanim"})
  {
    EXPECT_NE(primitives.find(rule), std::string::npos) << rule;
  }
  // The text of a compact button and of a choice chip never wraps: a long one is cut with "...".
  EXPECT_NE(
    primitives.find(
      ".qar-button-compact .qar-btn,.qar-choice-compact .qar-chip"
      "{white-space:nowrap;overflow:hidden}"),
    std::string::npos);
  EXPECT_NE(primitives.find("text-overflow:ellipsis"), std::string::npos);
  // The plain button keeps its wrapping: a long label of a generated page needs it.
  EXPECT_EQ(render_theme_css(ArTheme::dark()).find("white-space:nowrap;overflow:hidden"),
    std::string::npos);
  // Every length is a calc() over the theme's variables; the one exemption is the drawing.
  std::string stripped = primitives;
  for (const char * allowed : {"stroke-width:3", "font-size:18px"}) {
    for (std::size_t at = stripped.find(allowed); at != std::string::npos;
      at = stripped.find(allowed)) {
      stripped.erase(at, std::string(allowed).size());
    }
  }
  for (std::size_t i = 1; i < stripped.size(); ++i) {
    if (stripped[i] == 'p' && stripped[i + 1] == 'x' && stripped[i - 1] >= '0' &&
        stripped[i - 1] <= '9') {
      ADD_FAILURE() << "a bare pixel length near: " << stripped.substr(i > 30 ? i - 30 : 0, 40);
      break;
    }
  }

  // A model that uses none of them renders the stylesheet it always had; one that does gets the
  // rules after it.
  UiModel plain;
  plain.root = widgets::panel("p", "P").add(widgets::value("v", "a"));
  const std::string plain_html = render(plain);
  EXPECT_EQ(plain_html.find(".qar-detail"), std::string::npos);
  EXPECT_FALSE(model_uses_primitives(plain));
  UiModel used;
  used.root = widgets::panel("p", "P").add(widgets::button("b", "B", "a").with_compact());
  const std::string used_html = render(used);
  EXPECT_TRUE(model_uses_primitives(used));
  EXPECT_NE(used_html.find(base_css + primitives + "</style>"), std::string::npos);
  EXPECT_EQ(count(used_html, "\n.qar-detail{"), 1u);
  for (const auto & widget : {
      widgets::row("r").with_cols(2), widgets::column("c").with_scroll_host(),
      widgets::value("v", "a").with_detail_binding("d"), widgets::label("l", "x").with_weight(2),
      widgets::toggle("t", "a").with_active_binding("m"),
      widgets::row("w").with_indent_binding("i"),
      widgets::toggle("e", "a").with_enabled_binding("e"), tiny_animation(),
      widgets::column("q").with_visible_binding("a").with_visible_equals(UiValue("x"))})
  {
    UiModel one;
    one.root = widgets::panel("p", "P").add(widget);
    EXPECT_TRUE(model_uses_primitives(one)) << widget.id;
  }
  HtmlRenderOptions overlay;
  overlay.chrome = PageChrome::Overlay;
  EXPECT_NE(render(plain, overlay).find(".qar-conn-overlay"), std::string::npos);
}

TEST(Primitives, AScrollHostMarksItselfAndItsPanel)
{
  EXPECT_EQ(render_widget_fragment(widgets::column("h").with_scroll_host()),
    "<div class=\"qar-column qar-scroll-host\" data-qar-id=\"h\" data-qar-type=\"column\"></div>");
  EXPECT_NE(render_widget_fragment(widgets::section("h", "S").with_scroll_host())
    .find("<section class=\"qar-section qar-scroll-host\""), std::string::npos);
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::column("h").with_scroll_host());
  EXPECT_NE(render(model).find("<main class=\"qar-panel qar-hosted\""), std::string::npos);
  model.root.children[0].scroll_host = false;
  EXPECT_EQ(render(model).find("qar-hosted\""), std::string::npos);
}

TEST(Primitives, TheRuntimeReadsTheNewBindingsAndStaysEs5)
{
  const std::string js = runtime_javascript();
  for (const char * token : {"w.showEq", "sameValue(getPath(doc, entry.showSegs), w.showEq)",
      "w.detailBind", "w.activeBind", "w.indentBind", "w.enabledBind", "data-qar-active",
      "data-qar-indent", "data-qar-disabled", "data-qar-socket", "data-qar-noanim",
      "function sendProbe(", "type: 'probe'", "svg_anim", "inner_scroll", "flex_gap", "boot_ms",
      "function setupAnimations(", "function stepAnimation(", "offsetParent", "frameMs", "holdMs",
      "hostEl", ".qar-hosted .qar-scroll-host"})
  {
    EXPECT_NE(js.find(token), std::string::npos) << token;
  }
  // The word of the active binding is a short lower-case word, 1 to 8 letters.
  EXPECT_NE(js.find("/^[a-z]{1,8}$/"), std::string::npos);
  // The level of the indent is clamped to 0..6.
  EXPECT_NE(js.find("Math.max(0, Math.min(6, Math.floor(level)))"), std::string::npos);
  // One timer for every animation, and none in a page that has none.
  EXPECT_EQ(count(js, "stepAnimation(animations["), 1u);
  EXPECT_NE(js.find("if (animations.length) {"), std::string::npos);
  // The page sends its probe after its hello.
  EXPECT_NE(js.find("runtime: RUNTIME });\n      sendProbe();"), std::string::npos);
  // A page whose socket is not open takes no new value.
  EXPECT_NE(js.find("if (!(ws && ws.readyState === 1)) { refresh(entry); return null; }"),
    std::string::npos);
  EXPECT_EQ(js.find("innerHTML"), std::string::npos);
  EXPECT_EQ(js.find("eval("), std::string::npos);
  EXPECT_EQ(js.find("=>"), std::string::npos);
  EXPECT_EQ(js.find("http://"), std::string::npos);  // the SVG namespace is written in pieces
  for (unsigned char c : js) {
    ASSERT_LT(c, 0x80u) << "runtime must be pure ASCII";
  }
}

TEST(Primitives, ThePagerRailOfAHostThatHoldsFramesFollowsTheHostsOwnOverflow)
{
  // The page of each frame pages itself, so a page whose scroll host holds frames raises its rail
  // only for what the host holds itself, by the host's own overflow and not by the height of the
  // document; the check for frames is made once at boot, after the host is known.
  const std::string js = runtime_javascript();
  EXPECT_NE(
    js.find("hostHoldsFrames = !!(hostEl && hostEl.querySelector('[data-qar-type=\"frame\"]'))"),
    std::string::npos);
  EXPECT_NE(js.find("if (hostHoldsFrames) {"), std::string::npos);
  EXPECT_NE(js.find("setPagerMode(view > 0 && content > view + OVERFLOW_TOLERANCE_PX);"),
    std::string::npos);
  EXPECT_LT(js.find("hostEl = document.querySelector('.qar-hosted .qar-scroll-host');"),
    js.find("hostHoldsFrames = !!("));
}

TEST(Primitives, AnAnimationPageStaysUnderTheByteBudget)
{
  // 8 frames of 12 shapes, the size of the animations of the tool help: one widget well under
  // 8 KB of markup, so that 8 of them stay under 64 KB.
  std::vector<AnimationFrame> frames;
  for (int f = 0; f < 8; ++f) {
    AnimationFrame frame;
    for (int s = 0; s < 12; ++s) {
      frame.shapes.push_back(anim_shape(AnimationShapeKind::Line,
          {10.0 * s, 20.0 + f, 10.0 * s + 40.0, 100.0 + f}));
    }
    frame.caption = "Step " + std::to_string(f);
    frames.push_back(std::move(frame));
  }
  const std::string html = render_widget_fragment(widgets::animation("big", frames));
  EXPECT_LT(html.size(), 8u * 1024u) << html.size();
}

TEST(Primitives, AReservedColumnAndACompactLabelMarkTheirMarkup)
{
  EXPECT_EQ(render_widget_fragment(widgets::column("c").with_min_rows(1)),
    "<div class=\"qar-column\" data-qar-id=\"c\" data-qar-type=\"column\" "
    "data-qar-min-rows=\"1\"></div>");
  EXPECT_EQ(render_widget_fragment(widgets::label("l", "Text").with_compact()),
    "<p class=\"qar-widget qar-label qar-label-small\" data-qar-id=\"l\" data-qar-type=\"label\">"
    "Text</p>");
  EXPECT_EQ(render_widget_fragment(widgets::label("l", "Text")),
    "<p class=\"qar-widget qar-label\" data-qar-id=\"l\" data-qar-type=\"label\">Text</p>");
  // The runtime sets the text of a label from the document.
  EXPECT_NE(runtime_javascript().find("w.type === 'label'"), std::string::npos);
}

TEST(Primitives, TheMeasureKnowsTheNewPrimitives)
{
  const ArTheme theme = ArTheme::dark();
  const double touch = theme.touch_target_px;
  const double small = theme.small_font_px * kPageLineHeight;
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::button("b", "B", "a").with_compact(), theme), touch);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(
      widgets::button("b", "B", "a").with_compact().with_detail_binding("d"), theme),
    touch);
  EXPECT_GT(measure_widget_height(widgets::button("b", "B", "a"), theme), touch) << "the ack line";
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::choice("c", "x", "C", {{"A", "a"}}).with_compact(), theme),
    touch);
  EXPECT_GT(measure_widget_height(widgets::choice("c", "x", "C", {{"A", "a"}}), theme), touch);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::status_light("s", "x").with_compact(), theme), theme.chip_px);
  EXPECT_DOUBLE_EQ(measure_widget_height(widgets::label("l", "x").with_compact(), theme), small);
  EXPECT_GT(measure_widget_height(widgets::label("l", "x"), theme), small);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::toggle("t", "x").with_compact().with_detail_binding("d"), theme),
    touch);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::value("v", "x", "V").with_detail_binding("d"), theme),
    measure_widget_height(widgets::value("v", "x", "V"), theme) + small + theme.gap_tight_px);

  // An animation is its picture (400 x 224 design px at the default block) and one line of text.
  const double picture = theme.block_px * 28.0 / 15.0;
  EXPECT_DOUBLE_EQ(picture, 224.0);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(tiny_animation(), theme),
    picture + theme.gap_tight_px + theme.base_font_px * kPageLineHeight);

  // A row of four with two columns is two lines; with weights it stays one.
  Widget grid = widgets::row("g").with_cols(2);
  Widget strip = widgets::row("s");
  for (int i = 0; i < 4; ++i) {
    grid.add(widgets::button("b" + std::to_string(i), "B", "a").with_compact());
    strip.add(widgets::button("w" + std::to_string(i), "B", "a").with_compact().with_weight(1 + i));
  }
  EXPECT_DOUBLE_EQ(measure_widget_height(grid, theme), 2 * touch + theme.gap_px);
  EXPECT_DOUBLE_EQ(measure_widget_height(strip, theme), touch);
  Widget wide = widgets::row("w3").with_cols(3);
  for (int i = 0; i < 3; ++i) {
    wide.add(widgets::button("c" + std::to_string(i), "B", "a").with_compact());
  }
  EXPECT_DOUBLE_EQ(measure_widget_height(wide, theme), touch);

  // A reserved column keeps the height of its rows when it is empty or short, and grows past it.
  EXPECT_DOUBLE_EQ(measure_widget_height(widgets::column("c").with_min_rows(1), theme), touch);
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::column("c").with_min_rows(3), theme),
    3 * touch + 2 * theme.touch_gap_px);
  Widget tall = widgets::column("c").with_min_rows(1);
  tall.add(widgets::button("a", "A", "a").with_compact()).add(
    widgets::button("b", "B", "a").with_compact());
  EXPECT_DOUBLE_EQ(measure_widget_height(tall, theme), 2 * touch + theme.gap_px);
}

// ---- frames, notices and the table rules --------------------------------------------------------

namespace
{

UiModel
frame_page()
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(
    widgets::column("host").with_scroll_host()
    .add(widgets::frame("fr0", "Topic 0", "frames.f0.src")
      .with_visible_binding("tabs.slot").with_visible_equals(UiValue("0"))
      .with_ready_binding("frames.f0.ready").with_loading_binding("frames.f0.loading")));
  return model;
}

}  // namespace

TEST(Frames, AFrameIsOneIframeAndOneWaitingTextAndStartsHiddenOnABlankPage)
{
  const std::string html = render_widget_fragment(
    widgets::frame("fr0", "Topic 0", "frames.f0.src").with_visible_binding("tabs.slot")
    .with_visible_equals(UiValue("0")));
  EXPECT_EQ(html,
    "<div class=\"qar-widget qar-frame-host\" data-qar-id=\"fr0\" data-qar-type=\"frame\" "
    "style=\"display:none\"><iframe class=\"qar-frame\" data-qar-role=\"frame\" "
    "data-qar-ready=\"0\" src=\"about:blank\" scrolling=\"no\" title=\"Topic 0\"></iframe>"
    "<div class=\"qar-frame-loading\" data-qar-role=\"loading\"></div></div>");
  // The address of the page never stands in the markup: it comes from the document.
  EXPECT_EQ(html.find("/p/"), std::string::npos);
}

TEST(Frames, TheModelBlockCarriesTheThreeBindingsAndThePageAllowsOnlyItsOwnFrames)
{
  const UiModel model = frame_page();
  EXPECT_TRUE(model_has_frame(model));
  EXPECT_TRUE(model_uses_primitives(model));
  const std::string html = render(model);
  for (const char * key : {"\"srcBind\":\"frames.f0.src\"", "\"readyBind\":\"frames.f0.ready\"",
      "\"loadingBind\":\"frames.f0.loading\"", "\"type\":\"frame\""})
  {
    EXPECT_NE(html.find(key), std::string::npos) << key;
  }
  EXPECT_NE(html.find("base-uri 'none'; form-action 'none'; frame-src 'self'\">"),
    std::string::npos);
  EXPECT_NE(html.find(".qar-frame-host{"), std::string::npos) << "the rules come with the widget";

  // A page without a frame keeps the policy it always had, and no rule of the frame.
  const std::string plain = render(sample_model());
  EXPECT_EQ(plain.find("frame-src"), std::string::npos);
  EXPECT_NE(plain.find("base-uri 'none'; form-action 'none'\">"), std::string::npos);
  EXPECT_FALSE(model_has_frame(sample_model()));
  EXPECT_EQ(plain.find(".qar-frame-host"), std::string::npos);

  // Without the policy meta there is nothing to extend.
  HtmlRenderOptions bare;
  bare.include_csp = false;
  EXPECT_EQ(render(model, bare).find("frame-src"), std::string::npos);
}

TEST(Frames, TheRuntimeLoadsOnlyAddressesOfThisServerAndWritesTheAddressOnce)
{
  const std::string js = runtime_javascript();
  const std::string key = "var FRAME_SRC = /";
  const std::size_t begin = js.find(key);
  ASSERT_NE(begin, std::string::npos);
  const std::size_t end = js.find("/;", begin);
  ASSERT_NE(end, std::string::npos);
  const std::regex allowed(js.substr(begin + key.size(), end - begin - key.size()));
  const std::string token = "0123456789abcdef0123456789abcdef";
  EXPECT_TRUE(std::regex_search("/p/" + token + "/", allowed));
  EXPECT_TRUE(std::regex_search("/p/" + token + "/?frame=1", allowed));
  const std::vector<std::string> refused = {
    "http://x/", "https://x/p/" + token + "/", "javascript:alert(1)", "//x/p/" + token + "/",
    "data:text/html,x", "about:blank", "/", "/p/", "/p/short/", "/p/" + token,
    "/p/" + token + "/../x", "/p/" + token + "/x", "/p/0123456789ABCDEF0123456789ABCDEF/",
    "/q/" + token + "/", " /p/" + token + "/", "/p/" + token + "/ ",
    "/p/" + token + "/?<script>"};
  for (const std::string & bad : refused) {
    EXPECT_FALSE(std::regex_search(bad, allowed)) << bad;
  }

  // The address is an attribute write that happens only when it changes; refused ones are counted.
  EXPECT_NE(js.find("function refreshFrame("), std::string::npos);
  EXPECT_NE(js.find("if (entry.frameSrc !== want) {"), std::string::npos);
  EXPECT_NE(js.find("frame.setAttribute('src', want);"), std::string::npos);
  EXPECT_NE(js.find("frameRefused++"), std::string::npos);
  EXPECT_NE(js.find("case 'frame':"), std::string::npos);
  EXPECT_NE(js.find("w.srcBind"), std::string::npos);
  EXPECT_NE(js.find("w.readyBind"), std::string::npos);
  EXPECT_NE(js.find("w.loadingBind"), std::string::npos);
}

TEST(Frames, TheRuntimeTestsFrameLoadingBeforeItSpeaksOfIt)
{
  const std::string js = runtime_javascript();
  // The test runs only for a page with a frame widget and the probe waits for its answer.
  EXPECT_NE(js.find("if (hasFrame) { startFrameTest(); }"), std::string::npos);
  EXPECT_NE(js.find("if (frameTest === 'pending') { probeWaiting = true; return; }"),
    std::string::npos);
  EXPECT_NE(js.find("var FRAME_TEST_MS = 5000;"), std::string::npos);
  EXPECT_NE(js.find("body.frame_load = frameTest === 'ok';"), std::string::npos);
  // The copy of the page that the test frame loads stops before it connects.
  EXPECT_NE(js.find("window.location.hash === '#qar-frame-probe') { return; }"),
    std::string::npos);
  EXPECT_NE(js.find("'#qar-frame-probe'"), std::string::npos);
}

TEST(Frames, APageInsideAFrameMarksItselfAndReportsNoViewport)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("embedded = window.self !== window.top;"), std::string::npos);
  EXPECT_NE(js.find("setAttribute('data-qar-embedded', '1')"), std::string::npos);
  EXPECT_NE(js.find("if (embedded) { return false; }"), std::string::npos);

  const std::string css = render_theme_css(ArTheme::dark());
  for (const char * rule : {"[data-qar-embedded] .qar-header", "[data-qar-embedded] .qar-footer",
      "[data-qar-embedded] .qar-conn-overlay", "[data-qar-embedded] [data-qar-id=\"tp_back_bar\"]"})
  {
    EXPECT_NE(css.find(rule), std::string::npos) << rule;
  }
  // The rail of the page itself stays.
  EXPECT_EQ(css.find("[data-qar-embedded] .qar-scroll"), std::string::npos);
}

TEST(Frames, TheFrameFillsItsParentAndAnUnreadyFrameIsInvisible)
{
  const std::string css = render_primitives_css(ArTheme::dark());
  for (const char * rule : {
      ".qar-frame-host{position:relative;flex:1 1 auto;min-height:var(--qar-block)}",
      ".qar-frame{position:absolute;top:0;left:0;width:100%;height:100%;border:0;",
      ".qar-frame[data-qar-ready=\"0\"]{visibility:hidden}",
      ".qar-frame[data-qar-ready=\"1\"]+.qar-frame-loading,.qar-frame-loading:empty{display:none}"})
  {
    EXPECT_NE(css.find(rule), std::string::npos) << rule;
  }
}

TEST(Frames, TheMeasureCountsAFrameAsFourBlocks)
{
  const ArTheme theme;
  EXPECT_DOUBLE_EQ(
    measure_widget_height(widgets::frame("f", "F", "a.src"), theme), 4.0 * theme.block_px);
}

TEST(Notice, AWarnToneMarksTheContainerAndComesWithItsRules)
{
  Widget notice = widgets::column("n").with_tone("warn")
    .add(widgets::label("n_t", "Goal is armed")).add(widgets::label("n_l", "line"))
    .add(widgets::label("n_h", "hint").with_compact());
  const std::string html = render_widget_fragment(notice);
  EXPECT_NE(html.find("<div class=\"qar-column qar-notice qar-notice-warn\" data-qar-id=\"n\""),
    std::string::npos) << html;
  EXPECT_NE(render_widget_fragment(
      widgets::section("s", "S").with_tone("warn")).find("qar-section qar-notice qar-notice-warn"),
    std::string::npos);
  // A container without a tone renders as before.
  EXPECT_EQ(render_widget_fragment(widgets::column("n")).find("qar-notice"), std::string::npos);

  UiModel model;
  model.root = widgets::panel("p", "P").add(notice);
  EXPECT_TRUE(model_uses_primitives(model));
  const std::string css = render_primitives_css(ArTheme::dark());
  for (const char * rule : {
      ".qar-notice-warn{border-left:var(--qar-gap-tight) solid var(--qar-warn)}",
      ".qar-notice-warn>:nth-child(1){font-size:var(--qar-font-value);font-weight:700;"
      "color:var(--qar-warn)}",
      ".qar-notice-warn>:nth-child(2){font-size:var(--qar-font);",
      ".qar-notice-warn>:nth-child(3){font-size:var(--qar-font-small);",
      ".qar-notice-warn>:empty{display:none}"})
  {
    EXPECT_NE(css.find(rule), std::string::npos) << rule;
  }
}

TEST(TableCss, AHeaderOverANumberColumnIsRightAlignedAndTextCellsMayWrap)
{
  const std::string css = render_theme_css(ArTheme::dark());
  EXPECT_NE(css.find(".qar-table th.qar-num{text-align:right}"), std::string::npos);
  EXPECT_NE(css.find(".qar-table td.qar-num{text-align:right}"), std::string::npos);
  EXPECT_NE(css.find(".qar-table th .qar-unit{text-transform:none}"), std::string::npos);
  EXPECT_NE(css.find(".qar-table td:not(.qar-num){white-space:normal;word-break:break-word;"
      "overflow-wrap:anywhere}"), std::string::npos);
  // The number cells keep the rule that keeps them on one line.
  EXPECT_NE(css.find(".qar-table th,.qar-table td{height:var(--qar-row);"), std::string::npos);

  // The runtime marks the header of a column whose first filled cell is a number, over all rows.
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("heads[hc].className = numeric ? 'qar-num' : '';"), std::string::npos);
  EXPECT_NE(js.find("numeric = typeof first === 'number';"), std::string::npos);
}

TEST(PagerRail, TheChipStandsLeftOfTheRailAndAScrollHostKeepsItsFocusRing)
{
  const std::string css = render_primitives_css(ArTheme::dark());
  EXPECT_NE(css.find("[data-qar-pager] .qar-conn-overlay{right:calc(var(--qar-touch) + "
      "var(--qar-gap) * 3)}"), std::string::npos);
  // The reserve of the first row is not needed when the chip is hidden by a frame.
  EXPECT_NE(css.find("[data-qar-embedded] .qar-panel-overlay .qar-panel-body>:first-child"
      "{padding-right:0}"), std::string::npos);
  // The outline of a button at the edge of the scrolling column is not cut by its overflow.
  EXPECT_NE(css.find(".qar-column.qar-scroll-host{padding:calc(var(--qar-focus) + "
      "var(--qar-border-w))}"), std::string::npos);
}

// --- Controls that need no keyboard ------------------------------------------

namespace
{

std::size_t
count_of(const std::string & text, const std::string & needle)
{
  std::size_t count = 0;
  for (std::size_t at = text.find(needle); at != std::string::npos;
    at = text.find(needle, at + needle.size()))
  {
    ++count;
  }
  return count;
}

}  // namespace

TEST(KeyboardFree, ATypedEntryOffStepperHasNoInputElement)
{
  const std::string typed =
    render_widget_fragment(widgets::number("n", "x", "X").with_action("set"));
  EXPECT_NE(typed.find("<input"), std::string::npos) << "the default page is unchanged";

  const std::string fragment = render_widget_fragment(
    widgets::number("n", "x", "X").with_range(-5, 5).with_step(0.5).with_unit("m")
    .with_typed_entry(false).with_action("set"));
  EXPECT_EQ(fragment.find("<input"), std::string::npos) << fragment;
  EXPECT_NE(fragment.find("data-qar-role=\"dec\""), std::string::npos);
  EXPECT_NE(fragment.find("data-qar-role=\"inc\""), std::string::npos);
  EXPECT_NE(fragment.find("<span class=\"qar-readout-value\""), std::string::npos);
  EXPECT_NE(fragment.find("data-qar-role=\"value\""), std::string::npos);
}

TEST(KeyboardFree, SliderComponentsRenderThreeRangeRowsWithButtons)
{
  const std::string fragment = render_widget_fragment(
    widgets::vector3("v", "pos", "Position").with_range(-20, 20).with_step(0.05)
    .with_slider_components().with_typed_entry(false).with_action("set"));
  EXPECT_EQ(count_of(fragment, "type=\"range\""), 3u) << fragment;
  EXPECT_EQ(count_of(fragment, "data-qar-role=\"dec\""), 3u);
  EXPECT_EQ(count_of(fragment, "data-qar-role=\"inc\""), 3u);
  EXPECT_EQ(fragment.find("type=\"number\""), std::string::npos);
  EXPECT_EQ(fragment.find("<input class=\"qar-field\""), std::string::npos);
  EXPECT_NE(fragment.find("min=\"-20"), std::string::npos);
  EXPECT_NE(fragment.find("max=\"20"), std::string::npos);
  EXPECT_NE(fragment.find("step=\"0.05\""), std::string::npos);
  for (const char * name : {"x", "y", "z"}) {
    EXPECT_NE(fragment.find(std::string("data-qar-role=\"value\" data-qar-component=\"") + name),
      std::string::npos) << name;
  }
  // Not editable: plain readouts, as before.
  const std::string shown = render_widget_fragment(
    widgets::vector3("v", "pos", "Position").with_range(-20, 20).with_step(0.05)
    .with_slider_components().with_editable(false));
  EXPECT_EQ(shown.find("type=\"range\""), std::string::npos);
}

TEST(KeyboardFree, TheQuaternionWithSliderComponentsHasRollPitchYawSliders)
{
  const std::string fragment = render_widget_fragment(
    widgets::quaternion("q", "rot", "Orientation").with_slider_components()
    .with_typed_entry(false).with_step(5).with_action("set"));
  EXPECT_EQ(count_of(fragment, "type=\"range\""), 3u) << fragment;
  for (const char * name : {"roll", "pitch", "yaw"}) {
    EXPECT_NE(fragment.find(std::string("type=\"range\" data-qar-role=\"input\" "
        "data-qar-component=\"") + name), std::string::npos) << name;
  }
  EXPECT_NE(fragment.find("min=\"-180"), std::string::npos);
  EXPECT_NE(fragment.find("max=\"180"), std::string::npos);
  EXPECT_NE(fragment.find("step=\"5"), std::string::npos);
  // x y z w stay read-only values.
  EXPECT_NE(fragment.find("data-qar-component=\"w\""), std::string::npos);
  EXPECT_EQ(fragment.find("<input class=\"qar-field\""), std::string::npos);
}

TEST(KeyboardFree, TheQuaternionKeepsItsDisplayModeInsideItsOpeningTag)
{
  // The attribute is part of the tag; written after the tag it showed as text above the widget.
  for (const char * mode : {"both", "quaternion", "euler"}) {
    qar_ui_model::QuaternionDisplay display = qar_ui_model::QuaternionDisplay::Both;
    ASSERT_TRUE(qar_ui_model::quaternion_display_from_string(mode, display));
    Widget widget = widgets::quaternion("q", "rot", "Orientation");
    widget.quaternion_display = display;
    const std::string fragment = render_widget_fragment(widget);
    const std::string attribute = std::string("data-qar-display=\"") + mode + "\"";
    const std::size_t at = fragment.find(attribute);
    ASSERT_NE(at, std::string::npos) << mode << ": " << fragment;
    EXPECT_LT(at, fragment.find('>')) << mode << ": the attribute is outside the tag";
    EXPECT_EQ(fragment.find(attribute, at + 1), std::string::npos);
    EXPECT_EQ(fragment.rfind(">" + attribute), std::string::npos);
  }
}

TEST(KeyboardFree, AListPickerRendersArrowsTheValueAndAHiddenPagedList)
{
  const std::string fragment = render_widget_fragment(
    widgets::list_picker("pick", "frame", "Frame", "options.frames").with_action("set"));
  EXPECT_EQ(fragment.find("<input"), std::string::npos) << "nothing can take focus";
  EXPECT_EQ(fragment.find("<select"), std::string::npos);
  EXPECT_NE(fragment.find("data-qar-type=\"listpicker\""), std::string::npos);
  for (const char * role : {"lp-prev", "lp-current", "lp-next", "lp-up", "lp-down", "lp-close"}) {
    EXPECT_EQ(count_of(fragment, std::string("data-qar-role=\"") + role + "\""), 1u) << role;
  }
  EXPECT_EQ(count_of(fragment, "data-qar-role=\"lp-row\""), 5u);
  EXPECT_NE(fragment.find("data-qar-role=\"lp-list\" role=\"radiogroup\" style=\"display:none\""),
    std::string::npos) << "the list starts closed";
  // The list sits under the row of the three buttons.
  EXPECT_LT(fragment.find("lp-current"), fragment.find("lp-list"));
}

TEST(KeyboardFree, EveryNewPressableIsABigButton)
{
  const std::string fragments[] = {
    render_widget_fragment(widgets::list_picker("pick", "frame", "Frame", "options.frames")),
    render_widget_fragment(
      widgets::vector3("v", "pos").with_range(-1, 1).with_step(0.1).with_slider_components()),
    render_widget_fragment(widgets::number("n", "x").with_typed_entry(false)),
  };
  for (const std::string & fragment : fragments) {
    const std::size_t buttons = count_of(fragment, "<button");
    EXPECT_GT(buttons, 0u);
    // Every button wears the class whose minimum is the touch target.
    EXPECT_EQ(count_of(fragment, "<button type=\"button\" class=\"qar-btn"), buttons) << fragment;
  }
}

TEST(KeyboardFree, ThePageRuntimeCarriesThePickerAndTheSliderComponentsInEs5)
{
  const std::string js = runtime_javascript();
  EXPECT_NE(js.find("function wireListPicker"), std::string::npos);
  EXPECT_NE(js.find("function refreshListPicker"), std::string::npos);
  EXPECT_NE(js.find("function wireSliderComponent"), std::string::npos);
  EXPECT_NE(js.find("case 'listpicker'"), std::string::npos);
  EXPECT_NE(js.find("w.sliderComponents"), std::string::npos);
  EXPECT_NE(js.find("typedEntry"), std::string::npos);
  EXPECT_EQ(js.find("=>"), std::string::npos);
  EXPECT_EQ(js.find("let "), std::string::npos);
  EXPECT_EQ(js.find("const "), std::string::npos);
  EXPECT_EQ(js.find("`"), std::string::npos);
  EXPECT_EQ(js.find("<select"), std::string::npos);
  for (const char c : js) {
    EXPECT_LT(static_cast<unsigned char>(c), 0x80u) << "the runtime is pure ASCII";
    if (static_cast<unsigned char>(c) >= 0x80u) {
      break;
    }
  }
}

TEST(KeyboardFree, ThePageOfAModelWithoutTheNewFieldsCarriesNoneOfThem)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widgets::number("n", "x", "X").with_action("set"));
  model.initial_data = UiValue::object();
  std::string html;
  std::vector<UiProblem> problems;
  ASSERT_TRUE(render_html_page(model, HtmlRenderOptions{}, html, problems));
  EXPECT_EQ(html.find("\"typedEntry\""), std::string::npos);
  EXPECT_EQ(html.find("\"sliderComponents\""), std::string::npos);
  EXPECT_EQ(html.find("\"optionsBind\""), std::string::npos);
  EXPECT_NE(html.find("type=\"number\""), std::string::npos);
}

TEST(KeyboardFree, TheMeasureCountsAClosedPickerAsOneTouchTargetAndSliderComponentsTaller)
{
  const ArTheme theme = ArTheme::dark();
  const double number = measure_widget_height(widgets::number("n", "x", "X"), theme, 1);
  const double picker = measure_widget_height(
    widgets::list_picker("pick", "frame", "Frame", "options.frames"), theme, 1);
  EXPECT_DOUBLE_EQ(picker, number);
  const double stepper_vector = measure_widget_height(widgets::vector3("v", "pos"), theme, 1);
  const double slider_vector = measure_widget_height(
    widgets::vector3("v", "pos").with_range(-1, 1).with_step(0.1).with_slider_components(),
    theme, 1);
  EXPECT_GT(slider_vector, stepper_vector);
}

// --- Folding containers, button icons and the pad ----------------------------

TEST(Fold, AColumnWithACollapseGetsACaretHeaderAndAFoldBody)
{
  const Widget open = widgets::column("c").with_label("Forward speed").with_collapse("open")
    .add(widgets::label("l", "inside"));
  const std::string html = render_widget_fragment(open);
  EXPECT_NE(html.find("<div class=\"qar-column qar-foldable\" data-qar-id=\"c\""),
    std::string::npos) << html;
  EXPECT_EQ(html.find("data-qar-collapsed"), std::string::npos);
  EXPECT_NE(html.find("<button type=\"button\" class=\"qar-btn qar-fold\" data-qar-role=\"fold\" "
      "aria-expanded=\"true\">"), std::string::npos) << html;
  EXPECT_NE(html.find("<span class=\"qar-fold-title\">Forward speed</span>"), std::string::npos);
  // Both carets stand in the markup; the stylesheet shows the one of the state.
  EXPECT_NE(html.find("<span class=\"qar-caret-c\">&#9654;</span>"), std::string::npos);
  EXPECT_NE(html.find("<span class=\"qar-caret-o\">&#9660;</span>"), std::string::npos);
  // The header comes before the body, and the children are inside the body.
  const std::size_t header = html.find("qar-fold\"");
  const std::size_t body = html.find("qar-column qar-fold-body");
  const std::size_t child = html.find("inside");
  ASSERT_NE(body, std::string::npos);
  EXPECT_LT(header, body);
  EXPECT_LT(body, child);

  const std::string closed = render_widget_fragment(
    widgets::column("c").with_label("Strafe speed").with_collapse("closed")
    .add(widgets::label("l", "inside")));
  EXPECT_NE(closed.find(" data-qar-collapsed=\"1\""), std::string::npos) << closed;
  EXPECT_NE(closed.find("aria-expanded=\"false\""), std::string::npos);
  EXPECT_EQ(closed.find("aria-expanded=\"true\""), std::string::npos);
}

TEST(Fold, ASectionFoldsUnderItsTitleAndAPlainContainerIsUnchanged)
{
  const std::string html = render_widget_fragment(
    widgets::section("s", "Live").with_collapse("closed").with_description("sub")
    .add(widgets::label("l", "inside")));
  EXPECT_NE(html.find("<h2 class=\"qar-section-title\"><button type=\"button\" "
      "class=\"qar-btn qar-fold\""), std::string::npos) << html;
  EXPECT_NE(html.find("class=\"qar-section qar-foldable\""), std::string::npos);
  EXPECT_NE(html.find(" data-qar-collapsed=\"1\""), std::string::npos);
  EXPECT_NE(html.find("<div class=\"qar-section-body\">"), std::string::npos);

  const std::string plain = render_widget_fragment(
    widgets::section("s", "Live").add(widgets::label("l", "inside")));
  EXPECT_EQ(plain.find("qar-fold"), std::string::npos);
  EXPECT_EQ(plain.find("qar-caret"), std::string::npos);
  EXPECT_EQ(plain.find("aria-expanded"), std::string::npos);
  EXPECT_NE(plain.find("<h2 class=\"qar-section-title\">Live</h2>"), std::string::npos);
  const std::string plain_column = render_widget_fragment(
    widgets::column("c").add(widgets::label("l", "inside")));
  EXPECT_EQ(plain_column.find("qar-fold"), std::string::npos);
  EXPECT_EQ(plain_column.find("qar-foldable"), std::string::npos);
}

TEST(Fold, TheTitleIsEscapedAndTheHeaderIsABigButton)
{
  const std::string html = render_widget_fragment(
    widgets::column("c").with_label("<b>x</b> & y").with_collapse("open"));
  EXPECT_EQ(html.find("<b>"), std::string::npos);
  EXPECT_NE(html.find("&lt;b&gt;x&lt;/b&gt; &amp; y"), std::string::npos) << html;
  const std::string css = render_primitives_css(ArTheme::dark());
  for (const char * rule : {
      ".qar-fold{width:100%;justify-content:flex-start;",
      ".qar-caret-c{display:none}",
      "[data-qar-collapsed=\"1\"]>.qar-fold .qar-caret-c",
      "[data-qar-collapsed=\"1\"]>.qar-fold-body,[data-qar-collapsed=\"1\"]>.qar-section-body"}) {
    EXPECT_NE(css.find(rule), std::string::npos) << rule;
  }
  EXPECT_EQ(css.find(":hover"), std::string::npos) << "no hover anywhere";
  // The class that carries the touch target minimum is the one every button wears.
  EXPECT_NE(html.find("<button type=\"button\" class=\"qar-btn qar-fold\""), std::string::npos);
}

TEST(Fold, TheRuntimeTogglesTheStateInTheDomInEs5AndSendsNoControlEvent)
{
  const std::string js = runtime_javascript();
  const std::size_t at = js.find("function wireFold");
  ASSERT_NE(at, std::string::npos);
  const std::size_t end = js.find("/* ---- inbound", at);
  ASSERT_NE(end, std::string::npos);
  const std::string body = js.substr(at, end - at);
  EXPECT_NE(body.find("data-qar-collapsed"), std::string::npos);
  EXPECT_NE(body.find("aria-expanded"), std::string::npos);
  // The viewport report is the one frame a fold may cause: the content height changed.
  EXPECT_NE(body.find("scheduleViewportReport"), std::string::npos);
  EXPECT_EQ(body.find("send("), std::string::npos) << "a fold is the page's own";
  EXPECT_EQ(body.find("emit"), std::string::npos);
  EXPECT_EQ(body.find("doc"), std::string::npos) << "a fold reads nothing of the document";
  EXPECT_NE(js.find("if (w.collapse) { wireFold(entry); }"), std::string::npos);
  EXPECT_EQ(js.find("=>"), std::string::npos);
  EXPECT_EQ(js.find("let "), std::string::npos);
  EXPECT_EQ(js.find("const "), std::string::npos);
}

TEST(Fold, AModelWithAFoldUsesThePrimitivesAndCarriesTheKeyInItsJson)
{
  UiModel model;
  model.root = widgets::panel("p", "P")
    .add(widgets::column("c").with_label("A").with_collapse("open"));
  model.initial_data = UiValue::object();
  EXPECT_TRUE(model_uses_primitives(model));
  HtmlRenderOptions options;
  options.chrome = PageChrome::Standard;
  std::string html;
  std::vector<UiProblem> problems;
  ASSERT_TRUE(render_html_page(model, options, html, problems));
  EXPECT_NE(html.find("\"collapse\":\"open\""), std::string::npos);
  EXPECT_NE(html.find(".qar-fold{"), std::string::npos) << "the stylesheet comes with the page";

  UiModel plain;
  plain.root = widgets::panel("p", "P").add(widgets::column("c").add(widgets::label("l", "x")));
  plain.initial_data = UiValue::object();
  options.chrome = PageChrome::Standard;
  ASSERT_TRUE(render_html_page(plain, options, html, problems));
  EXPECT_EQ(html.find("qar-fold"), std::string::npos);
  EXPECT_EQ(html.find("\"collapse\""), std::string::npos);
}

TEST(Icon, AButtonShowsItsGlyphBeforeTheWord)
{
  const struct
  {
    const char * icon;
    const char * entity;
  } glyphs[] = {
    {"up", "&#9650;"}, {"down", "&#9660;"}, {"left", "&#9664;"}, {"right", "&#9654;"},
    {"turn-left", "&#8634;"}, {"turn-right", "&#8635;"}};
  for (const auto & glyph : glyphs) {
    const std::string html = render_widget_fragment(
      widgets::button("b", "Go", "a").with_icon(glyph.icon).with_compact());
    const std::string expected = std::string("<span class=\"qar-icon\" aria-hidden=\"true\">") +
      glyph.entity + "</span><span data-qar-role=\"text\">Go</span>";
    EXPECT_NE(html.find(expected), std::string::npos) << glyph.icon << ": " << html;
  }
  const std::string plain = render_widget_fragment(widgets::button("b", "Go", "a"));
  EXPECT_EQ(plain.find("qar-icon"), std::string::npos);
  // The markup stays ASCII: the glyph is an entity.
  for (const char c : render_widget_fragment(widgets::button("b", "Go", "a").with_icon("up"))) {
    EXPECT_LT(static_cast<unsigned char>(c), 0x80u);
  }
}

TEST(Icon, ACurveIconIsAnInlineSvgInTheColourOfTheTextAndMirrorsItsOtherSide)
{
  std::string drawn[2];
  const char * names[2] = {"curve-left", "curve-right"};
  for (int i = 0; i < 2; ++i) {
    const std::string html = render_widget_fragment(
      widgets::button("b", "Curve", "a").with_icon(names[i]).with_compact());
    const std::string head =
      "<span class=\"qar-icon\" aria-hidden=\"true\"><svg class=\"qar-icon-svg\" ";
    ASSERT_NE(html.find(head), std::string::npos) << names[i] << ": " << html;
    const std::size_t end = html.find("</svg></span><span data-qar-role=\"text\">Curve</span>");
    ASSERT_NE(end, std::string::npos) << names[i] << ": " << html;
    drawn[i] = html.substr(html.find("<svg"), end - html.find("<svg"));
    // The drawing follows the text colour and the font size; no file, no script, no external link.
    EXPECT_NE(drawn[i].find("stroke=\"currentColor\""), std::string::npos) << names[i];
    EXPECT_NE(drawn[i].find("fill=\"currentColor\""), std::string::npos) << names[i];
    EXPECT_NE(drawn[i].find("viewBox=\"0 0 24 24\""), std::string::npos) << names[i];
    for (const char * forbidden : {"<image", "href", "<script", "url(", "http"}) {
      EXPECT_EQ(drawn[i].find(forbidden), std::string::npos) << names[i] << " " << forbidden;
    }
    for (const char c : html) {
      EXPECT_LT(static_cast<unsigned char>(c), 0x80u);
    }
  }
  EXPECT_NE(drawn[0], drawn[1]) << "left and right are different drawings";
  const std::string css = render_primitives_css(ArTheme::dark());
  EXPECT_NE(css.find(".qar-icon-svg{display:block;width:1.6em;height:1.6em}"), std::string::npos);
}

TEST(Pad, ThePadToneMakesAClassAndTheButtonsTwoTouchTargetsHigh)
{
  const Widget pad = widgets::column("pad").with_tone("pad")
    .add(widgets::row("r").with_cols(3)
      .add(widgets::button("b1", "Forward", "x").with_icon("up").with_compact())
      .add(widgets::button("b2", "STOP", "x").with_compact())
      .add(widgets::button("b3", "Back", "x").with_icon("down").with_compact()));
  const std::string html = render_widget_fragment(pad);
  EXPECT_NE(html.find("<div class=\"qar-column qar-pad\" data-qar-id=\"pad\""), std::string::npos)
    << html;
  EXPECT_EQ(html.find("qar-notice"), std::string::npos);
  const std::string css = render_primitives_css(ArTheme::dark());
  EXPECT_NE(
    css.find(".qar-pad .qar-button-widget .qar-action{min-height:calc(var(--qar-touch) * 2)"),
    std::string::npos);

  // The measure: every row of the pad is two touch targets high.
  const ArTheme theme = ArTheme::dark();
  const double row = measure_widget_height(pad.children[0], theme, 1);
  EXPECT_DOUBLE_EQ(row, theme.touch_target_px);
  EXPECT_DOUBLE_EQ(measure_widget_height(pad, theme, 1), 2.0 * theme.touch_target_px);
  const Widget three = widgets::column("pad").with_tone("pad")
    .add(widgets::row("r1").with_cols(3).add(widgets::button("a", "A", "x").with_compact()))
    .add(widgets::row("r2").with_cols(3).add(widgets::button("b", "B", "x").with_compact()))
    .add(widgets::row("r3").with_cols(3).add(widgets::button("c", "C", "x").with_compact()));
  EXPECT_DOUBLE_EQ(
    measure_widget_height(three, theme, 1),
    6.0 * theme.touch_target_px + 2.0 * theme.gap_px);
}

TEST(Fold, TheMeasureCountsTheHeaderAndTheBodyOnlyWhileItIsOpen)
{
  const ArTheme theme = ArTheme::dark();
  const auto chart = [](bool compact) {
      Widget c = widgets::time_series("t", "a", "A");
      c.compact = compact;
      return c;
    };
  const double plain_chart = measure_widget_height(chart(false), theme, 1);
  const double compact_chart = measure_widget_height(chart(true), theme, 1);
  EXPECT_LT(compact_chart, plain_chart) << "the caption row goes";

  const double open = measure_widget_height(
    widgets::column("c").with_label("A").with_collapse("open").add(chart(true)), theme, 1);
  const double closed = measure_widget_height(
    widgets::column("c").with_label("A").with_collapse("closed").add(chart(true)), theme, 1);
  EXPECT_DOUBLE_EQ(closed, theme.touch_target_px);
  EXPECT_DOUBLE_EQ(open, theme.touch_target_px + theme.gap_px + compact_chart);

  const double section_open = measure_widget_height(
    widgets::section("s", "S").with_collapse("open").add(chart(true)), theme, 1);
  const double section_closed = measure_widget_height(
    widgets::section("s", "S").with_collapse("closed").add(chart(true)), theme, 1);
  EXPECT_LT(section_closed, section_open);
}

TEST(Fold, ACompactChartHasNoCaptionRowAndKeepsItsReadout)
{
  const std::string full = render_widget_fragment(widgets::time_series("t", "a", "Speed"));
  Widget compact = widgets::time_series("t", "a", "Speed");
  compact.compact = true;
  const std::string bare = render_widget_fragment(compact);
  EXPECT_NE(full.find("qar-caption"), std::string::npos);
  EXPECT_EQ(bare.find("qar-caption"), std::string::npos);
  EXPECT_EQ(bare.find("Speed"), std::string::npos);
  EXPECT_NE(bare.find("qar-readout"), std::string::npos);
  EXPECT_NE(bare.find("data-qar-role=\"svg\""), std::string::npos);
}
