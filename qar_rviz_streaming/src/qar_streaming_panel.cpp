// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/qar_streaming_panel.hpp"

#include "qar_rviz_streaming/ar_semantic_templates.hpp"
#include "qar_rviz_streaming/ar_tool_writability.hpp"
#include "qar_rviz_streaming/ar_topic_chooser.hpp"
#include "qar_rviz_streaming/ar_topics_page.hpp"
#include "qar_rviz_streaming/exit_guard.hpp"
#include "qar_rviz_streaming/owner_reaper.hpp"
#include "qar_rviz_streaming/panel_display_names.hpp"
#include "qar_rviz_streaming/panel_ground_rule.hpp"
#include "qar_rviz_streaming/panel_settings.hpp"
#include "qar_rviz_streaming/render_tick_timer.hpp"
#include "qar_rviz_streaming/stable_panel_layout.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

#include <QAbstractButton>
#include <QAbstractItemModel>
#include <QAbstractScrollArea>
#include <QApplication>
#include <QByteArray>
#include <QClipboard>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDockWidget>
#include <QEventLoop>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QFontMetrics>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QIODevice>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMainWindow>
#include <QPlainTextEdit>
#include <QProcess>
#include <QProcessEnvironment>
#include <QPushButton>
#include <QResizeEvent>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSize>
#include <QString>
#include <QStringList>
#include <QSysInfo>
#include <QTabWidget>
#include <QTextStream>
#include <QThread>
#include <QTimer>
#include <QTreeView>
#include <QVariant>
#include <QVBoxLayout>
#include <QWindow>

#include <pluginlib/class_list_macros.hpp>

#include <OgreFrameListener.h>
#include <OgreRenderSystem.h>
#include <OgreRenderSystemCapabilities.h>
#include <OgreRoot.h>

// Display discovery. NOT pluginlib::ClassLoader: its header pulls in
// <tinyxml2.h>, which the ROS 2 Humble Windows distro does not install.
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>

#include "qar_ogre_streaming/ogre_opengl_texture_bridge.hpp"  // GlFenceHook
#include "qar_ogre_streaming/ogre_qar_stereo_stream.hpp"  // complete type for set_active()

#include "qar_rviz_streaming/mock_sender_factory.hpp"
#include "qar_rviz_streaming/qar_offscreen_capture.hpp"

// Live streaming: the real-QAR-C-API sender factory and the QarOS panel, input and
// gesture adapters.
#include "qar_qar_adapter/env_config.hpp"
#include "qar_qar_adapter/geo_anchor.hpp"
#include "qar_qar_adapter/gui_call_guard.hpp"
#include "qar_capi_panels/qar_capi_panel_sender_adapter.hpp"
#include "qar_capi_panels/seam_c.hpp"
#include "qar_qar_adapter/qar_capi_render_sender_adapter.hpp"
#include "qar_qar_adapter/qar_capi_spatial_gesture_source.hpp"
#include "qar_qar_adapter/qar_session_owner.hpp"
// The QarOS side of a browser-backed panel — the URL sibling of the panel
// sender above. It borrows the same QarSession the render path owns.
#include "qar_qar_adapter/qar_capi_url_panel_adapter.hpp"
#include "qar_ros_ui/introspection.hpp"
#include "qar_ros_ui/node_handles.hpp"
// getDisplayContext() is declared by rviz_common::Panel, but reaching
// getRosNodeAbstraction() through it needs the complete DisplayContext type.
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
// "Add topic": DisplayGroup::createDisplay + addDisplay are what
// VisualizationManager::createDisplay is built from, and Display::setTopic is
// what RViz's own "New display by topic" window calls.
//
// NOT visualization_manager.hpp: it reaches pluginlib/class_loader.hpp (through
// transformation_manager.hpp -> pluginlib_factory.hpp), which includes
// <tinyxml2.h> — and the ROS 2 Humble Windows distro ships tinyxml2's DLL and a
// CMake shim but NOT its headers, so that include does not compile here.
// display_group.hpp pulls in only display.hpp and is therefore clean.
#include "rviz_common/display.hpp"
#include "rviz_common/display_group.hpp"
// A streamed dock panel is closed in AR when its RViz dock is closed: RViz hosts
// every panel in an rviz_common::PanelDockWidget (an exported class), and its
// closed() signal is emitted from closeEvent — i.e. by the dock's X button.
// Pulls in only <QDockWidget>, <QLabel> and the config/visibility headers
// panel.hpp already brought.
#include "rviz_common/panel_dock_widget.hpp"
// The tool bar of RViz, for the Tools tab of the AR control page. NOT tool_manager.hpp: it reaches
// pluginlib's class loader through pluginlib_factory.hpp and so <tinyxml2.h>, which the ROS 2
// Humble Windows distro does not install. tool.hpp includes only Qt headers.
#include "rviz_common/tool.hpp"
#include "rviz_common/visibility_control.hpp"

namespace rviz_common
{
/// The two exported, non-virtual members of the tool list that the census reads, declared here
/// because tool_manager.hpp cannot be included (see above). display_context.hpp names the class
/// without defining it; these calls bind to the library's own definitions of the members.
class ToolManager : public QObject
{
public:
  RVIZ_COMMON_PUBLIC int numTools();
  RVIZ_COMMON_PUBLIC Tool * getTool(int index);
};
}  // namespace rviz_common

// The hidden Displays panel: the off-screen window state (reusable, Qt only) and the
// RViz side that makes the panel (needs rviz_common, so it lives in this package).
#include "qar_qt_streaming/offscreen_panel.hpp"
#include "qar_qt_streaming/seam/timing_log.hpp"
#include "qar_rviz_streaming/ar_copy_property_delegate.hpp"
#include "qar_rviz_streaming/hidden_rviz_panel.hpp"

#include "qar_rviz_streaming/rviz_display_context_adapter.hpp"
#include "qar_rviz_streaming/rviz_render_lock.hpp"
#include "qar_rviz_streaming/rviz_render_thread_executor.hpp"

namespace qar_rviz_streaming
{
namespace seam = qar_qt_streaming::seam;
using qar_capi_panels::to_c;
using qar_capi_panels::to_seam;

/// A URL panel that the host can ask for its pose and its gestures although the Topics buffer or
/// the pop-out ring owns and ticks it. Every call is forwarded to the panel of the real adapter;
/// drain_results() keeps the outcomes of pose reads for the host and gives the rest to its caller.
/// Nothing here waits: a read is only queued, and the answer is taken with take_pose_read().
class ObservedUrlPanel : public qar_ar_core::IQarUrlPanelAdapter
{
public:
  explicit ObservedUrlPanel(std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> inner)
  : inner_(std::move(inner)) {}

  bool navigate(const std::string & url) override {return inner_->navigate(url);}
  bool set_placement(const qar_ar_core::UrlPanelPlacement & placement) override
  {
    return inner_->set_placement(placement);
  }
  bool set_state(QarGuiPanelState state) override {return inner_->set_state(state);}
  bool set_display_name(const std::string & name) override
  {
    return inner_->set_display_name(name);
  }
  void close() override {inner_->close();}
  void detach() override {inner_->detach();}
  bool supports_detach() const override {return inner_->supports_detach();}
  const std::string & last_error() const override {return inner_->last_error();}
  bool pending() const override {return inner_->pending();}
  bool closed_in_ar() const override {return inner_->closed_in_ar();}
  bool reported_state(QarGuiPanelState & out) const override
  {
    return inner_->reported_state(out);
  }
  bool log_runtime_record() override {return inner_->log_runtime_record();}
  std::string runtime_record() const override {return inner_->runtime_record();}
  bool request_pose_read() override {return inner_->request_pose_read();}
  bool subscribe_gestures() override {return inner_->subscribe_gestures();}
  void drain_gestures(std::vector<qar_ar_core::UrlPanelGesture> & out) override
  {
    inner_->drain_gestures(out);
  }
  void drain_results(std::vector<qar_ar_core::PanelOpResult> & out) override
  {
    std::vector<qar_ar_core::PanelOpResult> mine;
    inner_->drain_results(mine);
    for (qar_ar_core::PanelOpResult & result : mine) {
      if (result.op == qar_ar_core::PanelOpResult::Op::PoseRead) {
        pose_reads_.push_back(std::move(result));
      } else {
        out.push_back(std::move(result));
      }
    }
  }

  /// The oldest outcome of a pose read that the owner of this panel has not handed on; false when
  /// there is none.
  bool take_pose_read(qar_ar_core::PanelOpResult & out)
  {
    if (pose_reads_.empty()) {
      return false;
    }
    out = std::move(pose_reads_.front());
    pose_reads_.erase(pose_reads_.begin());
    return true;
  }

private:
  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> inner_;
  std::vector<qar_ar_core::PanelOpResult> pose_reads_;
};

/// Makes the panels of the Topics buffer and of the pop-out ring through the factory of the
/// session and remembers each one by its common name, so that the host can reach it as an
/// ObservedUrlPanel. It holds the panels weakly: their owners decide how long they live.
class ObservedUrlPanelFactory : public qar_ar_core::IQarUrlPanelFactory
{
public:
  explicit ObservedUrlPanelFactory(qar_ar_core::IQarUrlPanelFactory & inner)
  : inner_(inner) {}

  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> create_url_panel(
    const qar_ar_core::UrlPanelDesc & desc) override
  {
    std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> made = inner_.create_url_panel(desc);
    if (!made) {
      return nullptr;
    }
    auto observed = std::make_shared<ObservedUrlPanel>(std::move(made));
    panels_[desc.common_name] = observed;
    return observed;
  }
  const std::string & last_error() const override {return inner_.last_error();}

  /// The panel made under @p common_name that its owner still holds, or null.
  std::shared_ptr<ObservedUrlPanel> find(const std::string & common_name) const
  {
    const auto found = panels_.find(common_name);
    return found == panels_.end() ? nullptr : found->second.lock();
  }

private:
  qar_ar_core::IQarUrlPanelFactory & inner_;
  std::map<std::string, std::weak_ptr<ObservedUrlPanel>> panels_;
};

namespace
{

/// QAR_PANEL_HIDDEN_DISPLAYS_SIZE=WxH, in logical pixels, each side clamped to 200..2000
/// (qar_qt_streaming::parse_offscreen_size). When it holds a size, the copy has that size.
/// Without it, or with a value that is not a size, the copy starts at 480x756 and is made as high
/// as its display tree needs.
constexpr const char * kHiddenDisplaysSizeEnv = "QAR_PANEL_HIDDEN_DISPLAYS_SIZE";

/// The variable that switches the AR copy of this panel off: `off`, `false` or `0` streams the
/// panel itself, enlarged as a whole. Read once, when the settings are resolved.
constexpr const char * kSelfArCopyEnv = "QAR_PANEL_SELF_AR_COPY";

/// The size the hidden Displays copy starts at: the dock-shaped surface of the library (480 x
/// 720), 5 % taller.
constexpr int kHiddenDisplaysDefaultWidth = 480;
constexpr int kHiddenDisplaysDefaultHeight = 756;

/// The least and the most height the hidden Displays copy gets when it is fitted to its tree.
constexpr int kHiddenDisplaysMinFitHeight = 400;
constexpr int kHiddenDisplaysMaxFitHeight = 1400;

/// The size of the hidden Displays copy for the text of QAR_PANEL_HIDDEN_DISPLAYS_SIZE: the
/// default when @p setting is empty or not a size.
qar_qt_streaming::OffscreenSizeChoice hiddenDisplaysSize(const QString & setting)
{
  const QByteArray utf8 = setting.toUtf8();
  return qar_qt_streaming::parse_offscreen_size(
    setting.isEmpty() ? nullptr : utf8.constData(), kHiddenDisplaysDefaultWidth,
    kHiddenDisplaysDefaultHeight, kHiddenDisplaysSizeEnv);
}

/// The words for the fit of the hidden Displays copy in the log line of its creation. The copy is
/// fitted to its display tree on a member timer (advanceHiddenDisplaysFit()) before it streams,
/// unless the operator chose a size (@p size.explicitly_chosen, a well-formed value) or it has no
/// tree view to fit to.
QString hiddenDisplaysFitNote(
  const qar_qt_streaming::OffscreenSizeChoice & size, bool has_tree)
{
  if (size.explicitly_chosen) {
    return QString("size from %1").arg(QString::fromLatin1(kHiddenDisplaysSizeEnv));
  }
  if (!has_tree) {
    return QStringLiteral("not fitted: it has no tree view");
  }
  return QStringLiteral("fitting to its display tree before it streams");
}

/// The period of the member timers that take one look per period at a widget being fitted: time for
/// the layout, the rows of the views and the ranges of the bars to follow the last resize.
constexpr int kFitPeriodMs = 100;

/// The wait between a change of the display tree of the hidden Displays copy and the census it
/// earns: the changes of a burst of rows come in, and the tree lays itself out, before it is taken.
constexpr int kHiddenDisplaysCensusPeriodMs = 1000;

/// What the AR panel is titled in the headset.
constexpr const char * kHiddenDisplaysPanelName = "Displays (AR)";

/// The panel-list entry that starts the hidden Displays copy by hand. U+2014 is spelled
/// as a code point so the label does not depend on how the compiler reads this file.
QString hiddenDisplaysLabel()
{
  return QStringLiteral("Displays (AR copy ") + QChar(0x2014) + QStringLiteral(" hidden in RViz)");
}

/// "WxH", the spelling of the Resolution setting and of the "PANEL SIZE:" lines.
QString sizeWord(const QSize & size)
{
  return QString("%1x%2").arg(size.width()).arg(size.height());
}

/// "true" or "false", the spelling of the bool settings.
QString boolWord(bool on)
{
  return on ? QStringLiteral("true") : QStringLiteral("false");
}

/// How long the line `Restored: ...` waits for the pop-out ring to hold every restored panel.
constexpr std::chrono::seconds kRestoreReportWait(90);
/// The pace of the restored pop-outs: one panel a second.
constexpr std::chrono::seconds kRestorePopOutSpacing(1);

/// Where the value in force of @p key comes from, for a log line: "from QAR_PANEL_PEER_ADMISSION",
/// "from the panel settings" (the saved configuration or the Settings tab) or "the default".
QString settingSourceWords(const ResolvedSettings & settings, const char * key)
{
  const auto found = settings.find(key);
  if (found == settings.end()) {
    return QStringLiteral("the default");
  }
  switch (found->second.source) {
    case SettingSource::Environment:
      return QString("from %1").arg(QString::fromStdString(found->second.env_name));
    case SettingSource::Saved:
      return QStringLiteral("from the panel settings");
    case SettingSource::Default:
      break;
  }
  return QStringLiteral("the default");
}

/// Makes @p widget say that the environment decides its value, or stop saying it. A control
/// whose variable wins shows that value (the caller sets it), is disabled, and starts its tool
/// tip with the sentence below, ahead of the tool tip it was built with.
///
/// @p unused_because, when it is not empty, says why the control has no effect at the moment:
/// the control is disabled for that reason as well, and the sentence stands in for the tool tip
/// it was built with, after the sentence of the environment when both apply. Only the enabled
/// state and the tool tip change, so the size of the panel cannot.
void markEnvironmentControl(
  QWidget * widget, const ResolvedSetting & setting, const QString & unused_because = QString())
{
  if (widget == nullptr) {
    return;
  }
  const char * const kBaseToolTip = "qarBaseToolTip";
  if (!widget->property(kBaseToolTip).isValid()) {
    widget->setProperty(kBaseToolTip, widget->toolTip());
  }
  const QString base = widget->property(kBaseToolTip).toString();
  const bool from_environment = setting.source == SettingSource::Environment;
  const bool unused = !unused_because.isEmpty();
  widget->setEnabled(!from_environment && !unused);
  const QString rest = unused ? unused_because : base;
  if (!from_environment) {
    widget->setToolTip(rest);
    return;
  }
  const QString sentence = QString(
    "Set by the environment: %1=%2. It overrides the saved setting; unset the variable and "
    "restart RViz to choose here.")
    .arg(
      QString::fromStdString(setting.env_name),
      QString::fromStdString(setting.env_raw).trimmed());
  widget->setToolTip(rest.isEmpty() ? sentence : sentence + "\n\n" + rest);
}

/// The process of the test markers: a QProcess that can be told that its process is over without
/// asking the system (see QarStreamingPanel::releaseTestMarkersProcess()). Not a QObject class
/// of its own: it adds no signal or slot.
class MarkerProcess : public QProcess
{
public:
  explicit MarkerProcess(QObject * parent = nullptr)
  : QProcess(parent) {}

  /// Sets the state to NotRunning. Protected in QProcess, which offers it to subclasses.
  void markNotRunning() { setProcessState(QProcess::NotRunning); }
};

/// The program tag of the plugin: it names the identity folder and is part of every QarOS name.
constexpr const char * kProgramTag = "rviz2-plugin";

/// The longest a render tick waits between two refreshes of the approval countdown.
constexpr std::chrono::milliseconds kCountdownRefresh{500};

/// Runs a callable when the scope ends, on every return of the function.
template<typename F>
class AtScopeEnd
{
public:
  explicit AtScopeEnd(F f)
  : f_(std::move(f)) {}
  ~AtScopeEnd() {f_();}
  AtScopeEnd(const AtScopeEnd &) = delete;
  AtScopeEnd & operator=(const AtScopeEnd &) = delete;

private:
  F f_;
};

/// How far above kArCopyMaxHeightM a committed panel height may be before an enlarged copy is
/// lowered again (the factor is cut to hundredths and the heights are floats).
constexpr float kArCopyHeightSlackM = 0.01f;

/// The phase of the Connection tab that a state of the session owner stands for.
ConnectionPhase phaseOf(qar_qar_adapter::SessionState state)
{
  using qar_qar_adapter::SessionState;
  switch (state) {
    case SessionState::kIdle:
      return ConnectionPhase::Idle;
    case SessionState::kLoading:
      return ConnectionPhase::Loading;
    case SessionState::kWaitingForApproval:
      return ConnectionPhase::WaitingForApproval;
    case SessionState::kRunning:
      return ConnectionPhase::Running;
    case SessionState::kReconnecting:
      return ConnectionPhase::Reconnecting;
    case SessionState::kStopping:
      return ConnectionPhase::Stopping;
    case SessionState::kFailed:
      return ConnectionPhase::Failed;
    case SessionState::kLost:
      return ConnectionPhase::Lost;
  }
  return ConnectionPhase::Idle;
}

/// The word the heartbeat prints for a state of the session owner.
const char * ownerStateWord(qar_qar_adapter::SessionState state)
{
  using qar_qar_adapter::SessionState;
  switch (state) {
    case SessionState::kIdle:
      return "idle";
    case SessionState::kLoading:
      return "loading";
    case SessionState::kWaitingForApproval:
      return "waiting_for_approval";
    case SessionState::kRunning:
      return "running";
    case SessionState::kReconnecting:
      return "reconnecting";
    case SessionState::kStopping:
      return "stopping";
    case SessionState::kFailed:
      return "failed";
    case SessionState::kLost:
      return "lost";
  }
  return "unknown";
}

/// How often the streams are sampled for the words of the status strip.
constexpr std::chrono::milliseconds kStreamSamplePeriod{250};

/// The Hub answers again but no stream comes back: the session is given up at most this often.
constexpr std::chrono::seconds kDeclareLostSpacing{60};

/// Seconds the Hub may answer again without a stream coming back before the session is given up
/// (QAR_PANEL_REJOIN_AFTER_HUB_S; 0 never gives it up).
int rejoinAfterHubSeconds()
{
  constexpr int kDefaultSeconds = 45;
  const QString text = qEnvironmentVariable("QAR_PANEL_REJOIN_AFTER_HUB_S").trimmed();
  if (text.isEmpty()) {
    return kDefaultSeconds;
  }
  bool ok = false;
  const int seconds = text.toInt(&ok);
  return ok && seconds >= 0 ? seconds : kDefaultSeconds;
}

/// The name a person knows a target by.
std::string targetLabel(const qar_qar_adapter::TargetInfo & target)
{
  if (!target.device_name.empty()) {
    return target.device_name;
  }
  if (!target.display_name.empty()) {
    return target.display_name;
  }
  return qar_ogre_streaming::peer_id_to_hex(target.id).substr(0, 8);
}

/// The words of a device category in the target list.
const char * categoryWords(QarDeviceCategory category)
{
  switch (category) {
    case QAR_DEVICE_CATEGORY_DESKTOP_PC:
      return "PC";
    case QAR_DEVICE_CATEGORY_SERVER:
      return "server";
    case QAR_DEVICE_CATEGORY_HEADSET:
      return "headset";
    case QAR_DEVICE_CATEGORY_VISUALIZER:
      return "Visualizer";
    case QAR_DEVICE_CATEGORY_CAMERA:
      return "camera";
    case QAR_DEVICE_CATEGORY_OBSERVER:
      return "observer";
    case QAR_DEVICE_CATEGORY_UNKNOWN:
    default:
      break;
  }
  return "device";
}

const char * presenceWords(QarPeerPresence presence)
{
  switch (presence) {
    case QAR_PEER_PRESENCE_ONLINE:
      return "online";
    case QAR_PEER_PRESENCE_OFFLINE:
      return "offline";
    case QAR_PEER_PRESENCE_LEAVING:
      return "leaving";
    case QAR_PEER_PRESENCE_RETIRED:
      return "retired";
    case QAR_PEER_PRESENCE_UNKNOWN:
    default:
      break;
  }
  return "unknown";
}

/// Why "Closed AR panels:" has no effect while hiding is on.
constexpr const char * kCloseModeUnusedToolTip =
  "Used only when \"Hide panels in AR instead of closing them\" is off: hiding parks every "
  "closed window.";

/// The two environment variables of the test markers: the python to run and the script it runs.
constexpr const char * kTestMarkersPythonEnv = "QAR_PANEL_TEST_MARKERS_PYTHON";
constexpr const char * kTestMarkersScriptEnv = "QAR_PANEL_TEST_MARKERS_SCRIPT";

/// The longest piece of the test markers' output that one log line shows, in bytes.
constexpr std::size_t kTestMarkersLineBytes = 200;

/// How long after load() the default dock size is applied: time for RViz to restore its window
/// state first.
constexpr int kDefaultDockDelayMs = 500;

/// How long the dock of this panel is held at its default height by a temporary minimum height
/// (set_dock_height()) before the minimum is taken away: time for the layout of the window to
/// settle. A dock that is fitted for its stream is looked at every kFitPeriodMs instead.
constexpr int kDockSettleMs = 300;

/// The most that a dock is taken to add around a panel (title bar and frame), in pixels. A dock
/// that has not been laid out can give a number far beyond it.
constexpr int kMaxDockChromePx = 120;

/// The dock that holds @p widget, or null.
QDockWidget * enclosingDock(QWidget * widget)
{
  for (QWidget * ancestor = widget; ancestor != nullptr; ancestor = ancestor->parentWidget()) {
    if (auto * dock = qobject_cast<QDockWidget *>(ancestor)) {
      return dock;
    }
  }
  return nullptr;
}

/// The QarOS panel display names this process has handed out. One object for the whole
/// process, so that every QarStreamingPanel of the process counts together.
PanelDisplayNames & process_panel_display_names()
{
  static PanelDisplayNames names;
  return names;
}

/// Seconds on the steady clock. The placement policy compares two of them, so the origin does
/// not matter.
double steadySeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

/// "x, y, z" with two decimals, for the log lines of the AR control panel.
QString vector3Words(const QarVector3 & v)
{
  return QString("%1, %2, %3")
         .arg(static_cast<double>(v.x), 0, 'f', 2)
         .arg(static_cast<double>(v.y), 0, 'f', 2)
         .arg(static_cast<double>(v.z), 0, 'f', 2);
}

/// The turn about the vertical axis of an upright pose, in degrees within (-180, 180].
double yawDegrees(const QarQuaternion & q)
{
  double degrees = 2.0 * std::atan2(static_cast<double>(q.y), static_cast<double>(q.w)) *
    180.0 / 3.14159265358979323846;
  while (degrees > 180.0) {
    degrees -= 360.0;
  }
  while (degrees <= -180.0) {
    degrees += 360.0;
  }
  return degrees;
}

/// The first eight hex digits of a peer id, the way the AR control panel names a peer in logs.
QString shortPeerWords(const QarPeerId & peer)
{
  return QString::fromStdString(control_panel_instance_key(peer).substr(5, 8));
}

/// Text that came from a page, made safe for a log line: bytes 0x20 to 0x7E are kept, every other
/// byte becomes '?', at most @p max_bytes bytes are kept and "..." says that the rest was cut.
/// A frame that carries the page's token can hold any bytes, a line break included, and the log
/// is read line by line.
std::string printableText(const std::string & text, std::size_t max_bytes = 40)
{
  std::string out;
  for (std::size_t i = 0; i < text.size() && i < max_bytes; ++i) {
    const unsigned char c = static_cast<unsigned char>(text[i]);
    out.push_back((c >= 0x20 && c <= 0x7e) ? static_cast<char>(c) : '?');
  }
  if (text.size() > max_bytes) {
    out += "...";
  }
  return out;
}

/// The `RENDER:` line: the render system RViz renders with and the device behind it, read from
/// Ogre now. Without an Ogre root or a render system (a preview, a test) it says that there is
/// none yet; it never needs one and never throws.
std::string currentRenderDeviceLine()
{
  Ogre::Root * const root = Ogre::Root::getSingletonPtr();
  Ogre::RenderSystem * const system = root != nullptr ? root->getRenderSystem() : nullptr;
  if (system == nullptr) {
    return render_device_line(nullptr, nullptr);
  }
  const std::string name = system->getName();
  std::string device;
  if (const Ogre::RenderSystemCapabilities * const capabilities = system->getCapabilities()) {
    device = capabilities->getDeviceName();
  }
  return render_device_line(name.c_str(), device.c_str());
}

/// Reads a switch from the environment. Unset or blank gives @p fallback; so does a text that is
/// no switch word, and then @p note says so.
bool environmentSwitch(const char * name, bool fallback, QString & note)
{
  const QString raw = qEnvironmentVariable(name).trimmed();
  if (raw.isEmpty()) {
    return fallback;
  }
  bool value = fallback;
  if (parse_bool_word(raw.toStdString(), value)) {
    return value;
  }
  note = QString("%1='%2' is not a switch (on or off) - using %3")
    .arg(QString::fromLatin1(name), raw, fallback ? QStringLiteral("on") : QStringLiteral("off"));
  return fallback;
}

/// Reads a number from the environment. Unset or blank gives @p fallback; so does a text that is
/// no number or lies outside [@p low, @p high], and then @p note says so.
double environmentNumber(
  const char * name, double fallback, double low, double high, QString & note)
{
  const QString raw = qEnvironmentVariable(name).trimmed();
  if (raw.isEmpty()) {
    return fallback;
  }
  bool ok = false;
  const double value = raw.toDouble(&ok);
  if (!ok || !std::isfinite(value) || value < low || value > high) {
    note = QString("%1='%2' is not a number from %3 to %4 - using %5")
      .arg(QString::fromLatin1(name), raw)
      .arg(low).arg(high).arg(fallback);
    return fallback;
  }
  return value;
}

/// The id of the page of the popped-out TF tree (PanelSession::panel_id()), and of the page that a
/// ring panel shows until it holds a topic.
constexpr const char * kTfPopOutPanelId = "qar_tf";
constexpr const char * kRingSparePanelId = "qar_ring_spare";

/// The words of a view command for the log.
std::string viewCommandWords(const ControlPanelCommand & command, const ArControlPanelView & view)
{
  switch (command.kind) {
    case ControlPanelCommandKind::SetTab:
      return std::string("tab ") + to_string(view.tab);
    case ControlPanelCommandKind::PageStep:
      return command.page_step < 0 ? "previous page" : "next page";
    case ControlPanelCommandKind::OpenTool:
      return "tool " + printableText(view.open_tool, 60) + " opened";
    case ControlPanelCommandKind::ToolBack:
      return "back to the tools";
    case ControlPanelCommandKind::SetToolView:
      return std::string("tool view ") + to_string(view.tool_view);
    case ControlPanelCommandKind::SetTopicsFilter:
      return std::string("topics filter ") + to_string(view.filter);
    case ControlPanelCommandKind::OpenGroup:
      return "group " + printableText(view.group_path.empty() ? "" : view.group_path.back(), 60) +
             " opened";
    case ControlPanelCommandKind::GroupBack:
      return "back to the groups";
    default:
      break;
  }
  return "view";
}

/// Where a streamed panel stands as an AR panel. A notice (a retired panel) shows no window and
/// counts as off, whatever else is true of it; so does a parked panel (its window was closed on
/// the desktop; it is hidden in AR, and starting it again shows it).
PanelArState arStateOf(const seam::PanelStreamDiagnostics * panel)
{
  if (panel == nullptr || panel->tombstoned || panel->parked) {
    return PanelArState::Off;
  }
  if (panel->ar_panel_closed) {
    return PanelArState::ClosedInAr;
  }
  if (panel->ar_hidden) {
    return PanelArState::Hidden;
  }
  return panel->frames_submitted == 0 ? PanelArState::Starting : PanelArState::Streaming;
}

/// The diagnostics of the panel @p key in @p snapshot, or null.
const seam::PanelStreamDiagnostics * findPanelDiagnostics(
  const seam::PanelDiagnosticsSnapshot & snapshot, const std::string & key)
{
  for (const seam::PanelStreamDiagnostics & panel : snapshot.panels) {
    if (panel.key == key) {
      return &panel;
    }
  }
  return nullptr;
}

/// A copy of @p config for the record of the AR state (the tree of RViz is not copyable into
/// the pure unit).
ConfigNode nodeOfConfig(const rviz_common::Config & config)
{
  ConfigNode node;
  switch (config.getType()) {
    case rviz_common::Config::Map:
      node.kind = ConfigNode::Kind::Map;
      for (rviz_common::Config::MapIterator entry = config.mapIterator(); entry.isValid();
        entry.advance())
      {
        node.map_keys.push_back(entry.currentKey().toStdString());
        node.map_values.push_back(nodeOfConfig(entry.currentChild()));
      }
      break;
    case rviz_common::Config::List:
      node.kind = ConfigNode::Kind::List;
      for (int i = 0; i < config.listLength(); ++i) {
        node.list.push_back(nodeOfConfig(config.listChildAt(i)));
      }
      break;
    case rviz_common::Config::Value:
      node.kind = ConfigNode::Kind::Value;
      node.value = config.getValue().toString().toStdString();
      break;
    default:
      break;
  }
  return node;
}

/// The value @p text is written as: a bool and a whole number keep their type in the file, any
/// other text is a string.
QVariant variantOfText(const std::string & text)
{
  if (text == "true" || text == "false") {
    return QVariant(text == "true");
  }
  const bool digits = !text.empty() && text.size() <= 6 &&
    std::all_of(text.begin(), text.end(), [](char c) {return c >= '0' && c <= '9';});
  if (digits) {
    return QVariant(std::stoi(text));
  }
  return QVariant(QString::fromStdString(text));
}

/// Writes @p node into @p target (a map, a list or a value).
void fillConfig(rviz_common::Config target, const ConfigNode & node)
{
  switch (node.kind) {
    case ConfigNode::Kind::Map:
      for (std::size_t i = 0; i < node.map_keys.size(); ++i) {
        fillConfig(
          target.mapMakeChild(QString::fromStdString(node.map_keys[i])), node.map_values[i]);
      }
      break;
    case ConfigNode::Kind::List:
      for (const ConfigNode & element : node.list) {
        fillConfig(target.listAppendNew(), element);
      }
      break;
    case ConfigNode::Kind::Value:
      target.setValue(variantOfText(node.value));
      break;
    case ConfigNode::Kind::Empty:
      break;
  }
}

}  // namespace

QarStreamingPanel::QarStreamingPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  // The semantic layouts go in ahead of the generic form, which stays as the
  // fallback for everything they do not claim.
  register_semantic_templates(panel_templates_);
  // The environment of the persisted settings is read ONCE, here, and the settings in force are
  // resolved from it before the controls are built, so each control is built with the value it
  // is going to show. load() and the edits of the controls re-resolve from this snapshot.
  snapshotEnvironment();
  resolveSettings();
  // The stable names of the QarOS panels and of the app volume: this program, this instance and
  // this PC.
  name_scope_ = qar_ar_core::make_name_scope(
    kProgramTag, qEnvironmentVariable("QAR_PANEL_INSTANCE").trimmed().toStdString(),
    QSysInfo::machineHostName().toStdString());
  buildUi();
  applySettingsToUi();

  // The picker MUST use the same room -> ROS frame change the camera uses,
  // read from the same environment qar_pose_conversion.cpp reads. Anything else
  // puts the pick where the AR user was not pointing, silently.
  spatial_.set_transform(qar_ar_core::room_to_ros_from_environment());
  refreshSpatialUi();
  appendLog(
    QString("Qar streaming panel constructed (qar_rviz_streaming %1).")
    .arg(QAR_RVIZ_PLUGIN_VERSION));
  reportSettings();
  // The variables that have no effect with this QAROS say so, once.
  for (const std::string & sentence : removed_environment_sentences(
      [this](const char * name) -> std::optional<std::string> {
        if (qEnvironmentVariableIsSet(name)) {
          return qEnvironmentVariable(name).toStdString();
        }
        return std::nullopt;
      }))
  {
    appendLog("SETTINGS: " + QString::fromStdString(sentence));
  }

  // Per-frame stage timing (opt-in: QAR_VIDEO_TIMING_DIR, the launcher's -TimingCsv). Say so
  // loudly, so a log can never be mistaken for an uninstrumented run, and open the
  // render-tick gap file (the stage files are opened by the sources/streams themselves).
  {
    qar_ar_core::TimingLog & timing_log = qar_ar_core::TimingLog::instance();
    if (timing_log.enabled()) {
      gui_gap_timing_ = timing_log.open(
        "gui_gaps", {"start_us", "end_us", "gap_us"});
      appendLog(
        QString("TIMING: per-frame stage timing is ON -> %1 (video_*.csv, rx_*.csv, "
          "render3d*.csv, gui_gaps.csv; epoch microseconds; flushed ~1/s by a background "
          "thread, never on this one)")
        .arg(QString::fromStdString(timing_log.directory())));
    }
  }
}

/// Names RViz's own frame for the stall watchdog: an Ogre frame listener on Ogre's root. RViz
/// renders its main window through Ogre::Root::renderOneFrame (the documentation of
/// VisualizationManager::lockRender() says so; the call itself is in rviz_common, which is
/// not available as source), so frameStarted opens the frame, frameRenderingQueued comes when
/// every render target has been drawn and the buffers are about to be swapped, and frameEnded
/// closes it. The step that was current before the frame is put back at its end. The listener
/// never touches Ogre, Qt or QAROS; it only sets the step of the watchdog.
///
/// It is also the gate of the frames of RViz: frameStarted answers false, which makes
/// renderOneFrame render nothing, while the GPU progress watch says that the GPU has not finished
/// the frames queued so far, so the GUI thread issues no GL command that would wait for the GPU.
/// The gate is read-only on the GUI thread (atomics of the watch); frameEnded tells the watch that
/// one more frame was queued.
class RvizFrameBreadcrumbs : public Ogre::FrameListener
{
public:
  RvizFrameBreadcrumbs(QtStallWatchdog * watchdog, Ogre::Root * root, GpuFrameGate * gate)
  : watchdog_(watchdog), root_(root), gate_(gate)
  {
    root_->addFrameListener(this);
  }

  ~RvizFrameBreadcrumbs() override
  {
    // RViz may have shut Ogre down before the panel ends; then the listener list is gone too.
    if (Ogre::Root::getSingletonPtr() == root_) {
      root_->removeFrameListener(this);
    }
  }

  bool frameStarted(const Ogre::FrameEvent &) override
  {
    frames_.fetch_add(1, std::memory_order_relaxed);
    // A stopped frame fires neither frameRenderingQueued nor frameEnded, so it leaves the step as
    // it found it.
    if (gate_ != nullptr && !gate_->frame_may_start()) {
      return false;
    }
    const char * const current = watchdog_->step();
    if (current != kRender && current != kSwap) {
      outer_ = current;
    }
    watchdog_->set_step(kRender);
    return true;
  }

  bool frameRenderingQueued(const Ogre::FrameEvent &) override
  {
    watchdog_->set_step(kSwap);
    return true;
  }

  bool frameEnded(const Ogre::FrameEvent &) override
  {
    watchdog_->set_step(outer_);
    if (gate_ != nullptr) {
      gate_->frame_ended();
    }
    return true;
  }

  /// The frames of RViz that the listener has seen.
  std::uint64_t frames() const {return frames_.load(std::memory_order_relaxed);}

private:
  static constexpr const char kRender[] = "RViz frame: render";
  static constexpr const char kSwap[] = "RViz frame: swap";

  QtStallWatchdog * watchdog_;
  Ogre::Root * root_;
  GpuFrameGate * gate_;
  const char * outer_ = kStallStepOutsideTick;
  std::atomic<std::uint64_t> frames_{0};
};

namespace
{

/// One tick of the panel for the stall watchdog: counts the tick when it begins and puts the
/// step back to "outside the plugin tick" on every way out of onRenderTick().
class StallTickScope
{
public:
  explicit StallTickScope(QtStallWatchdog * watchdog)
  : watchdog_(watchdog)
  {
    if (watchdog_ != nullptr) {
      watchdog_->tick();
    }
  }

  ~StallTickScope()
  {
    if (watchdog_ != nullptr) {
      watchdog_->set_step(kStallStepOutsideTick);
    }
  }

  StallTickScope(const StallTickScope &) = delete;
  StallTickScope & operator=(const StallTickScope &) = delete;

private:
  QtStallWatchdog * watchdog_;
};

/// A slot or posted call of the panel that runs outside onRenderTick(): names its work for the
/// stall watchdog and puts the step that was current back when it ends (a slot that runs inside
/// the nested event loop of a tick step leaves that step as it found it).
class StallSlotScope
{
public:
  StallSlotScope(QtStallWatchdog * watchdog, const char * step)
  : watchdog_(watchdog), previous_(watchdog != nullptr ? watchdog->step() : nullptr)
  {
    if (watchdog_ != nullptr) {
      watchdog_->set_step(step);
    }
  }

  ~StallSlotScope()
  {
    if (watchdog_ != nullptr) {
      watchdog_->set_step(previous_);
    }
  }

  StallSlotScope(const StallSlotScope &) = delete;
  StallSlotScope & operator=(const StallSlotScope &) = delete;

private:
  QtStallWatchdog * watchdog_;
  const char * previous_;
};

/// A gap of the Qt thread of at least this many milliseconds that the heartbeat does not print as
/// its longest gap is named on its own, with its step.
constexpr double kHeartbeatGapNamedMs = 100.0;

/// A read of the ROS graph on the Qt thread that takes this many milliseconds is logged.
constexpr double kGraphReadLogMs = 20.0;

/// True once the application announced that it is about to quit (the signal is connected by the
/// first panel that makes an owner). A panel that is destroyed after that ends its owner in
/// place: the window is gone, and the exit guard bounds the wait.
std::atomic<bool> & application_quitting()
{
  static std::atomic<bool> quitting{false};
  return quitting;
}

}  // namespace

QarStreamingPanel::~QarStreamingPanel()
{
  stallStep("panel teardown");
  // The test-marker process is let go first: none of its signals reaches this panel any more,
  // and one that still runs is killed without waiting for it.
  releaseTestMarkersProcess();
  for (QTimer * timer : {default_dock_timer_, default_dock_release_timer_, dock_start_timer_,
      start_fit_timer_, hidden_displays_fit_timer_, hidden_displays_census_timer_,
      ar_copy_fit_timer_})
  {
    if (timer != nullptr) {
      timer->stop();
    }
  }
  // The display tree of the hidden Displays copy is watched through connections that end with this
  // panel; they are cut now, while every member is still alive.
  if (hidden_displays_tree_watched_ && hidden_displays_) {
    if (QTreeView * const tree = hidden_displays_->findChild<QTreeView *>()) {
      disconnect(tree, nullptr, this, nullptr);
      if (const QAbstractItemModel * const model = tree->model()) {
        disconnect(model, nullptr, this, nullptr);
      }
    }
  }
  // The AR copy of this panel is cut from it the same way: its binder stops forwarding, and the
  // signals of its widgets that reach this panel end, while every member is still alive.
  if (self_ar_copy_) {
    self_ar_copy_->binder().release();
    const QarPanelView & twin = self_ar_copy_->view();
    for (QObject * object : {static_cast<QObject *>(self_ar_copy_.get()),
        static_cast<QObject *>(twin.tabs), static_cast<QObject *>(twin.ar_panel_list),
        static_cast<QObject *>(twin.hub_widget)})
    {
      if (object != nullptr) {
        disconnect(object, nullptr, this, nullptr);
      }
    }
  }
  // The limits that a dock height request put on the other docks of the window come off now, for
  // the docks outlive the panel when the operator deletes it alone. Its own dock goes with it and
  // is not touched; it is found the way every other helper finds it.
  QDockWidget * const own_dock = enclosingDock(parentWidget());
  const auto release_all = [own_dock](DockHold & hold) {
      hold.docks.erase(
        std::remove_if(
          hold.docks.begin(), hold.docks.end(),
          [own_dock](const QPointer<QDockWidget> & dock) { return dock.data() == own_dock; }),
        hold.docks.end());
      release_dock_hold(hold);
    };
  release_all(default_dock_hold_);
  for (PendingDockStart & start : pending_dock_starts_) {
    release_all(start.hold);
  }
  if (start_fit_) {
    release_all(start_fit_->hold);
  }
  // Stop the render tick before the manager/adapter members are torn down so a
  // queued timeout can never call into a half-destroyed stream / DisplayContext.
  if (render_timer_ != nullptr) {
    render_timer_->stop();
    disconnect(render_timer_, nullptr, this, nullptr);
  }
  // The listener on Ogre's root goes before the watchdog it reports to.
  frame_breadcrumbs_.reset();
  // The control page's session outlives the members of this panel that its signals and its
  // control sink reach (the server that holds it is declared earlier and dies later, and closes
  // its viewers while it does): cut both now, while every member is still alive.
  if (ar_control_session_) {
    ar_control_session_->set_control_sink(nullptr);
    disconnect(ar_control_session_.get(), nullptr, this, nullptr);
  }
  for (ArControlInstance & instance : control_instances_) {
    if (instance.session) {
      instance.session->set_control_sink(nullptr);
      disconnect(instance.session.get(), nullptr, this, nullptr);
    }
  }
  // The pages of the Topics panel and of its tools the same way.
  for (const auto & session :
    {topics_.session, topics_.previous, topics_.tf_page, topics_.spare_page})
  {
    if (session) {
      session->set_control_sink(nullptr);
      disconnect(session.get(), nullptr, this, nullptr);
    }
  }
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    if (tool && tool->session) {
      tool->session->set_control_sink(nullptr);
      disconnect(tool->session.get(), nullptr, this, nullptr);
    }
  }
  // Everything built on the QAROS session goes first, in the order of the teardown (the QarOS
  // panels are hidden and let go, never closed), and then the session owner: its thread is
  // joined here (when RViz is quitting) or on the thread of the owner reaper (when RViz keeps
  // running), so no thread of this plugin outlives its code. The owner cancels a wait for approval
  // or for the Hub that is still in progress, and every step is bounded.
  stallStep("panel teardown: session consumers");
  // Their release settles the velocity pages of a QarOS session; without a session the pages are
  // settled below. One decision line per velocity tool, not two.
  const bool pages_settled_with_session = live_stream_mode_;
  releaseSessionConsumers(QStringLiteral("RViz is closing"), /*update_ui=*/false);
  stallStep("panel teardown: session owner exit");
  endSessionOwner();
  // The GL contexts of the render factories are deleted here, on the thread that owns the GL
  // context, and only those whose streams the owner thread has released.
  stallStep("panel teardown: GL contexts");
  qar_qar_adapter::QarCApiSenderFactory::delete_released_gl_contexts();
  // The ROS entities on RViz's node, and the callback group that holds them, go while this
  // library is loaded: RViz destroys its node only after it has freed the library.
  stallStep("panel teardown: ROS entities");
  if (!pages_settled_with_session) {
    pageLeftAll("RViz is closing");
  }
  releaseRosEntities();
  // Pairs the timeBeginPeriod(1) taken in onInitialize (no-op if it never ran).
  scheduling_guard_.release();
  // Per-frame timing CSVs (QAR_VIDEO_TIMING_DIR): stop the writer thread and write what is
  // still queued. The thread must not outlive this plugin's code (RViz may unload the
  // library), so this is a join, not a detach. A later panel simply restarts it.
  stallStep("panel teardown: timing logs");
  gui_gap_timing_.reset();
  // qar_qt_streaming keeps a timing log of its own (the video_*.csv files of its streams) with a
  // writer thread of its own. Its streams went with the session consumers above; the log is
  // stopped the same way, before the one of qar_ar_core.
  qar_qt_streaming::seam::TimingLog::instance().shutdown();
  qar_ar_core::TimingLog::instance().shutdown();
}

// ---------------------------------------------------------------------------
// UI construction
// ---------------------------------------------------------------------------
void QarStreamingPanel::buildUi()
{
  // The panel is a status strip over a tab widget. A control keeps its name and its text; only
  // the page it sits on changed. Why every page is a scroll page and why the panel's size hints
  // are constants: see stable_panel_layout.hpp. In short, this panel streams ITSELF to AR, and a
  // change of its size rebuilds the AR panel, so nothing a page shows may reach the panel's size.
  // The widgets come from build_qar_panel_view(), which also builds the second view of the AR copy
  // of this panel (qar_panel_ar_copy.hpp). The inputs are kept for that second build.
  view_inputs_.spatial_targets.clear();
  for (const SpatialTargetOption & option : spatial_target_options()) {
    view_inputs_.spatial_targets.push_back(
      {QString::fromUtf8(option.label), QString::fromUtf8(option.help), option.id});
  }
  view_inputs_.spatial_target_default_id = default_spatial_target_id();
  view_inputs_.invite_tool_tip =
    QString::fromStdString(make_connection_view(ConnectionInput()).invite_tooltip);
  view_inputs_.rows_by_style = false;
  const QarPanelView view = build_qar_panel_view(*this, view_inputs_);
  status_strip_ = view.status_strip;
  runtime_state_label_ = view.runtime_state_label;
  last_error_label_ = view.last_error_label;
  tabs_ = view.tabs;
  start_qar_button_ = view.start_qar_button;
  stop_qar_button_ = view.stop_qar_button;
  hub_widget_ = view.hub_widget;
  invite_group_ = view.invite_group;
  peer_kind_combo_ = view.peer_kind_combo;
  peer_hostname_edit_ = view.peer_hostname_edit;
  add_peer_button_ = view.add_peer_button;
  ar_control_status_label_ = view.ar_control_status_label;
  ar_control_show_button_ = view.ar_control_show_button;
  ar_control_copy_button_ = view.ar_control_copy_button;
  ar_panel_list_ = view.ar_panel_list;
  add_topic_button_ = view.add_topic_button;
  remove_topic_button_ = view.remove_topic_button;
  topic_watch_list_ = view.topic_watch_list;
  exposure_list_ = view.exposure_list;
  remove_exposure_button_ = view.remove_exposure_button;
  toggle_writable_button_ = view.toggle_writable_button;
  reopen_exposure_button_ = view.reopen_exposure_button;
  copy_url_button_ = view.copy_url_button;
  ar_panel_scale_spin_ = view.ar_panel_scale_spin;
  exposure_status_label_ = view.exposure_status_label;
  spatial_mode_combo_ = view.spatial_mode_combo;
  spatial_target_combo_ = view.spatial_target_combo;
  spatial_topic_combo_ = view.spatial_topic_combo;
  spatial_frame_edit_ = view.spatial_frame_edit;
  spatial_auto_confirm_ = view.spatial_auto_confirm;
  spatial_confirm_button_ = view.spatial_confirm_button;
  spatial_cancel_button_ = view.spatial_cancel_button;
  spatial_close_polygon_button_ = view.spatial_close_polygon_button;
  spatial_status_label_ = view.spatial_status_label;
  resolution_combo_ = view.resolution_combo;
  fps_combo_ = view.fps_combo;
  ar_copy_size_combo_ = view.ar_copy_size_combo;
  hidden_displays_checkbox_ = view.hidden_displays_checkbox;
  ar_control_checkbox_ = view.ar_control_checkbox;
  ar_motion_combo_ = view.ar_motion_combo;
  ar_shuffle_checkbox_ = view.ar_shuffle_checkbox;
  ar_auto_send_checkbox_ = view.ar_auto_send_checkbox;
  ar_web_update_combo_ = view.ar_web_update_combo;
  show_advanced_checkbox_ = view.show_advanced_checkbox;
  advanced_group_ = view.advanced_group;
  prime_checkbox_ = view.prime_checkbox;
  close_mode_combo_ = view.close_mode_combo;
  ar_visibility_checkbox_ = view.ar_visibility_checkbox;
  context_status_label_ = view.context_status_label;
  refresh_button_ = view.refresh_button;
  capture_button_ = view.capture_button;
  stereo_capture_button_ = view.stereo_capture_button;
  test_markers_button_ = view.test_markers_button;
  sim_peers_group_ = view.sim_peers_group;
  add_sim_peer_button_ = view.add_sim_peer_button;
  remove_peer_button_ = view.remove_peer_button;
  peer_list_ = view.peer_list;
  start_stream_button_ = view.start_stream_button;
  stop_stream_button_ = view.stop_stream_button;
  ar_panel_status_scroll_ = view.ar_panel_status_scroll;
  ar_panel_status_label_ = view.ar_panel_status_label;
  diagnostics_view_ = view.diagnostics_view;
  page_contents_ = view.page_contents;

  // The values the builder leaves to the panel: the starting value of the size multiplier of the
  // AR tools is the "Web Panel Scale" setting (applySettingsToUi() sets it again), and the prime
  // check box follows QAR_ADAPTER_PRIME.
  ar_panel_scale_spin_->setValue(setting_double(effective_settings_, settings_key::kWebPanelScale));
  const QString qprime = qEnvironmentVariable("QAR_ADAPTER_PRIME");
  const QByteArray qprime_utf8 = qprime.toUtf8();
  prime_checkbox_->setChecked(
    qar_qar_adapter::parse_bool_env(qprime.isEmpty() ? nullptr : qprime_utf8.constData(), true));

  // The states the controls start in: the preview's. onInitialize() knows whether the panel
  // is live and applies that.
  stop_qar_button_->setEnabled(false);
  add_peer_button_->setEnabled(false);
  hub_widget_->apply(make_connection_view(connectionInput()));
  refreshAdvancedVisibility();
  refreshTestMarkersUi();

  // The size hints are measured once, with every page built and holding its first content, and
  // are the answer of sizeHint() and minimumSizeHint() from now on.
  // A neighbouring dock must not squeeze the panel below what its tallest page needs: the least
  // height is that need, capped at 6/10 of the screen's available height and at 55/100 of the
  // height of the main window (refreshMinimumHeightCap() applies the cap again when the screen or
  // the window changes). The hint is as high as the tallest page needs, at most 900 pixels: the
  // Diagnostics page holds the counters of the AR panels (ten lines) and the log view.
  const StableHints hints = compute_stable_hints(
    *tabs_, page_contents_, *status_strip_, 900, 0);
  stable_size_hint_ = hints.hint;
  stable_plain_minimum_height_ = hints.minimum.height();
  stable_minimum_size_hint_ = hints.minimum;
  stable_minimum_size_hint_.setHeight(
    capped_minimum_height(
      stable_plain_minimum_height_, stable_size_hint_.height(), currentMinimumHeightCap()));

  connect(
    spatial_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    &QarStreamingPanel::onSpatialModeChanged);
  connect(
    spatial_target_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    &QarStreamingPanel::onSpatialTargetChanged);
  // The combo already displays index 0; adding the items fired no signal (the
  // connect above did not exist yet), so the controller is told explicitly.
  // Without this the panel would SHOW the Action Point while the controller was
  // still on its own library default, which is the quietest kind of wrong.
  {
    // Not the operator's choice, so it must not reach the settings as one.
    const QSignalBlocker blocker(spatial_target_combo_);
    spatial_target_combo_->setCurrentIndex(0);
  }
  spatial_.set_target(spatial_target_from_id(default_spatial_target_id()));
  connect(
    spatial_confirm_button_, &QPushButton::clicked, this, &QarStreamingPanel::onSpatialConfirm);
  connect(
    spatial_cancel_button_, &QPushButton::clicked, this, &QarStreamingPanel::onSpatialCancel);
  connect(
    spatial_close_polygon_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onSpatialClosePolygon);
  connect(
    spatial_frame_edit_, &QLineEdit::editingFinished, this,
    [this]() {
      const QString frame = spatial_frame_edit_->text().trimmed();
      spatial_.set_frame_id(frame.toStdString());
      onSettingEdited(settings_key::kPickFrame, frame);
    });
  connect(
    spatial_auto_confirm_, &QCheckBox::toggled, this,
    [this](bool on) {
      // One setting for this box and the `Auto-confirm` switch of the AR control panel. The box
      // does not refuse while a pick waits (the AR switch does): the waiting pick is published
      // by the next sample, and the log says so.
      if (on && spatial_.has_pending()) {
        appendLog(
          "SPATIAL: auto-confirm was switched on while a pick waits: the waiting pick is "
          "published without Confirm.");
      }
      spatial_.set_auto_confirm(on);
      onSettingEdited(settings_key::kPickAutoConfirm, boolWord(on));
      refreshSpatialUi();
    });
  // A choice from the list and a name typed in end the same way; the one that comes second finds
  // the topic in force already and changes nothing.
  connect(
    spatial_topic_combo_, QOverload<int>::of(&QComboBox::activated), this,
    [this](int index) {onPickTopicEntered(spatial_topic_combo_->itemText(index));});
  connect(
    spatial_topic_combo_->lineEdit(), &QLineEdit::returnPressed, this,
    [this]() {onPickTopicEntered(spatial_topic_combo_->currentText());});

  // --- Signal/slot wiring --------------------------------------------------
  connect(start_qar_button_, &QPushButton::clicked, this, &QarStreamingPanel::onStartQar);
  connect(stop_qar_button_, &QPushButton::clicked, this, &QarStreamingPanel::onStopQar);
  connect(add_peer_button_, &QPushButton::clicked, this, &QarStreamingPanel::onInvitePeer);
  connect(
    test_markers_button_, &QPushButton::clicked, this, &QarStreamingPanel::onTestMarkersClicked);
  connect(
    add_sim_peer_button_, &QPushButton::clicked, this, &QarStreamingPanel::onAddSimulatedPeer);
  connect(remove_peer_button_, &QPushButton::clicked, this, &QarStreamingPanel::onRemovePeer);
  connect(start_stream_button_, &QPushButton::clicked, this, &QarStreamingPanel::onStartStream);
  connect(stop_stream_button_, &QPushButton::clicked, this, &QarStreamingPanel::onStopStream);
  connect(refresh_button_, &QPushButton::clicked, this, &QarStreamingPanel::onRefreshDiagnostics);
  connect(
    capture_button_, &QPushButton::clicked, this, &QarStreamingPanel::onCaptureOffscreenFrame);
  connect(
    stereo_capture_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onCaptureStereoPair);
  connect(add_topic_button_, &QPushButton::clicked, this, &QarStreamingPanel::onAddTopic);
  connect(
    remove_topic_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onRemoveWatchedTopic);
  connect(
    ar_panel_list_, &ArPanelListWidget::primaryRequested, this,
    &QarStreamingPanel::onArPanelListPrimary);
  connect(
    ar_panel_list_, &ArPanelListWidget::sizeRequested, this,
    &QarStreamingPanel::onToggleArCopySize);
  connect(
    ar_panel_list_, &ArPanelListWidget::reopenRequested, this,
    &QarStreamingPanel::onArPanelListReopen);
  connect(
    ar_panel_list_, &ArPanelListWidget::refreshRequested, this,
    &QarStreamingPanel::onRefreshStreamablePanels);
  connect(
    remove_exposure_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onRemoveExposure);
  connect(
    toggle_writable_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onToggleExposureWritable);
  connect(
    exposure_list_, &QListWidget::currentItemChanged, this,
    [this]() {refreshExposureWritableButton();});
  connect(
    reopen_exposure_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onReopenExposure);
  connect(copy_url_button_, &QPushButton::clicked, this, &QarStreamingPanel::onCopyExposureUrl);
  connect(
    ar_control_show_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onShowArControlPanel);
  connect(
    ar_control_copy_button_, &QPushButton::clicked, this,
    &QarStreamingPanel::onCopyArControlUrl);
  connect(
    prime_checkbox_, &QCheckBox::toggled, this, &QarStreamingPanel::onPrimeCheckboxToggled);
  connect(
    show_advanced_checkbox_, &QCheckBox::toggled, this,
    [this](bool) { refreshAdvancedVisibility(); });

  // --- The persisted controls: an edit is the operator's own value ---------------------------
  connect(
    resolution_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(
        settings_key::kResolution,
        sizeWord(resolution_combo_->currentData().toSize()));
    });
  connect(
    fps_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(settings_key::kFpsCap, fps_combo_->currentData().toString());
    });
  connect(
    ar_copy_size_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(settings_key::kArCopySize, ar_copy_size_combo_->currentData().toString());
    });
  connect(
    hidden_displays_checkbox_, &QCheckBox::toggled, this,
    [this](bool on) { onSettingEdited(settings_key::kHiddenDisplaysOnConnect, boolWord(on)); });
  connect(
    ar_control_checkbox_, &QCheckBox::toggled, this,
    [this](bool on) { onSettingEdited(settings_key::kArControlPanel, boolWord(on)); });
  connect(
    ar_motion_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(settings_key::kArMotion, ar_motion_combo_->currentData().toString());
    });
  connect(
    ar_shuffle_checkbox_, &QCheckBox::toggled, this,
    [this](bool on) { onSettingEdited(settings_key::kArWindowShuffle, boolWord(on)); });
  connect(
    ar_auto_send_checkbox_, &QCheckBox::toggled, this,
    [this](bool on) { onSettingEdited(settings_key::kArAutoSend, boolWord(on)); });
  connect(
    ar_web_update_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(
        settings_key::kArWebPanelUpdate, ar_web_update_combo_->currentData().toString());
    });
  connect(
    close_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(settings_key::kArPanelCloseMode, close_mode_combo_->currentData().toString());
    });
  connect(
    ar_visibility_checkbox_, &QCheckBox::toggled, this,
    [this](bool on) {
      onSettingEdited(settings_key::kArVisibility, QString(on ? "hide" : "close"));
    });
  connect(
    ar_panel_scale_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double value) {
      onSettingEdited(settings_key::kWebPanelScale, QString::number(value, 'f', 2));
    });
  connect(
    peer_kind_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      onSettingEdited(settings_key::kInviteDevice, peer_kind_combo_->currentData().toString());
    });
  connect(
    peer_hostname_edit_, &QLineEdit::editingFinished, this,
    [this]() {
      onSettingEdited(settings_key::kInviteHostname, peer_hostname_edit_->text().trimmed());
    });

  // --- The QAROS Hub group: Cancel ------------------------------------------------------------
  connect(
    hub_widget_, &HubConnectionWidget::cancelRequested, this, &QarStreamingPanel::onCancelConnect);

  // --- The size of the panel is logged, to prove it does not move ------------------------------
  connect(
    tabs_, &QTabWidget::currentChanged, this,
    [this](int index) {
      const QString name = tabs_->tabText(index);
      // After the layout of the switch has run; a queued call dies with the panel.
      QMetaObject::invokeMethod(
        this, [this, name]() { logTabSelected(name); }, Qt::QueuedConnection);
    });
  resize_flush_timer_ = new QTimer(this);
  resize_flush_timer_->setSingleShot(true);
  connect(resize_flush_timer_, &QTimer::timeout, this, &QarStreamingPanel::flushResizeLog);
  // Started by load() when the saved configuration asks for the default dock size.
  default_dock_timer_ = new QTimer(this);
  default_dock_timer_->setSingleShot(true);
  connect(
    default_dock_timer_, &QTimer::timeout, this, &QarStreamingPanel::applyDefaultDockSize);
  // Both are children of the panel (a QTimer::singleShot would outlive it): the first takes the
  // temporary minimum height off a dock that applyDefaultDockSize() held, the second starts the
  // streams of docks that were grown for them.
  default_dock_release_timer_ = new QTimer(this);
  default_dock_release_timer_->setSingleShot(true);
  connect(
    default_dock_release_timer_, &QTimer::timeout, this,
    &QarStreamingPanel::releaseDefaultDockHold);
  dock_start_timer_ = new QTimer(this);
  dock_start_timer_->setSingleShot(true);
  connect(
    dock_start_timer_, &QTimer::timeout, this, &QarStreamingPanel::startPendingDockStreams);
  // The fit of this panel's own dock at start: started by the first show, one look per period.
  start_fit_timer_ = new QTimer(this);
  start_fit_timer_->setSingleShot(true);
  connect(start_fit_timer_, &QTimer::timeout, this, &QarStreamingPanel::startFit);
  // The same for the hidden Displays copy: one look per period while it is being fitted.
  hidden_displays_fit_timer_ = new QTimer(this);
  hidden_displays_fit_timer_->setSingleShot(true);
  connect(
    hidden_displays_fit_timer_, &QTimer::timeout, this,
    &QarStreamingPanel::advanceHiddenDisplaysFit);
  // And one wait of a second between a change of its display tree and the census it earns.
  hidden_displays_census_timer_ = new QTimer(this);
  hidden_displays_census_timer_->setSingleShot(true);
  connect(
    hidden_displays_census_timer_, &QTimer::timeout, this,
    &QarStreamingPanel::requestHiddenDisplaysCensus);
  // And one look per period at every AR copy of a dock or of this panel that is being fitted.
  ar_copy_fit_timer_ = new QTimer(this);
  ar_copy_fit_timer_->setSingleShot(true);
  connect(ar_copy_fit_timer_, &QTimer::timeout, this, &QarStreamingPanel::advanceArCopyFits);

  refreshStreamablePanels();
}

// ---------------------------------------------------------------------------
// Size hints and the size log
// ---------------------------------------------------------------------------
QSize QarStreamingPanel::sizeHint() const
{
  return stable_size_hint_;
}

QSize QarStreamingPanel::minimumSizeHint() const
{
  return stable_minimum_size_hint_;
}

void QarStreamingPanel::showEvent(QShowEvent * event)
{
  rviz_common::Panel::showEvent(event);
  hookScreenChanges();
  refreshMinimumHeightCap();
  scheduleSizeReport();
}

int QarStreamingPanel::currentMinimumHeightCap() const
{
  const int screen_height = screen() != nullptr ? screen()->availableGeometry().height() : 0;
  // A floating dock is a window of its own whose height follows the panel's: only the main window
  // that holds the dock limits the minimum.
  const QWidget * top = window();
  const int window_height =
    top != nullptr && top != this && qobject_cast<const QDockWidget *>(top) == nullptr ?
    top->height() : 0;
  return minimum_height_cap(screen_height, window_height);
}

void QarStreamingPanel::refreshMinimumHeightCap()
{
  if (stable_plain_minimum_height_ <= 0) {
    return;
  }
  QSize minimum = stable_minimum_size_hint_;
  minimum.setHeight(
    capped_minimum_height(
      stable_plain_minimum_height_, stable_size_hint_.height(), currentMinimumHeightCap()));
  if (minimum == stable_minimum_size_hint_) {
    return;
  }
  stable_minimum_size_hint_ = minimum;
  updateGeometry();
}

void QarStreamingPanel::hookScreenChanges()
{
  const QWidget * top = window();
  QWindow * handle = top != nullptr ? top->windowHandle() : nullptr;
  if (handle == nullptr || handle == screen_hook_window_.data()) {
    return;
  }
  screen_hook_window_ = handle;
  connect(handle, &QWindow::screenChanged, this, [this](QScreen *) { refreshMinimumHeightCap(); });
}

void QarStreamingPanel::resizeEvent(QResizeEvent * event)
{
  rviz_common::Panel::resizeEvent(event);
  if (!size_reported_ || event->size() == last_logged_panel_size_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const bool first = resize_logged_at_.time_since_epoch().count() == 0;
  const long long since_ms = first ? 1000000LL :
    static_cast<long long>(
    std::chrono::duration_cast<std::chrono::milliseconds>(now - resize_logged_at_).count());
  if (since_ms >= 1000) {
    appendLog(
      QString("PANEL SIZE: panel resized %1 -> %2")
      .arg(sizeWord(last_logged_panel_size_), sizeWord(event->size())));
    last_logged_panel_size_ = event->size();
    resize_logged_at_ = now;
    return;
  }
  // Within a second of the last line: one line a second. A burst is one line now and one for
  // where it ended. The timer is a member (a child of this panel), not a QTimer::singleShot: a
  // singleShot timer outlives the panel and would still hold a slot of this plugin when RViz
  // unloads it.
  if (resize_flush_timer_ != nullptr && !resize_flush_timer_->isActive()) {
    resize_flush_timer_->start(static_cast<int>(1000 - since_ms));
  }
}

void QarStreamingPanel::flushResizeLog()
{
  if (size() == last_logged_panel_size_) {
    return;
  }
  appendLog(
    QString("PANEL SIZE: panel resized %1 -> %2")
    .arg(sizeWord(last_logged_panel_size_), sizeWord(size())));
  last_logged_panel_size_ = size();
  resize_logged_at_ = std::chrono::steady_clock::now();
}

void QarStreamingPanel::scheduleSizeReport()
{
  if (!panel_initialized_ || size_report_scheduled_) {
    return;
  }
  size_report_scheduled_ = true;
  // After the layout of the show has run, so the sizes are the ones the panel settled on. A
  // queued call dies with the panel; a QTimer::singleShot would outlive it.
  QMetaObject::invokeMethod(this, [this]() { reportPanelSizes(); }, Qt::QueuedConnection);
}

void QarStreamingPanel::reportPanelSizes()
{
  if (tabs_ == nullptr || size_reported_) {
    return;
  }
  size_reported_ = true;
  last_logged_panel_size_ = size();
  appendLog(
    QString("PANEL SIZE: panel %1 (hint %2, min %3), strip %4 px, tab bar %5 px")
    .arg(sizeWord(size()), sizeWord(sizeHint()), sizeWord(minimumSizeHint()))
    .arg(status_strip_->height())
    .arg(tab_bar_height(*tabs_)));
  for (const std::string & line : describe_page_fit(*tabs_, page_contents_)) {
    appendLog("PANEL SIZE: " + QString::fromStdString(line));
  }
  // From the first show on, the dock may be fitted to the pages (armStartFit()).
  armStartFit();
}

void QarStreamingPanel::logTabSelected(const QString & tab_name)
{
  // Another page is another picture in AR: when this panel streams, its scroll areas are counted
  // again at the next frame it sends. The manager answers false when it does not stream. A panel
  // that streams its AR copy has another tab in AR (onSelfArCopyTabChanged()).
  if (panel_manager_ && !self_ar_copy_) {
    panel_manager_->request_scroll_census(
      kSelfPanelKey, QString("tab '%1' selected").arg(tab_name).toStdString());
  }
  if (!size_reported_) {
    return;
  }
  const QSize now = size();
  if (now == last_logged_panel_size_) {
    appendLog(
      QString("PANEL SIZE: tab '%1' selected; panel %2 unchanged").arg(tab_name, sizeWord(now)));
    return;
  }
  appendLog(
    QString("PANEL SIZE: tab '%1' selected; panel %2 CHANGED from %3")
    .arg(tab_name, sizeWord(now), sizeWord(last_logged_panel_size_)));
  last_logged_panel_size_ = now;
}

void QarStreamingPanel::refreshAdvancedVisibility()
{
  const bool advanced = show_advanced_checkbox_ != nullptr && show_advanced_checkbox_->isChecked();
  if (advanced_group_ != nullptr) {
    advanced_group_->setVisible(advanced);
  }
  if (sim_peers_group_ != nullptr) {
    sim_peers_group_->setVisible(!live_stream_mode_ || advanced);
  }
}

// ---------------------------------------------------------------------------
// Persisted settings (panel_settings.hpp)
// ---------------------------------------------------------------------------
void QarStreamingPanel::snapshotEnvironment()
{
  env_snapshot_.clear();
  for (const SettingSpec & spec : panel_setting_specs()) {
    if (spec.env != nullptr && qEnvironmentVariableIsSet(spec.env)) {
      env_snapshot_[spec.env] = qEnvironmentVariable(spec.env).toStdString();
    }
  }
  // The AR copy of this panel is on unless the variable says off (not a setting: it is the switch
  // back to streaming the panel itself).
  self_ar_copy_env_ = qEnvironmentVariable(kSelfArCopyEnv).trimmed();
  const QString word = self_ar_copy_env_.toLower();
  self_ar_copy_enabled_ = !(word == QLatin1String("off") || word == QLatin1String("false") ||
    word == QLatin1String("0"));
}

void QarStreamingPanel::resolveSettings()
{
  const EnvLookup lookup = [this](const char * name) -> std::optional<std::string> {
      const auto found = env_snapshot_.find(name);
      if (found == env_snapshot_.end()) {
        return std::nullopt;
      }
      return found->second;
    };
  settings_warnings_.clear();
  effective_settings_ = resolve_settings(user_settings_, lookup, settings_warnings_);
}

void QarStreamingPanel::logSettingsLine(const QString & text)
{
  if (settings_lines_logged_.insert(text.toStdString()).second) {
    appendLog("SETTINGS: " + text);
  }
}

void QarStreamingPanel::reportSettings()
{
  for (const std::string & warning : settings_warnings_) {
    logSettingsLine(QString::fromStdString(warning));
  }
  for (const SettingSpec & spec : panel_setting_specs()) {
    const auto found = effective_settings_.find(spec.key);
    if (found == effective_settings_.end() ||
      found->second.source != SettingSource::Environment)
    {
      continue;
    }
    logSettingsLine(
      QString("%1 = %2 comes from the environment (%3=%4); its control shows that value and is "
        "disabled")
      .arg(
        QString::fromLatin1(spec.key), QString::fromStdString(found->second.value),
        QString::fromStdString(found->second.env_name),
        QString::fromStdString(found->second.env_raw).trimmed()));
  }
}

QString QarStreamingPanel::refusedEnvironmentText(const char * key) const
{
  const SettingSpec * spec = find_setting_spec(key);
  if (spec == nullptr || spec->env == nullptr) {
    return QString();
  }
  const auto raw = env_snapshot_.find(spec->env);
  if (raw == env_snapshot_.end()) {
    return QString();
  }
  const auto found = effective_settings_.find(key);
  if (found != effective_settings_.end() && found->second.source == SettingSource::Environment) {
    return QString();
  }
  return QString::fromStdString(raw->second).trimmed().toLower();
}

void QarStreamingPanel::applySettingsToUi()
{
  const ResolvedSetting none;
  const auto resolved = [this, &none](const char * key) -> const ResolvedSetting & {
      const auto found = effective_settings_.find(key);
      return found != effective_settings_.end() ? found->second : none;
    };
  const auto text = [this](const char * key) {
      return QString::fromStdString(setting_text(effective_settings_, key));
    };
  const auto select_data = [](QComboBox * combo, const QVariant & data) {
      const int index = combo->findData(data);
      if (index >= 0) {
        combo->setCurrentIndex(index);
      }
    };

  // Streams: the combos hold the value; the streams created from now on read it.
  {
    const QSignalBlocker blocker(resolution_combo_);
    const QString word = text(settings_key::kResolution);
    for (int i = 0; i < resolution_combo_->count(); ++i) {
      if (sizeWord(resolution_combo_->itemData(i).toSize()) == word) {
        resolution_combo_->setCurrentIndex(i);
        break;
      }
    }
  }
  {
    const QSignalBlocker blocker(fps_combo_);
    select_data(fps_combo_, setting_int(effective_settings_, settings_key::kFpsCap));
  }
  {
    // The first item names the factor in force; the other states the setting's choice.
    const QSignalBlocker blocker(ar_copy_size_combo_);
    ar_copy_size_combo_->setItemText(
      0, QString::fromStdString(ar_copy_enlarged_item_text(arCopyEnlargedFactor())));
    select_data(ar_copy_size_combo_, text(settings_key::kArCopySize));
  }

  // Session.
  {
    const QSignalBlocker blocker(hidden_displays_checkbox_);
    hidden_displays_checkbox_->setChecked(
      setting_bool(effective_settings_, settings_key::kHiddenDisplaysOnConnect));
  }
  {
    const QSignalBlocker blocker(ar_control_checkbox_);
    ar_control_checkbox_->setChecked(
      setting_bool(effective_settings_, settings_key::kArControlPanel));
  }
  {
    const QSignalBlocker blocker(ar_motion_combo_);
    select_data(ar_motion_combo_, text(settings_key::kArMotion));
  }
  {
    const QSignalBlocker blocker(ar_shuffle_checkbox_);
    ar_shuffle_checkbox_->setChecked(
      setting_bool(effective_settings_, settings_key::kArWindowShuffle));
  }
  {
    const QSignalBlocker blocker(ar_auto_send_checkbox_);
    ar_auto_send_checkbox_->setChecked(
      setting_bool(effective_settings_, settings_key::kArAutoSend));
  }
  {
    const QSignalBlocker blocker(ar_web_update_combo_);
    select_data(ar_web_update_combo_, text(settings_key::kArWebPanelUpdate));
  }

  // Advanced.
  {
    const QSignalBlocker blocker(close_mode_combo_);
    select_data(close_mode_combo_, text(settings_key::kArPanelCloseMode));
  }
  {
    const QSignalBlocker blocker(ar_visibility_checkbox_);
    ar_visibility_checkbox_->setChecked(text(settings_key::kArVisibility) == "hide");
  }

  // AR tools: the spin box shows the scale; "Re-open in AR" is what applies it.
  {
    const QSignalBlocker blocker(ar_panel_scale_spin_);
    ar_panel_scale_spin_->setValue(
      setting_double(effective_settings_, settings_key::kWebPanelScale));
  }

  // Picking: what the signals of the two controls would have done goes to the controller.
  {
    const QSignalBlocker blocker(spatial_target_combo_);
    int target_id = default_spatial_target_id();
    if (pick_target_id_from_word(
        setting_text(effective_settings_, settings_key::kPickTarget), target_id))
    {
      select_data(spatial_target_combo_, target_id);
    }
    spatial_.set_target(spatial_target_from_id(target_id));
  }
  {
    const QSignalBlocker blocker(spatial_frame_edit_);
    spatial_frame_edit_->setText(text(settings_key::kPickFrame));
    spatial_.set_frame_id(text(settings_key::kPickFrame).toStdString());
  }
  {
    // The pick mode is never part of a configuration: only the rule for a pick that is made.
    const bool auto_confirm = setting_bool(effective_settings_, settings_key::kPickAutoConfirm);
    const QSignalBlocker blocker(spatial_auto_confirm_);
    spatial_auto_confirm_->setChecked(auto_confirm);
    spatial_.set_auto_confirm(auto_confirm);
  }
  markEnvironmentControl(spatial_auto_confirm_, resolved(settings_key::kPickAutoConfirm));
  // The Topic drop-down says when the variable of the topic list decides.
  markEnvironmentControl(spatial_topic_combo_, resolved(settings_key::kPickTopics));
  applyPickTopicsSetting();
  refreshSpatialUi();

  // Connection: which device "Invite peer" invites.
  {
    const QSignalBlocker blocker(peer_kind_combo_);
    select_data(peer_kind_combo_, text(settings_key::kInviteDevice));
  }
  {
    const QSignalBlocker blocker(peer_hostname_edit_);
    peer_hostname_edit_->setText(text(settings_key::kInviteHostname));
  }

  // A control whose variable decides says so, and cannot be edited.
  markEnvironmentControl(
    hidden_displays_checkbox_, resolved(settings_key::kHiddenDisplaysOnConnect));
  markEnvironmentControl(ar_control_checkbox_, resolved(settings_key::kArControlPanel));
  markEnvironmentControl(ar_motion_combo_, resolved(settings_key::kArMotion));
  markEnvironmentControl(ar_shuffle_checkbox_, resolved(settings_key::kArWindowShuffle));
  markEnvironmentControl(ar_web_update_combo_, resolved(settings_key::kArWebPanelUpdate));
  markEnvironmentControl(ar_visibility_checkbox_, resolved(settings_key::kArVisibility));
  markEnvironmentControl(ar_panel_scale_spin_, resolved(settings_key::kWebPanelScale));
  markEnvironmentControl(ar_copy_size_combo_, resolved(settings_key::kArCopySize));
  // After the visibility switch above has its value: the close choice is used only without hiding.
  refreshCloseModeControl();
  // The Connection tab follows the Hub settings and the state of the join.
  refreshConnectionView();
  updateArPanelList();
}

void QarStreamingPanel::refreshCloseModeControl()
{
  if (close_mode_combo_ == nullptr) {
    return;
  }
  const ResolvedSetting none;
  const auto found = effective_settings_.find(settings_key::kArPanelCloseMode);
  markEnvironmentControl(
    close_mode_combo_, found != effective_settings_.end() ? found->second : none,
    arVisibilityHides() ? QString::fromLatin1(kCloseModeUnusedToolTip) : QString());
}

void QarStreamingPanel::onSettingEdited(const char * key, const QString & text)
{
  const SettingSpec * spec = find_setting_spec(key);
  if (spec == nullptr) {
    return;
  }
  std::string value;
  std::string error;
  if (!canonicalize_setting(*spec, text.toStdString(), false, value, error)) {
    appendLog(
      QString("SETTINGS: %1 '%2' is %3 - not kept for the RViz config")
      .arg(QString::fromLatin1(key), text, QString::fromStdString(error)));
    return;
  }
  // An edit that changes nothing is not an edit: a line edit reports "finished" when it loses
  // the focus, whatever was typed, and that must not mark the configuration as changed.
  const auto previous = user_settings_.find(key);
  const auto in_force = effective_settings_.find(key);
  std::string current = spec->default_value;
  if (previous != user_settings_.end()) {
    current = previous->second;
  } else if (in_force != effective_settings_.end()) {
    current = in_force->second.value;
  }
  if (current == value) {
    return;
  }
  user_settings_[key] = value;
  resolveSettings();
  appendLog(
    QString("SETTINGS: %1 = %2 (the operator's own value, written by File > Save Config)")
    .arg(QString::fromLatin1(key), QString::fromStdString(value)));
  reportSettings();
  // Either of the two close settings changes what a window that closes does from now on, and
  // turning hiding on or off turns the choice of the close mode off or on.
  syncPanelCloseMode();
  refreshCloseModeControl();
  refreshExposureWritableButton();
  // The size of the AR copies applies at once to every streamed panel that has no choice of its
  // own; the panels that are streamed later read it when they start.
  if (std::string(key) == settings_key::kArCopySize) {
    if (ar_copy_size_combo_ != nullptr) {
      // An edit that came from the AR control page: the drop-down shows the value in force.
      const QSignalBlocker blocker(ar_copy_size_combo_);
      const int index = ar_copy_size_combo_->findData(
        QString::fromStdString(setting_text(effective_settings_, settings_key::kArCopySize)));
      if (index >= 0) {
        ar_copy_size_combo_->setCurrentIndex(index);
      }
    }
    applyArCopySizeToAll();
    updateArPanelList();
    ar_control_dirty_ = true;
  }
  Q_EMIT configChanged();
}

void QarStreamingPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);

  // Every key of the panel's map goes to the settings unit as text; it knows which keys are
  // its own, which values are acceptable and which keys it has never heard of.
  SettingsText saved;
  for (rviz_common::Config::MapIterator entry = config.mapIterator(); entry.isValid();
    entry.advance())
  {
    // A map or a list (the record "AR State") is not a setting; it is read below.
    if (entry.currentChild().getType() != rviz_common::Config::Value) {
      continue;
    }
    saved[entry.currentKey().toStdString()] =
      entry.currentChild().getValue().toString().toStdString();
  }
  SettingsLoadReport report;
  user_settings_ = parse_saved_settings(saved, report);

  if (!user_settings_.empty() || !report.warnings.empty() || !report.unknown_keys.empty() ||
    !report.migrated.empty())
  {
    appendLog(
      QString("SETTINGS: loaded %1 values from the RViz config (version %2)")
      .arg(user_settings_.size()).arg(report.version));
    for (const std::string & warning : report.warnings) {
      appendLog("SETTINGS: " + QString::fromStdString(warning));
    }
    for (const std::string & change : report.migrated) {
      appendLog("SETTINGS: " + QString::fromStdString(change));
    }
    if (!report.unknown_keys.empty()) {
      QStringList names;
      for (const std::string & name : report.unknown_keys) {
        names.append(QString::fromStdString(name));
      }
      appendLog("SETTINGS: ignored unknown keys: " + names.join(", "));
    }
  }

  resolveSettings();
  applySettingsToUi();
  reportSettings();
  syncPanelCloseMode();

  // The record "AR State": what was on in AR when the configuration was saved. It is read here and
  // applied later: the watched topics and the tools once the panel is initialised (a step per
  // tick), the panels after the first connect. Nothing in it connects, publishes or closes.
  {
    std::vector<std::string> state_warnings;
    ArStateConfigIo io;
    io.read = [&config]() {
        ConfigNode map;
        const rviz_common::Config record = config.mapGetChild(kArStateKey);
        if (record.getType() != rviz_common::Config::Invalid) {
          map.set(kArStateKey, nodeOfConfig(record));
        }
        return map;
      };
    restore_plan_ = ArRestorePlan();
    if (const std::optional<ArStateText> text = load_ar_state_text(io, state_warnings)) {
      restore_plan_ = parse_ar_state(*text, state_warnings);
    }
    for (const std::string & warning : state_warnings) {
      appendLog("SETTINGS: " + QString::fromStdString(warning));
    }
    // The size choices of single panels; a choice equal to the global one is no choice.
    ar_copy_choice_.clear();
    for (const ArPanelState & panel : restore_plan_.panels) {
      if (panel.size.has_value() && *panel.size != globalArCopySize()) {
        ar_copy_choice_[panel.key] = *panel.size;
      }
    }
    // A configuration loaded while panels stream takes their sizes to the choices it holds and to
    // the size setting; a manager exists only once a QarOS session has been joined.
    if (panel_manager_) {
      applyArCopySizeToAll(true);
      updateArPanelList();
      ar_control_dirty_ = true;
    }
    ar_panels_kept_ = restore_plan_.panels;
    restore_pending_ = !restore_plan_.panels.empty();

    // The tabs of the Topics panel in the order they are exposed (the strip left to right, then
    // the ring slots) and the layout round them. Nothing is exposed here: restoreArToolsStep()
    // does one tab per tick, restoreTopicsLayoutStep() the rest once the Qt panels are started.
    restore_result_ = apply_topics_layout(restore_plan_, nullptr);
    for (const std::string & warning : restore_result_.warnings) {
      appendLog("SETTINGS: " + QString::fromStdString(warning));
    }
    restore_tabs_.clear();
    const auto add_restore_tab = [this](const ArTabPlan & tab, int slot) {
        RestoreTab step;
        step.tf = tab.ref.tf;
        step.tool = tab.tool;
        step.slot = slot;
        step.hidden = tab.hidden;
        restore_tabs_.push_back(step);
      };
    for (const ArTabPlan & tab : restore_result_.strip) {
      add_restore_tab(tab, -1);
    }
    for (int slot = 0; slot < kArRingSlots; ++slot) {
      if (restore_result_.ring[static_cast<std::size_t>(slot)].has_value()) {
        add_restore_tab(*restore_result_.ring[static_cast<std::size_t>(slot)], slot);
      }
    }
    restore_tab_next_ = 0;
    restore_tools_pending_ = !restore_tabs_.empty() || !restore_plan_.watched.empty();
    restore_layout_pending_ = !restore_tabs_.empty();
    restore_topics_ = 0;
    restore_unavailable_ = 0;
    restore_popouts_open_ = false;
    restore_report_pending_ = false;
    restore_watched_done_ = false;

    // The words that seed every control page, and the places that differ from the circle.
    {
      const ArLayoutState & layout = restore_result_.layout;
      ControlTab tab = ControlTab::Panels;
      seed_tab_ = control_tab_from_string(layout.main_tab, tab) ? tab : ControlTab::Panels;
      TopicsFilter filter = TopicsFilter::All;
      seed_filter_ = topics_filter_from_string(layout.topics_filter, filter) ? filter
        : TopicsFilter::All;
      ToolView help = ToolView::Animation;
      seed_help_view_ = tool_view_from_string(layout.help_view, help) && help == ToolView::Text
        ? ToolView::Text : ToolView::Animation;
      saved_places_[0] = layout.topics_place;
      for (std::size_t i = 0; i < layout.ring_place.size(); ++i) {
        saved_places_[1 + i] = layout.ring_place[i];
      }
    }
    if (!restore_plan_.empty()) {
      appendLog(
        QString("SETTINGS: read the AR state: %1 panel(s), %2 tool(s), %3 watched topic(s)")
        .arg(restore_plan_.panels.size()).arg(restore_plan_.tools.size())
        .arg(restore_plan_.watched.size()));
    }
  }

  // A configuration written by an older panel restores the dock at the size of that panel. The
  // default size is applied once, a moment from now, when RViz has restored its window state
  // (load() runs before that). A configuration saved by this panel keeps the size it holds.
  if (wants_default_dock_size(report) && !default_dock_size_armed_ &&
    default_dock_timer_ != nullptr)
  {
    default_dock_size_armed_ = true;
    default_dock_saved_version_ =
      report.version > 0 ? QString::number(report.version) : QStringLiteral("none");
    default_dock_timer_->start(kDefaultDockDelayMs);
  }
}

void QarStreamingPanel::applyDefaultDockSize()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: default dock size");
  const QString version =
    QString("(the config had settings version %1)").arg(default_dock_saved_version_);

  // An AR panel that streams would be rebuilt by a change of its size, and a rebuild is a close
  // and a new QarOS panel: the size is left as it is. Nothing streams at this time unless the
  // timer fired very late.
  if (panel_manager_ && !panel_manager_->panel_keys().empty()) {
    appendLog(
      "PANEL SIZE: default dock size not applied: an AR panel is already streaming and a resize "
      "would rebuild it " + version);
    return;
  }

  // The dock that holds this panel, and the window it is docked in.
  QDockWidget * dock = enclosingDock(parentWidget());
  if (dock == nullptr) {
    appendLog("PANEL SIZE: default dock size not applied: the panel is not in a dock " + version);
    return;
  }
  auto * main_window = qobject_cast<QMainWindow *>(dock->parentWidget());

  // The room the dock may take: the screen for a floating dock, the RViz window for a docked one.
  QSize available;
  if (dock->isFloating()) {
    if (const QScreen * screen = dock->screen()) {
      available = screen->availableGeometry().size();
    }
  } else if (main_window != nullptr) {
    available = main_window->size();
  } else {
    appendLog("PANEL SIZE: default dock size not applied: the dock has no main window " + version);
    return;
  }

  // The hints are the panel's own; the dock is the panel plus its title bar and frame, and the
  // pages only fit when the panel has the height of its hint.
  const QSize chrome = dockChrome(*dock);
  const QSize target = default_dock_size(
    sizeHint() + chrome, available, minimumSizeHint() + chrome);
  if (dock->isFloating()) {
    dock->resize(target);
    logDefaultDockApplied(*dock, target);
    return;
  }
  main_window->resizeDocks({dock}, {target.width()}, Qt::Horizontal);
  giveDockHeight(*dock, QString::fromLatin1(kSelfPanelKey), target.height(), default_dock_hold_);
  if (!default_dock_hold_.active()) {
    logDefaultDockApplied(*dock, target);
    return;
  }
  // The dock shares its column with other docks, or docks around it keep their height: the limits
  // are taken away, and the size said, when the layout has settled.
  default_dock_held_ = dock;
  default_dock_asked_ = target;
  default_dock_release_timer_->start(kDockSettleMs);
}

void QarStreamingPanel::releaseDefaultDockHold()
{
  release_dock_hold(default_dock_hold_);
  QDockWidget * dock = default_dock_held_.data();
  default_dock_held_.clear();
  if (dock == nullptr) {
    return;
  }
  logDefaultDockApplied(*dock, default_dock_asked_);
}

DockHeightResult QarStreamingPanel::giveDockHeight(
  QDockWidget & dock, const QString & label, int height, DockHold & hold)
{
  DockHeightOptions options;
  options.keep = streamedDocksExcept(&dock);
  const DockHeightResult result = set_dock_height(dock, height, hold, options);
  if (result.window_after > result.window_before) {
    appendLog(
      QString("PANEL SIZE: RViz window grown from %1 to %2 px so that '%3' gets %4 px.")
      .arg(result.window_before).arg(result.window_after).arg(label).arg(height));
  }
  if (result.window != WindowGrowth::kNotNeeded && result.window != WindowGrowth::kGrown) {
    const char * reason = "screen bottom";
    if (result.window == WindowGrowth::kMaximized) {
      reason = "maximized";
    } else if (result.window == WindowGrowth::kFullScreen) {
      reason = "full screen";
    } else if (result.window == WindowGrowth::kStreamedElsewhere) {
      reason = "a streamed dock in another column";
    }
    appendLog(
      QString("PANEL SIZE: RViz window cannot grow (%1); '%2' stays %3 px.")
      .arg(QString::fromLatin1(reason), label).arg(result.got));
  }
  return result;
}

std::vector<QDockWidget *> QarStreamingPanel::streamedDocksExcept(const QDockWidget * dock) const
{
  std::vector<QDockWidget *> streamed;
  if (!panel_manager_) {
    return streamed;
  }
  const auto is_streamed = [this](const std::string & key) {
      return panel_manager_->has_panel(key) && !panel_manager_->is_tombstoned(key);
    };
  // This panel's own dock, when this panel is streamed.
  QDockWidget * own = enclosingDock(parentWidget());
  // A panel that streams a copy of itself has no stream that depends on its dock.
  if (own != nullptr && own != dock && is_streamed(kSelfPanelKey) && !self_ar_copy_) {
    streamed.push_back(own);
  }
  // The RViz docks, named as collectStreamableEntries() names them.
  if (QWidget * top = window()) {
    for (QDockWidget * other : top->findChildren<QDockWidget *>()) {
      if (other == dock || other == own || other->widget() == nullptr) {
        continue;
      }
      const QString title =
        other->windowTitle().isEmpty() ? other->objectName() : other->windowTitle();
      const std::string other_key = ("dock:" + title).toStdString();
      if (!title.isEmpty() && is_streamed(other_key) && ar_copy_panels_.count(other_key) == 0) {
        streamed.push_back(other);
      }
    }
  }
  return streamed;
}

QSize QarStreamingPanel::dockChrome(const QDockWidget & dock) const
{
  const QSize extra = dock.size() - size();
  return QSize(
    std::clamp(extra.width(), 0, kMaxDockChromePx),
    std::clamp(extra.height(), 0, kMaxDockChromePx));
}

void QarStreamingPanel::logDefaultDockApplied(const QDockWidget & dock, const QSize & asked)
{
  appendLog(
    QString("PANEL SIZE: default dock size applied: %1 (asked %2; the config had settings "
      "version %3)")
    .arg(sizeWord(dock.size()), sizeWord(asked), default_dock_saved_version_));
}

int QarStreamingPanel::dockRoomHeight(const QDockWidget & dock) const
{
  // The window can grow as far as the screen goes, so the screen is the limit for a docked dock
  // too; where the screen is not known, the window.
  int room = 0;
  if (const QScreen * screen = dock.screen()) {
    room = screen->availableGeometry().height();
  }
  if (room <= 0) {
    if (const auto * window = qobject_cast<const QMainWindow *>(dock.parentWidget())) {
      room = window->height();
    }
  }
  return room > 0 ? room - kDockClearance : std::numeric_limits<int>::max();
}

bool QarStreamingPanel::growDockBeforeStreaming(const QString & key, QWidget * widget)
{
  // The docks RViz hosts and this panel; the hidden Displays copy and the video panels have no
  // dock to grow.
  if (!key.startsWith(QStringLiteral("dock:")) && key != QString::fromLatin1(kSelfPanelKey)) {
    return false;
  }
  QDockWidget * dock = enclosingDock(widget);
  if (dock == nullptr || !dock->isVisible()) {
    return false;
  }

  // The fit at start may still look at the dock of this panel: one fit per dock at a time, so it
  // goes on as the fit of the stream instead of a second one starting beside it.
  if (key == QString::fromLatin1(kSelfPanelKey) && adoptStartFit(widget)) {
    return true;
  }

  // The dock is only ever made higher, as far as its screen goes. Whether a bar shows is not
  // settled by one look: the first one is taken now, the next ones on dock_start_timer_, and the
  // stream is added when two looks in a row agree after the hold on the dock was released.
  FitPolicy policy;
  policy.max_h = dockRoomHeight(*dock);
  PendingDockStart start(policy);
  start.key = key.toStdString();
  start.dock = dock;
  if (advanceDockStart(start) == DockStartStep::Finished) {
    // A dock without content has nothing to fit: the stream goes now.
    return false;
  }
  pending_dock_starts_.push_back(std::move(start));
  // The X of the dock ends the start while it waits (the hook of a stream is put in only when
  // the stream is added, and the dock can be closed before that).
  watchDockClose(key.toStdString(), widget, /*say=*/false);
  // Every start waits the full period, the earlier ones included.
  dock_start_timer_->start(kFitPeriodMs);
  return true;
}

QarStreamingPanel::DockStartStep QarStreamingPanel::advanceDockStart(PendingDockStart & start)
{
  QDockWidget * const dock = start.dock.data();
  QWidget * const content = dock != nullptr ? dock->widget() : nullptr;
  if (content == nullptr) {
    // Nothing to look at; the stream finds out whether its window is still there.
    release_dock_hold(start.hold);
    return DockStartStep::Finished;
  }
  const QString key = QString::fromStdString(start.key);
  const auto say = [this, &key, &start](const std::string & text) {
      if (!start.quiet) {
        appendLog(QString("AR PANEL: '%1' %2").arg(key, QString::fromStdString(text)));
      }
    };

  // The pages of this panel that are not on show are out of the census's sight: what they lack is
  // measured here, with the texts they hold now.
  ExtraNeed extra;
  if (start.key == kSelfPanelKey) {
    const PageShortfall shortfall = page_shortfall(*tabs_, page_contents_);
    extra.px = shortfall.px;
    extra.what = shortfall.page;
  }
  const SettledHeightFit::Step step = start.fit.advance(*content, dock->height(), extra);
  say(describe_fit_round(step));

  switch (step.action) {
    case SettledHeightFit::Action::Resize:
      start.window = giveDockHeight(*dock, key, step.target, start.hold).window;
      return DockStartStep::Waiting;
    case SettledHeightFit::Action::Wait:
      // The first look that finds nothing a taller dock would remove: the hold comes off now, and
      // the next look, a period later, is the one that confirms it, made on a layout that is free
      // to take the height back. That a hold was there is remembered: a dock that is low again at
      // the next look lost its height to the layout, and the last words of the fit say so.
      if (step.height_ok) {
        start.hold_released = start.hold_released || start.hold.active();
        release_dock_hold(start.hold);
      }
      return DockStartStep::Waiting;
    case SettledHeightFit::Action::Done:
    case SettledHeightFit::Action::GaveUp:
      break;
  }

  release_dock_hold(start.hold);
  std::string reason;
  if (step.action == SettledHeightFit::Action::GaveUp) {
    if (step.reason == kFitReasonNoGrowth) {
      reason = dock_growth_reason(start.window, start.hold_released);
    } else if (step.reason == kFitReasonHeight) {
      reason = "the screen height";
    }
  }
  start.result = describe_fit_result(step, dock->height(), reason);
  start.confirmed = step.action == SettledHeightFit::Action::Done && step.honest_no_bar;
  say(start.result);
  return DockStartStep::Finished;
}

void QarStreamingPanel::startPendingDockStreams()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: start dock streams");
  std::vector<PendingDockStart> pending;
  pending.swap(pending_dock_starts_);
  bool waiting = false;
  for (PendingDockStart & start : pending) {
    const QString key = QString::fromStdString(start.key);

    // What happened while the dock was being fitted: the session is not live, or the dock is not
    // on show (hidden by a way the dock hook does not see, or destroyed). The start ends here,
    // with the limits it put on the docks taken off.
    const char * ended = nullptr;
    if (!arSessionLive()) {
      ended = "the QarOS session is not live";
    } else if (start.dock.isNull() || !start.dock->isVisible()) {
      ended = "its dock is not visible";
    }
    if (ended != nullptr) {
      release_dock_hold(start.hold);
      unwatchDockClose(start.key);
      ar_control_dirty_ = true;
      appendLog(
        QString("AR PANEL: '%1' start cancelled (%2) while its dock was being fitted.")
        .arg(key, QString::fromLatin1(ended)));
      continue;
    }

    if (advanceDockStart(start) == DockStartStep::Waiting) {
      pending_dock_starts_.push_back(std::move(start));
      waiting = true;
      continue;
    }

    // The stream is added now, like a click that finds the dock settled. A refusal is the last
    // error, as for any other start; the hook that watched the dock meanwhile goes with it
    // (a stream that was added puts its own hook in).
    dock_start_resumed_ = true;
    streamPanelByKey(key);
    dock_start_resumed_ = false;
    if (panel_manager_ && !panel_manager_->has_panel(start.key)) {
      unwatchDockClose(start.key);
    }
  }
  if (waiting) {
    dock_start_timer_->start(kFitPeriodMs);
  }
}

bool QarStreamingPanel::dockStartWaits(const std::string & manager_key) const
{
  // The hidden Displays copy has no dock; its start waits for the fit of its height.
  if (manager_key == kHiddenDisplaysKey && hidden_displays_fit_) {
    return true;
  }
  if (arCopyFitWaits(manager_key)) {
    return true;
  }
  return std::any_of(
    pending_dock_starts_.begin(), pending_dock_starts_.end(),
    [&manager_key](const PendingDockStart & start) { return start.key == manager_key; });
}

bool QarStreamingPanel::panelSwitchWaits(const std::string & manager_key) const
{
  return visibility_requests_.count(manager_key) > 0 || dockStartWaits(manager_key);
}

bool QarStreamingPanel::cancelPendingDockStart(
  const std::string & requested_key, const QString & reason)
{
  // A copy, because the caller's reference may be to the key of the start that is taken out of
  // the list below.
  const std::string manager_key = requested_key;
  if (manager_key == kHiddenDisplaysKey) {
    return cancelHiddenDisplaysFit(reason);
  }
  if (cancelArCopyFit(manager_key, reason)) {
    return true;
  }
  const auto waiting = std::find_if(
    pending_dock_starts_.begin(), pending_dock_starts_.end(),
    [&manager_key](const PendingDockStart & start) { return start.key == manager_key; });
  if (waiting == pending_dock_starts_.end()) {
    return false;
  }
  // The limits the start put on the docks come off, and the hook that watched the dock goes.
  PendingDockStart start = std::move(*waiting);
  pending_dock_starts_.erase(waiting);
  release_dock_hold(start.hold);
  unwatchDockClose(manager_key);
  if (pending_dock_starts_.empty() && dock_start_timer_ != nullptr) {
    dock_start_timer_->stop();
  }
  ar_control_dirty_ = true;
  appendLog(
    QString("AR PANEL: '%1' start cancelled (%2) while its dock was being fitted.")
    .arg(QString::fromStdString(manager_key), reason));
  return true;
}

void QarStreamingPanel::cancelPendingDockStarts(const QString & reason)
{
  // Each cancel edits the list: take the first key until none is left.
  while (!pending_dock_starts_.empty()) {
    cancelPendingDockStart(pending_dock_starts_.front().key, reason);
  }
  cancelHiddenDisplaysFit(reason);
  std::vector<std::string> copy_keys;
  for (const auto & copy : ar_copy_fits_) {
    copy_keys.push_back(copy.first);
  }
  for (const std::string & key : copy_keys) {
    cancelArCopyFit(key, reason);
  }
}

void QarStreamingPanel::armStartFit()
{
  if (start_fit_armed_ || start_fit_timer_ == nullptr) {
    return;
  }
  start_fit_armed_ = true;
  // The same wait as for the default dock size, so that the window of RViz has settled.
  start_fit_timer_->start(kDefaultDockDelayMs);
}

void QarStreamingPanel::startFit()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: panel fit at start");
  // The default dock size comes first, and its limits on the layout come off before the fit looks
  // at the dock.
  if (default_dock_timer_->isActive() || default_dock_release_timer_->isActive()) {
    start_fit_timer_->start(kFitPeriodMs);
    return;
  }
  QDockWidget * const dock = enclosingDock(parentWidget());
  // The same facts decide at every look: a fit that has begun ends when an AR panel starts to
  // stream, for a change of a streamed size rebuilds its AR panel.
  StartFitFacts facts;
  facts.in_dock = dock != nullptr;
  facts.dock_visible = dock != nullptr && dock->isVisible();
  facts.ar_panel_streams = panel_manager_ && !panel_manager_->panel_keys().empty();
  facts.stream_fit_runs = std::any_of(
    pending_dock_starts_.begin(), pending_dock_starts_.end(),
    [](const PendingDockStart & waiting) { return waiting.key == kSelfPanelKey; });
  const std::string why = start_fit_skip_reason(facts);
  if (!why.empty()) {
    // What the dock has grown stays; the limits the fit put on the docks come off.
    if (start_fit_) {
      release_dock_hold(start_fit_->hold);
      start_fit_.reset();
    }
    appendLog(
      QString("PANEL SIZE: This QAR panel not fitted at start: %1")
      .arg(QString::fromStdString(why)));
    return;
  }

  if (!start_fit_) {
    // The dock is only ever made higher (the policy trims nothing), as far as its screen goes.
    FitPolicy policy;
    policy.max_h = dockRoomHeight(*dock);
    start_fit_ = std::make_unique<PendingDockStart>(policy);
    start_fit_->key = kSelfPanelKey;
    start_fit_->dock = dock;
    start_fit_->quiet = true;
    start_fit_->first_height = dock->height();
  }
  if (advanceDockStart(*start_fit_) == DockStartStep::Waiting) {
    start_fit_timer_->start(kFitPeriodMs);
    return;
  }
  appendLog(
    QString("PANEL SIZE: This QAR panel fitted at start: %1")
    .arg(
      QString::fromStdString(
        describe_start_fit(
          start_fit_->first_height, dock->height(), start_fit_->confirmed, start_fit_->result))));
  start_fit_.reset();
}

bool QarStreamingPanel::adoptStartFit(QWidget * widget)
{
  if (!start_fit_) {
    return false;
  }
  start_fit_timer_->stop();
  PendingDockStart start = std::move(*start_fit_);
  start_fit_.reset();
  // From here on the looks are logged like those of any other start of a stream.
  start.quiet = false;
  appendLog(
    QString("PANEL SIZE: This QAR panel fitted at start: goes on as the fit of its stream "
      "(dock %1 -> %2 px so far)")
    .arg(start.first_height).arg(start.dock.isNull() ? 0 : start.dock->height()));
  pending_dock_starts_.push_back(std::move(start));
  // The X of the dock ends the start while it waits, as for any other stream that waits.
  watchDockClose(kSelfPanelKey, widget, /*say=*/false);
  dock_start_timer_->start(kFitPeriodMs);
  return true;
}

bool QarStreamingPanel::arSessionLive() const
{
  return panel_manager_ != nullptr && (!live_stream_mode_ || live_connected_);
}

void QarStreamingPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);

  // The version key and the operator's own values; a value that only the environment supplied
  // is left out, so removing the variable brings the operator's choice back.
  const SettingsText out = settings_to_save(user_settings_, effective_settings_);
  int written = 0;
  for (const auto & [key, value] : out) {
    const QString name = QString::fromStdString(key);
    const QString text = QString::fromStdString(value);
    if (key == kSettingsVersionKey) {
      config.mapSetValue(name, kPanelSettingsVersion);
      continue;
    }
    const SettingSpec * spec = find_setting_spec(key);
    if (spec == nullptr) {
      continue;
    }
    switch (spec->kind) {
      case SettingKind::Int:
        config.mapSetValue(name, text.toInt());
        break;
      case SettingKind::Bool:
        config.mapSetValue(name, text == QStringLiteral("true"));
        break;
      case SettingKind::Double:
        config.mapSetValue(name, std::round(text.toDouble() * 100.0) / 100.0);
        break;
      case SettingKind::Choice:
      case SettingKind::Text:
        config.mapSetValue(name, text);
        break;
    }
    ++written;
  }
  appendLog(
    QString("SETTINGS: saved %1 values (version %2)").arg(written).arg(kPanelSettingsVersion));

  // The record "AR State": the AR panels that are on, the size choices, the AR tools and the
  // watched topics. The pick, the selected tab and the AR control panel instances are not part
  // of it. A record with nothing in it is left out.
  const ArRestorePlan state = currentArState();
  if (!state.empty()) {
    ArStateConfigIo io;
    io.read = []() {return ConfigNode();};
    io.write = [&config](const ConfigNode & map) {
        if (const ConfigNode * record = map.find(kArStateKey)) {
          fillConfig(config.mapMakeChild(kArStateKey), *record);
        }
      };
    store_ar_state_text(io, make_ar_state(state));
  }
  appendLog(
    QString("SETTINGS: saved the AR state: %1 panel(s), %2 tool(s), %3 watched topic(s)")
    .arg(state.panels.size()).arg(state.tools.size()).arg(state.watched.size()));
}

std::vector<ArPanelState> QarStreamingPanel::currentArPanels() const
{
  // The base is the plan or the last session while no session streams or the plan waits for the
  // first connect; otherwise the streams of the session are the whole truth.
  const std::vector<ArPanelState> base =
    panel_manager_ == nullptr || restore_pending_ ? ar_panels_kept_ : std::vector<ArPanelState>();
  std::vector<ArPanelLive> streams;
  if (panel_manager_) {
    const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
    for (const seam::PanelStreamDiagnostics & panel : snapshot.panels) {
      streams.push_back({panel.key, panel_state_is_on(arStateOf(&panel))});
    }
  }
  return merge_ar_panels(
    base, streams, panels_to_restore_, ar_copy_choice_,
    setting_bool(effective_settings_, settings_key::kHiddenDisplaysOnConnect));
}

ArRestorePlan QarStreamingPanel::currentArState() const
{
  ArRestorePlan plan;
  plan.panels = currentArPanels();

  // The tabs of the Topics panel by order, not by number: the tools, the strip, the ring slots and
  // the words of the layout (make_topics_layout() turns them into the record).
  ArTopicsLayoutInput input;
  for (const ExposedEntity & row : exposures_.entries()) {
    if (row.entity.type_name.empty()) {
      continue;
    }
    ArToolState tool;
    tool.kind = row.entity.kind;
    tool.name = row.entity.name;
    tool.type = row.entity.type_name;
    tool.writable = row.writable;
    for (const auto & panel : ar_tools_) {
      if (panel->panel_id == row.panel_id) {
        // Shown = a tab of the Topics panel or a pop-out; hidden = kept by the desktop's Hide.
        const TopicsTab * tab = topics_.state.find(panel->content_id);
        tool.shown = tab == nullptr || !tab->hidden;
        // A tool made read-only keeps the value of its switch; it is saved when it differs from
        // the setting that new pages start with, so that the switch comes back as it was.
        if (!panel->auto_send_label.empty() ||
          panel->auto_send != setting_bool(effective_settings_, settings_key::kArAutoSend))
        {
          tool.auto_send = panel->auto_send;
        }
        break;
      }
    }
    input.tools.push_back(std::move(tool));
  }
  // The tabs of the plan that the steps of the restore have not reached yet are kept.
  const bool restoring = restore_layout_pending_;
  for (std::size_t i = restore_tab_next_; restore_tools_pending_ && i < restore_tabs_.size(); ++i) {
    if (restore_tabs_[i].tf) {
      continue;
    }
    const ArToolState & tool = restore_plan_.tools[restore_tabs_[i].tool];
    if (!exposures_.contains(tool.kind, tool.name)) {
      input.tools.push_back(tool);
    }
  }
  const auto ref_of_tab = [](const TopicsTab & tab) {
      ArTabRef ref;
      ref.tf = tab.is_tf;
      if (!tab.is_tf) {
        ros_entity_kind_from_string(tab.kind, ref.kind);
        ref.name = tab.name;
      }
      return ref;
    };
  const auto ref_of_step = [this](const RestoreTab & step) {
      ArTabRef ref;
      ref.tf = step.tf;
      if (!step.tf) {
        ref.kind = restore_plan_.tools[step.tool].kind;
        ref.name = restore_plan_.tools[step.tool].name;
      }
      return ref;
    };
  bool tf_pending = false;
  if (restoring) {
    // Before the last step of the restore the tabs stand where the plan put them, not where the
    // steps left them (a tab of the ring is in the strip until it is popped out).
    for (const RestoreTab & step : restore_tabs_) {
      tf_pending = tf_pending || step.tf;
      const ArTabRef ref = ref_of_step(step);
      if (step.slot >= 0 && !input.ring[static_cast<std::size_t>(step.slot)].has_value()) {
        input.ring[static_cast<std::size_t>(step.slot)] = ref;
      } else {
        input.strip.push_back(ref);
      }
    }
    // A tab that was added since is at the end.
    for (const std::string & content_id : topics_.state.strip()) {
      const TopicsTab * tab = topics_.state.find(content_id);
      if (tab == nullptr) {
        continue;
      }
      const ArTabRef ref = ref_of_tab(*tab);
      const auto in_ring = [&ref](const std::optional<ArTabRef> & held) {
          return held.has_value() && *held == ref;
        };
      if (std::find(input.strip.begin(), input.strip.end(), ref) == input.strip.end() &&
        std::none_of(input.ring.begin(), input.ring.end(), in_ring))
      {
        input.strip.push_back(ref);
      }
    }
  } else {
    // The strip, left to right; a hidden tab stands after the tab that preceded it when it was
    // added (the state keeps no other record of where it stood).
    std::vector<std::string> order;
    for (const std::string & content_id : topics_.state.composition()) {
      const TopicsTab * tab = topics_.state.find(content_id);
      if (tab != nullptr && tab->ring_slot < 0) {
        order.push_back(content_id);
      }
    }
    std::vector<std::string> strip = topics_.state.strip();
    for (std::size_t i = 0; i < order.size(); ++i) {
      const TopicsTab * tab = topics_.state.find(order[i]);
      if (tab == nullptr || !tab->hidden) {
        continue;
      }
      std::size_t at = 0;
      for (std::size_t before = i; before > 0; --before) {
        const auto found = std::find(strip.begin(), strip.end(), order[before - 1]);
        if (found != strip.end()) {
          at = static_cast<std::size_t>(found - strip.begin()) + 1;
          break;
        }
      }
      strip.insert(strip.begin() + static_cast<std::ptrdiff_t>(at), order[i]);
    }
    for (const std::string & content_id : strip) {
      if (const TopicsTab * tab = topics_.state.find(content_id)) {
        input.strip.push_back(ref_of_tab(*tab));
      }
    }
    for (int slot = 0; slot < kArRingSlots; ++slot) {
      if (const TopicsTab * tab = topics_.state.find(topics_.state.ring_content(slot))) {
        input.ring[static_cast<std::size_t>(slot)] = ref_of_tab(*tab);
      }
    }
    if (const TopicsTab * active = topics_.state.find(topics_.state.active())) {
      input.active = ref_of_tab(*active);
    }
  }

  // The other fields of the layout. Before the last step of the restore, what the plan said.
  ArLayoutState & layout = input.layout;
  ArTabRef saved_active;
  if (restoring && ar_tab_from_word(restore_result_.layout.active_tab, saved_active)) {
    input.active = saved_active;
  }
  layout.topics_shown = restoring ? restore_result_.layout.topics_shown || topics_.shown
    : topics_.shown;
  layout.main_tab = to_string(seed_tab_);
  layout.topics_filter = to_string(seed_filter_);
  layout.help_view = to_string(seed_help_view_);
  const bool tf_live = topics_.state.find(ar_topics::kTfContentId) != nullptr;
  layout.tf_on = tf_live || tf_pending;
  if (tf_live || !tf_pending) {
    layout.tf_mode = to_string(topics_.tf_view.mode());
    layout.tf_list = to_string(topics_.tf_view.list());
    layout.tf_rotation = to_string(topics_.tf_view.rotation());
    layout.tf_a = topics_.tf_view.frame_a();
    layout.tf_b = topics_.tf_view.frame_b();
  } else {
    layout.tf_mode = restore_result_.layout.tf_mode;
    layout.tf_list = restore_result_.layout.tf_list;
    layout.tf_rotation = restore_result_.layout.tf_rotation;
    layout.tf_a = restore_result_.layout.tf_a;
    layout.tf_b = restore_result_.layout.tf_b;
  }
  layout.topics_place = saved_places_[0];
  for (std::size_t i = 0; i < layout.ring_place.size(); ++i) {
    layout.ring_place[i] = saved_places_[1 + i];
  }
  // A configuration with no tab and nothing but the defaults keeps no layout.
  const bool has_places = std::any_of(
    saved_places_.begin(), saved_places_.end(),
    [](const std::optional<ArPlace> & place) {return place.has_value();});
  if (!input.tools.empty() || layout.tf_on || has_places || seed_tab_ != ControlTab::Panels ||
    seed_filter_ != TopicsFilter::All || seed_help_view_ != ToolView::Animation)
  {
    make_topics_layout(input, plan);
  }

  for (const AddTopicSelection & topic : watched_topics_) {
    if (!topic.message_type.isEmpty()) {
      plan.watched.push_back({topic.name.toStdString(), topic.message_type.toStdString()});
    }
  }
  if (restore_tools_pending_ && !restore_watched_done_) {
    for (const WatchedTopicState & topic : restore_plan_.watched) {
      plan.watched.push_back(topic);
    }
  }
  return plan;
}

// ---------------------------------------------------------------------------
// RViz lifecycle
// ---------------------------------------------------------------------------
void QarStreamingPanel::onInitialize()
{
  // The thread of the panel's widgets: a QarOS call that takes long on it is named in the log
  // (the guard of qar_qar_adapter), and none of the adapters' blocking calls is made on it.
  qar_qar_adapter::mark_gui_thread();
  appendLog("QarStreamingPanel::onInitialize() — obtaining DisplayContext.");

  // Before anything timer-driven starts: a full-screen window covering RViz (the
  // QarOS Visualizer) makes Windows stop honouring RViz's timer-resolution
  // request and may power-throttle it, which snaps every timer cadence — the AR
  // video panels' included — back to the 15.6 ms scheduler tick. Opt out, once.
  appendLog(QString::fromStdString(scheduling_guard_.apply().summary()));

  // buildUi()'s refreshStreamablePanels() runs while pluginlib still owns an
  // unparented panel, so window() is `this` and finds no other docks — "This QAR
  // panel" only, until a manual Refresh. VisualizationFrame::addPane() has docked
  // us by now (it always runs before Panel::initialize()/onInitialize, for both
  // config-driven load and the runtime "Add New Panel" menu), so window() is the
  // real top level and any dock listed earlier in the config (Displays, Views, ...
  // precede us in every .rviz this repo ships) is found right away.
  refreshStreamablePanels();
  // Safety net for a dock listed AFTER us in Panels: (none of this repo's
  // .rviz files do that, but it is not guaranteed) — one more refresh
  // deferred to the next event-loop turn, by which point
  // VisualizationFrame::load() has finished the whole Panels: list plus the
  // window-geometry restore that follows it.
  QTimer::singleShot(0, this, &QarStreamingPanel::refreshStreamablePanels);

  adapter_ = std::make_unique<RVizDisplayContextAdapter>(getDisplayContext());
  executor_ = std::make_shared<RVizRenderThreadExecutor>();
  render_lock_ = std::make_shared<RVizRenderLock>(adapter_.get());
  frame_source_ = std::make_shared<qar_ogre_streaming::MockQarFrameInfoSource>();
  mock_factory_ = std::make_shared<AnimatedMockSenderFactory>();
  sender_factory_ = mock_factory_;
  rebuildFrameSource();  // pushes the base config into mock_factory_

  // Live streaming: when QAR_PANEL_LIVE_STREAM is set, the real-QAR-C-API sender
  // factory replaces the simulated one at connect. The peers, and their head
  // poses, then come FROM the QarOS runtime; the panel renders the live RViz
  // scene per peer and submits through the QAR C API. The offline preview path
  // is untouched.
  live_stream_mode_ = !qEnvironmentVariable("QAR_PANEL_LIVE_STREAM").isEmpty();
  if (!live_stream_mode_ && !qEnvironmentVariable("QAR_PANEL_AUTO_CONNECT").trimmed().isEmpty()) {
    appendLog(
      "QAR_PANEL_AUTO_CONNECT has no effect without QAR_PANEL_LIVE_STREAM (offline preview).");
  }
  if (live_stream_mode_) {
    // This makes the panel LIVE-CAPABLE but does NOT connect. The join to the QAROS Hub starts
    // from the "Connect to QarOS" button (onStartQar): the session owner loads the QAROS runtime
    // and joins the Hub on a thread of its own, and the render tick collects the result, so the
    // GUI thread never waits for it. Connecting during onInitialize would run the join before
    // the Qt event loop is live.
    appendLog(
      "LIVE mode: panel is live-capable. Click 'Connect to QarOS' to "
      "join the QAROS Hub - deferred, NOT connected at load.");
    refreshConnectionView();
    // Relabel the runtime controls so the live connection is discoverable (buildUi
    // runs before onInitialize, so live_stream_mode_ isn't known there).
    if (start_qar_button_ != nullptr) { start_qar_button_->setText("Connect to QarOS"); }
    scheduleAutoConnect();
    if (stop_qar_button_ != nullptr) { stop_qar_button_->setText("Disconnect (pause)"); }
    // A QarOS session has no simulated peers by default: "Invite peer" invites a physical
    // client head, a real device, into the running session. Its group (the device selector, the
    // host name and the button) is shown in every mode; the button follows the session.
  }
  // The simulated peers are how the offline preview works, and an advanced section of a live
  // session; the Advanced group follows its check box.
  refreshAdvancedVisibility();

  if (adapter_->isValid()) {
    try {
      qar_ogre_streaming::OgreQarStreamingConfig cfg;
      cfg.scene_manager = adapter_->getSceneManager();
      cfg.render_thread_executor = executor_;
      cfg.qar_sender_factory = sender_factory_;
      cfg.diagnostics = this;
      // RViz's only light is a DIRECTIONAL "MainDirectional" that
      // VisualizationManager re-aims at the LOCAL view camera every frame — a
      // headlight. Shared with remote peers that is wrong: their shading pivots
      // around whenever the RViz operator orbits. Add a world-fixed omni light (and
      // optionally one per peer head) while streaming. Applied on set_streaming_active
      // and fully restored on stop; OFF by default outside live mode so the offline
      // preview and the scripted captures keep RViz's own lighting.
      const qar_ogre_streaming::SceneLightingConfig light_cfg = buildSceneLightingConfig();
      scene_lighting_ = std::make_shared<qar_ogre_streaming::QarSceneLighting>(
        adapter_->getSceneManager(), light_cfg);
      cfg.scene_lighting = scene_lighting_;
      appendLog(
        QString("Scene lighting: mode=%1, RViz headlight=%2")
        .arg(qar_ogre_streaming::to_string(light_cfg.mode))
        .arg(light_cfg.suppress_light_name.empty() ? "kept" : "suppressed while streaming"));
      // Which graphics card RViz renders the streamed scene on, once, with the other startup lines.
      appendLog(QString::fromStdString(currentRenderDeviceLine()));
      // Render budget: target 60 FPS/peer, hard floor 30, ~16 ms/tick batch time
      // budget, designed for up to 8 peers. A single batch render lock (via
      // render_lock_) wraps all peers so they share one coherent scene snapshot.
      cfg.render_lock = render_lock_;
      cfg.render_budget.max_batch_milliseconds = 16.0;
      cfg.render_budget.floor_fps = 30;
      // Install the real GL fence seam. After each stream's targets render (in
      // the batch, inside lockRender), a glFenceSync is inserted and carried on the
      // submitted QarVideoFrameOpenGl so the Qar consumer can wait before sampling.
      cfg.fence_hook = std::make_shared<qar_ogre_streaming::GlFenceHook>();
      manager_ = std::make_unique<qar_ogre_streaming::OgreQarStreamingManager>(cfg);
      appendLog("Reusable qar_ogre_streaming manager constructed and wired to the RViz scene.");
      // Seed the prime switch from the current checkbox (itself seeded from
      // QAR_ADAPTER_PRIME in buildUi()) so a stream created before it is ever
      // touched still gets the requested value. The tick period is seeded the same
      // way below, via applyTickPeriodMs(), once render_timer_ exists.
      manager_->set_prime_enabled(prime_checkbox_->isChecked());
      clearLastError();
      // Do NOT auto-start streaming in live mode. Streaming begins when the
      // operator connects (onStartQar builds qar_factory_ and calls set_streaming_active).
    } catch (const std::exception & e) {
      setLastError(QString("Library manager construction failed: %1").arg(e.what()));
    }
  } else {
    setLastError("DisplayContext or Ogre::SceneManager unavailable at onInitialize().");
  }

  // Floor-plane feature: an opaque companion box under every
  // rviz_default_plugins Grid display, so the AR depth map sees a solid floor
  // instead of the gaps between grid lines. On by default; read the same way
  // the panel reads its other QAR_PANEL_* env vars (see geo_enabled_ below).
  // Independent of whether the qar_ogre_streaming manager above constructed
  // successfully — this only needs the scene, not a working streaming
  // manager — but still gated on adapter_->isValid() for the same reason.
  const bool floor_plane_enabled =
    qEnvironmentVariable("QAR_PANEL_FLOOR_PLANE").trimmed().toLower() != "off";
  if (!floor_plane_enabled) {
    appendLog("Floor plane: disabled via QAR_PANEL_FLOOR_PLANE=off.");
  } else if (adapter_->isValid()) {
    floor_plane_ = std::make_unique<GridFloorPlaneManager>(
      adapter_->getSceneManager(), getDisplayContext(),
      [this](const std::string & line) {appendLog(QString::fromStdString(line));});
  }

  refreshContextStatus();
  updateRuntimeStateLabel();

  // Periodic render tick on the Qt/render thread. It renders active streaming
  // streams each tick and is a no-op when nothing is streaming, so it does not
  // interfere with the auto-dump / auto-capture flows.
  // NOT a fixed FPS target: the scheduler paces per-peer via the render budget
  // regardless of how often this timer fires. Qt picks CoarseTimer by default, which
  // may drift 5% and — on Windows — is served off the ~15.6 ms system tick, so even
  // the slowest stock period (16 ms) would alias to ~31ms/~32 FPS without PreciseTimer
  // (the multimedia timer); apply_tick_plan() always sets PreciseTimer.
  render_timer_ = new QTimer(this);
  connect(render_timer_, &QTimer::timeout, this, &QarStreamingPanel::onRenderTick);
  // The watchdog starts before the tick does, so that the period below reaches it.
  startStallWatchdog();
  // The period of the tick is QAR_PANEL_TICK_MS and nothing else: 0.1 ms when the variable is
  // unset or is not a period (a negative, a huge or a non-numeric text), since the tightest
  // stock setting is the one a frame-timing A/B starts from. The panel has no control for it.
  // QTimer's own interval cannot represent sub-1ms periods; 0.1 ms is realized as a
  // zero-interval timer (fires whenever the event loop is otherwise idle) plus a
  // steady-clock throttle in onRenderTick() that runs the tick body at most once per
  // its nominal period (100us here). That is the streaming tier; until a stream exists the tick
  // runs on an ordinary timer of kIdleTickMs - see applyTickTier().
  // A scripted run drives the panel through the tick (the auto dump and capture) or by itself
  // (stereo, multi-peer): none of them waits for the idle tier to end.
  scripted_driver_ = !qEnvironmentVariable("QAR_PANEL_AUTODUMP").isEmpty() ||
    !qEnvironmentVariable("QAR_PANEL_AUTOCAPTURE").isEmpty() ||
    !qEnvironmentVariable("QAR_PANEL_AUTOSTEREO").isEmpty() ||
    !qEnvironmentVariable("QAR_PANEL_AUTOMULTI").isEmpty();
  {
    const QString qtick_ms = qEnvironmentVariable("QAR_PANEL_TICK_MS");
    const QByteArray qtick_ms_utf8 = qtick_ms.toUtf8();
    // A fallback of -1 tells "the variable gave a period" from "the variable gave nothing usable".
    const double env_tick_ms = qar_qar_adapter::parse_tick_ms_env(
      qtick_ms.isEmpty() ? nullptr : qtick_ms_utf8.constData(), -1.0);
    const bool tick_from_environment = env_tick_ms >= 0.0;
    applyTickPeriodMs(tick_from_environment ? env_tick_ms : 0.1, tick_from_environment);
  }

  // Geolocation source. Subscribing costs nothing when the topic is absent, so
  // this is armed unconditionally and simply never fires without a GPS.
  geo_enabled_ =
    qEnvironmentVariable("QAR_PANEL_GEO").trimmed().toLower() != "off";
  gps_topic_ = qEnvironmentVariable("QAR_PANEL_GPS_TOPIC").trimmed().toStdString();
  if (gps_topic_.empty()) { gps_topic_ = "/gps/fix"; }
  setupGeoSubscription();

  // Heartbeat cadence for the live debug loops; QAR_PANEL_HEARTBEAT_S=0 turns it
  // off. Left ON by default: it is one line every 2 s and it is the only record
  // that survives a run, since the panel's log widget does not.
  {
    const QString hb = qEnvironmentVariable("QAR_PANEL_HEARTBEAT_S");
    if (!hb.isEmpty()) {
      bool hb_ok = false;
      const double hb_v = hb.toDouble(&hb_ok);
      if (hb_ok && hb_v >= 0.0) {
        heartbeat_period_s_ = hb_v;
      }
    }
  }

  // Non-interactive verification hook: dump + quit.
  const QString dump_path = qEnvironmentVariable("QAR_PANEL_AUTODUMP");
  if (!dump_path.isEmpty()) {
    bool ok = false;
    int delay_ms = qEnvironmentVariable("QAR_PANEL_AUTODUMP_DELAY_MS").toInt(&ok);
    if (!ok || delay_ms <= 0) {
      delay_ms = 4000;
    }
    appendLog(
      QString("AUTODUMP mode active: dump to '%1' in %2 ms, then quit RViz.")
      .arg(dump_path).arg(delay_ms));
    QTimer::singleShot(delay_ms, this, &QarStreamingPanel::runAutoDump);
  }

  // Non-interactive offscreen-capture hook: render the live scene
  // into the offscreen color+depth targets, write PNGs, then quit RViz.
  const QString capture_prefix = qEnvironmentVariable("QAR_PANEL_AUTOCAPTURE");
  if (!capture_prefix.isEmpty()) {
    bool ok = false;
    int delay_ms = qEnvironmentVariable("QAR_PANEL_AUTOCAPTURE_DELAY_MS").toInt(&ok);
    if (!ok || delay_ms <= 0) {
      delay_ms = 6000;  // give RViz time to render the scene (TF/markers to arrive)
    }
    appendLog(
      QString("AUTOCAPTURE mode active: capture to '%1*' in %2 ms, then quit RViz.")
      .arg(capture_prefix).arg(delay_ms));
    QTimer::singleShot(delay_ms, this, &QarStreamingPanel::runAutoCapture);
  }

  // Non-interactive single-peer stereo capture hook: create a simulated peer +
  // stereo stream, render an animated sequence, capture left/right color+depth
  // PNG pairs at two poses, write metadata + parallax stats, then quit RViz.
  const QString stereo_prefix = qEnvironmentVariable("QAR_PANEL_AUTOSTEREO");
  if (!stereo_prefix.isEmpty()) {
    bool ok = false;
    int delay_ms = qEnvironmentVariable("QAR_PANEL_AUTOSTEREO_DELAY_MS").toInt(&ok);
    if (!ok || delay_ms <= 0) {
      delay_ms = 6000;  // give RViz time to render the scene (markers to arrive)
    }
    appendLog(
      QString("AUTOSTEREO mode active: stereo capture to '%1*' in %2 ms, then quit RViz.")
      .arg(stereo_prefix).arg(delay_ms));
    QTimer::singleShot(delay_ms, this, &QarStreamingPanel::runAutoStereo);
  }

  // Non-interactive MULTI-PEER scripted proof: add K simulated peers with
  // independent views, batch-render them for a few seconds via manager.render_tick(),
  // dump per-peer achieved FPS + per-batch timing + served/skipped, then quit.
  const QString multi_prefix = qEnvironmentVariable("QAR_PANEL_AUTOMULTI");
  if (!multi_prefix.isEmpty()) {
    bool ok = false;
    int delay_ms = qEnvironmentVariable("QAR_PANEL_AUTOMULTI_DELAY_MS").toInt(&ok);
    if (!ok || delay_ms <= 0) {
      delay_ms = 6000;  // let RViz render the scene (markers/TF to arrive)
    }
    appendLog(
      QString("AUTOMULTI mode active: multi-peer batch proof to '%1*' in %2 ms, then quit RViz.")
      .arg(multi_prefix).arg(delay_ms));
    QTimer::singleShot(delay_ms, this, &QarStreamingPanel::runAutoMultiPeer);
  }

  // From here on the first show of the panel reports its size ("PANEL SIZE:"). A panel that is
  // already on screen has had its first show; report now.
  panel_initialized_ = true;
  if (isVisible()) {
    scheduleSizeReport();
  }
}

// ---------------------------------------------------------------------------
// OgreQarDiagnosticsSink
// ---------------------------------------------------------------------------
void QarStreamingPanel::on_message(
  qar_ogre_streaming::DiagnosticSeverity severity,
  const std::string & category,
  const std::string & message,
  const std::string & peer_id_hex)
{
  QString line = QString("[lib:%1:%2] %3")
    .arg(qar_ogre_streaming::to_string(severity))
    .arg(QString::fromStdString(category))
    .arg(QString::fromStdString(message));
  if (!peer_id_hex.empty()) {
    line += QString(" (peer %1)").arg(QString::fromStdString(peer_id_hex));
  }

  // The library may emit from the render thread; marshal to the GUI thread.
  if (QThread::currentThread() == this->thread()) {
    appendLog(line);
  } else {
    const QString captured = line;
    QMetaObject::invokeMethod(
      this, [this, captured]() { appendLog(captured); }, Qt::QueuedConnection);
  }
}

// ---------------------------------------------------------------------------
// PanelDiagnosticsSink
// ---------------------------------------------------------------------------
void QarStreamingPanel::on_message(
  seam::DiagnosticSeverity severity,
  const std::string & category,
  const std::string & message,
  const std::string & panel_key)
{
  QString line = QString("[qt_lib:%1:%2] %3")
    .arg(QString::fromLatin1(seam::to_string(severity)))
    .arg(QString::fromStdString(category))
    .arg(QString::fromStdString(message));
  if (!panel_key.empty()) {
    line += QString(" (panel '%1')").arg(QString::fromStdString(panel_key));
  }

  // The manager only ever calls this on the Qt GUI thread, but the sink contract
  // makes no promise a host may lean on, so marshal like the other two sinks.
  if (QThread::currentThread() == this->thread()) {
    appendLog(line);
  } else {
    const QString captured = line;
    QMetaObject::invokeMethod(
      this, [this, captured]() { appendLog(captured); }, Qt::QueuedConnection);
  }
}

// ---------------------------------------------------------------------------
// Slots
// ---------------------------------------------------------------------------
void QarStreamingPanel::scheduleAutoConnect()
{
  // QAR_PANEL_AUTO_CONNECT=1 (QAROS sets it when it launches RViz) presses "Connect to QarOS"
  // once, after the panel and its saved configuration are loaded. It is tried once: a failed join
  // shows its failure and waits for the operator, like any other failed connect.
  std::string warning;
  const bool wanted = auto_connect_requested(
    [](const char * name) -> std::optional<std::string> {
      const QByteArray value = qgetenv(name);
      if (value.isNull()) {return std::nullopt;}
      return std::string(value.constData());
    }, warning);
  if (!warning.empty()) {
    appendLog(QString("LIVE: WARNING: %1.").arg(QString::fromStdString(warning)));
  }
  if (!wanted) {return;}
  appendLog(
    "LIVE: QAR_PANEL_AUTO_CONNECT is on: connecting to QarOS by itself once the panel has "
    "loaded.");
  QTimer::singleShot(
    500, this, [this]() {
      if (connection_phase_ == ConnectionPhase::Idle) {onStartQar();}
    });
}

void QarStreamingPanel::onStartQar()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: connect to QarOS");
  // LIVE: "Connect to QarOS" connects to the real QarOS runtime and begins streaming.
  // The session is built HERE (on an operator click, event loop running), never at load.
  if (live_stream_mode_) {
    if (!manager_) {
      setLastError("Cannot connect: manager not initialized (no DisplayContext).");
      return;
    }
    if (streamingPaused()) {
      // "Disconnect (pause)" kept the session, the render factory and every panel built on
      // them: streaming starts again at once, with no new join.
      appendLog("QarOS: streaming resumed.");
      paused_by_person_ = false;
      finishLiveConnect();
      return;
    }
    if (connection_phase_ == ConnectionPhase::Lost && session_owner_) {
      // The owner joins the Hub again by itself; this click asks for the next attempt at once.
      appendLog("QarOS: joining the Hub again at once.");
      session_owner_->rejoin_now();
      return;
    }
    if (connection_phase_ == ConnectionPhase::Running ||
      connection_phase_ == ConnectionPhase::Reconnecting)
    {
      appendLog("QarOS: already connected.");
      return;
    }
    if (connection_phase_ != ConnectionPhase::Idle &&
      connection_phase_ != ConnectionPhase::Failed)
    {
      appendLog("QarOS: connect already in progress - RViz stays live; please wait.");
      return;
    }
    if (!session_owner_ && qar_rviz_streaming::process_owner_reaper_pending() > 0) {
      // The owner of a panel that RViz deleted is still ending on the thread of the reaper (at
      // most 3.5 s). A new owner would load the QAROS runtime beside it, so the connect waits;
      // the render tick starts it (tickConnectWait()) and the state line counts the seconds.
      if (!connect_waits_for_owner_) {
        connect_waits_for_owner_ = true;
        connect_wait_shown_s_ = -1;
        appendLog(
          "QarOS: the QarOS session of the closed panel is still ending; connecting when it "
          "has ended (RViz stays responsive).");
      }
      refreshConnectionView();
      return;
    }
    connect_waits_for_owner_ = false;
    // The owner loads the QAROS runtime and joins the Hub on its own thread: this click returns
    // at once, and the render tick collects the state changes.
    ensureSessionOwner();
    clearLastError();
    owner_failure_message_.clear();
    appendLog(
      "Connecting to QarOS (the QAROS runtime is loaded and the Hub joined on a thread of its "
      "own; RViz stays responsive)...");
    connection_phase_ = ConnectionPhase::Loading;
    session_owner_->connect();
    updateRuntimeStateLabel();
    return;
  }

  // Offline preview path.
  qar_running_ = true;
  if (manager_) {
    manager_->set_streaming_active(true);
  }
  updateRuntimeStateLabel();
  appendLog("Qar runtime STARTED (offline preview, simulated peers).");
  // The control page is served here too, with no QarOS panel: Copy page URL opens it in a
  // desktop browser, where the pick commands work and the panel commands answer that QarOS is
  // not connected. Serving the page makes no QarOS call.
  startArControlPage(false);
}

void QarStreamingPanel::setupGeoSubscription()
{
  if (!geo_enabled_ || gps_sub_) {
    return;
  }
  if (getDisplayContext() == nullptr) {
    return;
  }
  auto ros_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros_abstraction) {
    appendLog("GEO: no ROS node available; geolocation disabled for this session.");
    geo_enabled_ = false;
    return;
  }
  ros_node_ = ros_abstraction->get_raw_node();
  if (!ros_node_) {
    geo_enabled_ = false;
    return;
  }

  // Sensor data is conventionally BEST_EFFORT, and a RELIABLE subscriber would
  // silently receive nothing from such a publisher — the same QoS mismatch that
  // makes rosbag point clouds invisible. SensorDataQoS is the matching profile.
  // The subscription joins the panel's own callback group (see ros_callback_group_).
  rclcpp::SubscriptionOptions options;
  try {
    options.callback_group = rosCallbackGroup();
  } catch (const std::exception & e) {
    appendLog(QString("GEO: no callback group on RViz's node (%1); geolocation disabled for "
      "this session.").arg(e.what()));
    geo_enabled_ = false;
    return;
  }
  gps_sub_ = ros_node_->create_subscription<sensor_msgs::msg::NavSatFix>(
    gps_topic_, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
      // Runs on RViz's executor: STORE only, never call QAR from here.
      if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
        return;
      }
      std::lock_guard<std::mutex> lk(gps_mutex_);
      gps_lat_ = msg->latitude;
      gps_lon_ = msg->longitude;
      gps_alt_ = msg->altitude;
      gps_have_fix_ = true;
      gps_fix_pending_ = true;
    },
    options);
  appendLog(QString("GEO: listening for NavSatFix on '%1' "
      "(QAR_PANEL_GPS_TOPIC; QAR_PANEL_GEO=off disables).")
    .arg(QString::fromStdString(gps_topic_)));
}

rclcpp::CallbackGroup::SharedPtr QarStreamingPanel::rosCallbackGroup()
{
  if (!ros_callback_group_ && ros_node_) {
    // Added to RViz's executor with the node, so it is spun where the node is (on this thread).
    ros_callback_group_ = ros_node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, true);
  }
  return ros_callback_group_;
}

void QarStreamingPanel::releaseRosEntities()
{
  // The entities first, then their group: each goes while this library is loaded, and with the
  // group go the weak references to them that it holds (see ros_callback_group_). RViz's executor
  // finds the group expired at its next spin and forgets it. Nothing here waits.
  const bool had_group = ros_callback_group_ != nullptr;
  const std::weak_ptr<rclcpp::CallbackGroup> group = ros_callback_group_;
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    if (tool) {
      tool->subscription.reset();
      tool->jog_deadline.reset();  // its action holds the publisher; the worker leaves first
      tool->publisher.reset();
      tool->goal.reset();
    }
  }
  spatial_publisher_.reset();
  // The TF bridge spins a thread of its own; its destructor joins it, so it goes while the node
  // and this library are still there.
  topics_.tf_bridge.reset();
  action_bridge_.reset();
  service_bridge_.reset();
  topic_bridge_.reset();
  graph_discovery_.reset();
  gps_sub_.reset();
  ros_callback_group_.reset();
  // The bridges' entities hold the bridges' copies of the node handles, and so the group: the
  // log says whether it is gone now or goes with a holder outside this list.
  if (had_group) {
    appendLog(
      group.expired() ?
      QString("ROS UI: the panel's ROS entities and their callback group on RViz's node are "
      "released.") :
      QString("ROS UI: the panel let its ROS entities go; the callback group on RViz's node is "
      "still held and goes with its last holder."));
  }
}

void QarStreamingPanel::applyPendingGeoFix()
{
  if (!geo_enabled_ || !qar_factory_ || !live_connected_) {
    return;
  }
  if (geo_in_flight_) {
    // The change was queued for the session's thread; its outcome comes back on a later tick, and
    // the newest fix waits until then.
    std::string outcome;
    if (!qar_factory_->take_geo_anchor_result(outcome)) {
      return;
    }
    geo_in_flight_ = false;
    if (!outcome.empty()) {
      // Non-fatal: streaming continues un-georeferenced. Log once so a missing
      // anchor is visible without spamming a line per fix.
      if (!geo_applied_) {
        appendLog(QString("GEO: anchor NOT set — %1").arg(QString::fromStdString(outcome)));
        geo_enabled_ = false;
      }
      return;
    }
    geo_last_lat_ = geo_queued_lat_;
    geo_last_lon_ = geo_queued_lon_;
    geo_last_alt_ = geo_queued_alt_;
    const bool first = !geo_applied_;
    geo_applied_ = true;
    if (first) {
      appendLog(QString("GEO: app volume anchored at lat=%1 lon=%2 alt=%3 m "
          "(ECEF WGS84, ENU axes).")
        .arg(geo_last_lat_, 0, 'f', 7).arg(geo_last_lon_, 0, 'f', 7).arg(geo_last_alt_, 0, 'f', 2));
    }
  }
  double lat = 0.0, lon = 0.0, alt = 0.0;
  {
    std::lock_guard<std::mutex> lk(gps_mutex_);
    if (!gps_fix_pending_ || !gps_have_fix_) {
      return;
    }
    gps_fix_pending_ = false;
    lat = gps_lat_;
    lon = gps_lon_;
    alt = gps_alt_;
  }

  // Re-anchoring on every 10 Hz fix would issue an SDK call per message for what
  // is usually receiver jitter, so only move the anchor when it actually moved.
  // Degrees -> metres is ~111320 m/deg of latitude; longitude shrinks with
  // cos(lat), and using latitude's scale for both is a deliberate over-estimate
  // that errs towards re-anchoring rather than missing real movement.
  if (geo_applied_ &&
    !qar_qar_adapter::geo_fix_moved(
      geo_last_lat_, geo_last_lon_, geo_last_alt_, lat, lon, alt,
      kGeoReanchorMetres))
  {
    return;
  }

  // Queued for the session's thread: an empty answer means accepted, and the outcome is taken
  // above on a later tick.
  const std::string err = qar_factory_->set_geo_anchor_wgs84(lat, lon, alt);
  if (!err.empty()) {
    // Non-fatal: streaming continues un-georeferenced. Log once so a missing
    // anchor is visible without spamming a line per fix.
    if (!geo_applied_) {
      appendLog(QString("GEO: anchor NOT set — %1").arg(QString::fromStdString(err)));
      geo_enabled_ = false;
    }
    return;
  }
  geo_in_flight_ = true;
  geo_queued_lat_ = lat;
  geo_queued_lon_ = lon;
  geo_queued_alt_ = alt;
}

qar_qar_adapter::SessionOwnerConfig QarStreamingPanel::makeSessionOwnerConfig()
{
  qar_qar_adapter::SessionOwnerConfig cfg;
  // The owner joins the Hub of this PC as a local app (QarOnboardLocalAppExt); the Hub of another
  // PC is reached through the Hub of this PC as a member of it.
  cfg.program_tag = kProgramTag;
  cfg.display_name = "RViz2 (QAROS ROS plugin) on " + QSysInfo::machineHostName().toStdString();
  cfg.app_version = QAR_RVIZ_PLUGIN_VERSION;

  // How long the Hub waits for the person to click Allow: 0 is the Hub's own default (120 s),
  // and the Hub takes at most 600 s.
  approval_timeout_s_ = 120;
  const QString timeout_text = qEnvironmentVariable("QAR_PANEL_APPROVAL_TIMEOUT_S").trimmed();
  if (!timeout_text.isEmpty()) {
    bool timeout_ok = false;
    const int seconds = timeout_text.toInt(&timeout_ok);
    if (!timeout_ok || seconds < 0) {
      appendLog(
        QString("LIVE: WARNING: QAR_PANEL_APPROVAL_TIMEOUT_S='%1' is not a number of seconds "
          "(0 to 600) - the Hub's default of 120 s applies").arg(timeout_text));
    } else {
      const int clamped = std::min(seconds, 600);
      cfg.approval_timeout_ms = static_cast<std::uint32_t>(clamped) * 1000U;
      approval_timeout_s_ = clamped > 0 ? clamped : 120;
    }
  }
  bool max_ok = false;
  const int max_targets = qEnvironmentVariable("QAR_PANEL_MAX_PEERS").trimmed().toInt(&max_ok);
  if (max_ok && max_targets > 0) { cfg.max_targets = static_cast<std::uint32_t>(max_targets); }

  // QAROS library log folder (TRACE severity is the default): full library logs should
  // accompany bug reports to the QarOS vendor. Empty => %TEMP%/quaternar.
  const QString qlog = qEnvironmentVariable("QAR_PANEL_LOG_DIR");
  if (!qlog.isEmpty()) { cfg.log_folder_path = qlog.toStdString(); }
  // Library log severity and console duplication. TRACE (+ console) is the default
  // so that full logs accompany bug reports to the QarOS vendor -
  // but TRACE costs real I/O (tens of MB per minute once frames flow: 480k lines /
  // 81 MB in six minutes), so QAR_PANEL_LOG_SEVERITY / _CONSOLE lower it
  // when the question is throughput or stability rather than protocol.
  //
  // Resolved by a pure function because the vendor library gives the QAR_LOG_SEVERITY
  // ENVIRONMENT VARIABLE precedence over QarLibraryInit.log_severity: a run passing
  // severity=warn still logs at TRACE when a stale QAR_LOG_SEVERITY=trace sits in
  // the shell. The owner exports the decision to the environment as well
  // (QarSessionOwner); see qar_qar_adapter::resolve_library_logging for the
  // precedence and qar_ogre_adapter docs/QAROS_INTEGRATION_NOTES.md, "Logging
  // control", for the measurements.
  {
    const QByteArray panel_severity = qgetenv("QAR_PANEL_LOG_SEVERITY");
    const QByteArray env_severity = qgetenv("QAR_LOG_SEVERITY");
    const QByteArray panel_console = qgetenv("QAR_PANEL_LOG_CONSOLE");
    const qar_qar_adapter::LibraryLogging logging = qar_qar_adapter::resolve_library_logging(
      panel_severity.isEmpty() ? nullptr : panel_severity.constData(),
      env_severity.isEmpty() ? nullptr : env_severity.constData(),
      panel_console.isEmpty() ? nullptr : panel_console.constData(),
      qar_qar_adapter::LogSeverity::kTrace);
    cfg.log_severity = static_cast<QarLogSeverity>(static_cast<int>(logging.severity));
    cfg.enable_console_logging = logging.console;
    appendLog(
      QString("LIVE: QarOS library logging: severity=%1 (from %2), console duplicate to "
        "stdout=%3%4")
      .arg(QString::fromLatin1(qar_qar_adapter::log_severity_name(logging.severity)))
      .arg(QString::fromLatin1(logging.severity_source))
      .arg(QString::fromLatin1(logging.console ? "on" : "off"))
      .arg(logging.environment_overridden ?
        QString(" - QAR_LOG_SEVERITY in the environment disagrees and is overwritten "
          "(the vendor library would otherwise obey it over the init struct)") :
        QString()));
    if (!logging.warning.empty()) {
      appendLog(QString("LIVE: WARNING: %1").arg(QString::fromStdString(logging.warning)));
    }
  }
  // The owner's log lines (every one starts with "QAROS: ") reach stderr unchanged, which is the
  // file the launcher keeps, and are queued for the diagnostics view: the sink runs on the owner
  // thread and must not touch a widget.
  const std::shared_ptr<OwnerLogQueue> queue = owner_log_;
  cfg.log_sink = [queue](const std::string & line) {
      std::fprintf(stderr, "%s\n", line.c_str());
      std::fflush(stderr);
      constexpr std::size_t kMaxQueuedLines = 2000;
      std::lock_guard<std::mutex> lock(queue->mutex);
      if (queue->lines.size() < kMaxQueuedLines) {
        queue->lines.push_back(line);
      }
    };
  return cfg;
}

qar_qar_adapter::QarCApiSenderFactory::Config QarStreamingPanel::makeFactoryConfig()
{
  qar_qar_adapter::QarCApiSenderFactory::Config cfg;
  // near/far are BOTH the clip planes we render with and the range we advertise to
  // QAR every show_frame (QarRenderFrameShow.rendered_near_far, which cannot
  // compensate for a wrong depth encoding). The far plane matters: the Visualizer
  // expects the window-space z-buffer value (QAR_DEPTH_ENCODING=ndc), which is
  // reciprocal in distance, so an over-wide far plane squashes a room-sized scene
  // into the first per-cent of the range and every object comes out the same
  // colour (content spanning 0.14-4.99 m under a 0.1-500 m range; see
  // qar_ogre_adapter docs/ARCHITECTURE.md, "Depth encoding"). Tunable per run for
  // exactly that. 0.01 m near keeps close-up content out of the near plane. The
  // far default is 150 m: a real LiDAR bag reaches much further (an Ouster OS1
  // sees ~120 m), and everything past the far plane is simply clipped away - a
  // 50 m far plane removes most of a 32768-point frame before it ever reaches the
  // Visualizer. Still far short of 500 m, which costs depth precision under the
  // reciprocal NDC encoding.
  float near_m = 0.01f;
  float far_m = 150.0f;
  bool nf_ok = false;
  const QString near_s = qEnvironmentVariable("QAR_PANEL_NEAR_M").trimmed();
  if (!near_s.isEmpty()) {
    const float v = near_s.toFloat(&nf_ok);
    if (nf_ok && v > 0.0f) { near_m = v; }
  }
  const QString far_s = qEnvironmentVariable("QAR_PANEL_FAR_M").trimmed();
  if (!far_s.isEmpty()) {
    const float v = far_s.toFloat(&nf_ok);
    if (nf_ok && v > near_m) { far_m = v; }
  }
  cfg.near_far = QarNearFar{near_m, far_m};
  // depth_scale converts our metric metres into whatever a consumer that honours
  // it expects ("norm" is shorthand for 1/far, i.e. metres -> [0,1] across the
  // frustum). It cannot make metric depth right for the Visualizer, which needs
  // QAR_DEPTH_ENCODING=ndc (qar_ogre_adapter docs/ARCHITECTURE.md, "Depth
  // encoding").
  const QString ds = qEnvironmentVariable("QAR_PANEL_DEPTH_SCALE").trimmed().toLower();
  if (ds == "norm") {
    cfg.depth_scale = 1.0f / far_m;
  } else if (!ds.isEmpty()) {
    bool ok = false;
    const float v = ds.toFloat(&ok);
    if (ok && v > 0.0f) {
      cfg.depth_scale = v;
    } else {
      setLastError(QString("bad QAR_PANEL_DEPTH_SCALE '%1' (use a number or 'norm')")
        .arg(ds));
    }
  }
  appendLog(QString("LIVE: near/far = %1 / %2 m, depth_scale = %3")
    .arg(near_m).arg(far_m).arg(cfg.depth_scale));
  // Folder of the per-frame trace files of the senders (QAR_ADAPTER_FRAME_TRACE). The QAROS
  // library's own logs go to the same variable's folder through the session owner. Empty =>
  // %TEMP%/quaternar.
  const QString qlog = qEnvironmentVariable("QAR_PANEL_LOG_DIR");
  if (!qlog.isEmpty()) { cfg.log_folder_path = qlog.toStdString(); }
  // qar_render_sender_frame_opengl takes an OUT frame, so QAR owns the textures and
  // we must copy our Ogre color/depth INTO them. The hook does that with an FBO blit
  // (glBlitFramebuffer) on the render thread. QAR_PANEL_GL_SUBMIT=supply-own still
  // allows a supply-own run for comparison, but it renders black against the real
  // SDK (QAR overwrites the ids we pass). See qar_ogre_adapter
  // docs/QAROS_INTEGRATION_NOTES.md, "Render-into and the GL context".
  cfg.copy_hook = qar_qar_adapter::make_gl_copy_image_hook();
  const QString submit = qEnvironmentVariable("QAR_PANEL_GL_SUBMIT").trimmed().toLower();
  if (submit == "supply-own") {
    cfg.submit_mode = qar_qar_adapter::GlSubmitMode::kSupplyOwnTextureIds;
    appendLog("LIVE: GL submit mode = supply-own (expected BLACK against the real SDK)");
  } else if (!submit.isEmpty() && submit != "render-into") {
    setLastError(QString("unknown QAR_PANEL_GL_SUBMIT '%1' (use render-into|supply-own)")
      .arg(submit));
  }
  bool max_ok = false;
  const int max_peers = qEnvironmentVariable("QAR_PANEL_MAX_PEERS").trimmed().toInt(&max_ok);
  if (max_ok && max_peers > 0) { cfg.max_peers = static_cast<uint32_t>(max_peers); }
  appendLog(QString("LIVE: max_peers=%1 (the session owner serves at most that many targets)")
    .arg(cfg.max_peers));
  // --- App volume (the mixer's unit of work) --------------------------------
  // Every render stream is keyed to one app volume; with the mixer enabled a
  // stream without one lands nowhere and the Visualizer stays empty. Size and
  // scale are env-tunable because the right values depend on how big the RViz
  // scene is: nothing clips the content to the box, but it states where the
  // app is meant to be, so a 20 m grid needs a big box or a small app_scale.
  if (qEnvironmentVariable("QAR_PANEL_APP_VOLUME").trimmed().toLower() == "off") {
    cfg.create_app_volume = false;
    appendLog("LIVE: app volume DISABLED - streams get app_volume_id=NULL "
      "(mixer-off path only)");
  }
  const QString vol_name = qEnvironmentVariable("QAR_PANEL_VOLUME_NAME").trimmed();
  if (!vol_name.isEmpty()) { cfg.app_volume_name = vol_name.toStdString(); }
  // The box covers size / app_scale metres of the scene. A stated size is the edge of the
  // cube; with only the scale stated the edge is the default one times the scale, so the box
  // keeps holding the same part of the scene (choose_app_volume_size()).
  bool vs_ok = false;
  const float vol_size =
    qEnvironmentVariable("QAR_PANEL_VOLUME_SIZE").trimmed().toFloat(&vs_ok);
  bool vsc_ok = false;
  const float vol_scale =
    qEnvironmentVariable("QAR_PANEL_VOLUME_SCALE").trimmed().toFloat(&vsc_ok);
  const float default_edge_m = cfg.app_volume_width_m;
  const AppVolumeSize volume_size = choose_app_volume_size(
    vs_ok ? std::optional<float>(vol_size) : std::nullopt,
    vsc_ok ? std::optional<float>(vol_scale) : std::nullopt, default_edge_m);
  cfg.app_volume_width_m = volume_size.edge_m;
  cfg.app_volume_length_m = volume_size.edge_m;
  cfg.app_volume_height_m = volume_size.edge_m;
  if (vsc_ok && vol_scale > 0.0f) { cfg.app_volume_scale = vol_scale; }
  bool vy_ok = false;
  const float vol_y = qEnvironmentVariable("QAR_PANEL_VOLUME_Y").trimmed().toFloat(&vy_ok);
  if (vy_ok) { cfg.app_volume_center_y_m = vol_y; }
  // The centre of the box is the RViz ground until QarOS reports where the scene really is
  // (the placement rule of the AR panels falls back to it).
  volume_center_y_m_ = cfg.app_volume_center_y_m;
  // How the panels with a fixed place are hung: from a fixed height of the room (the default)
  // or from the RViz ground.
  const QByteArray fixed_poses_text = qEnvironmentVariable("QAR_PANEL_FIXED_POSES").toUtf8();
  const FixedPoseChoice fixed_poses = parse_fixed_pose_mode(
    fixed_poses_text.isEmpty() ? nullptr : fixed_poses_text.constData());
  fixed_pose_mode_ = fixed_poses.mode;
  if (!fixed_poses.warning.empty()) {
    appendLog(QString("LIVE: WARNING: %1").arg(QString::fromStdString(fixed_poses.warning)));
  }
  if (cfg.create_app_volume) {
    const QString edge_source =
      volume_size.source == AppVolumeSizeSource::Stated ?
      QStringLiteral("QAR_PANEL_VOLUME_SIZE") :
      volume_size.source == AppVolumeSizeSource::FromScale ?
      QString("%1 m x app_scale %2")
        .arg(static_cast<double>(default_edge_m)).arg(static_cast<double>(vol_scale)) :
      QStringLiteral("default size");
    appendLog(QString("LIVE: app volume '%1' %2 m cube (%3) at y=%4 m, app_scale=%5, fixed "
        "panel poses: %6")
      .arg(QString::fromStdString(cfg.app_volume_name))
      .arg(static_cast<double>(cfg.app_volume_width_m))
      .arg(edge_source)
      .arg(static_cast<double>(cfg.app_volume_center_y_m))
      .arg(static_cast<double>(cfg.app_volume_scale))
      .arg(QString::fromLatin1(to_string(fixed_pose_mode_))));
  } else {
    appendLog(QString("LIVE: fixed panel poses: %1")
      .arg(QString::fromLatin1(to_string(fixed_pose_mode_))));
  }
  // The frame QarOS draws around the video of an AR panel (QAR_PANEL_AR_FRAME).
  readArFrame();
  cfg.name_scope = name_scope_;
  return cfg;
}

// ---------------------------------------------------------------------------
// The QAROS session: the owner, its events, and what is built on its session
// ---------------------------------------------------------------------------
void QarStreamingPanel::ensureSessionOwner()
{
  if (session_owner_) {
    // The owner and the QAROS library it holds are made once and live until RViz closes the
    // panel.
    return;
  }
  startExitGuardOnce();
  session_owner_ = std::make_shared<qar_qar_adapter::QarSessionOwner>(makeSessionOwnerConfig());
  appendLog(
    QString("QAROS: session owner made (program %1, joins the Hub of this PC)")
    .arg(QString::fromLatin1(kProgramTag)));
}

// The process exit guard is made before the first QAROS library is loaded (a thread made later
// could wait for a loader lock that a stuck library call holds) and armed when the application is
// about to quit; a panel that is removed while RViz keeps running never arms it.
void QarStreamingPanel::startExitGuardOnce()
{
  static std::once_flag once;
  std::call_once(once, [this] {
      QString note;
      const bool enabled = environmentSwitch("QAR_EXIT_GUARD", true, note);
      qar_rviz_streaming::start_process_exit_guard(enabled);
      // The thread on which the owner of a panel that RViz deletes (File > Open Config, Delete
      // Panel) ends. Made here for the same reason as the guard: before the first QAROS call.
      qar_rviz_streaming::start_process_owner_reaper(true);
      if (QCoreApplication * const app = QCoreApplication::instance()) {
        QObject::connect(
          app, &QCoreApplication::aboutToQuit, app,
          [enabled] {
            application_quitting().store(true, std::memory_order_release);
            if (enabled) {
              qar_rviz_streaming::arm_process_exit_guard();
            }
          }, Qt::DirectConnection);
      }
      if (!note.isEmpty()) {
        appendLog(note);
      }
      appendLog(
        enabled ?
        QStringLiteral("QAROS: exit guard on: RViz ends itself 5 s after it was asked to quit "
          "when it has not ended by then (QAR_EXIT_GUARD=off turns it off)") :
        QStringLiteral("QAROS: exit guard off (QAR_EXIT_GUARD=off): RViz waits for its own exit"));
    });
}

bool QarStreamingPanel::ownerEndsOffTheQtThread() const
{
  return !QCoreApplication::closingDown() &&
         !application_quitting().load(std::memory_order_acquire) &&
         qar_rviz_streaming::process_owner_reaper_running();
}

void QarStreamingPanel::endSessionOwner()
{
  if (!session_owner_) {
    return;
  }
  connect_waits_for_owner_ = false;
  if (ownerEndsOffTheQtThread()) {
    // RViz keeps running (File > Open Config, Panels > Delete Panel): the destructor of the owner
    // waits for its thread for up to 3.5 s, which the GUI must never sit through. The last
    // reference goes to the reaper; it moves the pointer only when it takes it. A reference that
    // is still held elsewhere would make that holder the one that waits, so the count is logged.
    const long references = session_owner_.use_count();
    if (references != 1) {
      appendLog(
        QString("QAROS: the session owner is still referenced %1 times at the hand-over to its "
          "own thread; the last holder waits for it").arg(references));
    }
    std::shared_ptr<void> owner(std::move(session_owner_));
    if (qar_rviz_streaming::hand_over_to_process_reaper(std::move(owner))) {
      return;
    }
    // The reaper did not take it (it was not running after all): the bounded wait is here, as
    // when RViz quits.
    owner.reset();
    return;
  }
  session_owner_.reset();
}

void QarStreamingPanel::tickConnectWait()
{
  if (!connect_waits_for_owner_) {
    return;
  }
  if (qar_rviz_streaming::process_owner_reaper_pending() == 0) {
    connect_waits_for_owner_ = false;
    connect_wait_shown_s_ = -1;
    appendLog("QarOS: the previous QarOS session has ended; connecting.");
    if (connection_phase_ == ConnectionPhase::Idle ||
      connection_phase_ == ConnectionPhase::Failed)
    {
      onStartQar();
    } else {
      updateRuntimeStateLabel();
    }
    return;
  }
  // The text on screen counts whole seconds; it is made again when the count changes.
  const int seconds = static_cast<int>(qar_rviz_streaming::process_owner_reaper_waiting_s());
  if (seconds != connect_wait_shown_s_) {
    connect_wait_shown_s_ = seconds;
    refreshConnectionView();
  }
}

void QarStreamingPanel::noteGraphRead(
  std::chrono::steady_clock::time_point began, std::size_t topics)
{
  const auto now = std::chrono::steady_clock::now();
  const double took_ms = std::chrono::duration<double, std::milli>(now - began).count();
  if (took_ms < kGraphReadLogMs) {
    return;
  }
  if (graph_read_logged_.time_since_epoch().count() != 0 &&
    now - graph_read_logged_ < std::chrono::seconds(1))
  {
    return;
  }
  graph_read_logged_ = now;
  appendLog(
    QString("GRAPH: reading the ROS graph took %1 ms (%2 topics)")
    .arg(took_ms, 0, 'f', 0)
    .arg(static_cast<qulonglong>(topics)));
}

void QarStreamingPanel::pollSessionOwner()
{
  // The lines of the owner's log, queued by its thread.
  std::vector<std::string> lines;
  {
    std::lock_guard<std::mutex> lock(owner_log_->mutex);
    lines.swap(owner_log_->lines);
  }
  for (const std::string & line : lines) {
    appendToView(QString::fromStdString(line));
  }

  if (!session_owner_) {
    return;
  }
  std::vector<qar_qar_adapter::SessionEvent> events;
  session_owner_->poll(events);
  for (const qar_qar_adapter::SessionEvent & event : events) {
    handleSessionEvent(event);
  }
  pollAttach();
  // The countdown of the approval wait is local: it counts from the configured timeout. The
  // seconds of a silent Hub and the seconds to the next automatic attempt are read from the owner
  // the same way, so these phases refresh the view without an event.
  if (connection_phase_ == ConnectionPhase::WaitingForApproval ||
    connection_phase_ == ConnectionPhase::Reconnecting ||
    connection_phase_ == ConnectionPhase::Lost)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - approval_shown_ >= kCountdownRefresh) {
      approval_shown_ = now;
      refreshConnectionView();
    }
  }
  sampleStreamHealth();
}

void QarStreamingPanel::handleSessionEvent(const qar_qar_adapter::SessionEvent & event)
{
  using Kind = qar_qar_adapter::SessionEvent::Kind;
  using qar_qar_adapter::SessionState;
  switch (event.kind) {
    case Kind::kState: {
        const ConnectionPhase before = connection_phase_;
        connection_phase_ = phaseOf(event.state);
        const std::string & message = event.status.message;
        if (event.state == SessionState::kWaitingForApproval) {
          approval_started_ = std::chrono::steady_clock::now();
          approval_shown_ = approval_started_;
        }
        if (event.state == SessionState::kFailed) {
          owner_failure_message_ = message;
          if (!message.empty()) {
            setLastError("QarOS: " + QString::fromStdString(message));
          }
        }
        if (event.state == SessionState::kLost) {
          // The Hub did not answer for long: the session is given up. What was built on it goes
          // and the owner is told, so that it releases the session and joins the Hub again.
          onSessionLost(message);
        } else if (event.state == SessionState::kRunning) {
          clearLastError();
          owner_failure_message_.clear();
          if (session_lost_) {
            onSessionRejoined();
          } else if (hub_was_silent_ && before == ConnectionPhase::Reconnecting) {
            // The Hub answers again. A session that follows it brings the streams back by
            // itself; one that does not is given up after a while (judgeSessionAfterHub).
            verdict_limit_s_ = rejoinAfterHubSeconds();
            verdict_armed_ = verdict_limit_s_ > 0;
            verdict_since_ = std::chrono::steady_clock::now();
            verdict_frames_ = std::numeric_limits<std::uint64_t>::max();
          }
          hub_was_silent_ = false;
          if (!qar_factory_) {
            onSessionRunning();
          }
        } else if (event.state != SessionState::kReconnecting && qar_factory_) {
          // The owner left the running state on its own: what was built on its session goes.
          releaseSessionConsumers(QStringLiteral("the QAROS session ended"));
        }
        if (event.state == SessionState::kReconnecting) {
          hub_was_silent_ = true;
          // The pages that drive a robot cannot be trusted while the link is down: one zero each.
          pageLeftAll("the QarOS link is reconnecting");
        } else if (event.state != SessionState::kRunning) {
          hub_was_silent_ = false;
          verdict_armed_ = false;
        }
        if (event.state == SessionState::kIdle || event.state == SessionState::kFailed ||
          event.state == SessionState::kStopping)
        {
          // No session is left to resume.
          paused_by_person_ = false;
          onAutomaticRejoinEnded();
        }
        refreshTargetList();
        updateRuntimeStateLabel();
        break;
      }
    case Kind::kProgress:
      // The owner logged it ("QAROS: progress ..."); the State line is made from the state.
      break;
    case Kind::kTargetUp:
      stream_tracker_.target_back(
        qar_ogre_streaming::peer_id_to_hex(event.target.id).substr(0, 8));
      refreshTargetList();
      refreshConnectionView();
      break;
    case Kind::kTargetDown:
      stream_tracker_.target_left(
        steadySeconds(), qar_ogre_streaming::peer_id_to_hex(event.target.id).substr(0, 8),
        targetLabel(event.target));
      refreshTargetList();
      refreshConnectionView();
      break;
    case Kind::kInviteDone: {
        invites_in_flight_ = std::max(0, invites_in_flight_ - 1);
        const QString device = QString::fromStdString(event.text);
        if (event.status.code != 0) {
          setLastError(
            QString("Invite %1 failed: %2")
            .arg(device, QString::fromStdString(event.status.message)));
        } else {
          clearLastError();
          appendLog(
            QString("LIVE: invited %1 as peer %2. Its stream opens when the device connects.")
            .arg(device, QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(
                event.target.id).substr(0, 10))));
        }
        refreshConnectionView();
        break;
      }
    case Kind::kLog:
      appendLog("QAROS: " + QString::fromStdString(event.text));
      break;
  }
}

void QarStreamingPanel::onSessionLost(const std::string & cause)
{
  if (!session_lost_) {
    session_lost_ = true;
    lost_at_ = std::chrono::steady_clock::now();
    std::string words = cause;
    if (words.empty() && session_owner_) {
      words = session_owner_->rejoin_info().lost_cause;
    }
    appendLog(
      QString("QarOS: the QAROS session was lost (%1); everything built on it is released and "
        "the owner joins again by itself.").arg(QString::fromStdString(words)));
  }
  // A failed automatic attempt reports the loss again: nothing is built then, and the hand-back
  // below is the same call as the first.
  releaseSessionConsumers(QStringLiteral("the QAROS session was lost"), true, true);
  stream_tracker_ = StreamOutageTracker();
  degraded_shown_.clear();
  verdict_armed_ = false;
  if (session_owner_) {
    session_owner_->release_lost_session();
  }
}

void QarStreamingPanel::onSessionRejoined()
{
  session_lost_ = false;
  const int attempt = session_owner_ ? session_owner_->rejoin_info().attempt : 0;
  const long long seconds = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::steady_clock::now() - lost_at_).count();
  QString line = QString("QarOS: rejoined the Hub (attempt %1, %2 s after the loss); restoring "
      "%3 AR panel(s)")
    .arg(attempt)
    .arg(seconds)
    .arg(panels_to_restore_.size());
  if (!panels_to_restore_.empty()) {
    QStringList keys;
    for (const std::string & key : panels_to_restore_) {
      keys.append(QString::fromStdString(key));
    }
    line += ": " + keys.join(", ");
  }
  appendLog(line);
}

void QarStreamingPanel::onAutomaticRejoinEnded()
{
  if (!session_lost_ && panels_to_restore_.empty()) {
    return;
  }
  session_lost_ = false;
  panels_to_restore_.clear();
  appendLog("QarOS: automatic rejoin stopped; press Connect to QarOS to join again.");
}

bool QarStreamingPanel::targetStaysOnline(const QarPeerId & id) const
{
  if (!session_owner_) {
    return false;
  }
  const bool held = qar_factory_ && qar_factory_->senders_held_for_hub();
  bool online = false;
  for (const qar_qar_adapter::TargetInfo & target : session_owner_->targets()) {
    if (qar_ogre_streaming::peer_id_equal(target.id, id)) {
      online = target.served && target.presence == QAR_PEER_PRESENCE_ONLINE;
      break;
    }
  }
  return target_stays_for_panels(held, online);
}

void QarStreamingPanel::sampleStreamHealth()
{
  if (!live_stream_mode_ || !session_owner_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - stream_sampled_ < kStreamSamplePeriod) {
    return;
  }
  stream_sampled_ = now;

  std::vector<StreamSample> samples;
  std::uint64_t frames_total = 0;
  bool target_online = false;
  const bool joined = connection_phase_ == ConnectionPhase::Running ||
    connection_phase_ == ConnectionPhase::Reconnecting;
  if (joined && live_connected_ && qar_factory_ && manager_) {
    const std::vector<qar_qar_adapter::TargetInfo> targets = session_owner_->targets();
    for (const qar_qar_adapter::TargetInfo & target : targets) {
      target_online = target_online || target.presence == QAR_PEER_PRESENCE_ONLINE;
    }
    const auto find_target = [&targets](const std::string & hex) {
        for (const qar_qar_adapter::TargetInfo & target : targets) {
          if (qar_ogre_streaming::peer_id_to_hex(target.id) == hex) {
            return &target;
          }
        }
        return static_cast<const qar_qar_adapter::TargetInfo *>(nullptr);
      };
    const auto snapshot = manager_->diagnostics_snapshot();
    for (const auto & stream : snapshot.streams) {
      StreamSample sample;
      sample.peer8 = stream.peer_id_hex.substr(0, 8);
      const qar_qar_adapter::TargetInfo * target = find_target(stream.peer_id_hex);
      sample.name = target != nullptr ? targetLabel(*target) : sample.peer8;
      sample.frames_submitted = stream.frames_submitted;
      frames_total += stream.frames_submitted;
      sample.not_ready =
        stream.last_skip_reason == qar_ogre_streaming::SkipReason::SenderNotReady ||
        stream.last_skip_reason == qar_ogre_streaming::SkipReason::SenderError;
      // The receiver restarts: the runtime answers 603, says it in words, or the stream state of
      // the sender is reconnecting. Any other answer of the begin-frame call that is an error:
      // the receiver was reached again but sends no render request.
      const SkipDetailClass skip = classify_skip_detail(stream.last_skip_detail);
      sample.reconnecting = skip.reconnecting;
      sample.render_request_missing = skip.render_request_missing;
      for (const QarPeerId & id : live_peers_) {
        if (qar_ogre_streaming::peer_id_to_hex(id) == stream.peer_id_hex) {
          const int attempt = qar_factory_->create_attempt(id);
          sample.create_attempt = attempt > 1 ? attempt : 0;
          sample.tripped = qar_factory_->frame_calls_stopped(id);
          break;
        }
      }
      samples.push_back(std::move(sample));
    }
    // A target whose 3D sender is being made again has no stream yet.
    for (const qar_qar_adapter::TargetInfo & target : targets) {
      if (!target.served || target.presence != QAR_PEER_PRESENCE_ONLINE) {
        continue;
      }
      const bool has_stream = std::any_of(
        live_peers_.begin(), live_peers_.end(), [&target](const QarPeerId & id) {
          return qar_ogre_streaming::peer_id_equal(id, target.id);
        });
      const int attempt = has_stream ? 0 : qar_factory_->create_attempt(target.id);
      if (attempt > 1) {
        StreamSample sample;
        sample.peer8 = qar_ogre_streaming::peer_id_to_hex(target.id).substr(0, 8);
        sample.name = targetLabel(target);
        sample.not_ready = true;
        sample.create_attempt = attempt;
        samples.push_back(std::move(sample));
      }
    }
  }
  const double now_s = steadySeconds();
  stream_tracker_.sample(now_s, samples);
  for (const std::string & line : stream_tracker_.take_log_lines()) {
    appendLog(QString::fromStdString(line));
    // "QarOS: stream <peer> back after <n> s": a Visualizer that restarted brings the 3D stream
    // back too, so the record of the AR control panel is read again.
    if (line.find(" back after ") != std::string::npos) {
      if (ar_control_viewers_ == 0) {
        ar_control_stall_at_zero_ = true;
      }
      requestArControlRecords(
        QString::fromStdString(line.substr(line.find("stream "))), true,
        std::chrono::steady_clock::now());
    }
  }
  if (connection_phase_ == ConnectionPhase::Running) {
    const std::string text = stream_tracker_.degraded_text(now_s);
    if (text != degraded_shown_) {
      degraded_shown_ = text;
      refreshConnectionView();
    }
  } else if (!degraded_shown_.empty()) {
    degraded_shown_.clear();
  }
  if (verdict_armed_) {
    judgeSessionAfterHub(frames_total, target_online);
  }
}

void QarStreamingPanel::judgeSessionAfterHub(std::uint64_t frames_submitted, bool target_online)
{
  if (connection_phase_ != ConnectionPhase::Running || !session_owner_) {
    verdict_armed_ = false;
    return;
  }
  if (verdict_frames_ == std::numeric_limits<std::uint64_t>::max() ||
    frames_submitted < verdict_frames_)
  {
    // The count at the moment the Hub answered again, or fewer streams than then.
    verdict_frames_ = frames_submitted;
  }
  if (frames_submitted > verdict_frames_) {
    verdict_armed_ = false;  // a stream submitted a frame: the session works
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - verdict_since_ < std::chrono::seconds(verdict_limit_s_)) {
    return;
  }
  verdict_armed_ = false;
  if (target_online) {
    return;  // a receiver is there: the session works, its streams are the receiver's matter
  }
  if (last_declared_lost_.time_since_epoch().count() != 0 &&
    now - last_declared_lost_ < kDeclareLostSpacing)
  {
    return;
  }
  last_declared_lost_ = now;
  session_owner_->declare_lost("no stream came back after the Hub returned");
}

void QarStreamingPanel::queuePanelsOfTheConfig()
{
  if (!restore_pending_ || live_peers_.empty() || !sessionReadyForPanels()) {
    return;
  }
  // The plan is used once per load: a later pause or resume restores nothing, and a lost session
  // restores what streamed before the loss.
  restore_pending_ = false;
  std::vector<std::string> already = panels_to_restore_;
  if (panel_manager_) {
    const std::vector<std::string> streaming = panel_manager_->panel_keys();
    already.insert(already.end(), streaming.begin(), streaming.end());
  }
  for (const PendingDockStart & waiting : pending_dock_starts_) {
    already.push_back(waiting.key);
  }
  const std::vector<std::string> keys = panels_to_start(restore_plan_, already);
  if (keys.empty()) {
    return;
  }
  panels_to_restore_.insert(panels_to_restore_.end(), keys.begin(), keys.end());
  appendLog(
    QString("QarOS: restoring %1 AR panel(s) saved in the RViz config")
    .arg(static_cast<int>(keys.size())));
}

void QarStreamingPanel::restoreArToolsStep()
{
  if (!restore_tools_pending_ || getDisplayContext() == nullptr) {
    return;
  }
  if (!restore_watched_done_) {
    // The list of watched topics only; RViz restored the displays itself.
    restore_watched_done_ = true;
    for (const WatchedTopicState & topic : restore_plan_.watched) {
      const std::size_t before = watched_topics_.size();
      AddTopicSelection selection;
      selection.kind = RosEntityKind::Topic;
      selection.name = QString::fromStdString(topic.name);
      selection.message_type = QString::fromStdString(topic.type);
      selection.expose_as_ar_tool = false;
      pinWatchedTopic(selection);
      if (watched_topics_.size() > before) {
        appendLog(
          QString("TOPICS: restored the watched topic %1 [%2] from the RViz config")
          .arg(selection.name, selection.message_type));
      }
    }
  }
  if (restore_tab_next_ >= restore_tabs_.size()) {
    restore_tools_pending_ = false;
    return;
  }

  // One tab per tick: the exposure is local work (introspection, a served page), but a long list
  // must not hold the Qt thread. No QarOS call: the tool becomes a tab of the Topics panel, in
  // the order of the plan (the strip left to right, then the ring slots).
  const RestoreTab step = restore_tabs_[restore_tab_next_++];
  if (restore_tab_next_ >= restore_tabs_.size()) {
    restore_tools_pending_ = false;
  }
  if (step.tf) {
    restoreTfTab();
    return;
  }
  const ArToolState tool = restore_plan_.tools[step.tool];
  const QString name = QString::fromStdString(tool.name);
  const QString type = QString::fromStdString(tool.type);
  if (exposures_.contains(tool.kind, tool.name)) {
    appendLog(
      QString("AR TOOL: %1 is exposed already; the RViz config leaves it as it is").arg(name));
    ++restore_topics_;
    return;
  }
  AddTopicSelection selection;
  selection.kind = tool.kind;
  selection.name = name;
  selection.message_type = type;
  selection.expose_as_ar_tool = true;
  selection.auto_send = tool.auto_send;
  if (tool.kind == RosEntityKind::Topic) {
    // A saved writable flag is kept only for a type that may still publish from AR. The flag is a
    // choice only when it differs from the rule of the type, as in the dialog.
    const WriteRule write_rule = write_rule_for(tool.kind, tool.type);
    selection.allow_publish = tool.writable && write_rule.may_write;
    if (tool.writable && !write_rule.may_write) {
      appendLog(
        QString("AR TOOL: %1 [%2] restored read-only: %3")
        .arg(name, type, QString::fromStdString(write_rule.reason)));
    }
    selection.write_chosen = selection.allow_publish != write_rule.default_on;
  } else {
    selection.allow_publish = tool.writable;
    selection.write_chosen = tool.writable != default_write_for(tool.kind, tool.type).writable;
  }
  // The tab does not make the Topics panel wanted: restoreTopicsLayoutStep() says whether it is.
  restoring_tab_ = true;
  const QString error = exposeEntity(selection);
  restoring_tab_ = false;
  if (!error.isEmpty()) {
    appendLog(QString("AR TOOL: %1 [%2] not restored: %3").arg(name, type, error));
    ++restore_unavailable_;
    return;
  }
  ++restore_topics_;
  const ExposedEntity * row = exposures_.find(tool.kind, tool.name);
  if (!tool.shown && row != nullptr) {
    // Kept by the desktop's Hide: a tab that is not in the strip.
    if (const ArToolPanel * panel = findArTool(row->panel_id)) {
      topics_.state.set_hidden(panel->content_id, true);
    }
  }
  appendLog(
    QString("AR TOOL: restored %1 [%2] from the RViz config (%3, %4 in AR)")
    .arg(name, type,
      row != nullptr && row->writable ? QStringLiteral("writable") : QStringLiteral("read-only"),
      tool.shown ? QStringLiteral("shown") : QStringLiteral("hidden")));
}

void QarStreamingPanel::restoreTfTab()
{
  if (topics_.state.find(ar_topics::kTfContentId) != nullptr) {
    return;  // the person chose it already
  }
  const QString error = ensureTfBridge();
  if (!error.isEmpty()) {
    appendLog(QString("TF: the TF tree is not restored: %1").arg(error));
    ++restore_unavailable_;
    return;
  }
  TopicsTab tab;
  tab.content_id = ar_topics::kTfContentId;
  tab.is_tf = true;
  tab.name = "TF tree";
  std::string why;
  if (!topics_.state.add(tab, why)) {
    appendLog(QString("TF: the TF tree is not restored: %1").arg(QString::fromStdString(why)));
    ++restore_unavailable_;
    return;
  }
  // The view comes back by the names of the frames: a frame that TF does not know yet waits and
  // is dropped by the view after the first TF data (ArTfViewState::restore).
  const ArLayoutState & layout = restore_result_.layout;
  topics_.tf_view.restore(
    layout.tf_mode == "two" ? TfMode::Two : TfMode::One,
    layout.tf_list == "az" ? TfList::AZ : TfList::Tree,
    layout.tf_rotation == "quat" ? TfRotation::Quaternion : TfRotation::Rpy,
    layout.tf_a, layout.tf_b);
  appendLog(
    QString("TF: the TF tree is restored from the RViz config (%1, %2, %3, frames '%4' and '%5')")
    .arg(
      QString::fromLatin1(to_string(topics_.tf_view.mode())),
      QString::fromLatin1(to_string(topics_.tf_view.list())),
      QString::fromLatin1(to_string(topics_.tf_view.rotation())),
      QString::fromStdString(topics_.tf_view.frame_a()),
      QString::fromStdString(topics_.tf_view.frame_b())));
}

void QarStreamingPanel::restoreTopicsLayoutStep(std::chrono::steady_clock::time_point now)
{
  if (!restore_layout_pending_ && !restore_report_pending_) {
    return;
  }
  // The content id of the tab that a step of the plan made, or "".
  const auto content_of_step = [this](const RestoreTab & step) -> std::string {
      if (step.tf) {
        return ar_topics::kTfContentId;
      }
      const ArToolState & tool = restore_plan_.tools[step.tool];
      for (const auto & panel : ar_tools_) {
        if (panel->entity.kind == tool.kind && panel->entity.name == tool.name) {
          return panel->content_id;
        }
      }
      return std::string();
    };

  if (restore_layout_pending_) {
    // The order of the design: the Qt panels first (queuePanelsOfTheConfig() and the one-per-tick
    // start), the tabs are all exposed, and only then the Topics panel and its pop-outs.
    if (restore_tools_pending_ || restore_pending_ || !panels_to_restore_.empty() ||
      !pending_dock_starts_.empty())
    {
      return;
    }
    restore_layout_pending_ = false;
    const ArLayoutState & layout = restore_result_.layout;

    // The tabs of the ring slots leave the strip; the ring serves them one at a second.
    std::size_t popped = 0;
    for (const RestoreTab & step : restore_tabs_) {
      if (step.slot < 0) {
        continue;
      }
      const std::string content_id = content_of_step(step);
      const TopicsTab * tab = content_id.empty() ? nullptr : topics_.state.find(content_id);
      if (tab == nullptr || tab->hidden || tab->ring_slot >= 0) {
        continue;
      }
      std::string why;
      if (topics_.state.pop_out(content_id, why, step.slot) < 0) {
        appendLog(
          QString("AR POP-OUT: %1 stays in the strip - %2")
          .arg(QString::fromStdString(tab->name), QString::fromStdString(why)));
        continue;
      }
      ++popped;
    }

    // The active tab of the plan (the first visible tab when the saved one is gone).
    if (restore_result_.active.has_value() &&
      *restore_result_.active < restore_result_.strip.size())
    {
      const ArTabRef & ref = restore_result_.strip[*restore_result_.active].ref;
      std::string content_id;
      if (ref.tf) {
        content_id = ar_topics::kTfContentId;
      } else {
        for (const auto & panel : ar_tools_) {
          if (panel->entity.kind == ref.kind && panel->entity.name == ref.name) {
            content_id = panel->content_id;
          }
        }
      }
      if (!content_id.empty()) {
        topics_.state.set_active(content_id);
      }
    }

    // The Topics panel: shown as it was saved, or as the person has set it since.
    wantTopicsPanel(layout.topics_shown || topics_.shown);

    // The tab, the filter and the help view of the control pages that exist already.
    seedControlView(ar_control_preview_);
    for (ArControlInstance & instance : control_instances_) {
      seedControlView(instance.page);
    }
    restore_popped_ = popped;
    restore_popouts_open_ = popped > 0;
    restore_popout_at_ = now;
    restore_report_pending_ = true;
    restore_report_since_ = SteadyTime{};
    appendLog(
      QString("AR TOPICS: restoring %1 tab(s) from the RViz config, %2 of them popped out, the "
        "Topics panel is %3")
      .arg(static_cast<qulonglong>(topics_.state.count()))
      .arg(static_cast<qulonglong>(popped))
      .arg(topics_.shown ? QStringLiteral("shown") : QStringLiteral("hidden")));
  }

  // The line for the control pages, once the ring holds what it should (or after 90 s).
  if (restore_report_pending_ && !control_instances_.empty()) {
    if (restore_report_since_.time_since_epoch().count() == 0) {
      restore_report_since_ = now;
    }
    std::size_t held = 0;
    std::size_t waiting = 0;
    for (int slot = 0; slot < kArRingSlots; ++slot) {
      const std::string content_id = topics_.state.ring_content(slot);
      if (content_id.empty()) {
        continue;
      }
      if (topics_.ring && topics_.ring->slot_of(content_id) >= 0) {
        ++held;
      } else {
        ++waiting;
      }
    }
    if (waiting > 0 && now - restore_report_since_ < kRestoreReportWait) {
      return;
    }
    restore_report_pending_ = false;
    restore_popouts_open_ = false;
    // A tab that the ring refused went back to the strip: it did not come back as popped out.
    const std::size_t returned =
      restore_popped_ > held + waiting ? restore_popped_ - held - waiting : 0;
    const std::size_t unavailable = restore_unavailable_ + returned + waiting;
    std::string text = "Restored: " + std::to_string(restore_topics_) + " topics, " +
      std::to_string(held) + " popped out";
    if (unavailable > 0) {
      text += ", " + std::to_string(unavailable) + " not available";
    }
    answerAllArControlPages(text);
  }
}

void QarStreamingPanel::answerAllArControlPages(const std::string & text)
{
  appendLog(QString("AR CONTROL PANEL: %1").arg(QString::fromStdString(text)));
  const SteadyTime until = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  ar_control_preview_.answer = text;
  ar_control_preview_.answer_until = until;
  for (ArControlInstance & instance : control_instances_) {
    instance.page.answer = text;
    instance.page.answer_until = until;
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::seedControlView(ArControlPage & page)
{
  // Only what the person has not chosen on this page yet.
  if (page.view.tab == ControlTab::Panels && seed_tab_ != ControlTab::Panels) {
    page.view.tab = seed_tab_;
    topic_census_due_ = topic_census_due_ || seed_tab_ == ControlTab::Topics;
  }
  if (page.view.filter == TopicsFilter::All) {
    page.view.filter = seed_filter_;
  }
  if (page.view.last_help_view == ToolView::Animation) {
    page.view.last_help_view = seed_help_view_;
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::noteControlViewSeeds(const ArControlPanelView & view)
{
  const ToolView help =
    view.last_help_view == ToolView::Text ? ToolView::Text : ToolView::Animation;
  if (seed_tab_ == view.tab && seed_filter_ == view.filter && seed_help_view_ == help) {
    return;
  }
  seed_tab_ = view.tab;
  seed_filter_ = view.filter;
  seed_help_view_ = help;
  // The words are part of the saved layout.
  Q_EMIT configChanged();
}

void QarStreamingPanel::restorePanelsWhenAPeerStreams()
{
  queuePanelsOfTheConfig();
  if (panels_to_restore_.empty() || live_peers_.empty() || !sessionReadyForPanels()) {
    return;
  }
  // One panel per tick: each start builds a QarOS panel and a video sender.
  const std::string key = panels_to_restore_.front();
  panels_to_restore_.erase(panels_to_restore_.begin());
  const QString text = QString::fromStdString(key);
  clearLastError();
  if (streamPanelByKey(text)) {
    appendLog(QString("QarOS: restored AR panel '%1'").arg(text));
    return;
  }
  QString why = last_error_text_;
  if (why.startsWith("AR panel: ")) {
    why = why.mid(static_cast<int>(std::strlen("AR panel: ")));
  }
  if (why.endsWith("press Refresh.")) {
    why = QStringLiteral("no such panel in RViz");
  }
  appendLog(QString("QarOS: AR panel '%1' not restored: %2").arg(text, why));
}

void QarStreamingPanel::onSessionRunning()
{
  if (!manager_ || !session_owner_) {
    setLastError("Cannot stream: the streaming manager is not initialized (no DisplayContext).");
    if (session_owner_) {
      session_owner_->disconnect();
    }
    return;
  }
  appendLog("QarOS: the Hub session is open; making the render factory.");
  qar_factory_ = std::make_shared<qar_qar_adapter::QarCApiSenderFactory>(
    session_owner_, makeFactoryConfig());
  if (!qar_factory_->begin_attach()) {
    setLastError(
      QString("QarOS connect failed: %1").arg(QString::fromStdString(qar_factory_->last_error())));
    qar_factory_->detach();
    qar_factory_.reset();
    wireGpuGate();
    session_owner_->disconnect();
    return;
  }
  // The app volume is made on the owner's thread; the tick watches the attach (pollAttach), so
  // the window stays alive however long the volume takes.
  attach_pending_ = true;
  appendLog("QarOS: the app volume of the session is being made on the owner's thread.");
  updateRuntimeStateLabel();
}

void QarStreamingPanel::pollAttach()
{
  if (!attach_pending_) {
    return;
  }
  if (!qar_factory_) {
    attach_pending_ = false;
    return;
  }
  using AttachState = qar_qar_adapter::QarCApiSenderFactory::AttachState;
  const AttachState state = qar_factory_->attach_state();
  if (state == AttachState::kPending) {
    return;
  }
  attach_pending_ = false;
  if (state == AttachState::kAttached) {
    finishLiveConnect();
    return;
  }
  setLastError(
    QString("QarOS connect failed: %1").arg(QString::fromStdString(qar_factory_->last_error())));
  qar_factory_->detach();
  qar_factory_.reset();
  wireGpuGate();
  if (session_owner_) {
    session_owner_->disconnect();
  }
  updateRuntimeStateLabel();
}

void QarStreamingPanel::wireGpuGate()
{
  // The GPU progress watch belongs to the QarOS factory (it follows a fence of every frame that
  // the GUI thread issues and closes the gate while the GPU finishes none). The scheduler of the
  // 3D batch and the frame listener of RViz ask it; neither waits on it. The listener keeps
  // asking after the factory is gone, so it holds the watch weakly: an ended factory means an
  // open gate.
  using Watch = qar_qar_adapter::GpuProgressWatch;
  gpu_frame_gate_.clear_hooks();
  if (manager_) {
    manager_->scheduler().set_gpu_gate(nullptr);
  }
  if (!qar_factory_) {
    return;
  }
  const std::shared_ptr<Watch> watch = qar_factory_->gpu_watch();
  if (!watch) {
    return;
  }
  const std::weak_ptr<Watch> weak = watch;
  GpuFrameGateHooks hooks;
  hooks.closed = [weak] {
      const std::shared_ptr<Watch> held = weak.lock();
      return held && held->rviz_gate_closed();
    };
  hooks.frame_issued = [weak] {
      if (const std::shared_ptr<Watch> held = weak.lock()) {
        held->note_frame_issued(Watch::Kind::kRvizFrame);
      }
    };
  hooks.frame_skipped = [weak] {
      if (const std::shared_ptr<Watch> held = weak.lock()) {
        held->note_frame_skipped();
      }
    };
  gpu_frame_gate_.set_hooks(std::move(hooks));
  if (manager_) {
    manager_->scheduler().set_gpu_gate(watch);
  }
}

bool QarStreamingPanel::sessionReadyForPanels() const
{
  return qar_factory_ && !attach_pending_ && qar_factory_->ready();
}

void QarStreamingPanel::finishLiveConnect()
{
  if (!qar_factory_ || !manager_) {
    updateRuntimeStateLabel();
    return;
  }
  sender_factory_ = qar_factory_;
  manager_->set_sender_factory(qar_factory_);
  wireGpuGate();
  if (paused_by_person_) {
    // The person paused before the session was lost: the session is open again, the streams wait
    // for "Connect to QarOS".
    manager_->set_streaming_active(false);
    live_connected_ = false;
    qar_running_ = false;
    updateRuntimeStateLabel();
    appendLog(
      "QarOS: the session is open again; streaming stays paused until Connect to QarOS.");
    return;
  }
  manager_->set_streaming_active(true);
  startSpatialGestureSource();
  live_connected_ = true;
  qar_running_ = true;
  updateRuntimeStateLabel();
  // Every target of the Hub gets a stream as it comes online; nothing is invited by default.
  appendLog(
    "Connected to QarOS: session open, streaming active; a stream opens for each target that "
    "is online.");
  inviteFromEnvironment();
  // How a panel is switched off from now on: hidden (the QarOS panel stays) or closed.
  appendLog(
    arVisibilityHides()
    ? "AR VISIBILITY: hide (panels are hidden and parked in AR, never closed while the session "
      "runs; experimental)"
    : "AR VISIBILITY: close (panels are closed and made again)");

  // The hidden RViz Displays panel goes up with the session, by default: a second
  // instance of RViz's own Displays panel, never shown on the desktop, streamed into AR
  // so the headset can toggle, edit, add and remove the real displays. It is made once
  // the first peer's 3D stream is open (driveLiveStreaming()): a panel made before anything
  // can receive it shows black until the first frame arrives. A failure there (it logs its
  // own and carries on) can never leave the connect half done. A connect can run more than
  // once (a resume after a pause runs this again); the start is idempotent.
  hidden_displays_start_pending_ = true;

  // How the page of the Topics panel is changed (a setting and two variables): read now, so that
  // a change takes effect at the next connect and the panels never mix two ways.
  readTopicsPolicy();

  // Last: the AR control panel. The page is served now; its QarOS panels are made by the
  // render tick, each in front of its user once that user's head pose is known. Idempotent
  // like the start above: a second connect creates nothing new.
  startArControlPage(true);
}

void QarStreamingPanel::inviteFromEnvironment()
{
  const QString list = qEnvironmentVariable("QAR_PANEL_INVITE_PEERS").trimmed();
  if (list.isEmpty() || !session_owner_) {
    return;
  }
  if (environment_invites_done_) {
    appendLog(
      "LIVE: QAR_PANEL_INVITE_PEERS was handled when this session first connected; it is not "
      "handled again on a resume.");
    return;
  }
  environment_invites_done_ = true;
  appendLog(QString("LIVE: inviting devices at connect: %1").arg(list));
  for (const QString & item : list.split(QLatin1Char(','), Qt::SkipEmptyParts)) {
    const int colon = item.indexOf(QLatin1Char(':'));
    const QString word = (colon < 0 ? item : item.left(colon)).trimmed().toLower();
    const QString host = colon < 0 ? QString() : item.mid(colon + 1).trimmed();
    qar_qar_adapter::DeviceKind kind = qar_qar_adapter::DeviceKind::kHoloLens;
    if (word == QLatin1String("hololens")) {
      kind = qar_qar_adapter::DeviceKind::kHoloLens;
    } else if (word == QLatin1String("headset")) {
      kind = qar_qar_adapter::DeviceKind::kHeadset;
    } else {
      appendLog(
        QString("LIVE: QAR_PANEL_INVITE_PEERS entry '%1' skipped: the kind is hololens or "
          "headset.").arg(item.trimmed()));
      continue;
    }
    if (host.isEmpty()) {
      appendLog(
        QString("LIVE: QAR_PANEL_INVITE_PEERS entry '%1' skipped: it needs a host (kind:host).")
        .arg(item.trimmed()));
      continue;
    }
    const std::string refusal = session_owner_->invite_device(kind, host.toStdString());
    if (!refusal.empty()) {
      appendLog(
        QString("LIVE: invite %1 '%2' refused: %3")
        .arg(word, host, QString::fromStdString(refusal)));
      continue;
    }
    ++invites_in_flight_;
  }
}

void QarStreamingPanel::releaseUrlPanel(
  const std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> & adapter)
{
  if (!adapter) {
    return;
  }
  if (!arVisibilityHides()) {
    adapter->close();
    return;
  }
  // Hidden, then let go: the QarOS panel stays in the Hub under its name, and the next session
  // finds it and shows it again. Nothing is closed.
  if (!adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN)) {
    appendLog(
      QString("AR VISIBILITY: set_state(HIDDEN) failed at the end of the session: %1")
      .arg(QString::fromStdString(adapter->last_error())));
  }
  adapter->detach();
}

void QarStreamingPanel::releaseSessionConsumers(
  const QString & reason, bool update_ui, bool session_lost)
{
  if (!live_stream_mode_) {
    return;
  }
  // The pages of AR are going: a velocity that a page sent last is stopped first.
  pageLeftAll("the QarOS session ended (" + reason.toStdString() + ")");
  // A start that waits for its dock to be fitted ends here: no stream is added to a session that
  // is going.
  cancelPendingDockStarts(reason);
  hidden_displays_start_pending_ = false;
  control_waits_for_copy_since_ = SteadyTime{};
  control_waits_for_copy_logged_ = false;
  const bool built = qar_factory_ || panel_manager_ || panel_sender_factory_ ||
    panel_input_source_ || url_panel_factory_ || spatial_gesture_source_ || !live_peers_.empty();
  live_connected_ = false;
  attach_pending_ = false;
  geo_in_flight_ = false;
  qar_running_ = false;
  environment_invites_done_ = false;
  if (!built) {
    return;
  }
  const auto started = std::chrono::steady_clock::now();
  appendLog(QString("QarOS: releasing everything built on the session (%1).").arg(reason));
  geo_applied_ = false;

  // What was on in AR is what the RViz configuration keeps when it is saved after the session.
  if (panel_manager_ && !restore_pending_) {
    ar_panels_kept_ = currentArPanels();
  }

  // The streamed RViz panels that a lost session had in AR come back after the rejoin. A panel
  // the person hid in AR, or whose notice replaced it, stays as it is.
  if (session_lost) {
    for (const auto & streamed : streamed_panels_) {
      const std::string & key = streamed.first;
      const bool shown = panel_manager_ && panel_manager_->has_panel(key) &&
        !panel_manager_->is_tombstoned(key) && !panel_manager_->is_ar_hidden(key);
      if (shown &&
        std::find(panels_to_restore_.begin(), panels_to_restore_.end(), key) ==
        panels_to_restore_.end())
      {
        panels_to_restore_.push_back(key);
      }
    }
  }

  // 1. The browser panels (the Topics panel and the AR control panel): hidden and let go. The owner
  //    runs its tasks in the order they were queued, and a destroy of a video sender can hang
  //    (the QAROS Hub may be gone): the hide of a browser panel queued behind it would never run,
  //    and the next session would find the page of this one still on show.
  releasePopOutRing();
  if (topics_.buffer) {
    // The panel or the two panels of the Topics panel: hidden and let go, so that the Hub keeps
    // them by name. The page is shown again, from the same session, at the next connect. What it
    // made goes into the session total before its counters are dropped.
    foldBufferCounters();
    topics_.buffer->detach_all();
    for (const std::string & line : topics_.buffer->take_log()) {
      appendLog(QString::fromStdString(line));
    }
    topics_.buffer.reset();
    topics_.made_seen = 0;
    topics_.reattached_seen = 0;
  }
  // The ring and the buffer are gone: nothing holds the panels any more, and what was read from
  // them or heard of them is not of the next session.
  topics_.observed_factory.reset();
  topics_.gestures_subscribed = false;
  topics_.gestures.clear();
  topics_.presser.reset();
  topics_.topics_read_pose.reset();
  topics_.ring_read_pose = {};
  topics_.pose_reads_open = 0;
  topics_.replace_pending = false;
  for (ArControlInstance & instance : control_instances_) {
    releaseUrlPanel(instance.adapter);
    instance.adapter.reset();
    instance.read_open = false;
    instance.recreate_waits = false;
    instance.next_attempt = std::chrono::steady_clock::time_point{};
  }
  // What this session made, and a new count for the next one; a lost session that is joined again
  // goes on with the same one.
  logWebPanelsMade();
  if (!session_lost) {
    web_panels_made_ = WebPanelsMade{};
    // The next connect reads the policy again: a change of the setting takes effect then.
    topics_.policy_read = false;
    topics_.placed = false;
    topics_.reference_asked = false;
    topics_.anchor.clear();
    topics_.anchor_wait_since = SteadyTime{};
    topics_.anchor_wait_logged = false;
  }

  // 2. The QarOS panels of the streamed windows: the manager hides each of them and lets go of
  //    its sender and its input subscription. Then the windows and their video sources, which
  //    no stream reads.
  // The panels that stay in the Hub hide and lose their video sender; the Visualizer closes such
  // a panel when the next session does not reattach it in time, and a close can crash it.
  if (panel_manager_ &&
    panel_manager_->close_mode() != qar_qt_streaming::PanelCloseMode::Destroy)
  {
    const auto snapshot = panel_manager_->diagnostics();
    const std::size_t held = static_cast<std::size_t>(snapshot.panel_count) +
      panel_manager_->replaced_panel_count();
    const std::size_t closed_in_ar = snapshot.ar_closed_panels;
    if (held > closed_in_ar) {
      appendLog(QString::fromStdString(panels_losing_stream_text(held - closed_in_ar)));
    }
  }
  panel_manager_.reset();
  panel_sender_factory_.reset();
  panel_input_source_.reset();
  video_regions_.clear();
  video_panels_.clear();
  streamed_panels_.clear();
  stream_scale_.clear();
  stream_pose_.clear();
  for (auto & connection : dock_close_connections_) {
    QObject::disconnect(connection.second);
  }
  dock_close_connections_.clear();
  visibility_requests_.clear();
  control_commands_.clear();
  control_toggles_.clear();

  url_panel_factory_.reset();

  // 3. The render senders of the 3D streams, and the simulated factory back in their place.
  if (manager_) {
    manager_->set_streaming_active(false);
    for (const QarPeerId & id : live_peers_) {
      manager_->destroy_stream(id);
      if (qar_factory_) {
        qar_factory_->forget(id);
      }
    }
    if (mock_factory_) {
      manager_->set_sender_factory(mock_factory_);
    }
  }
  live_peers_.clear();
  remade_stream_peers_.clear();
  sender_factory_ = mock_factory_;
  invites_in_flight_ = 0;

  // 4. The gesture subscription of the app volume.
  spatial_gesture_source_.reset();
  spatial_subscription_attempted_ = false;

  // 5. The render factory lets go of the volume; the owner then takes the session back. The gate
  // of the GPU progress watch goes with the factory.
  if (qar_factory_) {
    qar_factory_->detach();
    qar_factory_.reset();
  }
  wireGpuGate();

  if (update_ui) {
    refreshStreamablePanels();
    updateArPanelStatus();
    refreshExposureList();
  }
  ar_control_dirty_ = true;
  ar_control_status_dirty_ = true;
  // The hides and detaches above were queued for the owner's thread, which runs them before it
  // releases the session.
  const std::size_t queued_tasks =
    session_owner_ ? session_owner_->task_stats().queued : std::size_t{0};
  appendLog(
    QString("QarOS: %1 session task(s) queued; the owner runs them before it releases the "
      "session (%2 ms on this thread). AR panels are hidden in the Hub; start them again with "
      "'Stream to AR' after the next connect.")
    .arg(static_cast<qulonglong>(queued_tasks))
    .arg(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - started).count()));
}

std::string QarStreamingPanel::panelCommonName(const std::string & key) const
{
  return qar_ar_core::make_panel_common_name(key, name_scope_);
}

void QarStreamingPanel::appendToView(const QString & line) const
{
  if (diagnostics_view_ != nullptr) {
    diagnostics_view_->appendPlainText(
      QDateTime::currentDateTime().toString("HH:mm:ss.zzz ") + line);
  }
}

void QarStreamingPanel::onCancelConnect()
{
  if (!session_owner_) {
    return;
  }
  if (connection_phase_ == ConnectionPhase::Reconnecting) {
    // "Join again": the Hub does not answer, so the session is given up, released and joined
    // again without waiting for the owner's own limit.
    appendLog("QarOS: giving the session up and joining the Hub again.");
    session_owner_->declare_lost("the person asked to join again");
    return;
  }
  if (connection_phase_ == ConnectionPhase::Lost || session_owner_->rejoin_info().automatic) {
    // "Stop rejoining": the owner ends the automatic rejoin and the state becomes idle.
    appendLog("QarOS: stopping the automatic rejoin.");
  } else {
    appendLog("QarOS: cancelling the join.");
  }
  session_owner_->cancel();
}

bool QarStreamingPanel::streamingPaused() const
{
  return live_stream_mode_ && !live_connected_ && qar_factory_ && !attach_pending_ &&
         (connection_phase_ == ConnectionPhase::Running ||
         connection_phase_ == ConnectionPhase::Reconnecting);
}

ConnectionInput QarStreamingPanel::connectionInput() const
{
  ConnectionInput input;
  input.phase = live_stream_mode_ ? connection_phase_ : ConnectionPhase::Preview;
  input.program_name =
    QFileInfo(QCoreApplication::applicationFilePath()).fileName().toStdString();
  if (input.program_name.empty()) {
    input.program_name = "rviz2.exe";
  }
  input.streaming_paused = streamingPaused();
  input.attaching = attach_pending_;
  if (session_owner_) {
    const std::vector<qar_qar_adapter::TargetInfo> targets = session_owner_->targets();
    input.target_count = targets.size();
    for (const qar_qar_adapter::TargetInfo & target : targets) {
      input.served_count += target.served ? 1U : 0U;
    }
  }
  if (input.phase == ConnectionPhase::WaitingForApproval) {
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - approval_started_).count();
    input.approval_seconds_left = std::max(0, approval_timeout_s_ - static_cast<int>(elapsed));
  }
  input.failure_message = owner_failure_message_;
  input.invite_in_flight = invites_in_flight_ > 0;
  if (session_owner_) {
    if (input.phase == ConnectionPhase::Reconnecting) {
      const int silent_ms = session_owner_->health().silent_for_ms;
      input.hub_silent_s = silent_ms >= 0 ? silent_ms / 1000 : -1;
    }
    if (input.phase == ConnectionPhase::Lost ||
      input.phase == ConnectionPhase::WaitingForApproval)
    {
      const qar_qar_adapter::RejoinInfo rejoin = session_owner_->rejoin_info();
      input.auto_rejoin = rejoin.automatic;
      input.rejoin_prompt_open = rejoin.prompt_open;
      if (rejoin.next_in_ms >= 0) {
        // The owner waits: the text names the attempt that comes next.
        input.rejoin_attempt = rejoin.attempt + 1;
        input.rejoin_in_s = (rejoin.next_in_ms + 999) / 1000;
      } else {
        input.rejoin_attempt = rejoin.attempt;
        input.rejoin_in_s = -1;
      }
      input.releasing = input.phase == ConnectionPhase::Lost && rejoin.attempt == 0 &&
        rejoin.next_in_ms < 0;
    }
  }
  if (input.phase == ConnectionPhase::Running) {
    input.degraded_text = stream_tracker_.degraded_text(steadySeconds());
  }
  return input;
}

void QarStreamingPanel::refreshConnectionView()
{
  if (hub_widget_ == nullptr) {
    return;
  }
  ConnectionView view = make_connection_view(connectionInput());
  if (connect_waits_for_owner_) {
    // A Connect click waits for the owner of a deleted panel to end (tickConnectWait()).
    view.state_text = QStringLiteral("Waiting for the previous QarOS session to end (%1 s)")
      .arg(std::max(0, connect_wait_shown_s_)).toStdString();
  }
  hub_widget_->apply(view);
  if (HubConnectionWidget * const copy_hub = copyHubWidget()) {
    copy_hub->apply(view);
  }
  if (add_peer_button_ != nullptr) {
    add_peer_button_->setEnabled(view.invite_enabled);
    add_peer_button_->setToolTip(QString::fromStdString(view.invite_tooltip));
    const QString text = invites_in_flight_ > 0 ? QStringLiteral("Inviting...")
                                                : QStringLiteral("Invite peer");
    if (add_peer_button_->text() != text) {
      add_peer_button_->setText(text);
    }
  }
  if (live_stream_mode_ && runtime_state_label_ != nullptr) {
    // The status strip says what the State line says.
    runtime_state_label_->setFullText(QString::fromStdString(view.state_text));
    switch (connection_phase_) {
      case ConnectionPhase::Running:
        runtime_state_label_->setStyleSheet(
          streamingPaused() ? "font-weight: bold; color: #d35400;" :
          "font-weight: bold; color: #27ae60;");
        break;
      case ConnectionPhase::Failed:
        runtime_state_label_->setStyleSheet("font-weight: bold; color: #c0392b;");
        break;
      case ConnectionPhase::Idle:
      case ConnectionPhase::Preview:
        runtime_state_label_->setStyleSheet("font-weight: bold;");
        break;
      case ConnectionPhase::Loading:
      case ConnectionPhase::WaitingForApproval:
      case ConnectionPhase::Reconnecting:
      case ConnectionPhase::Lost:
      case ConnectionPhase::Stopping:
        runtime_state_label_->setStyleSheet("font-weight: bold; color: #d35400;");
        break;
    }
  }
}

void QarStreamingPanel::refreshTargetList()
{
  if (hub_widget_ == nullptr) {
    return;
  }
  std::vector<HubTargetRow> rows;
  const bool joined = connection_phase_ == ConnectionPhase::Running ||
    connection_phase_ == ConnectionPhase::Reconnecting;
  if (session_owner_ && joined) {
    for (const qar_qar_adapter::TargetInfo & target : session_owner_->targets()) {
      HubTargetRow row;
      if (!target.device_name.empty()) {
        row.name = target.device_name;
      } else if (!target.display_name.empty()) {
        row.name = target.display_name;
      } else {
        row.name = qar_ogre_streaming::peer_id_to_hex(target.id).substr(0, 8);
      }
      row.category = categoryWords(target.category);
      row.presence = presenceWords(target.presence);
      row.served = target.served;
      row.not_served_reason = target.not_served_reason;
      rows.push_back(std::move(row));
    }
  }
  hub_widget_->set_targets(rows);
  if (HubConnectionWidget * const copy_hub = copyHubWidget()) {
    copy_hub->set_targets(rows);
  }
}

void QarStreamingPanel::startArControlPage(bool live)
{
  if (!setting_bool(effective_settings_, settings_key::kArControlPanel)) {
    appendLog(
      "AR CONTROL PANEL: not created - the setting \"Show the AR control panel when "
      "connecting\" is off");
    refreshArControlStatus(true);
    return;
  }
  const QString error = ensureArControlPage();
  if (!error.isEmpty()) {
    ar_control_page_error_ = error;
    setLastError("AR control panel: " + error);
    appendLog("AR CONTROL PANEL: not created - " + error);
    refreshArControlStatus(true);
    return;
  }
  ar_control_page_error_.clear();
  if (live) {
    // The placement policy starts counting its wait from here; a second call is ignored.
    control_policy_.session_started(steadySeconds());
  }
  refreshArControlStatus(true);
}

void QarStreamingPanel::onStopQar()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: stop QarOS");
  // An AR panel whose dock is still being fitted is not started after the session has been
  // stopped.
  cancelPendingDockStarts(
    live_stream_mode_ && live_connected_ ? QStringLiteral("streaming paused")
                                         : QStringLiteral("the Qar runtime was stopped"));

  // LIVE: "Disconnect (pause)" pauses streaming. The QAROS session, the render factory, the panel
  // manager with the streamed windows, the URL panels and the AR control panel stay as they are;
  // "Connect to QarOS" resumes at once. Everything built on the session is released only when
  // the session ends on its own or when RViz closes the panel.
  if (live_stream_mode_) {
    if (session_owner_ &&
      (connection_phase_ == ConnectionPhase::Lost || session_owner_->rejoin_info().automatic))
    {
      // The owner joins the Hub again by itself: pausing ends that. The state becomes idle and
      // "Connect to QarOS" starts a join.
      appendLog("QarOS: stopping the automatic rejoin.");
      paused_by_person_ = false;
      session_owner_->cancel();
      return;
    }
    if (attach_pending_) {
      // Stopped while the app volume is being made: the factory lets go and the session is given
      // back, as after a failed attach.
      appendLog("QarOS: the connect was stopped while the session was being set up.");
      attach_pending_ = false;
      if (qar_factory_) {
        qar_factory_->detach();
        qar_factory_.reset();
      }
      wireGpuGate();
      if (session_owner_) {
        session_owner_->disconnect();
      }
      updateRuntimeStateLabel();
      return;
    }
    if (live_connected_) {
      if (manager_) {
        manager_->set_streaming_active(false);
      }
      live_connected_ = false;
      qar_running_ = false;
      paused_by_person_ = true;
      panels_to_restore_.clear();
      updateRuntimeStateLabel();
      appendLog("QarOS: streaming paused (session kept open).");
    }
    return;
  }

  qar_running_ = false;
  if (manager_) {
    manager_->set_streaming_active(false);
  }
  updateRuntimeStateLabel();
  appendLog("Qar runtime STOPPED.");
}

void QarStreamingPanel::onInvitePeer()
{
  // "Invite peer" asks the Hub of this PC to start the app of a real device. The button is
  // enabled only while connected; a simulated peer has its own button
  // (onAddSimulatedPeer()), so this one never adds one by mistake.
  if (!live_stream_mode_ || !live_connected_ || !session_owner_) {
    setLastError("Invite peer: not connected to QarOS.");
    return;
  }
  inviteSelectedPeer();
}

void QarStreamingPanel::onAddSimulatedPeer()
{
  addMockPeerInternal(nullptr);
}

void QarStreamingPanel::inviteSelectedPeer()
{
  if (!session_owner_) {
    setLastError("Invite peer: not connected to QarOS.");
    return;
  }
  const QString kind_text = (peer_kind_combo_ != nullptr)
    ? peer_kind_combo_->currentData().toString() : QString("hololens");
  const qar_qar_adapter::DeviceKind kind = kind_text == QLatin1String("headset")
    ? qar_qar_adapter::DeviceKind::kHeadset : qar_qar_adapter::DeviceKind::kHoloLens;
  const QString host = (peer_hostname_edit_ != nullptr)
    ? peer_hostname_edit_->text().trimmed() : QString();
  if (host.isEmpty()) {
    setLastError(
      "Invite peer: type the host name or address of the device in the field next to the "
      "device selector.");
    return;
  }

  // The call returns at once: the Hub's answer arrives as an event of the session owner, and the
  // button reads "Inviting..." until then.
  const std::string refusal = session_owner_->invite_device(kind, host.toStdString());
  if (!refusal.empty()) {
    setLastError(QString("Invite %1 failed: %2").arg(kind_text, QString::fromStdString(refusal)));
    return;
  }
  clearLastError();
  ++invites_in_flight_;
  appendLog(
    QString("LIVE: inviting %1 '%2'; the Hub's answer follows.").arg(kind_text, host));
  refreshConnectionView();
}

qar_ogre_streaming::SceneLightingConfig QarStreamingPanel::buildSceneLightingConfig() const
{
  using qar_ogre_streaming::SceneLightingMode;
  qar_ogre_streaming::SceneLightingConfig cfg;

  // Default OFF outside live mode: the offline preview and the scripted captures keep
  // RViz's own lighting. LIVE mode defaults to BOTH: the omnipresent directional rig
  // leaves no surface unlit, and a modest light at each peer's own head keeps what
  // that peer looks at well lit (a single static point light leaves far sides and
  // undersides dark).
  cfg.mode = live_stream_mode_
    ? SceneLightingMode::kOmniAndPerPeer : SceneLightingMode::kOff;
  const QString mode_env = qEnvironmentVariable("QAR_SCENE_LIGHT").trimmed();
  if (!mode_env.isEmpty()) {
    SceneLightingMode parsed = cfg.mode;
    if (qar_ogre_streaming::parse_scene_lighting_mode(mode_env.toStdString(), parsed)) {
      cfg.mode = parsed;
    }
    // An unparseable value keeps the default; the effective mode is logged by the
    // caller either way, so a typo shows up there rather than silently changing modes.
  }

  // Suppress RViz's camera-tracking headlight ("MainDirectional", created in
  // rviz_rendering::RenderWindowImpl::initialize and re-aimed every frame by
  // VisualizationManager::update). Adding lights alone only SOFTENS the reported
  // symptom — the headlight has to go for it to stop swimming. Restored on stop.
  // QAR_SCENE_LIGHT_HEADLIGHT=keep leaves RViz's own view lit exactly as before.
  const QString headlight = qEnvironmentVariable("QAR_SCENE_LIGHT_HEADLIGHT")
    .trimmed().toLower();
  const bool keep_headlight = (headlight == "keep" || headlight == "on" ||
    cfg.mode == SceneLightingMode::kOff);
  cfg.suppress_light_name = keep_headlight ? std::string() : std::string("MainDirectional");

  auto env_float = [](const char * name, float fallback) {
      const QString v = qEnvironmentVariable(name).trimmed();
      if (v.isEmpty()) { return fallback; }
      bool ok = false;
      const float parsed = v.toFloat(&ok);
      return ok ? parsed : fallback;
    };
  auto env_grey = [](const char * name, qar_ogre_streaming::Rgb fallback) {
      // One number sets all three channels — enough for the fill/ambient tuning this
      // needs, without inventing a colour-triple syntax nobody will remember.
      const QString v = qEnvironmentVariable(name).trimmed();
      if (v.isEmpty()) { return fallback; }
      bool ok = false;
      const float g = v.toFloat(&ok);
      return ok ? qar_ogre_streaming::Rgb{g, g, g} : fallback;
    };

  cfg.ambient = env_grey("QAR_SCENE_LIGHT_AMBIENT", cfg.ambient);
  cfg.key_diffuse = env_grey("QAR_SCENE_LIGHT_INTENSITY", cfg.key_diffuse);
  // 1.0 makes the rig perfectly uniform (and shapeless); 0 lights only from above.
  cfg.fill_ratio = env_float("QAR_SCENE_LIGHT_FILL", cfg.fill_ratio);
  cfg.peer_diffuse = env_grey("QAR_SCENE_LIGHT_PEER", cfg.peer_diffuse);
  cfg.attenuation_range = env_float("QAR_SCENE_LIGHT_RANGE", cfg.attenuation_range);
  return cfg;
}

void QarStreamingPanel::onRemovePeer()
{
  QarPeerId id{};
  if (selectedPeerId(id)) {
    removePeerInternal(id);
  } else {
    setLastError("Remove peer: no peer selected.");
  }
}

void QarStreamingPanel::onStartStream()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: start stream");
  QarPeerId id{};
  if (selectedPeerId(id)) {
    startStreamInternal(id);
  } else {
    setLastError("Start stream: no peer selected.");
  }
}

void QarStreamingPanel::onStopStream()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: stop stream");
  QarPeerId id{};
  if (selectedPeerId(id)) {
    stopStreamInternal(id);
  } else {
    setLastError("Stop stream: no peer selected.");
  }
}

void QarStreamingPanel::onRefreshDiagnostics()
{
  refreshContextStatus();
  updateArPanelStatus();
  if (manager_) {
    const auto snap = manager_->diagnostics_snapshot();
    appendLog(
      QString(
        "Diagnostics: streaming=%1 streams=%2 render_ticks=%3 batches=%4 "
        "batch_last=%5ms batch_avg=%6ms served=%7 skipped=%8 budget_skips=%9")
      .arg(snap.streaming_active ? "true" : "false")
      .arg(snap.stream_count)
      .arg(static_cast<qulonglong>(stereo_render_ticks_))
      .arg(static_cast<qulonglong>(snap.batches_rendered))
      .arg(snap.last_batch_ms, 0, 'f', 2)
      .arg(snap.avg_batch_ms, 0, 'f', 2)
      .arg(snap.last_batch_streams_served)
      .arg(snap.last_batch_streams_skipped)
      .arg(static_cast<qulonglong>(snap.budget_skipped_frames)));
    // Per-stream (per-peer) live diagnostics: frames, per-eye + total timing,
    // derived achieved FPS, and this peer's current head pose (independent view).
    for (const auto & sd : snap.streams) {
      QString line = QString(
        "  peer %1 [%2x%3 @%4fps] submitted=%5 skipped=%6 fps=%7 "
        "L=%8ms R=%9ms total=%10ms avg=%11ms")
        .arg(QString::fromStdString(sd.peer_id_hex).left(8))
        .arg(sd.width).arg(sd.height).arg(sd.max_fps)
        .arg(static_cast<qulonglong>(sd.frames_submitted))
        .arg(static_cast<qulonglong>(sd.frames_skipped))
        .arg(sd.achieved_fps, 0, 'f', 1)
        .arg(sd.last_left_render_ms, 0, 'f', 2)
        .arg(sd.last_right_render_ms, 0, 'f', 2)
        .arg(sd.last_render_ms, 0, 'f', 2)
        .arg(sd.avg_render_ms, 0, 'f', 2);
      // Per-peer head pose from that peer's own (phase-offset) source => the views
      // are provably independent. Match the source by peer-id hex.
      std::shared_ptr<const qar_ogre_streaming::MockQarFrameInfoSource> src;
      if (mock_factory_) {
        for (const auto & ps : mock_factory_->sources()) {
          if (qar_ogre_streaming::peer_id_to_hex(ps.peer_id) == sd.peer_id_hex) {
            src = ps.source;
            break;
          }
        }
      }
      if (src && sd.frames_submitted > 0) {
        const QarVector3 hp = src->head_position_at(sd.frames_submitted - 1);
        line += QString(" head=(%1,%2,%3)")
          .arg(hp.x, 0, 'f', 2).arg(hp.y, 0, 'f', 2).arg(hp.z, 0, 'f', 2);
      }
      appendLog(line);
    }
  } else {
    appendLog("Diagnostics: library manager not initialized.");
  }
}

// ---------------------------------------------------------------------------
// Test markers
// ---------------------------------------------------------------------------
QarStreamingPanel::TestMarkersSetup QarStreamingPanel::testMarkersSetup() const
{
  TestMarkersSetup setup;
  setup.python = qEnvironmentVariable(kTestMarkersPythonEnv).trimmed();
  setup.script = qEnvironmentVariable(kTestMarkersScriptEnv).trimmed();
  // What is missing, named so that the tool tip tells the operator what to fix.
  const auto missing = [](const char * variable, const QString & path) -> QString {
      if (path.isEmpty()) {
        return QString("%1 is not set").arg(QString::fromLatin1(variable));
      }
      if (!QFileInfo::exists(path)) {
        return QString("the file %1=%2 does not exist").arg(QString::fromLatin1(variable), path);
      }
      return QString();
    };
  QStringList problems;
  const QString python_problem = missing(kTestMarkersPythonEnv, setup.python);
  const QString script_problem = missing(kTestMarkersScriptEnv, setup.script);
  if (!python_problem.isEmpty()) {
    problems.append(python_problem);
  }
  if (!script_problem.isEmpty()) {
    problems.append(script_problem);
  }
  setup.problem = problems.join("; ");
  return setup;
}

void QarStreamingPanel::refreshTestMarkersUi()
{
  if (test_markers_button_ == nullptr) {
    return;
  }
  // The text of the button changes with the state; the size of the panel cannot follow it, because
  // the size hints of the panel are constants.
  if (test_markers_process_ != nullptr) {
    test_markers_button_->setText("Stop test markers");
    test_markers_button_->setEnabled(!test_markers_stop_requested_);
    test_markers_button_->setToolTip(
      test_markers_stop_requested_
      ? QString("The test markers are being stopped.")
      : QString("Stop the test marker publisher that this button started."));
    return;
  }
  const TestMarkersSetup setup = testMarkersSetup();
  test_markers_button_->setText("Start test markers");
  test_markers_button_->setEnabled(setup.problem.isEmpty());
  test_markers_button_->setToolTip(
    setup.problem.isEmpty()
    ? QString("Start the test marker publisher (%1 %2). What it prints goes to the log, one line "
      "a second at most. The button then stops it.").arg(setup.python, setup.script)
    : QString("Test markers are not available: %1. The launchers set both variables when they "
      "find python and the test marker script.").arg(setup.problem));
}

void QarStreamingPanel::onTestMarkersClicked()
{
  if (test_markers_process_ != nullptr) {
    stopTestMarkers();
  } else {
    startTestMarkers();
  }
}

void QarStreamingPanel::startTestMarkers()
{
  if (test_markers_process_ != nullptr) {
    return;
  }
  // The files are looked at again: they may be gone since the panel was built.
  const TestMarkersSetup setup = testMarkersSetup();
  if (!setup.problem.isEmpty()) {
    appendLog("TEST MARKERS: not started - " + setup.problem);
    refreshTestMarkersUi();
    return;
  }

  auto * process = new MarkerProcess(this);
  // One stream for the log: what the script writes to either output channel.
  process->setProcessChannelMode(QProcess::MergedChannels);
  // The environment of this process. Python writes to a pipe in blocks unless it is told not to,
  // and the lines would reach the log only when the script ends.
  QProcessEnvironment environment = QProcessEnvironment::systemEnvironment();
  environment.insert("PYTHONUNBUFFERED", "1");
  process->setProcessEnvironment(environment);

  // Nothing here waits: the process reports through signals, which run on the GUI thread between
  // two events. A handler ignores a process that is not the current one of this panel.
  connect(
    process, &QProcess::started, this,
    [this, setup]() {
      appendLog(QString("TEST MARKERS: started (%1 %2)").arg(setup.python, setup.script));
    });
  connect(
    process, &QProcess::readyReadStandardOutput, this, [this]() { drainTestMarkersOutput(false); });
  connect(
    process, &QProcess::errorOccurred, this,
    [this, process](QProcess::ProcessError error) {
      if (error != QProcess::FailedToStart || process != test_markers_process_) {
        return;  // a crash is reported by the finished signal
      }
      appendLog("TEST MARKERS: could not start (" + process->errorString() + ")");
      test_markers_process_ = nullptr;
      test_markers_stop_requested_ = false;
      QObject::disconnect(process, nullptr, this, nullptr);
      process->deleteLater();
      refreshTestMarkersUi();
    });
  connect(
    process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
    [this, process](int exit_code, QProcess::ExitStatus status) {
      if (process == test_markers_process_) {
        finishTestMarkers(exit_code, status == QProcess::CrashExit);
      }
    });

  test_markers_pending_.clear();
  test_markers_logged_at_ = std::chrono::steady_clock::time_point{};
  test_markers_held_back_ = 0;
  test_markers_held_back_total_ = 0;
  test_markers_stop_requested_ = false;
  test_markers_process_ = process;
  process->start(setup.python, QStringList{setup.script});
  refreshTestMarkersUi();
}

void QarStreamingPanel::stopTestMarkers()
{
  if (test_markers_process_ == nullptr || test_markers_stop_requested_) {
    return;
  }
  test_markers_stop_requested_ = true;
  // kill() asks the system to end the process and returns at once; finishTestMarkers() runs when
  // the event loop reports that it has ended. The button stays off until then.
  test_markers_process_->kill();
  refreshTestMarkersUi();
}

void QarStreamingPanel::drainTestMarkersOutput(bool final_read)
{
  if (test_markers_process_ == nullptr) {
    return;
  }
  test_markers_pending_ += test_markers_process_->readAllStandardOutput();
  int start = 0;
  for (int end = test_markers_pending_.indexOf('\n', start); end >= 0;
    end = test_markers_pending_.indexOf('\n', start))
  {
    logTestMarkersLine(test_markers_pending_.mid(start, end - start));
    start = end + 1;
  }
  test_markers_pending_.remove(0, start);
  // The end of the output, or a script that prints no line breaks at all: what is held is a line.
  if (!test_markers_pending_.isEmpty() &&
    (final_read || test_markers_pending_.size() > static_cast<int>(4 * kTestMarkersLineBytes)))
  {
    logTestMarkersLine(test_markers_pending_);
    test_markers_pending_.clear();
  }
}

void QarStreamingPanel::logTestMarkersLine(const QByteArray & raw)
{
  QByteArray line = raw;
  while (line.endsWith('\r') || line.endsWith(' ')) {
    line.chop(1);
  }
  if (line.isEmpty()) {
    return;
  }
  // At most one line a second reaches the log; the others are counted and the count is said with
  // the next line that is shown, and again when the process ends.
  const auto now = std::chrono::steady_clock::now();
  const bool none_yet = test_markers_logged_at_.time_since_epoch().count() == 0;
  if (!none_yet && now - test_markers_logged_at_ < std::chrono::seconds(1)) {
    ++test_markers_held_back_;
    ++test_markers_held_back_total_;
    return;
  }
  QString text = "TEST MARKERS: " + QString::fromLatin1(
    printableText(std::string(line.constData(), static_cast<std::size_t>(line.size())),
      kTestMarkersLineBytes).c_str());
  if (test_markers_held_back_ > 0) {
    text += QString(" (%1 more line(s) since the last one shown)").arg(test_markers_held_back_);
  }
  test_markers_held_back_ = 0;
  test_markers_logged_at_ = now;
  appendLog(text);
}

void QarStreamingPanel::finishTestMarkers(int exit_code, bool crashed)
{
  QProcess * process = test_markers_process_;
  if (process == nullptr) {
    return;
  }
  drainTestMarkersOutput(true);
  if (test_markers_held_back_total_ > 0) {
    appendLog(
      QString("TEST MARKERS: %1 output line(s) were not shown (at most one line a second is "
        "logged)").arg(test_markers_held_back_total_));
  }
  if (test_markers_stop_requested_) {
    appendLog("TEST MARKERS: stopped");
  } else {
    appendLog(
      QString("TEST MARKERS: exited with code %1%2")
      .arg(exit_code).arg(crashed ? QString(" (the process crashed)") : QString()));
  }
  test_markers_process_ = nullptr;
  test_markers_stop_requested_ = false;
  test_markers_pending_.clear();
  // It is over: nothing more is wanted from it, and it is freed once its own signal has returned.
  QObject::disconnect(process, nullptr, this, nullptr);
  process->deleteLater();
  refreshTestMarkersUi();
}

void QarStreamingPanel::releaseTestMarkersProcess()
{
  QProcess * process = test_markers_process_;
  test_markers_process_ = nullptr;
  test_markers_stop_requested_ = false;
  if (process == nullptr) {
    return;
  }
  // No signal of the process reaches this panel from here on.
  QObject::disconnect(process, nullptr, this, nullptr);
  if (process->state() != QProcess::NotRunning) {
    appendLog("TEST MARKERS: stopped (the panel is closing)");
    // ~QProcess waits for a process that it believes still runs, and the destructor of the panel
    // may not wait. So the process is killed (which returns at once) and the object is told that
    // it is over; the system finishes ending it by itself. The object cannot be left to outlive
    // the panel instead: its virtual table is in this plugin, which RViz may unload straight
    // after the panel is gone, and the event that reports the end of the process would then
    // call into code that has been unloaded.
    process->kill();
    static_cast<MarkerProcess *>(process)->markNotRunning();
  }
  delete process;
}

// ---------------------------------------------------------------------------
// Offscreen capture
// ---------------------------------------------------------------------------
void QarStreamingPanel::onCaptureOffscreenFrame()
{
  // Interactive capture: write to QAR_PANEL_AUTOCAPTURE (if set) else the CWD,
  // with a timestamped prefix.
  QString base = qEnvironmentVariable("QAR_PANEL_AUTOCAPTURE");
  if (base.isEmpty()) {
    const QString stamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    base = QDir(QDir::currentPath()).filePath("qar_offscreen_" + stamp);
  }
  QString summary;
  const bool ok = captureOffscreenToPrefix(base, summary);
  if (!ok) {
    setLastError("Offscreen capture failed: " + summary);
  } else {
    clearLastError();
  }
}

void QarStreamingPanel::runAutoCapture()
{
  const QString prefix = qEnvironmentVariable("QAR_PANEL_AUTOCAPTURE");
  appendLog("AUTOCAPTURE: running non-interactive offscreen capture sequence.");
  QString summary;
  const bool ok = captureOffscreenToPrefix(prefix, summary);
  appendLog(QString("AUTOCAPTURE result: %1 — %2").arg(ok ? "OK" : "FAIL").arg(summary));
  // Flush pending events, then quit RViz cleanly (scriptable).
  QTimer::singleShot(250, QCoreApplication::instance(), &QCoreApplication::quit);
}

bool QarStreamingPanel::captureOffscreenToPrefix(const QString & prefix, QString & summary)
{
  if (prefix.isEmpty()) {
    summary = "empty output prefix";
    return false;
  }
  if (!adapter_ || !adapter_->isValid()) {
    summary = "no valid DisplayContext / SceneManager";
    return false;
  }
  if (executor_ && !executor_->is_render_thread()) {
    // All Ogre/GL work must run on the render thread. Our call sites (button
    // click / QTimer) are already on it; refuse otherwise.
    summary = "capture must be invoked on the render thread";
    return false;
  }

  Ogre::SceneManager * sm = adapter_->getSceneManager();
  Ogre::Camera * src = adapter_->getViewCamera();
  if (src == nullptr) {
    summary = "no active RViz view camera (getViewManager()->getCurrent()->getCamera())";
    return false;
  }

  const RenderSettings s = currentSettings();

  if (!offscreen_rt_) {
    try {
      offscreen_rt_ =
        std::make_unique<qar_ogre_streaming::OgreStereoRenderTarget>(sm, "qar_offscreen");
    } catch (const std::exception & e) {
      summary = QString("render target ctor failed: %1").arg(e.what());
      return false;
    }
  }

  std::vector<std::uint8_t> rgba;
  std::vector<float> depth;
  std::uint32_t w = s.width;
  std::uint32_t h = s.height;

  bool ok = true;
  QString err;

  // --- All Ogre/GL work inside the RViz render lock -------------------------
  adapter_->lockRender();
  if (!offscreen_rt_->is_created()) {
    const auto r = offscreen_rt_->create(
      w, h, QAR_PIXEL_FORMAT_R8G8B8A8, QAR_PIXEL_FORMAT_D32_FLOAT, /*with_depth=*/true);
    if (!r.ok()) {
      ok = false;
      err = QString::fromStdString(r.message);
    }
  } else {
    const auto r = offscreen_rt_->resize(w, h);
    if (!r.ok()) {
      ok = false;
      err = QString::fromStdString(r.message);
    }
  }
  if (ok) {
    offscreen_rt_->cloneCameraFrom(src);
    const auto rr = offscreen_rt_->render();
    if (!rr.ok()) {
      ok = false;
      err = QString::fromStdString(rr.message);
    }
  }
  if (ok) {
    w = offscreen_rt_->width();
    h = offscreen_rt_->height();
    const auto cr = offscreen_rt_->readColorRgba(rgba);
    if (!cr.ok()) {
      ok = false;
      err = QString::fromStdString(cr.message);
    }
    const auto dr = offscreen_rt_->readDepthMetric(depth);
    if (!dr.ok()) {
      appendLog("AUTOCAPTURE: depth readback failed: " + QString::fromStdString(dr.message));
      depth.clear();
    }
  }
  adapter_->unlockRender();

  if (!ok) {
    summary = "offscreen render failed: " + err;
    return false;
  }

  // --- CPU-side PNG / raw dump (outside the render lock) --------------------
  QFileInfo fi(prefix);
  if (!fi.absolutePath().isEmpty()) {
    QDir().mkpath(fi.absolutePath());
  }
  const std::string color_path = (prefix + "_color.png").toStdString();
  const std::string depth_png_path = (prefix + "_depth.png").toStdString();
  const std::string depth_raw_path = (prefix + "_depth.f32").toStdString();

  const bool color_ok = writeColorPng(color_path, w, h, rgba);
  const bool depth_png_ok = !depth.empty() && writeDepthVisualizationPng(depth_png_path, w, h, depth);
  const bool depth_raw_ok = !depth.empty() && writeDepthRawF32(depth_raw_path, w, h, depth);
  const CaptureStats st = computeCaptureStats(w, h, rgba, depth);

  const bool content_ok = st.color_non_background_pixels > 0;
  const bool depth_ok = st.depth_nonzero_pixels > 0 && st.depth_max > st.depth_min;
  const bool overall = color_ok && content_ok && depth_ok;

  // Stats file for scriptable verification.
  QString report;
  QTextStream ts(&report);
  ts << "# Qar RViz2 offscreen capture\n";
  ts << "timestamp=" << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
  ts << "color_png=" << QString::fromStdString(color_path) << "\n";
  ts << "depth_png=" << QString::fromStdString(depth_png_path) << "\n";
  ts << "depth_raw=" << QString::fromStdString(depth_raw_path) << "\n";
  ts << "width=" << w << "\n";
  ts << "height=" << h << "\n";
  ts << "color_written=" << (color_ok ? "true" : "false") << "\n";
  ts << "depth_png_written=" << (depth_png_ok ? "true" : "false") << "\n";
  ts << "depth_raw_written=" << (depth_raw_ok ? "true" : "false") << "\n";
  ts << "color_content_pixels=" << static_cast<qulonglong>(st.color_non_background_pixels) << "\n";
  ts << "depth_nonzero_pixels=" << static_cast<qulonglong>(st.depth_nonzero_pixels) << "\n";
  ts << "depth_min=" << st.depth_min << "\n";
  ts << "depth_max=" << st.depth_max << "\n";
  ts << "overall_capture_pass=" << (overall ? "true" : "false") << "\n";
  ts.flush();

  QFile sf(prefix + "_capture.txt");
  if (sf.open(QIODevice::WriteOnly | QIODevice::Text)) {
    sf.write(report.toUtf8());
    sf.close();
  }

  summary = QString(
    "%1x%2 color_content_px=%3 depth_nonzero_px=%4 depth=[%5..%6]m pass=%7 -> %8")
    .arg(w).arg(h)
    .arg(static_cast<qulonglong>(st.color_non_background_pixels))
    .arg(static_cast<qulonglong>(st.depth_nonzero_pixels))
    .arg(st.depth_min, 0, 'f', 3).arg(st.depth_max, 0, 'f', 3)
    .arg(overall ? "true" : "false")
    .arg(QString::fromStdString(color_path));
  appendLog(summary);
  return overall;
}

// ---------------------------------------------------------------------------
// Single-peer stereo streaming
// ---------------------------------------------------------------------------
void QarStreamingPanel::rebuildFrameSource()
{
  if (!frame_source_) {
    return;
  }
  const RenderSettings s = currentSettings();
  qar_ogre_streaming::MockQarFrameInfoSource::Config cfg;  // library defaults (IPD 64 mm)
  cfg.aspect = (s.height > 0)
    ? static_cast<float>(s.width) / static_cast<float>(s.height) : cfg.aspect;
  // IPD is configurable (default 64 mm). The scripted stereo capture sets a wider
  // baseline via QAR_STEREO_IPD_M so the parallax is unmistakable to the eye;
  // the metadata always records the actual value used.
  bool ipd_ok = false;
  // Accept both '.' and ',' decimal separators (robust to the shell locale that
  // set the env var); QString::toDouble itself is C-locale only.
  QString ipd_str = qEnvironmentVariable("QAR_STEREO_IPD_M");
  ipd_str.replace(',', '.');
  const double ipd_env = ipd_str.toDouble(&ipd_ok);
  if (ipd_ok && ipd_env > 0.0) {
    cfg.ipd_metres = static_cast<float>(ipd_env);
  }
  frame_source_->set_config(cfg);
  // Push the same base config into the factory so every per-peer stream is built
  // from it (each peer offset in orbit phase for an independent view).
  if (mock_factory_) {
    mock_factory_->set_base_config(cfg);
  }
}

void QarStreamingPanel::driveLiveStreaming()
{
  if (!qar_factory_ || !manager_ || !adapter_ || !adapter_->isValid()) {
    return;
  }

  // 0) Latch the Ogre/WGL context while it is current on this thread. QAR needs it
  //    (QarStreamParamsOpenGlWgl) when a sender is created, but this tick is a QTimer
  //    slot that can land BETWEEN Ogre frames — so we capture opportunistically
  //    every tick and create_sender() uses the latched handles.
  stallStep("live: GL context");
  const bool gl_ready = qar_factory_->capture_gl_context();

  // 1) Open a stereo stream for every peer that requested one (the real QAR
  //    render-request path). create_stream() only bookkeeps; the scheduler lazily
  //    creates the Ogre eye targets under the render lock during render_tick().
  stallStep("live: new peers");
  // A Hub process that ended releases the 3D senders (they are listed as closed below), and the
  // requests of the peers wait until the new Hub process runs.
  if (session_owner_) {
    for (const std::string & text : qar_factory_->note_hub_process(session_owner_->hub_process())) {
      appendLog("QarOS: " + QString::fromStdString(text));
    }
  }
  qar_factory_->log_render_requests();
  std::vector<QarPeerId> new_peers;
  qar_factory_->poll_new_peer_requests(new_peers);
  const RenderSettings s = currentSettings();
  for (const QarPeerId & id : new_peers) {
    if (manager_->has_stream(id)) {
      continue;
    }
    qar_ogre_streaming::StereoStreamConfig sc;
    sc.peer_id = id;
    sc.width = s.width;
    sc.height = s.height;
    sc.max_fps = s.fps;
    const auto cr = manager_->create_stream(sc);
    if (cr.ok()) {
      if (auto * st = manager_->get_stream(id)) {
        st->set_active(true);
      }
      // The AR control panel is placed in front of every peer that has a render stream.
      live_peers_.push_back(id);
      remade_stream_peers_.stream_opened(id);
      appendLog(QString("LIVE: opened stream for peer %1")
        .arg(QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(id).substr(0, 10))));
    } else if (cr.status != qar_ogre_streaming::Status::AlreadyExists) {
      // Re-queue and retry next tick rather than dropping the peer. A null sender is
      // the NORMAL case for the first few ticks: sender creation is asynchronous
      // (qar_render_sender_create_async), so it reports "not yet" until the receiver
      // has finished negotiating. The other benign case is the startup race where
      // RViz has not drawn a frame yet, so no GL context could be chained.
      //
      // Deliberately not an error: the tick keeps running and the GUI thread is
      // never blocked waiting for the sender.
      qar_factory_->on_render_request(id);
      if (gl_ready && !live_sender_pending_logged_) {
        live_sender_pending_logged_ = true;
        appendLog("LIVE: sender creation in flight (async) — RViz stays responsive; "
          "the stream opens as soon as the peer completes negotiation.");
      }
    }
  }

  // 1b) The hidden Displays copy goes up once a peer has a 3D stream, and so do the AR panels
  //     that a lost session had open.
  stallStep("live: hidden displays and restore");
  startHiddenDisplaysWhenAPeerStreams();
  restorePanelsWhenAPeerStreams();

  // 2) Render + submit every active stream. The scheduler renders the LIVE RViz
  //    scene from each peer's head pose (begin_frame) and submits via the QAR C API.
  stallStep("3D render batch");
  const qar_ogre_streaming::Result res = manager_->render_tick();
  if (res.ok()) {
    ++stereo_render_ticks_;
    adapter_->queueRender();
  } else {
    const QString msg = QString::fromStdString(res.message);
    if (msg != last_error_text_) {
      setLastError("live render_tick: " + msg);
    }
  }

  // 3) Close streams the runtime closed (begin_frame reported STREAM_CLOSED).
  stallStep("live: closed peers");
  std::vector<QarPeerId> closed;
  qar_factory_->poll_closed_peers(closed);
  for (const QarPeerId & id : closed) {
    // A stream that closed while its target is still online and served is made again by
    // forget(): the AR panels of that peer stay shown. Only a target that left hides them.
    remade_stream_peers_.stream_closed(id, targetStaysOnline(id));
    manager_->destroy_stream(id);
    qar_factory_->forget(id);
    live_peers_.erase(
      std::remove_if(
        live_peers_.begin(), live_peers_.end(),
        [&id](const QarPeerId & tracked) {return qar_ogre_streaming::peer_id_equal(tracked, id);}),
      live_peers_.end());
    appendLog(QString("LIVE: closed stream for peer %1")
      .arg(QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(id).substr(0, 10))));
  }

}

void QarStreamingPanel::onRenderTick()
{
  // Zero-interval throttle (streaming tier with a tick below 1 ms, 0.1 ms by default): a
  // zero-interval QTimer fires as fast as the event loop is otherwise idle, which on
  // a quiet system is far more often than any real begin-frame wait could resolve.
  // Cap the actual tick body to at most once per throttle period (100us at 0.1 ms) so
  // heartbeat cadence, budget pacing, etc. all keep their designed effective rate
  // regardless of how often Qt calls in - and so a throttled call is the cheapest possible
  // no-op: one steady_clock read, one comparison, no logging, no allocation. Ticks at 1 ms
  // and above, and the idle tier, are paced by Qt::PreciseTimer itself and are all admitted.
  if (!tick_throttle_.admit(std::chrono::steady_clock::now())) {
    return;
  }

  // Tick accounting runs FIRST, ahead of every early-out: the heartbeat has to
  // record that the Qt timer is still being served even when there is nothing to
  // render, and the inter-tick gap is what exposes a GUI-thread stall after the
  // fact. Measuring only inside the streaming path would go quiet during exactly
  // the states we most need to tell apart (idle vs. blocked).
  const StallTickScope stall_scope(stall_watchdog_.get());
  const auto tick_now = std::chrono::steady_clock::now();
  ++render_timer_fires_;
  if (tick_gap_valid_) {
    const double gap_ms =
      std::chrono::duration<double, std::milli>(tick_now - tick_last_).count();
    if (gap_ms > tick_max_gap_ms_) {
      tick_max_gap_ms_ = gap_ms;
      // The wall-clock time at which the gap began; the heartbeat prints it behind the length.
      tick_max_gap_began_ = std::chrono::system_clock::now() -
        std::chrono::duration_cast<std::chrono::system_clock::duration>(
        std::chrono::duration<double, std::milli>(gap_ms));
    }
    if (gap_ms > gui_gap_record_ms(tick_timer_period_ms_) && gui_gap_timing_) {
      // A stall of the Qt thread, with absolute (epoch) bounds so it lines up with the
      // stage CSVs. One queued row; the clock is read only on the rare gap.
      const std::int64_t end_us = qar_ar_core::timing_epoch_us();
      gui_gap_timing_->append({
          end_us - static_cast<std::int64_t>(gap_ms * 1000.0), end_us,
          static_cast<std::int64_t>(gap_ms * 1000.0)});
    }
  }
  tick_last_ = tick_now;
  tick_gap_valid_ = true;
  // The last thing every tick does, after every early return below: look at what is streamed and
  // set the speed of the tick. The tick that creates the first stream is the one that switches.
  const AtScopeEnd tier_check([this, tick_now] {checkTickTier(tick_now);});
  stallStep("heartbeat");
  emitHeartbeat();
  mirrorStallReport();

  // AR input is pumped from a POSTED event, never from inside this timer
  // handler: a click that opens a modal dialog spins a nested event loop, and
  // Qt will not re-enter a timer whose handler is still on the stack — which is
  // exactly how the whole stream would freeze for as long as a dialog opened by an
  // AR tap on "Add" stays open. See scheduleArPanelInputPump().
  stallStep("AR panel input pump");
  scheduleArPanelInputPump();

  // The state of the join to the QAROS Hub: the events of the session owner, the lines of its
  // log, a release that a click asked for. Before the early-outs below, because the join goes on
  // whatever state the 3D path is in. Nothing here waits for QAROS.
  if (live_stream_mode_) {
    stallStep("session owner poll");
    pollSessionOwner();
    tickConnectWait();
  }

  // AR GUI panels run BEFORE the early-outs below: they are independent of the
  // Ogre scene path (a widget capture needs no DisplayContext and no peer), and
  // they are paced by their own per-panel FPS cap, so an idle 3D stream must not
  // stop them.
  stallStep("AR panels");
  tickArPanels();
  // Same reasoning for the generated AR panels: they need no DisplayContext and
  // no peer, they are paced per panel, and the ROS bridges' timeout tick must
  // keep running whether or not the 3D path has anything to do.
  stallStep("AR tool panels");
  restoreArToolsStep();
  tickArToolPanels();
  // The docks of RViz's window: a panel that comes or goes reaches the desktop's list and the
  // AR control page. A walk over a few dozen objects, at most every 500 ms.
  stallStep("dock census");
  pollDockCensus(tick_now, /*force=*/false);
  // And for the AR control panel: its page and its commands need no peer, and every QarOS
  // call it makes belongs on this tick, not on a click or on a control event.
  stallStep("AR control panel");
  tickArControlPanel();
  // The Topics panel: its page, its tabs and the TF tree. Every QarOS call of it is queued for
  // the owner's thread here, never made from a click or from a control event.
  stallStep("Topics panel");
  restoreTopicsLayoutStep(tick_now);
  tickTopicsPanel(tick_now);
  // Same again for spatial picks: they arrive on the QarOS gesture thread, are
  // drained here on the Qt thread, and need neither a DisplayContext nor a peer.
  stallStep("spatial interaction");
  tickSpatialInteraction();
  // Floor plane: re-sync against the display tree regardless of streaming
  // state, same reasoning as the three ticks above — it tracks the Grid
  // display's own properties, not anything peer/stream related. Cheap (see
  // GridFloorPlaneManager::sync()'s own comment); null when disabled via
  // QAR_PANEL_FLOOR_PLANE=off or construction failed.
  if (floor_plane_) {
    stallStep("floor plane");
    floor_plane_->sync();
  }

  if (!manager_ || !adapter_ || !adapter_->isValid()) {
    return;
  }
  if (live_stream_mode_) {
    if (live_connected_) {
      // Both of these call into QAR, so they belong on this thread, not on the
      // ROS executor that delivered the fix.
      stallStep("geo fix");
      applyPendingGeoFix();
      driveLiveStreaming();
    }
    return;
  }
  if (!manager_->streaming_active()) {
    return;
  }
  // Batched multi-peer render on the Qt render thread. The scheduler collects the
  // streams due this tick (FPS + time budget), then renders them ALL inside ONE
  // DisplayContext render lock (via render_lock_) so every peer samples the same
  // scene snapshot. Callbacks never render — only this tick.
  stallStep("3D render batch");
  const qar_ogre_streaming::Result res = manager_->render_tick();
  if (res.ok()) {
    ++stereo_render_ticks_;
    adapter_->queueRender();
  } else {
    const QString msg = QString::fromStdString(res.message);
    if (msg != last_error_text_) {
      setLastError("render_tick: " + msg);
    }
  }
}

void QarStreamingPanel::applyTickPeriodMs(double ms, bool from_environment)
{
  if (render_timer_ == nullptr) {
    return;
  }
  configured_tick_ms_ = ms;
  // The period the timer runs at is the one of the tier: the configured period while a stream
  // exists, the idle period otherwise. A forced application stops, reconfigures and restarts the
  // timer, never leaving it running with a stale interval (a queued timeout of the OLD period
  // could otherwise still land after the start).
  applyTickTier(desiredTickTier(), /*force=*/true);

  if (manager_) {
    manager_->set_tick_ms(ms);  // informational only; see set_tick_ms doc comment
  }
  appendLog(QString("Render tick: %1 ms (%2)")
    .arg(ms)
    .arg(from_environment ? QStringLiteral("QAR_PANEL_TICK_MS") : QStringLiteral("default")));
}

TickTier QarStreamingPanel::desiredTickTier() const
{
  TickDemand demand;
  demand.live_mode = live_stream_mode_;
  demand.live_connected = live_connected_;
  demand.preview_streaming = !live_stream_mode_ && manager_ && manager_->streaming_active();
  demand.scripted_driver = scripted_driver_;
  demand.streams_3d = manager_ ? manager_->stream_count() : 0;
  if (panel_manager_) {
    // A parked panel keeps its stream but sends nothing, so it does not hold the streaming tier.
    const std::size_t kept = panel_manager_->panel_keys().size();
    const std::size_t parked = panel_manager_->parked_panel_keys().size();
    demand.ar_panel_streams = kept > parked ? kept - parked : 0;
  }
  return tick_tier_for(demand);
}

void QarStreamingPanel::applyTickTier(TickTier tier, bool force)
{
  if (render_timer_ == nullptr || (!force && tier == tick_tier_)) {
    return;
  }
  const TickTimerPlan plan = tick_timer_plan(tier, configured_tick_ms_);
  tick_tier_ = tier;
  tick_timer_period_ms_ = plan.period_ms;
  tick_throttle_.configure(plan);
  // The limit of the watchdog is the larger of 3 s and four periods: 3 s in both tiers.
  if (stall_watchdog_) {
    stall_watchdog_->set_tick_period_ms(plan.period_ms);
  }
  // A switch from inside the tick changes the interval of the running timer; a timer that a
  // scripted run stopped stays stopped.
  apply_tick_plan(*render_timer_, plan, force);
  // The gap across a switch is a change of period, not a stall of the Qt thread.
  tick_gap_valid_ = false;
  if (tier == TickTier::kIdle) {
    appendLog(QString("Render tick: idle, every %1 ms (nothing to stream)").arg(plan.period_ms));
  } else {
    appendLog(QString("Render tick: streaming, %1 ms").arg(plan.period_ms));
  }
}

void QarStreamingPanel::checkTickTier(std::chrono::steady_clock::time_point tick_now)
{
  // The idle tier looks at every tick (every 50 ms); the streaming tier at most every 50 ms,
  // because it ticks up to ten thousand times a second and the look reads both managers.
  if (tick_tier_ == TickTier::kStreaming &&
    tick_now - tier_checked_ < std::chrono::milliseconds(static_cast<int>(kIdleTickMs)))
  {
    return;
  }
  tier_checked_ = tick_now;
  applyTickTier(desiredTickTier(), /*force=*/false);
}

void QarStreamingPanel::onPrimeCheckboxToggled(bool checked)
{
  if (manager_) {
    manager_->set_prime_enabled(checked);
  }
  appendLog(QString("Prime next frame: %1").arg(checked ? "ON" : "OFF"));
}

bool QarStreamingPanel::renderActiveStreamsOnce()
{
  if (!manager_ || !adapter_ || !adapter_->isValid()) {
    return false;
  }
  if (executor_ && !executor_->is_render_thread()) {
    return false;  // never touch Ogre off the render thread
  }

  bool any_rendered = false;
  QString err;
  adapter_->lockRender();
  for (const RvizPeerEntry & entry : peer_model_.peers()) {
    if (!entry.streaming) {
      continue;
    }
    auto * stream = manager_->get_stream(entry.id);
    if (stream == nullptr || !stream->active()) {
      continue;
    }
    if (!stream->targets_ready()) {
      const auto ir = stream->initialize_targets();
      if (!ir.ok()) {
        err = QString::fromStdString(ir.message);
        continue;
      }
    }
    const auto rr = stream->render_and_submit();
    if (!rr.ok()) {
      err = QString::fromStdString(rr.message);
      continue;
    }
    any_rendered = true;
  }
  adapter_->unlockRender();

  if (any_rendered) {
    ++stereo_render_ticks_;
    adapter_->queueRender();
  }
  // Surface render errors only when the message changes (avoid per-tick spam).
  if (!err.isEmpty() && err != last_error_text_) {
    setLastError("stereo render: " + err);
  }
  return any_rendered;
}

bool QarStreamingPanel::captureStereoPair(
  const QarPeerId & peer_id, const QString & prefix, QString & summary)
{
  if (prefix.isEmpty()) {
    summary = "empty output prefix";
    return false;
  }
  if (!manager_ || !adapter_ || !adapter_->isValid()) {
    summary = "no valid manager / DisplayContext";
    return false;
  }
  if (executor_ && !executor_->is_render_thread()) {
    summary = "stereo capture must be invoked on the render thread";
    return false;
  }
  auto * stream = manager_->get_stream(peer_id);
  if (stream == nullptr) {
    summary = "no stream for peer";
    return false;
  }

  std::vector<std::uint8_t> l_rgba;
  std::vector<std::uint8_t> r_rgba;
  std::vector<float> l_depth;
  std::vector<float> r_depth;
  std::uint32_t w = 0;
  std::uint32_t h = 0;
  bool ok = true;
  QString err;

  adapter_->lockRender();
  if (!stream->targets_ready()) {
    const auto ir = stream->initialize_targets();
    if (!ir.ok()) {
      ok = false;
      err = QString::fromStdString(ir.message);
    }
  }
  qar_ogre_streaming::OgreStereoRenderTarget * lt =
    ok ? stream->left_target() : nullptr;
  qar_ogre_streaming::OgreStereoRenderTarget * rt =
    ok ? stream->right_target() : nullptr;
  if (ok && lt != nullptr && rt != nullptr && lt->is_created() && rt->is_created()) {
    w = lt->width();
    h = lt->height();
    lt->readColorRgba(l_rgba);
    lt->readDepthMetric(l_depth);
    rt->readColorRgba(r_rgba);
    rt->readDepthMetric(r_depth);
  } else if (ok) {
    ok = false;
    err = "eye targets not created (render at least one frame first)";
  }
  adapter_->unlockRender();

  if (!ok) {
    summary = "stereo readback failed: " + err;
    return false;
  }

  // --- CPU-side PNG / raw dump + metadata (outside the render lock) ----------
  QFileInfo fi(prefix);
  if (!fi.absolutePath().isEmpty()) {
    QDir().mkpath(fi.absolutePath());
  }
  const bool lc = writeColorPng((prefix + "_left_color.png").toStdString(), w, h, l_rgba);
  const bool rc = writeColorPng((prefix + "_right_color.png").toStdString(), w, h, r_rgba);
  writeDepthVisualizationPng((prefix + "_left_depth.png").toStdString(), w, h, l_depth);
  writeDepthVisualizationPng((prefix + "_right_depth.png").toStdString(), w, h, r_depth);
  writeDepthRawF32((prefix + "_left_depth.f32").toStdString(), w, h, l_depth);
  writeDepthRawF32((prefix + "_right_depth.f32").toStdString(), w, h, r_depth);

  const CaptureStats ls = computeCaptureStats(w, h, l_rgba, l_depth);
  const CaptureStats rs = computeCaptureStats(w, h, r_rgba, r_depth);
  const StereoParallaxStats sp = computeStereoParallax(w, h, l_rgba, r_rgba, l_depth, r_depth);

  // Per-eye pose/FOV metadata: reproduce the exact frame the stream just rendered
  // (deterministic from the source and the stream's submitted-frame count).
  const auto diag = stream->diagnostics();
  const std::uint64_t last_idx = diag.frames_submitted > 0 ? diag.frames_submitted - 1 : 0;
  const qar_ogre_streaming::QarFrameInfo info = frame_source_->frame_at(last_idx);

  const bool both_content = ls.color_non_background_pixels > 0 && rs.color_non_background_pixels > 0;
  const bool depth_ok =
    ls.depth_nonzero_pixels > 0 && ls.depth_max > ls.depth_min &&
    rs.depth_nonzero_pixels > 0 && rs.depth_max > rs.depth_min;
  const bool differ = sp.image_mean_abs_diff > 0.5;  // eyes are not identical
  const bool overall = lc && rc && both_content && depth_ok && differ && sp.nearer_shifts_more;

  QString report;
  QTextStream ts(&report);
  ts << "# Qar RViz2 single-peer stereo capture\n";
  ts << "timestamp=" << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
  ts << "peer_id=" << QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(peer_id)) << "\n";
  ts << "layout=SEPARATED_TEXTURES\n";
  ts << "width=" << w << "\n";
  ts << "height=" << h << "\n";
  ts << "source_frame_index=" << static_cast<qulonglong>(info.frame_index) << "\n";
  ts << "ipd_metres=" << frame_source_->config().ipd_metres << "\n";
  auto write_eye = [&ts](const char * label, const qar_ogre_streaming::EyeView & e) {
    ts << label << "_eye_pos=" << e.pose.position.x << "," << e.pose.position.y
       << "," << e.pose.position.z << "\n";
    ts << label << "_eye_quat_xyzw=" << e.pose.orientation.x << "," << e.pose.orientation.y
       << "," << e.pose.orientation.z << "," << e.pose.orientation.w << "\n";
    ts << label << "_eye_fov_lrud=" << e.fov.angle_left << "," << e.fov.angle_right
       << "," << e.fov.angle_up << "," << e.fov.angle_down << "\n";
  };
  write_eye("left", info.left_eye);
  write_eye("right", info.right_eye);
  ts << "left_color_content_px=" << static_cast<qulonglong>(ls.color_non_background_pixels) << "\n";
  ts << "right_color_content_px=" << static_cast<qulonglong>(rs.color_non_background_pixels) << "\n";
  ts << "left_depth_range_m=" << ls.depth_min << ".." << ls.depth_max << "\n";
  ts << "right_depth_range_m=" << rs.depth_min << ".." << rs.depth_max << "\n";
  ts << "image_mean_abs_diff=" << sp.image_mean_abs_diff << "\n";
  ts << "near_band_m=" << sp.near_band_lo << ".." << sp.near_band_hi << "\n";
  ts << "far_band_m=" << sp.far_band_lo << ".." << sp.far_band_hi << "\n";
  ts << "near_disparity_px=" << sp.near_disparity_px << "\n";
  ts << "far_disparity_px=" << sp.far_disparity_px << "\n";
  ts << "nearer_shifts_more=" << (sp.nearer_shifts_more ? "true" : "false") << "\n";
  ts << "overall_stereo_pass=" << (overall ? "true" : "false") << "\n";
  ts.flush();

  QFile sf(prefix + "_stereo.txt");
  if (sf.open(QIODevice::WriteOnly | QIODevice::Text)) {
    sf.write(report.toUtf8());
    sf.close();
  }

  summary = QString(
    "%1x%2 L_px=%3 R_px=%4 diff=%5 near_disp=%6px far_disp=%7px nearer_more=%8 pass=%9")
    .arg(w).arg(h)
    .arg(static_cast<qulonglong>(ls.color_non_background_pixels))
    .arg(static_cast<qulonglong>(rs.color_non_background_pixels))
    .arg(sp.image_mean_abs_diff, 0, 'f', 2)
    .arg(sp.near_disparity_px, 0, 'f', 2)
    .arg(sp.far_disparity_px, 0, 'f', 2)
    .arg(sp.nearer_shifts_more ? "true" : "false")
    .arg(overall ? "true" : "false");
  appendLog("stereo capture: " + summary);
  return overall;
}

void QarStreamingPanel::onCaptureStereoPair()
{
  // Find the first streaming peer (the capture is single-peer). Ensure it has rendered.
  const RvizPeerEntry * target = nullptr;
  for (const RvizPeerEntry & e : peer_model_.peers()) {
    if (e.streaming) {
      target = &e;
      break;
    }
  }
  if (target == nullptr) {
    setLastError("Capture stereo pair: start a stream first (no streaming peer).");
    return;
  }
  renderActiveStreamsOnce();  // ensure the eye targets hold a fresh frame

  const QString stamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
  const QString base = QDir(QDir::currentPath()).filePath("qar_stereo_" + stamp);
  QString summary;
  const bool ok = captureStereoPair(target->id, base, summary);
  if (!ok) {
    setLastError("Stereo capture failed: " + summary);
  } else {
    clearLastError();
  }
}

void QarStreamingPanel::runAutoStereo()
{
  const QString prefix = qEnvironmentVariable("QAR_PANEL_AUTOSTEREO");
  appendLog("AUTOSTEREO: running non-interactive single-peer stereo capture.");

  // Drive the pipeline deterministically (stop the async timer so only this
  // loop advances the animation). No tick means no stall here, so the watchdog rests.
  if (render_timer_ != nullptr) {
    render_timer_->stop();
  }
  if (stall_watchdog_) {
    stall_watchdog_->set_paused(true);
  }
  rebuildFrameSource();

  onStartQar();
  bool add_ok = false;
  const QarPeerId id = addMockPeerInternal(&add_ok);
  const bool start_ok = startStreamInternal(id);

  bool ok = true;
  int frames = qEnvironmentVariable("QAR_PANEL_AUTOSTEREO_FRAMES").toInt(&ok);
  if (!ok || frames < 2) {
    frames = 140;
  }
  const int cap_a = 0;
  const int cap_b = frames - 1;  // a clearly different pose (orbit advanced)

  QString summary_a;
  QString summary_b;
  bool pass_a = false;
  bool pass_b = false;
  if (add_ok && start_ok) {
    for (int i = 0; i < frames; ++i) {
      renderActiveStreamsOnce();  // renders + submits source frame i (animates)
      if (i == cap_a) {
        pass_a = captureStereoPair(id, prefix + "_frameA", summary_a);
      }
      if (i == cap_b) {
        pass_b = captureStereoPair(id, prefix + "_frameB", summary_b);
      }
    }
  }

  // Confirm the two captured poses actually differ (changing pose changes view).
  const qar_ogre_streaming::QarFrameInfo fa = frame_source_->frame_at(cap_a);
  const qar_ogre_streaming::QarFrameInfo fb = frame_source_->frame_at(cap_b);
  const float dx = fa.left_eye.pose.position.x - fb.left_eye.pose.position.x;
  const float dy = fa.left_eye.pose.position.y - fb.left_eye.pose.position.y;
  const float dz = fa.left_eye.pose.position.z - fb.left_eye.pose.position.z;
  const double pose_delta = std::sqrt(
    static_cast<double>(dx) * dx + static_cast<double>(dy) * dy + static_cast<double>(dz) * dz);
  const bool pose_changed = pose_delta > 0.5;

  const auto diag = manager_ ? manager_->diagnostics_snapshot() : qar_ogre_streaming::DiagnosticsSnapshot{};
  std::uint64_t submitted = 0;
  double avg_ms = 0.0;
  for (const auto & sd : diag.streams) {
    submitted += sd.frames_submitted;
    avg_ms = sd.avg_render_ms;
  }

  const bool overall = add_ok && start_ok && pass_a && pass_b && pose_changed;

  QString report;
  QTextStream ts(&report);
  ts << "# Qar RViz2 single-peer stereo AUTOSTEREO summary\n";
  ts << "timestamp=" << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
  ts << "peer_added=" << (add_ok ? "true" : "false") << "\n";
  ts << "stream_started=" << (start_ok ? "true" : "false") << "\n";
  ts << "frames_rendered=" << frames << "\n";
  ts << "frames_submitted=" << static_cast<qulonglong>(submitted) << "\n";
  ts << "avg_render_ms=" << avg_ms << "\n";
  ts << "frameA_prefix=" << prefix << "_frameA\n";
  ts << "frameB_prefix=" << prefix << "_frameB\n";
  ts << "frameA_pass=" << (pass_a ? "true" : "false") << "  (" << summary_a << ")\n";
  ts << "frameB_pass=" << (pass_b ? "true" : "false") << "  (" << summary_b << ")\n";
  ts << "pose_delta_m=" << pose_delta << "\n";
  ts << "pose_changed=" << (pose_changed ? "true" : "false") << "\n";
  ts << "overall_pass=" << (overall ? "true" : "false") << "\n";
  ts.flush();
  appendLog(report);

  QFile file(prefix + "_autostereo.txt");
  if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    file.write(report.toUtf8());
    file.close();
    appendLog(QString("AUTOSTEREO summary written to %1_autostereo.txt").arg(prefix));
  }

  QTimer::singleShot(250, QCoreApplication::instance(), &QCoreApplication::quit);
}

// ---------------------------------------------------------------------------
// Multi-peer batched render scheduler proof
// ---------------------------------------------------------------------------
bool QarStreamingPanel::capturePeerColorPng(
  const QarPeerId & peer_id, const QString & path, QString & summary)
{
  if (!manager_ || !adapter_ || !adapter_->isValid()) {
    summary = "no valid manager / DisplayContext";
    return false;
  }
  if (executor_ && !executor_->is_render_thread()) {
    summary = "must run on the render thread";
    return false;
  }
  auto * stream = manager_->get_stream(peer_id);
  if (stream == nullptr) {
    summary = "no stream for peer";
    return false;
  }

  std::vector<std::uint8_t> rgba;
  std::uint32_t w = 0;
  std::uint32_t h = 0;
  bool ok = true;
  QString err;

  adapter_->lockRender();
  qar_ogre_streaming::OgreStereoRenderTarget * lt = stream->left_target();
  if (lt != nullptr && lt->is_created()) {
    w = lt->width();
    h = lt->height();
    lt->readColorRgba(rgba);
  } else {
    ok = false;
    err = "left target not created (render at least one frame first)";
  }
  adapter_->unlockRender();

  if (!ok) {
    summary = err;
    return false;
  }
  const bool wrote = writeColorPng(path.toStdString(), w, h, rgba);
  const CaptureStats st = computeCaptureStats(w, h, rgba, std::vector<float>{});
  summary = QString("%1x%2 content_px=%3")
    .arg(w).arg(h).arg(static_cast<qulonglong>(st.color_non_background_pixels));
  return wrote && st.color_non_background_pixels > 0;
}

void QarStreamingPanel::runAutoMultiPeer()
{
  const QString prefix = qEnvironmentVariable("QAR_PANEL_AUTOMULTI");
  appendLog("AUTOMULTI: running non-interactive multi-peer batched render proof.");

  bool ok = false;
  int peers = qEnvironmentVariable("QAR_PANEL_AUTOMULTI_PEERS").toInt(&ok);
  if (!ok || peers < 1) {
    peers = 3;  // validate with 3-4 peers
  }
  if (peers > 8) {
    peers = 8;  // designed for up to 8
  }
  int ticks = qEnvironmentVariable("QAR_PANEL_AUTOMULTI_TICKS").toInt(&ok);
  if (!ok || ticks < 2) {
    ticks = 180;  // ~3 s at ~60 Hz
  }

  // Drive the pipeline deterministically: stop the async timer so only this loop
  // advances the batch. No tick means no stall here, so the watchdog rests.
  if (render_timer_ != nullptr) {
    render_timer_->stop();
  }
  if (stall_watchdog_) {
    stall_watchdog_->set_paused(true);
  }
  rebuildFrameSource();  // push base config into the factory (per-peer offsets)

  onStartQar();  // manager.set_streaming_active(true)

  std::vector<QarPeerId> ids;
  for (int i = 0; i < peers; ++i) {
    bool add_ok = false;
    const QarPeerId id = addMockPeerInternal(&add_ok);
    if (add_ok && startStreamInternal(id)) {
      ids.push_back(id);  // startStreamInternal creates the stream + its own source
    }
  }

  // Batch-render for `ticks`, pacing the DRIVER to ~120 Hz so the per-peer
  // RenderBudget (target 60 FPS/peer) is the real limiter — i.e. the scheduler's
  // FPS pacing, not the driver, determines the achieved rate. Each
  // manager.render_tick() renders the due peers that the budget admits inside ONE
  // render lock (the scheduler's batch). A precise BUSY-WAIT is used instead of sleep_for
  // because Windows' ~15.6 ms sleep granularity would otherwise alias the cadence down.
  const auto driver_period = std::chrono::duration<double>(1.0 / 120.0);
  std::uint32_t max_served = 0;
  int full_batch_ticks = 0;  // ticks where every active peer rendered in one batch
  const auto run_start = std::chrono::steady_clock::now();
  auto next_tick = std::chrono::steady_clock::now();
  for (int i = 0; i < ticks; ++i) {
    const qar_ogre_streaming::Result r = manager_->render_tick();
    if (!r.ok()) {
      appendLog("AUTOMULTI: render_tick error: " + QString::fromStdString(r.message));
    }
    const auto snap_served = manager_->diagnostics_snapshot().last_batch_streams_served;
    if (snap_served > max_served) {
      max_served = snap_served;
    }
    if (snap_served == static_cast<std::uint32_t>(ids.size()) && !ids.empty()) {
      ++full_batch_ticks;
    }
    // Pump RViz's event loop periodically (not every tick): processEvents() drives
    // RViz's OWN main render (~tens of ms), which would otherwise dominate the loop
    // and mask the scheduler's throughput. ~every 30th tick keeps RViz responsive
    // while the offscreen batch runs freely between pumps (the peer targets do not
    // need the main window repainted).
    if ((i % 30) == 0) {
      adapter_->queueRender();
      QCoreApplication::processEvents();
    }
    // Precise busy-wait to the next 120 Hz driver tick (skip if already overran,
    // e.g. right after a processEvents pump).
    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(driver_period);
    const auto now_tp = std::chrono::steady_clock::now();
    if (next_tick < now_tp) {
      next_tick = now_tp;  // fell behind (pump tick): don't try to catch up
    } else {
      while (std::chrono::steady_clock::now() < next_tick) {
        std::this_thread::yield();
      }
    }
  }
  const double elapsed_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start).count();

  // Per-peer color PNGs (proof of independent views from the same scene).
  for (std::size_t i = 0; i < ids.size(); ++i) {
    QString png_summary;
    const QString png_path = QString("%1_peer%2_color.png").arg(prefix).arg(i);
    capturePeerColorPng(ids[i], png_path, png_summary);
  }

  // Assemble the report from the coherent diagnostics snapshot.
  const auto snap = manager_->diagnostics_snapshot();
  bool all_peers_min_fps = !snap.streams.empty();
  bool all_peers_submitted = !snap.streams.empty();
  double min_fps = 1e9;
  for (const auto & sd : snap.streams) {
    if (sd.achieved_fps < 30.0) {
      all_peers_min_fps = false;
    }
    if (sd.frames_submitted == 0) {
      all_peers_submitted = false;
    }
    if (sd.achieved_fps < min_fps) {
      min_fps = sd.achieved_fps;
    }
  }
  const bool same_batch = full_batch_ticks > 0;  // all peers rendered in one tick
  const bool overall =
    static_cast<int>(ids.size()) == peers && all_peers_submitted &&
    all_peers_min_fps && same_batch;

  QString report;
  QTextStream ts(&report);
  ts << "# Qar RViz2 multi-peer batched render scheduler proof\n";
  ts << "timestamp=" << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
  ts << "peers_requested=" << peers << "\n";
  ts << "peers_started=" << static_cast<int>(ids.size()) << "\n";
  ts << "ticks_driven=" << ticks << "\n";
  ts << "elapsed_seconds=" << elapsed_s << "\n";
  ts << "batches_rendered=" << static_cast<qulonglong>(snap.batches_rendered) << "\n";
  ts << "last_batch_ms=" << snap.last_batch_ms << "\n";
  ts << "avg_batch_ms=" << snap.avg_batch_ms << "\n";
  // Intrinsic scheduler headroom: how many full N-peer batches/s the render loop
  // could sustain if not throttled by RViz's own main-window redraw during this
  // synchronous scripted drive (i.e. the per-peer FPS ceiling the batch supports).
  ts << "batch_capacity_fps_per_peer="
     << (snap.avg_batch_ms > 0.0 ? 1000.0 / snap.avg_batch_ms : 0.0) << "\n";
  ts << "last_batch_streams_served=" << snap.last_batch_streams_served << "\n";
  ts << "last_batch_streams_skipped=" << snap.last_batch_streams_skipped << "\n";
  ts << "max_streams_served_in_one_batch=" << max_served << "\n";
  ts << "full_batch_ticks=" << full_batch_ticks
     << "  (ticks where ALL active peers rendered in ONE batch)\n";
  ts << "budget_skipped_frames=" << static_cast<qulonglong>(snap.budget_skipped_frames) << "\n";
  ts << "min_achieved_fps=" << min_fps << "\n";
  for (const auto & sd : snap.streams) {
    // Per-peer head pose from that peer's own offset source => independent view.
    QString head;
    if (mock_factory_) {
      for (const auto & ps : mock_factory_->sources()) {
        if (qar_ogre_streaming::peer_id_to_hex(ps.peer_id) == sd.peer_id_hex &&
          sd.frames_submitted > 0)
        {
          const QarVector3 hp = ps.source->head_position_at(sd.frames_submitted - 1);
          head = QString(" head=(%1,%2,%3)")
            .arg(hp.x, 0, 'f', 2).arg(hp.y, 0, 'f', 2).arg(hp.z, 0, 'f', 2);
          break;
        }
      }
    }
    ts << "peer " << QString::fromStdString(sd.peer_id_hex).left(8)
       << " " << sd.width << "x" << sd.height << " @" << sd.max_fps << "fps"
       << " submitted=" << static_cast<qulonglong>(sd.frames_submitted)
       << " skipped=" << static_cast<qulonglong>(sd.frames_skipped)
       << " achieved_fps=" << sd.achieved_fps
       << " L=" << sd.last_left_render_ms << "ms R=" << sd.last_right_render_ms << "ms"
       << " total=" << sd.last_render_ms << "ms avg=" << sd.avg_render_ms << "ms"
       << head << "\n";
  }
  ts << "overall_pass=" << (overall ? "true" : "false") << "\n";
  ts.flush();
  appendLog(report);

  QFile file(prefix + "_automulti.txt");
  if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    file.write(report.toUtf8());
    file.close();
    appendLog(QString("AUTOMULTI summary written to %1_automulti.txt").arg(prefix));
  }

  QTimer::singleShot(250, QCoreApplication::instance(), &QCoreApplication::quit);
}

// ---------------------------------------------------------------------------
// Internal operations (shared by slots and the auto-dump verification)
// ---------------------------------------------------------------------------
QarStreamingPanel::RenderSettings QarStreamingPanel::currentSettings() const
{
  RenderSettings s;
  if (resolution_combo_ != nullptr) {
    const QSize size = resolution_combo_->currentData().toSize();
    if (size.isValid()) {
      s.width = static_cast<std::uint32_t>(size.width());
      s.height = static_cast<std::uint32_t>(size.height());
    }
  }
  if (fps_combo_ != nullptr) {
    bool ok = false;
    const int fps = fps_combo_->currentData().toInt(&ok);
    if (ok && fps > 0) {
      s.fps = static_cast<std::uint32_t>(fps);
    }
  }
  return s;
}

QarPeerId QarStreamingPanel::addMockPeerInternal(bool * ok)
{
  const RenderSettings s = currentSettings();
  const RvizPeerEntry & entry = peer_model_.addMockPeer(s.width, s.height, s.fps);
  const QarPeerId id = entry.id;
  appendLog(
    QString("Added %1 (%2), %3x%4 @ %5fps")
    .arg(QString::fromStdString(entry.label))
    .arg(QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(id)))
    .arg(entry.width).arg(entry.height).arg(entry.fps));
  refreshPeerList();
  if (ok != nullptr) {
    *ok = true;
  }
  return id;
}

bool QarStreamingPanel::startStreamInternal(const QarPeerId & id)
{
  RvizPeerEntry * entry = peer_model_.find(id);
  if (entry == nullptr) {
    setLastError("Start stream: peer not found in model.");
    return false;
  }
  if (!manager_) {
    setLastError("Start stream: library manager not initialized.");
    return false;
  }

  qar_ogre_streaming::StereoStreamConfig cfg;
  cfg.peer_id = id;
  cfg.width = entry->width;
  cfg.height = entry->height;
  cfg.max_fps = entry->fps;

  const auto res = manager_->create_stream(cfg);
  if (!res.ok() && res.status != qar_ogre_streaming::Status::AlreadyExists) {
    setLastError(
      QString("create_stream failed: %1").arg(QString::fromStdString(res.message)));
    return false;
  }

  if (auto * stream = manager_->get_stream(id)) {
    stream->set_active(true);
  }
  entry->streaming = true;
  appendLog(QString("Stream started for %1.").arg(QString::fromStdString(entry->label)));
  refreshPeerList();
  clearLastError();
  return true;
}

bool QarStreamingPanel::stopStreamInternal(const QarPeerId & id)
{
  RvizPeerEntry * entry = peer_model_.find(id);
  if (entry == nullptr) {
    setLastError("Stop stream: peer not found in model.");
    return false;
  }
  if (manager_) {
    if (auto * stream = manager_->get_stream(id)) {
      stream->set_active(false);
    }
  }
  entry->streaming = false;
  appendLog(QString("Stream stopped for %1.").arg(QString::fromStdString(entry->label)));
  refreshPeerList();
  return true;
}

bool QarStreamingPanel::removePeerInternal(const QarPeerId & id)
{
  const bool existed = peer_model_.find(id) != nullptr;
  if (manager_ && manager_->has_stream(id)) {
    manager_->destroy_stream(id);
  }
  const bool removed = peer_model_.removePeer(id);
  refreshPeerList();
  if (removed) {
    appendLog(
      QString("Removed peer %1.")
      .arg(QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(id))));
  }
  return removed && existed;
}

// ---------------------------------------------------------------------------
// Non-interactive verification: dump diagnostics + quit RViz
// ---------------------------------------------------------------------------
void QarStreamingPanel::runAutoDump()
{
  appendLog("AUTODUMP: running non-interactive verification sequence.");

  const bool ctx_valid = adapter_ && adapter_->isValid();
  const bool scene_valid = adapter_ && adapter_->getSceneManager() != nullptr;
  const QString sm_name =
    adapter_ ? QString::fromStdString(adapter_->sceneManagerName()) : "<no-adapter>";
  const std::size_t camera_count = adapter_ ? adapter_->cameraCount() : 0;
  const std::size_t node_count = adapter_ ? adapter_->sceneNodeChildCount() : 0;
  const unsigned long long frame_count = adapter_ ? adapter_->frameCount() : 0;
  const bool executor_ready = executor_ != nullptr;
  const bool on_render_thread = executor_ ? executor_->is_render_thread() : false;
  const bool manager_ready = manager_ != nullptr;

  // Drive the simulated runtime + reusable library end to end.
  onStartQar();
  bool add_ok = false;
  const QarPeerId id = addMockPeerInternal(&add_ok);
  const QString peer_hex = QString::fromStdString(qar_ogre_streaming::peer_id_to_hex(id));
  const bool stream_start_ok = startStreamInternal(id);
  const std::size_t streams_after_start = manager_ ? manager_->stream_count() : 0;
  const bool stream_stop_ok = stopStreamInternal(id);
  const bool remove_ok = removePeerInternal(id);
  const std::size_t streams_after_remove = manager_ ? manager_->stream_count() : 0;

  const bool overall_pass = ctx_valid && scene_valid && manager_ready && add_ok &&
    stream_start_ok && stream_stop_ok && remove_ok && streams_after_remove == 0;

  QString report;
  QTextStream ts(&report);
  ts << "# Qar RViz2 streaming panel - auto diagnostics dump\n";
  ts << "timestamp=" << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
  ts << "panel_loaded=true\n";
  ts << "context_valid=" << (ctx_valid ? "true" : "false") << "\n";
  ts << "scene_manager_valid=" << (scene_valid ? "true" : "false") << "\n";
  ts << "scene_manager_name=" << sm_name << "\n";
  ts << "camera_count=" << static_cast<qulonglong>(camera_count) << "\n";
  ts << "scene_node_children=" << static_cast<qulonglong>(node_count) << "\n";
  ts << "rviz_frame_count=" << frame_count << "\n";
  ts << "render_thread_executor_ready=" << (executor_ready ? "true" : "false") << "\n";
  ts << "on_render_thread=" << (on_render_thread ? "true" : "false") << "\n";
  ts << "library_manager_ready=" << (manager_ready ? "true" : "false") << "\n";
  ts << "qar_runtime_started=" << (qar_running_ ? "true" : "false") << "\n";
  ts << "mock_peer_added=" << (add_ok ? "true" : "false") << "\n";
  ts << "mock_peer_id=" << peer_hex << "\n";
  ts << "stream_started=" << (stream_start_ok ? "true" : "false") << "\n";
  ts << "stream_count_after_start=" << static_cast<qulonglong>(streams_after_start) << "\n";
  ts << "stream_stopped=" << (stream_stop_ok ? "true" : "false") << "\n";
  ts << "mock_peer_removed=" << (remove_ok ? "true" : "false") << "\n";
  ts << "stream_count_after_remove=" << static_cast<qulonglong>(streams_after_remove) << "\n";
  ts << "last_error=" << (last_error_text_.isEmpty() ? QString("<none>") : last_error_text_)
     << "\n";
  ts << "overall_pass=" << (overall_pass ? "true" : "false") << "\n";
  ts.flush();

  appendLog(report);

  const QString path = qEnvironmentVariable("QAR_PANEL_AUTODUMP");
  if (!path.isEmpty()) {
    QFile file(path);
    if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
      file.write(report.toUtf8());
      file.close();
      appendLog(QString("AUTODUMP written to %1").arg(path));
    } else {
      appendLog(QString("AUTODUMP FAILED to open %1 for writing").arg(path));
    }
  }

  // Flush pending events, then quit RViz cleanly.
  QTimer::singleShot(250, QCoreApplication::instance(), &QCoreApplication::quit);
}

// ---------------------------------------------------------------------------
// Small UI helpers
// ---------------------------------------------------------------------------
void QarStreamingPanel::emitHeartbeat()
{
  if (heartbeat_period_s_ <= 0.0) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (heartbeat_last_.time_since_epoch().count() == 0) {
    heartbeat_last_ = now;
    heartbeat_last_fires_ = render_timer_fires_;
    return;
  }
  const double elapsed_s =
    std::chrono::duration<double>(now - heartbeat_last_).count();
  if (elapsed_s < heartbeat_period_s_) {
    return;
  }

  const std::uint64_t fires = render_timer_fires_ - heartbeat_last_fires_;
  // Ticks actually served per second of WALL time. This is the number the 60 FPS
  // question turns on: it is immune to how fast one render is, and a timer that is
  // merely being under-served (Qt::CoarseTimer landing on the ~15.6 ms Windows
  // system tick) reads here as ~32 even when each batch costs almost nothing.
  const double tick_fps =
    elapsed_s > 0.0 ? static_cast<double>(fires) / elapsed_s : 0.0;

  QString line = QString("HB dt=%1s ticks=%2 tick_fps=%3 max_gap=%4ms")
    .arg(elapsed_s, 0, 'f', 2)
    .arg(static_cast<qulonglong>(fires))
    .arg(tick_fps, 0, 'f', 1)
    .arg(tick_max_gap_ms_, 0, 'f', 1);
  // The wall-clock time at which the longest gap began, so that nobody has to subtract.
  if (tick_max_gap_ms_ > 0.0) {
    line += QDateTime::fromMSecsSinceEpoch(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        tick_max_gap_began_.time_since_epoch()).count())
      .toString("@HH:mm:ss.zzz");
  }
  // The step the watchdog attributes to the longest gap of this window (the longest single
  // stretch inside it). The watchdog also counts the gap across a change of the tick timer, which
  // the panel does not: a window gap that differs from the printed one is named on its own.
  StallWindowGap window_gap;
  if (stall_watchdog_ && stall_watchdog_->take_window_gap(&window_gap)) {
    const bool same_gap = tick_max_gap_ms_ > 0.0 &&
      std::fabs(window_gap.gap_ms - tick_max_gap_ms_) <= std::max(10.0, 0.1 * tick_max_gap_ms_);
    if (same_gap) {
      line += QString(" in '%1'").arg(QString::fromLatin1(window_gap.step));
    } else if (window_gap.gap_ms >= kHeartbeatGapNamedMs) {
      char began[16];
      format_stall_clock(window_gap.began_ms_of_day, began);
      line += QString(" (watchdog gap %1ms@%2 in '%3')")
        .arg(window_gap.gap_ms, 0, 'f', 1)
        .arg(QString::fromLatin1(began))
        .arg(QString::fromLatin1(window_gap.step));
    }
  }

  std::uint64_t trace_rows_total = 0;
  std::uint64_t trace_changed_total = 0;
  if (manager_ != nullptr) {
    const auto snap = manager_->diagnostics_snapshot();
    line += QString(" streams=%1 batch_avg=%2ms budget_skips=%3")
      .arg(snap.stream_count)
      .arg(snap.avg_batch_ms, 0, 'f', 2)
      .arg(static_cast<qulonglong>(snap.budget_skipped_frames));
    std::map<std::string, std::uint64_t> submitted_now;
    for (const auto & sd : snap.streams) {
      // The rate of the scheduler is that of the last submits and stays when no frame lands:
      // a stream whose count did not grow since the previous heartbeat prints 0.
      const auto before = heartbeat_submitted_.find(sd.peer_id_hex);
      const double fps = heartbeat_fps(
        sd.achieved_fps, sd.frames_submitted, before != heartbeat_submitted_.end(),
        before != heartbeat_submitted_.end() ? before->second : 0);
      submitted_now[sd.peer_id_hex] = sd.frames_submitted;
      line += QString(" | %1 fps=%2 sub=%3 skip=%4 rend=%5ms")
        .arg(QString::fromStdString(sd.peer_id_hex).left(8))
        .arg(fps, 0, 'f', 1)
        .arg(static_cast<qulonglong>(sd.frames_submitted))
        .arg(static_cast<qulonglong>(sd.frames_skipped))
        .arg(sd.avg_render_ms, 0, 'f', 2);
      // WHY the skips happened. A bare climbing `skip=` next to a frozen `sub=`
      // is the shape every stereo stall takes, and on its own it names no cause.
      // The reason, the per-reason totals and the adapter's own detail turn a
      // stall into a single line of log.
      if (sd.frames_skipped > 0) {
        line += QString(" why=%1[nr=%2 err=%3 tgt=%4 bud=%5]")
          .arg(QString::fromLatin1(qar_ogre_streaming::to_string(sd.last_skip_reason)))
          .arg(static_cast<qulonglong>(sd.skips_sender_not_ready))
          .arg(static_cast<qulonglong>(sd.skips_sender_error))
          .arg(static_cast<qulonglong>(sd.skips_target_init))
          .arg(static_cast<qulonglong>(sd.skips_budget));
        // The first line only: a library error can run over several lines, and the fields after
        // the detail (tick=, prime=) must stay on this one.
        const std::string detail = first_line_limited(sd.last_skip_detail, 160);
        if (!detail.empty()) {
          line += QString(" (%1)").arg(QString::fromStdString(detail));
        }
      }
      trace_rows_total += sd.frame_trace_rows;
      trace_changed_total += sd.frame_trace_changed_rows;
    }
    heartbeat_submitted_ = std::move(submitted_now);
  }
  // tick=, prime= and rr= come after the per-stream fields, and the panels section, the
  // spatial counters and vdisp are appended after them, so existing parsers of the earlier
  // fields are unaffected. rr=<changed>/<frames> only while the trace is on (at least one
  // row written by some stream). configured_tick_ms_ (not render_timer_->interval()) is the
  // source of truth: the zero-interval 0.1 ms setting reports a raw QTimer interval of 0. tier=
  // says which speed the tick had at this heartbeat: tick= stays the configured period of the
  // streaming tier in both, and tick_fps is about 20 in the idle tier.
  line += QString(" tick=%1 prime=%2 tier=%3")
    .arg(configured_tick_ms_, 0, 'g', 4)
    .arg((prime_checkbox_ != nullptr && prime_checkbox_->isChecked()) ? 1 : 0)
    .arg(tick_tier_ == TickTier::kStreaming ? QStringLiteral("stream") : QStringLiteral("idle"));
  if (trace_rows_total > 0) {
    line += QString(" rr=%1/%2")
      .arg(static_cast<qulonglong>(trace_changed_total))
      .arg(static_cast<qulonglong>(trace_rows_total));
  }

  // AR panel streams: without them a session with three live GUI panels would
  // print `streams=1` and say nothing about the other two, and a panel QarOS is
  // asking for and we are not serving would go unnoticed for the whole session.
  //
  // Per panel: frames submitted, then — only when it is not being served — the
  // not-ready streak and how long the sender has gone without landing a frame.
  // A healthy panel is therefore one short field; an unserved one says so on
  // every heartbeat until it is fixed or retired. The part of every panel ends with the
  // brightness of the frame it sent last (brightness_field()).
  if (panel_manager_) {
    const auto panels = panel_manager_->diagnostics();
    // Shown once any panel has ever been closed too: in the default (destroy) close
    // mode a session whose panels have all been closed has panel_count 0, and a line
    // that vanishes then says nothing about the three it closed.
    if (panels.panel_count > 0 || panels.panels_closed > 0) {
      // live / closed / notice, not just a total: `live` is what is being streamed
      // now, `closed` is how many panels were closed AND destroyed this session (no
      // entry is left to count them by), `notice` is how many show the closed-window
      // notice instead (notice mode only). A total alone cannot tell these apart.
      line += QString(" || panels=%1 live=%2 closed=%3 notice=%4")
        .arg(panels.panel_count)
        .arg(panels.live_panels)
        .arg(static_cast<qulonglong>(panels.panels_closed))
        .arg(panels.tombstoned_panels);
      // hidden= comes right after notice= and only while a panel is hidden in AR, so a parser
      // of the fields before it reads the line as it always did. parked= follows it, only while
      // a panel is parked (its window closed on the desktop): the check counts parked panels
      // with it.
      if (panels.hidden_panels > 0) {
        line += QString(" hidden=%1").arg(panels.hidden_panels);
      }
      if (panels.parked_panels > 0) {
        line += QString(" parked=%1").arg(panels.parked_panels);
      }
      if (panels.ar_closed_panels > 0) {
        line += QString(" arclosed=%1").arg(panels.ar_closed_panels);
      }
      if (panels.close_panel_failures > 0) {
        line += QString(" CLOSEFAIL=%1")
          .arg(static_cast<qulonglong>(panels.close_panel_failures));
      }
      std::uint64_t visibility_failures = 0;
      for (const auto & pd : panels.panels) {
        visibility_failures += pd.visibility_failures;
      }
      if (visibility_failures > 0) {
        line += QString(" VISFAIL=%1").arg(static_cast<qulonglong>(visibility_failures));
      }
      if (panels.tombstone_cap_refusals > 0) {
        line += QString(" CAPPED=%1")
          .arg(static_cast<qulonglong>(panels.tombstone_cap_refusals));
      }
      for (const auto & pd : panels.panels) {
        QStringList marks;
        if (pd.tombstoned) {
          marks.append("NOTICE");
        }
        if (pd.ar_panel_closed) {
          marks.append("ARCLOSED");
        }
        if (pd.ar_hidden) {
          marks.append("HIDDEN");
        }
        if (pd.parked) {
          marks.append("PARKED");
        }
        line += QString(" | %1%2 sub=%3")
          .arg(QString::fromStdString(pd.key))
          .arg(marks.isEmpty() ? QString() : "[" + marks.join(",") + "]")
          .arg(static_cast<qulonglong>(pd.frames_submitted));
        if (pd.frames_submitted == 0 && pd.active && !pd.ar_panel_closed && !pd.ar_hidden &&
          !pd.parked)
        {
          // nr= is the streak split by cause: <no destination>/<604>/<603>. Only here: the nr=
          // of a panel that is being served stays one number.
          line += QString(" UNSERVED %1s nr=%2 stream=%3")
            .arg(pd.unserved_seconds, 0, 'f', 1)
            .arg(QString::fromStdString(seam::not_ready_split_text(pd)))
            .arg(QString::fromStdString(pd.stream_id));
        } else if (pd.not_ready_streak > 0) {
          line += QString(" nr=%1").arg(static_cast<qulonglong>(pd.not_ready_streak));
        }
        // Last in the part, after every tail above: the scorecard reads it from the end.
        line += QString::fromStdString(brightness_field(pd));
      }
    }
  }
  // The spatial pointer path, on EVERY heartbeat and not only when something
  // arrives: "rx=0" repeated once every two seconds is the observation that
  // proves the runtime is silent, and a line that appears only when an event
  // lands could never make it.
  line += QString(" || %1").arg(spatialCountersLine());
  if (live_stream_mode_) {
    // The session owner's task queue and the guard of the calls the GUI thread makes: a queue that
    // never drains or a call that took long on this thread shows here, by name.
    if (session_owner_) {
      const qar_qar_adapter::QarSessionOwner::TaskStats tasks = session_owner_->task_stats();
      line += QString(" | tasks q=%1 run=%2 slow=%3")
        .arg(static_cast<qulonglong>(tasks.queued))
        .arg(
          tasks.running.empty() ? QStringLiteral("-") :
          QString("%1/%2ms").arg(QString::fromStdString(tasks.running))
          .arg(tasks.running_ms, 0, 'f', 0))
        .arg(
          tasks.slowest.empty() ? QStringLiteral("-") :
          QString("%1/%2ms").arg(QString::fromStdString(tasks.slowest))
          .arg(tasks.slowest_ms, 0, 'f', 0));
    }
    const qar_qar_adapter::GuiCallStats guard = qar_qar_adapter::gui_call_stats();
    line += QString(" | gui_calls slow=%1 worst=%2")
      .arg(static_cast<qulonglong>(guard.slow))
      .arg(
        guard.worst.empty() ? QStringLiteral("-") :
        QString("%1/%2ms").arg(QString::fromStdString(guard.worst)).arg(guard.worst_ms, 0, 'f', 0));
    // How the Hub and the owner thread are doing, and the automatic rejoin: silence is the set of
    // reasons the Hub counts as silent (a number, "-" when none), rejoin is the attempt and the
    // milliseconds to the next one.
    if (session_owner_) {
      const qar_qar_adapter::OwnerHealth health = session_owner_->health();
      const qar_qar_adapter::RejoinInfo rejoin = session_owner_->rejoin_info();
      line += QString(" | health silence=%1 state=%2 rejoin=%3/%4 abandoned=%5")
        .arg(health.silence == 0 ? QStringLiteral("-") : QString::number(health.silence))
        .arg(QString::fromLatin1(ownerStateWord(session_owner_->state())))
        .arg(rejoin.attempt)
        .arg(rejoin.next_in_ms < 0 ? QStringLiteral("-") : QString::number(rejoin.next_in_ms))
        .arg(health.abandoned_owners);
    }
  }
  // RViz's own Image/Camera displays, last so every earlier field keeps its place:
  // "No Image" leaves nothing in the log to tell "RViz never saw the publisher"
  // from "saw it, received nothing", so this field carries that evidence.
  const QString video_displays = videoDisplayHealthField();
  if (!video_displays.isEmpty()) {
    line += QString(" || vdisp %1").arg(video_displays);
  }
  appendLog(line);
  if (stall_watchdog_ && !stall_frames_noted_ &&
    std::chrono::duration<double>(now - stall_watchdog_started_).count() >= 10.0)
  {
    // Says once whether RViz's own frames are named in a stall line, so a stall line that
    // reads "outside the plugin tick" can be told from a frame that was never named.
    stall_frames_noted_ = true;
    const std::uint64_t frames = frame_breadcrumbs_ ? frame_breadcrumbs_->frames() : 0;
    appendLog(
      frame_breadcrumbs_ == nullptr ?
      QString("STALL: no Ogre root; the frames of RViz are not named in a stall line") :
      frames == 0 ?
      QString("STALL: no Ogre frame callback in 10 s; the frames of RViz are not named in a "
        "stall line") :
      QString("STALL: the frames of RViz are named in a stall line (%1 Ogre frame callbacks "
        "in 10 s)").arg(static_cast<qulonglong>(frames)));
  }

  heartbeat_last_ = now;
  heartbeat_last_fires_ = render_timer_fires_;
  tick_max_gap_ms_ = 0.0;
}

void QarStreamingPanel::stallStep(const char * step) const
{
  qar_rviz_streaming::set_process_exit_step(step);
  if (stall_watchdog_) {
    stall_watchdog_->set_step(step);
  }
}

void QarStreamingPanel::startStallWatchdog()
{
  QString note;
  const bool with_dump = environmentSwitch("QAR_STALL_DUMP", false, note);
  stall_watchdog_ = make_system_stall_watchdog(with_dump);
  stall_watchdog_started_ = std::chrono::steady_clock::now();
  stall_watchdog_->start();
  if (!note.isEmpty()) {
    appendLog(note);
  }
  appendLog(
    QString("STALL: watchdog on: a [qar-stall] line names the step after 3 s without a tick%1")
    .arg(with_dump ? QStringLiteral(", and a stack dump after 5 s (QAR_STALL_DUMP=1)") :
    QString()));
  installFrameBreadcrumbs();
}

void QarStreamingPanel::installFrameBreadcrumbs()
{
  if (frame_breadcrumbs_ || !stall_watchdog_) {
    return;
  }
  Ogre::Root * const root = Ogre::Root::getSingletonPtr();
  if (root != nullptr) {
    frame_breadcrumbs_ = std::make_unique<RvizFrameBreadcrumbs>(
      stall_watchdog_.get(), root, &gpu_frame_gate_);
  }
}

void QarStreamingPanel::mirrorStallReport()
{
  StallReport report;
  if (!stall_watchdog_ || !stall_watchdog_->take_report(&report)) {
    return;
  }
  char began[16];
  char since[16];
  format_stall_clock(report.began_ms_of_day, began);
  format_stall_clock(report.step_since_ms_of_day, since);
  appendLog(
    QString("STALL: the Qt thread did not tick for %1 s (from %2); last step: %3 (since %4)")
    .arg(report.gap_s, 0, 'f', 1)
    .arg(QString::fromLatin1(began))
    .arg(QString::fromLatin1(report.step))
    .arg(QString::fromLatin1(since)));
}

void QarStreamingPanel::appendLog(const QString & line) const
{
  const QString stamped =
    QDateTime::currentDateTime().toString("HH:mm:ss.zzz ") + line;
  if (diagnostics_view_ != nullptr) {
    diagnostics_view_->appendPlainText(stamped);
  }
  // Mirror every panel log line to stderr so the run script's rviz_live_*.err.log
  // carries the same record. Without this the panel's diagnostics live only in the
  // GUI text box: unreadable after the fact, impossible to diff between runs, and
  // absent from exactly the file the live-debug loops are supposed to be read from.
  std::fprintf(stderr, "[qar-panel] %s\n", stamped.toUtf8().constData());
  std::fflush(stderr);
}

void QarStreamingPanel::setLastError(const QString & error)
{
  last_error_text_ = error;
  if (last_error_label_ != nullptr) {
    // One elided line in the status strip; the whole text is its tool tip and the log line below.
    last_error_label_->setFullText("Last error: " + error);
    last_error_label_->setStyleSheet("color: #c0392b;");
  }
  appendLog("ERROR: " + error);
}

void QarStreamingPanel::clearLastError()
{
  last_error_text_.clear();
  if (last_error_label_ != nullptr) {
    last_error_label_->setFullText("Last error: <none>");
    last_error_label_->setStyleSheet(QString());
  }
}

void QarStreamingPanel::refreshContextStatus()
{
  if (context_status_label_ == nullptr) {
    return;
  }
  if (adapter_) {
    context_status_label_->setText(QString::fromStdString(adapter_->statusSummary()));
  } else {
    context_status_label_->setText("DisplayContext: (adapter not created)");
  }
}

void QarStreamingPanel::updateRuntimeStateLabel()
{
  if (runtime_state_label_ == nullptr) {
    return;
  }
  // The buttons that follow the state. "Connect to QarOS" is on while no join is under way or
  // running, and while streaming is paused on an open session (a second click in any other state
  // would only log that one is in progress). "Disconnect (pause)" is on while streaming runs,
  // "Invite peer" is on while streaming runs, and "Stream to AR" is on while
  // a QarOS session exists.
  // While the owner joins the Hub again by itself, "Connect to QarOS" asks for the next attempt at
  // once and "Disconnect (pause)" stops the automatic rejoin.
  const bool can_connect = connection_phase_ == ConnectionPhase::Idle ||
    connection_phase_ == ConnectionPhase::Failed || connection_phase_ == ConnectionPhase::Lost ||
    streamingPaused();
  const bool rejoining_by_itself = connection_phase_ == ConnectionPhase::Lost ||
    (connection_phase_ == ConnectionPhase::WaitingForApproval && session_owner_ &&
    session_owner_->rejoin_info().automatic);
  const bool streaming = rejoining_by_itself || (live_connected_ &&
    (connection_phase_ == ConnectionPhase::Running ||
    connection_phase_ == ConnectionPhase::Reconnecting));
  if (start_qar_button_ != nullptr) {
    start_qar_button_->setEnabled(live_stream_mode_ ? can_connect : true);
  }
  if (stop_qar_button_ != nullptr) {
    stop_qar_button_->setEnabled(live_stream_mode_ ? streaming : qar_running_);
  }
  if (ar_panel_list_ != nullptr) {
    ar_panel_list_->set_stream_allowed(static_cast<bool>(qar_factory_) && !attach_pending_);
  }
  if (ArPanelListWidget * const copy_list = copyArPanelList()) {
    copy_list->set_stream_allowed(static_cast<bool>(qar_factory_) && !attach_pending_);
  }
  // The Connection tab, the invite button and (in a QarOS run) the status strip follow the join.
  refreshConnectionView();
  // The AR control panel's line and its two buttons follow the same states.
  refreshArControlStatus(true);
  if (live_stream_mode_) {
    return;
  }
  // The offline preview has its own simulated runtime.
  runtime_state_label_->setFullText(
    qar_running_ ? "Qar runtime: RUNNING (offline preview)" : "Qar runtime: STOPPED");
  runtime_state_label_->setStyleSheet(
    qar_running_ ? "font-weight: bold; color: #27ae60;" : "font-weight: bold;");
}

void QarStreamingPanel::refreshPeerList()
{
  if (peer_list_ == nullptr) {
    return;
  }

  QarPeerId previous{};
  const bool had_selection = selectedPeerId(previous);

  peer_list_->clear();
  for (const RvizPeerEntry & entry : peer_model_.peers()) {
    QString text = QString::fromStdString(entry.label) +
      QString("  [%1x%2 @ %3fps]").arg(entry.width).arg(entry.height).arg(entry.fps);
    if (entry.streaming) {
      text += "  STREAMING";
    }
    auto * item = new QListWidgetItem(text, peer_list_);
    const QByteArray id_bytes(
      reinterpret_cast<const char *>(entry.id.data), static_cast<int>(sizeof(entry.id.data)));
    item->setData(Qt::UserRole, id_bytes);
    if (had_selection && qar_ogre_streaming::peer_id_equal(entry.id, previous)) {
      peer_list_->setCurrentItem(item);
    }
  }
}

bool QarStreamingPanel::selectedPeerId(QarPeerId & out_id) const
{
  if (peer_list_ == nullptr) {
    return false;
  }
  QListWidgetItem * item = peer_list_->currentItem();
  if (item == nullptr) {
    return false;
  }
  const QByteArray bytes = item->data(Qt::UserRole).toByteArray();
  if (bytes.size() != static_cast<int>(sizeof(out_id.data))) {
    return false;
  }
  std::memcpy(out_id.data, bytes.constData(), sizeof(out_id.data));
  return true;
}

// ===========================================================================
//  ROS topic browser + AR GUI panels
// ===========================================================================

void QarStreamingPanel::ensureDisplayCatalog()
{
  if (display_catalog_ready_) {
    return;
  }
  display_catalog_ready_ = true;  // one attempt; a failure is not worth retrying per click

  // rviz_common::DisplayFactory already builds this index, but its header lives in
  // rviz_common's src/ and is NOT installed — getDisplayFactory() hands back an
  // incomplete type. So walk the same manifests ourselves (see
  // display_class_catalog.hpp).
  //
  // Discovery goes through the ament resource index rather than
  // pluginlib::ClassLoader: <pluginlib/class_loader.hpp> includes <tinyxml2.h>,
  // and the ROS 2 Humble Windows distro ships tinyxml2's CMake config but NOT its
  // headers, so that include does not compile here. The index is the same source
  // of truth pluginlib itself reads — `pluginlib_export_plugin_description_file`
  // registers each manifest under the `rviz_common__pluginlib__plugin` resource
  // type as "<package> -> <path relative to its install prefix>".
  try {
    const auto resources =
      ament_index_cpp::get_resources("rviz_common__pluginlib__plugin");
    for (const auto & [package, _] : resources) {
      std::string content;
      std::string prefix;
      if (!ament_index_cpp::get_resource(
          "rviz_common__pluginlib__plugin", package, content, &prefix))
      {
        continue;
      }
      // One package may register several manifests, one per line.
      const QStringList relative_paths =
        QString::fromStdString(content).split('\n', Qt::SkipEmptyParts);
      for (const QString & relative : relative_paths) {
        const QString manifest =
          QString::fromStdString(prefix) + '/' + relative.trimmed();
        QFile file(manifest);
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
          continue;  // a broken plugin must not sink the whole catalog
        }
        display_catalog_.add_manifest(QString::fromUtf8(file.readAll()));
      }
    }
  } catch (const std::exception & e) {
    appendLog(QString("TOPICS: could not enumerate RViz displays: %1").arg(e.what()));
    return;
  }

  appendLog(
    QString("TOPICS: indexed %1 message type(s) across the installed RViz displays.")
    .arg(display_catalog_.type_count()));
}

QString QarStreamingPanel::createDisplayForTopic(const AddTopicSelection & selection)
{
  if (selection.display_class.isEmpty()) {
    return "no RViz display handles " + selection.message_type;
  }
  if (getDisplayContext() == nullptr) {
    return "no RViz DisplayContext";
  }
  rviz_common::DisplayGroup * root = getDisplayContext()->getRootDisplayGroup();
  if (root == nullptr) {
    return "RViz has no root display group";
  }

  // These four steps ARE VisualizationManager::createDisplay + addDisplay, which
  // this plugin cannot call directly (see the display_group.hpp include note).
  rviz_common::Display * display = root->createDisplay(selection.display_class);
  if (display == nullptr) {
    return "RViz refused to create a " + selection.display_class + " display";
  }
  root->addDisplay(display);
  display->initialize(getDisplayContext());
  display->setName(selection.name);

  // No success check here on purpose: for an unloadable plugin RViz hands back a
  // FailedDisplay whose getClassId() is the REQUESTED id (it calls
  // setClassId(desired_class_id)), so there is nothing cheap to compare against.
  // That is fine — a FailedDisplay appears in RViz's own display tree with an
  // error icon and message, which is exactly what RViz's native "Add by topic"
  // does too.

  // setTopic is exactly what RViz's own "New display by topic" window calls.
  display->setTopic(selection.name, selection.message_type);
  display->setEnabled(true);
  return QString();
}

void QarStreamingPanel::pinWatchedTopic(const AddTopicSelection & selection)
{
  for (const auto & existing : watched_topics_) {
    if (existing.name == selection.name) {
      return;
    }
  }
  watched_topics_.push_back(selection);

  auto * item = new QListWidgetItem(
    QString("%1  [%2]").arg(selection.name, selection.message_type), topic_watch_list_);
  item->setData(Qt::UserRole, selection.name);
  item->setToolTip(
    selection.display_class.isEmpty()
    ? QString("%1\nNo RViz display for this type.").arg(selection.name)
    : QString("%1\nDisplay: %2").arg(selection.name, selection.display_class));
}

void QarStreamingPanel::onAddTopic()
{
  ensureDisplayCatalog();

  auto entries = queryRosGraph();
  if (entries.empty()) {
    appendLog("GRAPH: no ROS node, or nothing visible on the graph.");
  }

  AddTopicDialog dialog(std::move(entries), display_catalog_, this);
  // The dialog never touches ROS itself; a refresh comes back here for a fresh
  // listing, which keeps every rclcpp call on the GUI thread with the rest.
  connect(
    &dialog, &AddTopicDialog::refreshRequested, this,
    [this, &dialog]() { dialog.setEntries(queryRosGraph()); });

  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const AddTopicSelection selection = dialog.selection();
  if (selection.empty()) {
    return;
  }

  // For a TOPIC, "Add" creates the matching RViz display AND pins it to the watch
  // list. The optional third thing is the generated AR panel — and when that's
  // what the operator asked for, an IMAGE topic (sensor_msgs/Image or
  // CompressedImage) gets NO RViz display at all: exposing a topic as an AR web
  // panel must not add a display that was not asked for. (Skipping only
  // Image/Camera displays would let a colour video exposed this way still get
  // whatever else the catalog offers for sensor_msgs/Image, such as a DepthCloud
  // display.) Skipped entirely rather than created-then-hidden. See
  // should_skip_display_for_exposed_topic().
  if (selection.kind == RosEntityKind::Topic) {
    const bool skip_display = should_skip_display_for_exposed_topic(
      selection.expose_as_ar_tool, selection.message_type.toStdString(),
      selection.display_class.toStdString());
    if (skip_display) {
      appendLog(
        QString("TOPICS: no RViz display created for %1 [%2] — it is exposed as a QAR "
          "AR tool, and exposing an image topic must not add a display that was not "
          "asked for (candidate was %3).")
        .arg(
          selection.name, selection.message_type,
          selection.display_class.isEmpty() ? QString("none") : selection.display_class));
    } else {
      const QString error = createDisplayForTopic(selection);
      if (error.isEmpty()) {
        appendLog(
          QString("TOPICS: added display %1 for %2.")
          .arg(selection.display_class, selection.name));
      } else {
        // Still pin it: a topic with no display is legitimately watchable.
        appendLog(QString("TOPICS: %1 (%2) — added to the watch list only.")
          .arg(selection.name, error));
      }
    }
    pinWatchedTopic(selection);
    Q_EMIT configChanged();  // the watched topics are saved in the RViz config
  }

  if (!selection.expose_as_ar_tool) {
    return;
  }
  const QString expose_error = exposeEntity(selection);
  if (!expose_error.isEmpty()) {
    setLastError("AR tool: " + expose_error);
    appendLog(QString("AR TOOL: could not expose %1 — %2")
      .arg(selection.name, expose_error));
    return;
  }
  Q_EMIT configChanged();  // the tools are saved in the RViz config
}

void QarStreamingPanel::onRemoveWatchedTopic()
{
  auto * item = topic_watch_list_->currentItem();
  if (item == nullptr) {
    return;
  }
  const QString topic = item->data(Qt::UserRole).toString();
  watched_topics_.erase(
    std::remove_if(
      watched_topics_.begin(), watched_topics_.end(),
      [&topic](const AddTopicSelection & s) { return s.name == topic; }),
    watched_topics_.end());
  delete topic_watch_list_->takeItem(topic_watch_list_->row(item));
  // The RViz display is deliberately left alone: it is now an ordinary display
  // the operator owns, and silently deleting it from here would be surprising.
  appendLog(QString("TOPICS: stopped watching %1 (its display, if any, stays).").arg(topic));
  Q_EMIT configChanged();  // the watched topics are saved in the RViz config
}

QString QarStreamingPanel::ensurePanelManager()
{
  if (panel_manager_) {
    return QString();
  }
  if (!sessionReadyForPanels()) {
    return "QarOS session is not running — connect to QarOS first (live mode)";
  }

  // The input source first, so the factory can hand it to every panel it mints.
  // This is the whole click path: a streamed QWidget reacts to being poked in AR
  // through a per-panel contact binding (qar_ogre_adapter
  // docs/QAROS_INTEGRATION_NOTES.md, "Panel pixel coordinates and
  // content_scale"). It is
  // qar_gui_panels_subscribe_all_gesture_events, one reader carrying hover / tap /
  // long-press / DRAG, so the same source also makes a QSlider handle draggable
  // in AR.
  // The lane of the owner takes the cancel and the destroy of its tokens when the last owner lets
  // go on this thread, so a Hub that does not answer cannot hold the GUI thread there.
  panel_input_source_ = std::make_shared<qar_capi_panels::QarCApiPanelInputSource>(
    qar_factory_->session(), qar_factory_->release_lane());

  panel_sender_factory_ = std::make_shared<qar_capi_panels::QarCApiPanelSenderFactory>(
    qar_factory_.get(), panel_input_source_);

  qar_qt_streaming::QtPanelStreamingConfig config;
  config.panel_sender_factory = panel_sender_factory_;
  // Drained on the Qt GUI thread. The QarOS callback thread only ever reaches
  // the queue inside the source.
  config.input_source = panel_input_source_;
  // ...but NOT from inside tick(), because tick() runs in a QTimer handler and
  // a delivered click can enter QDialog::exec(). scheduleArPanelInputPump()
  // owns the drain instead, from a posted event.
  config.pump_input_in_tick = false;
  const QString error = startPanelManager(std::move(config));
  if (!error.isEmpty()) {
    panel_sender_factory_.reset();
    panel_input_source_.reset();
  }
  return error;
}

QString QarStreamingPanel::startPanelManager(qar_qt_streaming::QtPanelStreamingConfig config)
{
  // The manager's diagnostics: without a sink `emit_diagnostic` has nowhere to go,
  // and every line it produces — panel added, dialog promoted, panel closed, the
  // "never served a frame" warning — is lost from the .err.log. The panel IS the
  // sink, and it forwards to appendLog.
  config.diagnostics = this;
  // The stable QarOS name of every panel is made from its key and this scope: the same name
  // finds the same panel in the next session, so a panel that was hidden at the end of one
  // session is found and shown again.
  config.name_scope = seam::NameScope{
    name_scope_.program_tag, name_scope_.instance, name_scope_.host};
  // What a size change of a window does to its QarOS panel (QAR_PANEL_RESIZE): by default a size
  // change makes a new QarOS panel and the old one stays hidden, so a visible panel never has its
  // video sender released and made again and no QarOS panel is closed, whatever the close mode.
  // Each stream keeps at most max_replaced_panels hidden panels as a ring: with the ring full, the
  // next size is served by the oldest hidden panel. The library's own default, swap, applies only
  // when the variable names it.
  {
    const QByteArray resize_text = qgetenv(qar_qt_streaming::kPanelResizeModeEnv);
    const qar_qt_streaming::PanelResizeModeChoice resize =
      qar_qt_streaming::parse_panel_resize_mode(
      resize_text.isEmpty() ? nullptr : resize_text.constData());
    config.resize_mode =
      resize.explicitly_chosen ? resize.mode : qar_qt_streaming::PanelResizeMode::NewPanel;
    config.max_replaced_panels = 8;
    if (!resize.warning.empty()) {
      appendLog(
        QString("AR PANEL: %1='%2' is not a resize mode (expected 'swap', 'new-panel' or "
          "'defer'); using 'new-panel'.")
        .arg(QString::fromLatin1(qar_qt_streaming::kPanelResizeModeEnv),
          QString::fromUtf8(resize_text).trimmed()));
    } else if (!resize.explicitly_chosen) {
      appendLog(
        "AR PANEL: size changes make a new QarOS panel and keep the old one hidden "
        "(QAR_PANEL_RESIZE unset; set swap or defer to change)");
    }
  }
  // The frame of QarOS in every AR panel (QAR_PANEL_AR_FRAME, else the library default); the
  // height of a panel that is placed before it exists comes from the manager (ar_panel_height_m).
  config.ar_frame = ar_frame_;
  // What a closing Qt window does to its AR panel: park it (hidden in AR, nothing closed while
  // the session runs) while "AR Visibility" says hide, else destroy it (the default) or keep it
  // as a closed-window notice, as the "AR Panel Close Mode" setting says
  // (QAR_PANEL_CLOSE_MODE=destroy|notice when set and acceptable; any other text is refused
  // when the settings are resolved, with a SETTINGS: line). The mode is taken here, when the
  // manager starts, and again whenever either setting changes (syncPanelCloseMode()).
  const qar_qt_streaming::PanelCloseModeChoice close_choice = closeModeFromSettings();
  config.close_mode = close_choice.mode;
  if (!close_choice.warning.empty()) {
    appendLog(QString("AR PANEL: %1").arg(QString::fromStdString(close_choice.warning)));
  }
  appendLog(
    QString("AR PANEL: close mode '%1' (%2) - a streamed window that closes %3.")
    .arg(
      QString::fromLatin1(qar_qt_streaming::to_string(close_choice.mode)),
      close_choice.mode == qar_qt_streaming::PanelCloseMode::Park
      ? QString("AR Visibility is hide: %1")
        .arg(settingSourceWords(effective_settings_, settings_key::kArVisibility))
      : settingSourceWords(effective_settings_, settings_key::kArPanelCloseMode),
      closeModeSentence(close_choice.mode)));
  configureWindowShuffle(config);
  try {
    panel_manager_ = std::make_unique<qar_qt_streaming::QtPanelStreamManager>(config);
  } catch (const std::exception & e) {
    return QString("could not start the AR panel manager: %1").arg(e.what());
  }
  // What the stacks of windows do is written to the log, a line for each window that is placed and
  // for each move that ends; both only read poses, and both run on this thread.
  panel_manager_->set_shuffle_reporter(
    [this](const qar_qt_streaming::QtPanelStreamManager::ShuffleEvent & event) {
      logShuffleEvent(event);
    });
  panel_manager_->set_motion_reporter(
    [this](const qar_qt_streaming::QtPanelStreamManager::MotionEvent & event) {
      logMotionEvent(event);
    });
  // A stack of windows is pushed away from the nearest head: the owner steps back, not towards
  // the wearer. Read on this thread when the first dialog of an owner opens.
  panel_manager_->set_viewer_provider(
    [this](
      const qar_qt_streaming::seam::Vector3 & around, qar_qt_streaming::seam::Vector3 & viewer) {
      double metres = 0.0;
      return nearestHead(around, viewer, metres);
    });
  // A dialog that is promoted to a panel of its own (the Add-display box, say) hangs beside its
  // owner; the ground rule keeps its lower edge off the RViz ground like every other AR panel.
  // The manager gives no key here, so the line says "dialog".
  panel_manager_->set_dialog_pose_adjuster(
    [this](const seam::Pose & top_centre, float height_m) {
      const GroundedPose grounded = liftAboveGround(to_c(top_centre), height_m);
      // The manager asks again for a dialog that waits (to place the windows behind it) and for
      // the same dialog when its panel is made: the same pose is one line, not two.
      const std::array<float, 4> seen{
        grounded.pose.position.x, grounded.pose.position.y, grounded.pose.position.z,
        grounded.raised_m};
      if (std::find(dialog_raise_logged_.begin(), dialog_raise_logged_.end(), seen) ==
        dialog_raise_logged_.end())
      {
        if (dialog_raise_logged_.size() >= kDialogRaiseMemory) {
          dialog_raise_logged_.erase(dialog_raise_logged_.begin());
        }
        dialog_raise_logged_.push_back(seen);
        logGroundRaise(QStringLiteral("dialog"), grounded);
      }
      return to_seam(grounded.pose);
    });
  // A dialog is fitted to its scroll areas on the desktop before its AR panel is created: the
  // manager measures it over a few rounds and streams it once, at the size the fit ends with, so
  // that its QarOS panel is made at the final size and a later change of the dialog's size does
  // not rebuild it. A text browser that scrolls by design is left out of the measure. A dialog
  // made below an AR copy takes the text of that copy first, so the fit measures it at the size
  // the AR user sees.
  panel_manager_->set_dialog_size_adjuster(
    [this, census = qar_qt_streaming::QtPanelStreamManager::make_census_dialog_adjuster()](
      QWidget & dialog, const QRect & room, int round) {
      // Called before the dialog is measured: a window does not take its parent's font, so a
      // dialog drawn with the style of a copy gets the text of that copy here.
      dialog_copy_text_.give(dialog);
      return census(dialog, room, round);
    });
  // A dialog is streamed as large as the AR copies of the panels: at the size of its own copy
  // where it is drawn with the style of a copy, else at the whole-panel scale of the setting,
  // whatever scale the panel that opened it has. The dialog on the desktop is not changed except
  // for the text of a copy; its capture and its place in the room are. The line in the log says
  // what the panel really got, once it exists.
  pending_dialog_scale_.clear();
  panel_manager_->set_dialog_scale_provider(
    [this](const std::string & owner_key, const QWidget & dialog) {
      return dialogScaleFor(owner_key, dialog);
    });
  panel_manager_->set_dialog_scale_reporter(
    [this](
      const std::string & owner_key, const QWidget & dialog, const std::string &,
      const qar_qt_streaming::QtPanelStreamManager::DialogScale & applied, bool)
    {
      reportDialogScale(owner_key, dialog, applied);
    });
  return QString();
}

void QarStreamingPanel::configureWindowShuffle(qar_qt_streaming::QtPanelStreamingConfig & config)
{
  // The shuffle is the setting "AR Window Shuffle" in force: the variable QAR_PANEL_SHUFFLE
  // decides when it is set and is never written, and a text that does not fit was named by the
  // settings (reportSettings()). The distances and the motion are variables only. A text that
  // does not fit is named in the log and the default stands.
  QString note;
  const bool shuffle = setting_bool(effective_settings_, settings_key::kArWindowShuffle);
  config.dialog_placement = shuffle ? qar_qt_streaming::DialogPlacement::InFront :
    qar_qt_streaming::DialogPlacement::Beside;
  // The owner steps back this far for each level behind the window in front. The library's own
  // default is shorter, so the plugin passes its value here.
  constexpr double kShuffleBackM = 0.50;
  config.shuffle.back_m = environmentNumber(
    "QAR_PANEL_SHUFFLE_BACK_M", kShuffleBackM, 0.02, 2.0, note);
  config.shuffle.drop_m = environmentNumber(
    "QAR_PANEL_SHUFFLE_DROP_M", config.shuffle.drop_m, 0.0, 1.0, note);
  config.shuffle.max_drop_m = std::max(config.shuffle.max_drop_m, 2.0 * config.shuffle.drop_m);
  // An owner that steps back behind a dialog also stands this much higher for each level, so that
  // its title bar stays visible above the dialog. The library's own default is no lift, so the
  // plugin passes its value here.
  constexpr double kShuffleLiftM = 0.12;
  config.shuffle.lift_m = environmentNumber(
    "QAR_PANEL_SHUFFLE_LIFT_M", kShuffleLiftM, 0.0, 0.5, note);
  const bool flip = environmentSwitch("QAR_PANEL_SHUFFLE_FLIP", false, note);
  // With a head known the owner moves away from it (the provider set with the manager); without
  // one it moves along -Z of its panel space. The flip turns either round.
  config.shuffle.back_sign = -1.0;
  config.shuffle.flip = flip;
  // QarOS keeps an early update of a quick series of pose updates, so a move is sent as one
  // update unless the variable asks for the animation.
  std::string motion_note;
  const QString motion_text = qEnvironmentVariable("QAR_PANEL_SHUFFLE_MOTION");
  config.motion = shuffle_motion_animated(motion_text.toStdString(), motion_note) ?
    qar_qt_streaming::MotionMode::Animated : qar_qt_streaming::MotionMode::Step;
  if (!motion_note.empty()) {
    note += (note.isEmpty() ? QString() : QStringLiteral("; ")) +
      QString::fromStdString(motion_note);
  }
  if (!note.isEmpty()) {
    appendLog("AR SHUFFLE: " + note.trimmed());
  }
  appendLog(
    QString("AR SHUFFLE: dialogs %1, back %2 m, drop %3 m (at most %4 m), lift %5 m, flip %6, "
      "motion %7")
    .arg(
      shuffle ? QStringLiteral("stand in front of their owner") : QStringLiteral("stand beside "
        "their owner"))
    .arg(config.shuffle.back_m, 0, 'f', 2)
    .arg(config.shuffle.drop_m, 0, 'f', 2)
    .arg(config.shuffle.max_drop_m, 0, 'f', 2)
    .arg(config.shuffle.lift_m, 0, 'f', 2)
    .arg(flip ? QStringLiteral("on") : QStringLiteral("off"))
    .arg(
      QString(config.motion == qar_qt_streaming::MotionMode::Step ? QStringLiteral("step")
        : QStringLiteral("animated")) +
      (motion_text.trimmed().isEmpty() ? QString() :
        QStringLiteral(" (QAR_PANEL_SHUFFLE_MOTION)"))));
}

bool QarStreamingPanel::nearestHeadDistance(
  const qar_qt_streaming::seam::Vector3 & point, double & metres)
{
  qar_qt_streaming::seam::Vector3 head{};
  return nearestHead(point, head, metres);
}

bool QarStreamingPanel::nearestHead(
  const qar_qt_streaming::seam::Vector3 & point, qar_qt_streaming::seam::Vector3 & nearest,
  double & metres)
{
  bool found = false;
  const auto consider = [&](const QarVector3 & head) {
      const double dx = static_cast<double>(point.x) - static_cast<double>(head.x);
      const double dy = static_cast<double>(point.y) - static_cast<double>(head.y);
      const double dz = static_cast<double>(point.z) - static_cast<double>(head.z);
      const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (!found || distance < metres) {
        metres = distance;
        nearest = qar_qt_streaming::seam::Vector3{head.x, head.y, head.z};
        found = true;
      }
    };
  // The heads as they are, from the eye poses of each stream; the head an instance was placed
  // by is the fallback when no stream reports one.
  if (manager_) {
    for (const QarPeerId & id : live_peers_) {
      qar_ogre_streaming::OgreQarStereoStream * stream = manager_->get_stream(id);
      QarPose left{};
      QarPose right{};
      QarVector3 head{};
      QarVector3 gaze{};
      if (stream != nullptr && stream->last_eye_poses(left, right) &&
        head_from_eye_poses(left, right, scene_placement_, head, gaze))
      {
        consider(head);
      }
    }
  }
  if (!found) {
    for (const ArControlInstance & instance : control_instances_) {
      if (instance.has_head) {
        consider(instance.head);
      }
    }
  }
  return found;
}

void QarStreamingPanel::logShuffleEvent(
  const qar_qt_streaming::QtPanelStreamManager::ShuffleEvent & event)
{
  const auto words = [](const qar_qt_streaming::seam::Vector3 & v) {
      return QString("%1, %2, %3")
        .arg(static_cast<double>(v.x), 0, 'f', 2)
        .arg(static_cast<double>(v.y), 0, 'f', 2)
        .arg(static_cast<double>(v.z), 0, 'f', 2);
    };
  const double dx = static_cast<double>(event.to.position.x - event.from.position.x);
  const double dy = static_cast<double>(event.to.position.y - event.from.position.y);
  const double dz = static_cast<double>(event.to.position.z - event.from.position.z);
  double before = 0.0;
  double after = 0.0;
  const bool heads_known =
    nearestHeadDistance(event.from.position, before) &&
    nearestHeadDistance(event.to.position, after);
  const QString heads = heads_known
    ? QString("nearest head %1 m -> %2 m").arg(before, 0, 'f', 2).arg(after, 0, 'f', 2)
    : QStringLiteral("nearest head unknown");
  // The edges of the window that moves (top = y of its top-centre pose, bottom = top - height) and
  // how far its title bar stands above the top of the window directly in front of it.
  const double top_to = static_cast<double>(event.to.position.y);
  const double top_from = static_cast<double>(event.from.position.y);
  const bool height_known = event.height_m > 0.0;
  const auto edges = [&](bool moved) {
      QString text = moved
        ? QString("top %1 -> %2 m").arg(top_from, 0, 'f', 2).arg(top_to, 0, 'f', 2)
        : QString("top %1 m").arg(top_to, 0, 'f', 2);
      if (height_known) {
        text += moved
          ? QString(", bottom %1 -> %2 m").arg(top_from - event.height_m, 0, 'f', 2)
            .arg(top_to - event.height_m, 0, 'f', 2)
          : QString(", bottom %1 m").arg(top_to - event.height_m, 0, 'f', 2);
      }
      if (std::isfinite(event.front_top_y) && std::isfinite(event.front_height_m)) {
        const double margin = top_to - event.front_top_y;
        text += QString("; window in front: top %1, bottom %2 m, title bar %3 m %4 its top")
          .arg(event.front_top_y, 0, 'f', 2)
          .arg(event.front_top_y - event.front_height_m, 0, 'f', 2)
          .arg(std::fabs(margin), 0, 'f', 2)
          .arg(margin >= 0.0 ? QStringLiteral("above") : QStringLiteral("below"));
      }
      return text;
    };
  if (event.level == 0) {
    // The window in front takes the place of its owner (the owner's home pose); the distance
    // between the two poses is the rise of the ground rule, not a step back.
    appendLog(
      QString("AR SHUFFLE: '%1' in front of '%2' at (%3) (%4); %5; %6")
      .arg(
        QString::fromStdString(printableText(event.window_key, 80)),
        QString::fromStdString(printableText(event.owner_key, 80)), words(event.to.position))
      .arg(
        dy > 0.0005 ? QString("raised %1 m by the ground rule").arg(dy, 0, 'f', 2)
        : QStringLiteral("not raised"),
        heads, edges(false)));
    return;
  }
  appendLog(
    QString("AR SHUFFLE: '%1' of '%2' level %3 back %4 m along %5Z of the panel: (%6) -> (%7); "
      "%8; %9")
    .arg(
      QString::fromStdString(printableText(event.window_key, 80)),
      QString::fromStdString(printableText(event.owner_key, 80)))
    .arg(event.level)
    .arg(std::sqrt(dx * dx + dy * dy + dz * dz), 0, 'f', 2)
    .arg(event.sign < 0.0 ? QStringLiteral("-") : QStringLiteral("+"))
    .arg(words(event.from.position), words(event.to.position), heads, edges(true)));
}

void QarStreamingPanel::logMotionEvent(
  const qar_qt_streaming::QtPanelStreamManager::MotionEvent & event)
{
  appendLog(
    QString("AR MOTION: '%1' %2 steps in %3 ms (%4)")
    .arg(QString::fromStdString(printableText(event.key, 80)))
    .arg(event.steps)
    .arg(event.ms, 0, 'f', 0)
    .arg(event.mode == qar_qt_streaming::MotionMode::Step ? QStringLiteral("step")
      : QStringLiteral("animated")));
}

QString QarStreamingPanel::closeModeSentence(qar_qt_streaming::PanelCloseMode mode)
{
  switch (mode) {
    case qar_qt_streaming::PanelCloseMode::Destroy:
      return QStringLiteral("has its AR panel closed and its video sender destroyed");
    case qar_qt_streaming::PanelCloseMode::Notice:
      return QStringLiteral(
        "leaves its AR panel up as a closed-window notice and keeps its video sender until the "
        "session ends");
    case qar_qt_streaming::PanelCloseMode::Park:
      break;
  }
  return QStringLiteral(
    "is hidden and parked in AR: nothing is closed while the session runs, its QarOS panel and "
    "video sender are kept until it ends, and opening the window again shows the panel again");
}

qar_qt_streaming::PanelCloseModeChoice QarStreamingPanel::closeModeFromSettings() const
{
  if (arVisibilityHides()) {
    qar_qt_streaming::PanelCloseModeChoice choice;
    choice.mode = qar_qt_streaming::PanelCloseMode::Park;
    choice.explicitly_chosen = true;
    return choice;
  }
  const std::string text = setting_text(effective_settings_, settings_key::kArPanelCloseMode);
  return qar_qt_streaming::parse_panel_close_mode(text.c_str());
}

void QarStreamingPanel::syncPanelCloseMode()
{
  if (!panel_manager_) {
    return;  // ensurePanelManager() takes the mode when the manager starts
  }
  const qar_qt_streaming::PanelCloseMode mode = closeModeFromSettings().mode;
  if (panel_manager_->close_mode() == mode) {
    return;
  }
  panel_manager_->set_close_mode(mode);
  appendLog(
    QString("AR PANEL: close mode is now '%1' - a streamed window that closes %2; panels that "
      "are parked or show a notice stay as they are.")
    .arg(QString::fromLatin1(qar_qt_streaming::to_string(mode)), closeModeSentence(mode)));
}

QarStreamingPanel::GroundedPose QarStreamingPanel::liftAboveGround(
  const QarPose & top_centre, float height_m)
{
  // The scene can be moved, turned and scaled by grabbing it, so the ground is read where it is.
  refreshScenePlacement();
  GroundedPose grounded;
  grounded.ground_room_y = scene_ground_room_y(
    scene_placement_, top_centre.position.x, top_centre.position.z, volume_center_y_m_);
  grounded.raised_m = ground_raise_m(top_centre, height_m, grounded.ground_room_y);
  grounded.pose = keep_above_ground(top_centre, height_m, grounded.ground_room_y);
  return grounded;
}

void QarStreamingPanel::readArFrame()
{
  // QarOS draws the video of a stream panel at the full panel width under its title bar when it
  // fits there, and otherwise scrolls it behind a track that narrows it. The library therefore
  // makes a panel a fit margin taller than its video needs and gives a dialog the width its height
  // needs (qar_qt_streaming's panel_geometry.hpp). The four insets and the margin come from
  // QAR_PANEL_AR_FRAME; QAR_PANEL_AR_HEADROOM, one number, sets the top inset when that is not
  // set.
  const QByteArray frame_text = qEnvironmentVariable("QAR_PANEL_AR_FRAME").toUtf8();
  const QByteArray headroom_text = qEnvironmentVariable("QAR_PANEL_AR_HEADROOM").toUtf8();
  const qar_qt_streaming::PanelFrame defaults{};
  const ArFrameChoice choice = parse_ar_frame(
    frame_text.isEmpty() ? nullptr : frame_text.constData(),
    headroom_text.isEmpty() ? nullptr : headroom_text.constData(),
    ArFrameInsets{
      defaults.top_m, defaults.bottom_m, defaults.left_m, defaults.right_m,
      defaults.fit_margin_m});
  ar_frame_ = qar_qt_streaming::PanelFrame{
    choice.insets.top_m, choice.insets.bottom_m, choice.insets.left_m, choice.insets.right_m,
    choice.insets.fit_margin_m};
  if (!choice.warning.empty()) {
    appendLog(QString("LIVE: WARNING: %1").arg(QString::fromStdString(choice.warning)));
  }
  appendLog(
    QString("LIVE: AR panel frame top %1, bottom %2, left %3, right %4 m, fit margin %5 m (QarOS "
      "draws a stream panel's video at the full panel width under its title bar when it fits "
      "there and otherwise adds a scroll track at the right: a panel is made as tall as the "
      "video needs plus the margin, a dialog as narrow; source: %6%7)")
    .arg(ar_frame_.top_m, 0, 'f', 3)
    .arg(ar_frame_.bottom_m, 0, 'f', 3)
    .arg(ar_frame_.left_m, 0, 'f', 3)
    .arg(ar_frame_.right_m, 0, 'f', 3)
    .arg(ar_frame_.fit_margin_m, 0, 'f', 3)
    .arg(QString::fromLatin1(to_string(choice.source)))
    .arg(choice.headroom_ignored ?
      QStringLiteral(", QAR_PANEL_AR_HEADROOM ignored") : QString()));
}

QarVector3 QarStreamingPanel::fixedPanelPosition(float room_x, float room_z)
{
  // The room is the default: the top edge is at a fixed height and nothing is read. Hung from the
  // ground, the scene is read where it is now (it can be moved by grabbing it).
  if (fixed_pose_mode_ == FixedPoseMode::Ground) {
    refreshScenePlacement();
  }
  return QarVector3{
    room_x,
    fixed_panel_top_y(fixed_pose_mode_, scene_placement_, room_x, room_z, volume_center_y_m_),
    room_z};
}

void QarStreamingPanel::logGroundRaise(const QString & label, const GroundedPose & grounded)
{
  if (!(grounded.raised_m > 0.0f)) {
    return;
  }
  appendLog(
    QString("AR PANEL: '%1' raised by %2 m so that its lower edge lies %3 m above the RViz "
      "ground (room y %4).")
    .arg(label)
    .arg(static_cast<double>(grounded.raised_m), 0, 'f', 2)
    .arg(static_cast<double>(kPanelGroundMarginM), 0, 'f', 2)
    .arg(static_cast<double>(grounded.ground_room_y), 0, 'f', 2));
}

ArCopySize QarStreamingPanel::globalArCopySize() const
{
  ArCopySize size = ArCopySize::Enlarged;
  ar_copy_size_from_word(setting_text(effective_settings_, settings_key::kArCopySize), size);
  return size;
}

double QarStreamingPanel::arCopyEnlargedFactor() const
{
  const double factor = setting_double(effective_settings_, settings_key::kArCopyScale);
  return factor >= kArCopyScaleMin && factor <= kArCopyScaleMax ? factor : kArCopyScaleDefault;
}

ArCopySize QarStreamingPanel::arCopySizeFor(const std::string & key) const
{
  const auto own = ar_copy_choice_.find(key);
  return own != ar_copy_choice_.end() ? own->second : globalArCopySize();
}

double QarStreamingPanel::arCopyOverallFactor() const
{
  const double factor = setting_double(effective_settings_, settings_key::kArCopyOverallScale);
  return factor >= kArCopyOverallScaleMin && factor <= kArCopyOverallScaleMax ?
         factor : kArCopyOverallScaleDefault;
}

bool QarStreamingPanel::usesControlsCopy(const std::string & key) const
{
  if (key == kHiddenDisplaysKey) {
    return true;
  }
  if (key == kSelfPanelKey) {
    return self_ar_copy_ != nullptr;
  }
  return ar_copy_panels_.count(key) > 0 && ar_copy_class_mismatch_.count(key) == 0;
}

bool QarStreamingPanel::controlsCopyExpected(const std::string & key) const
{
  if (usesControlsCopy(key)) {
    return true;
  }
  if (key == kSelfPanelKey) {
    return self_ar_copy_enabled_ && !self_ar_copy_failed_;
  }
  return ar_copy_failed_.count(key) == 0 && ar_copy_dock_keys_.count(key) > 0;
}

ArCopyScale QarStreamingPanel::arCopyScaleFor(
  const std::string & key, const QWidget & widget) const
{
  const ArCopySize size = arCopySizeFor(key);
  const bool own_choice = ar_copy_choice_.count(key) > 0;
  const double factor = arCopyEnlargedFactor();
  // A copy that draws its controls larger keeps its text at the size a native copy has: its
  // metres and its render scale follow the overall factor, its controls follow the style.
  const bool controls = usesControlsCopy(key);
  const double metres_factor = controls ? arCopyOverallFactor() : factor;
  float native_height_m = 0.0f;
  float wanted_height_m = 0.0f;
  if (size == ArCopySize::Enlarged && panel_manager_) {
    // The frame of QarOS is in metres and does not scale: the height at the wanted factor is
    // asked of the manager, with the options the stream would get.
    qar_qt_streaming::PanelStreamOptions options;
    native_height_m = panel_manager_->ar_panel_height_m(widget, options);
    options.meters_per_logical_px = qar_qt_streaming::kDefaultMetersPerLogicalPx * metres_factor;
    options.render_scale = metres_factor;
    wanted_height_m = panel_manager_->ar_panel_height_m(widget, options);
  }
  if (controls) {
    return ar_copy_controls_scale(
      size, factor, metres_factor, native_height_m, wanted_height_m, own_choice);
  }
  return ar_copy_scale(size, factor, native_height_m, wanted_height_m, own_choice);
}

std::optional<qar_qt_streaming::QtPanelStreamManager::DialogScale>
QarStreamingPanel::dialogScaleFor(const std::string & owner_key, const QWidget & dialog)
{
  if (!panel_manager_) {
    return std::nullopt;
  }
  const bool own_choice = ar_copy_choice_.count(owner_key) > 0;
  const double factor = arCopyEnlargedFactor();
  // The window decides, not the key of its owner: RViz parents its colour picker and its input
  // boxes into the panel they were opened from, and the spreader of an AR copy gives the style to
  // every window made below the copy. Such a dialog is drawn with controls of the copy's size
  // already; streaming it at the whole-panel factor as well would enlarge it twice.
  const qar_qt_streaming::EnlargedControlsStyle * const style =
    qar_qt_streaming::enlarged_controls_style_of(&dialog);
  ArDialogScaleInputs inputs;
  inputs.styled = style != nullptr;
  inputs.control_factor = style != nullptr ? style->factor() : factor;
  inputs.size = arCopySizeFor(owner_key);
  inputs.enlarged_factor = factor;
  inputs.overall_factor = arCopyOverallFactor();
  inputs.panel_choice = own_choice;
  // The heights are the ones the manager gives the panel of this dialog (its video at the width
  // of the dialog, which has the text of its copy by now), at the default metres and at the
  // metres of the factor the rule uses.
  if (inputs.styled || inputs.size == ArCopySize::Enlarged) {
    const double wanted = inputs.styled ? inputs.overall_factor : factor;
    qar_qt_streaming::PanelStreamOptions options;
    options.dialog_panel = true;
    inputs.native_height_m = panel_manager_->ar_panel_height_m(dialog, options);
    options.meters_per_logical_px = qar_qt_streaming::kDefaultMetersPerLogicalPx * wanted;
    options.render_scale = wanted;
    inputs.height_at_wanted_m = panel_manager_->ar_panel_height_m(dialog, options);
  }
  PendingDialogScale pending;
  pending.scale = ar_dialog_scale(inputs);
  pending.text_scale = inputs.styled ? dialog_copy_text_.text_scale_of(dialog) : 0.0;
  pending_dialog_scale_[&dialog] = pending;
  // A dialog that is dismissed (deleted) while it waits for its panel never reports: its entry is
  // dropped with it, once per dialog.
  if (watched_dialogs_.insert(&dialog).second) {
    const QWidget * const key = &dialog;
    connect(
      &dialog, &QObject::destroyed, this,
      [this, key]() {
        pending_dialog_scale_.erase(key);
        watched_dialogs_.erase(key);
      });
  }
  qar_qt_streaming::QtPanelStreamManager::DialogScale out;
  out.meters_per_logical_px = qar_qt_streaming::kDefaultMetersPerLogicalPx * pending.scale.factor;
  out.render_scale = pending.scale.render_scale;
  return out;
}

void QarStreamingPanel::reportDialogScale(
  const std::string & owner_key, const QWidget & dialog,
  const qar_qt_streaming::QtPanelStreamManager::DialogScale & applied)
{
  const auto found = pending_dialog_scale_.find(&dialog);
  if (found == pending_dialog_scale_.end()) {
    return;
  }
  PendingDialogScale pending = found->second;
  pending_dialog_scale_.erase(found);
  // The stream's own numbers are what the panel has, so they are what the line says.
  pending.scale.factor =
    applied.meters_per_logical_px / qar_qt_streaming::kDefaultMetersPerLogicalPx;
  pending.scale.render_scale = applied.render_scale;
  appendLog(
    QString::fromStdString(
      ar_dialog_scale_line(
        dialog.windowTitle().toStdString(), owner_key, pending.scale, pending.text_scale)));
}


float QarStreamingPanel::panelSlotStepM() const
{
  return globalArCopySize() == ArCopySize::Enlarged ?
         panel_slot_step_m(arCopyEnlargedFactor()) : kPanelSlotStepM;
}

double QarStreamingPanel::arCopyShownFactor(const std::string & key) const
{
  // The factor a running copy has (the height limit may have lowered it). A key that does not
  // stream has none, whatever an earlier stream left in the table: it gets the enlarged factor
  // when it starts. A copy that draws its controls larger shows the factor of its controls.
  const bool streams = panel_manager_ && panel_manager_->has_panel(key) &&
    !panel_manager_->is_tombstoned(key);
  const auto running = stream_scale_.find(key);
  if (streams && running != stream_scale_.end()) {
    if (running->second.method == ArCopyMethod::EnlargedControls) {
      if (running->second.control_factor >= 1.0) {
        return running->second.control_factor;
      }
    } else if (running->second.factor >= 1.0) {
      return running->second.factor;
    }
  }
  return arCopyEnlargedFactor();
}

std::string QarStreamingPanel::arCopyCaptionSize(const std::string & key) const
{
  if (!ar_copy_scales_key(key)) {
    return std::string();
  }
  const ArCopySize size = arCopySizeFor(key);
  // The scale a running stream has (the height limit may have lowered it), else the scale the
  // next stream starts with.
  const bool streams = panel_manager_ && panel_manager_->has_panel(key) &&
    !panel_manager_->is_tombstoned(key);
  const auto running = stream_scale_.find(key);
  if (streams && running != stream_scale_.end()) {
    return ar_copy_caption(running->second, size);
  }
  ArCopyScale next;
  if (controlsCopyExpected(key)) {
    next.method = ArCopyMethod::EnlargedControls;
    next.control_factor = size == ArCopySize::Enlarged ? arCopyEnlargedFactor() : 1.0;
    next.factor = size == ArCopySize::Enlarged ? arCopyOverallFactor() : 1.0;
  } else {
    next.factor = size == ArCopySize::Enlarged ? arCopyEnlargedFactor() : 1.0;
  }
  return ar_copy_caption(next, size);
}

QWidget * QarStreamingPanel::arCopyWidgetFor(const std::string & key) const
{
  if (key == kSelfPanelKey) {
    return self_ar_copy_ ? static_cast<QWidget *>(self_ar_copy_.get()) :
           const_cast<QarStreamingPanel *>(this);
  }
  if (key == kHiddenDisplaysKey) {
    return hidden_displays_.get();
  }
  const auto copy = ar_copy_panels_.find(key);
  if (copy != ar_copy_panels_.end() && ar_copy_class_mismatch_.count(key) == 0) {
    return copy->second.get();
  }
  for (const auto & streamed : streamed_panels_) {
    if (streamed.first == key) {
      return streamed.second.data();
    }
  }
  return nullptr;
}

qar_qt_streaming::EnlargedControlsStyle * QarStreamingPanel::arControlsStyle(double factor)
{
  auto found = ar_controls_styles_.find(factor);
  if (found == ar_controls_styles_.end()) {
    auto style = std::make_unique<qar_qt_streaming::EnlargedControlsStyle>(factor);
    appendLog(
      QString("AR PANEL: AR copies draw their controls x%1 with the '%2' style; their text keeps "
        "its size.").arg(QString::number(style->factor(), 'f', 2), style->base_key()));
    found = ar_controls_styles_.emplace(factor, std::move(style)).first;
  }
  return found->second.get();
}

QStyle * QarStreamingPanel::arCopyStyleFor(const std::string & key)
{
  return arCopySizeFor(key) == ArCopySize::Enlarged ? arControlsStyle(arCopyEnlargedFactor())
                                                    : nullptr;
}

bool QarStreamingPanel::applyArCopyStyle(const std::string & key, QWidget & copy)
{
  const double factor =
    arCopySizeFor(key) == ArCopySize::Enlarged ? arCopyEnlargedFactor() : 0.0;
  const auto had = ar_copy_styled_.find(key);
  if (had != ar_copy_styled_.end() && had->second == factor) {
    return false;
  }
  QStyle * const style = arCopyStyleFor(key);
  ArCopyText text;
  if (self_ar_copy_ && &copy == self_ar_copy_.get()) {
    self_ar_copy_->set_style(style);
    text = ar_copy_text_from_environment(style != nullptr);
  } else {
    // The text first: the style centres a form label against the size hint of its field.
    text = set_ar_copy_text(copy, style != nullptr);
    if (style != nullptr) {
      qar_qt_streaming::apply_style_to_tree(&copy, style);
      install_ar_copy_property_delegate(copy);
    } else {
      qar_qt_streaming::remove_style_from_tree(&copy);
      remove_ar_copy_property_delegate(copy);
    }
  }
  appendLog(QString::fromStdString(ar_copy_text_line(key, text.scale, text.hinting)));
  ar_copy_styled_[key] = factor;
  // The windows below the copy have taken or lost the style with it; their text follows.
  dialog_copy_text_.sync();
  return true;
}

int QarStreamingPanel::arCopyWidthFor(const std::string & key, int base_width) const
{
  return ar_copy_width_px(
    base_width, arCopySizeFor(key) == ArCopySize::Enlarged ? arCopyEnlargedFactor() : 1.0);
}

int QarStreamingPanel::fittedArCopyHeight(const std::string & key, int fallback) const
{
  const auto styled = ar_copy_styled_.find(key);
  const auto found = ar_copy_fitted_height_.find(
    {key, styled != ar_copy_styled_.end() ? styled->second : 0.0});
  return found != ar_copy_fitted_height_.end() ? found->second : fallback;
}

void QarStreamingPanel::rememberFittedArCopyHeight(const std::string & key, int height)
{
  const auto styled = ar_copy_styled_.find(key);
  ar_copy_fitted_height_[{key, styled != ar_copy_styled_.end() ? styled->second : 0.0}] = height;
}

bool QarStreamingPanel::restyleArCopy(const std::string & key)
{
  QWidget * const copy = arCopyWidgetFor(key);
  if (copy == nullptr || !usesControlsCopy(key) || !applyArCopyStyle(key, *copy)) {
    return false;
  }
  // The rows of the trees and the lists change height with the style, and the width of a copy
  // with the factor: the copy is fitted again at once while it streams, else at its next stream.
  // A copy that was fitted at this style before takes its width and that height in one size
  // change; the fit then only confirms it. Only a style that has not been fitted yet needs the
  // look of a fit at the new width, and the stream adopts the size that settles (the resize
  // threshold and settle time of QtPanelStream), not each step of the fit.
  const bool streams = panel_manager_ && panel_manager_->has_panel(key) &&
    !panel_manager_->is_tombstoned(key);
  if (key == kHiddenDisplaysKey) {
    if (!hidden_displays_width_explicit_) {
      hidden_displays_fit_width_ = arCopyWidthFor(key, hidden_displays_base_width_);
      copy->setFixedSize(hidden_displays_fit_width_, fittedArCopyHeight(key, copy->height()));
      hidden_displays_needs_fit_ = hidden_displays_->findChild<QTreeView *>() != nullptr;
      if (streams && !hidden_displays_fit_) {
        hidden_displays_stream_after_fit_ = false;
        beginHiddenDisplaysFit();
      }
    }
    return true;
  }
  const auto state = ar_copy_fits_.find(key);
  if (state == ar_copy_fits_.end()) {
    return true;
  }
  if (self_ar_copy_ && copy == self_ar_copy_.get()) {
    state->second.width = self_ar_copy_->stable_size().width();
  } else {
    state->second.width = arCopyWidthFor(key, state->second.base_width);
  }
  copy->setFixedSize(state->second.width, fittedArCopyHeight(key, copy->height()));
  state->second.needs_fit = true;
  if (streams) {
    beginArCopyFit(key, /*stream_when_done=*/false);
  }
  return true;
}

void QarStreamingPanel::applyArCopySize(const std::string & key)
{
  if (!panel_manager_ || !ar_copy_scales_key(key) || !panel_manager_->has_panel(key) ||
    panel_manager_->is_tombstoned(key))
  {
    return;
  }
  QWidget * widget = arCopyWidgetFor(key);
  if (widget == nullptr) {
    return;
  }
  // A copy that draws its controls larger gets the style of the size in force first (and is
  // fitted again where the style changed): the widget behind the stream stays the same.
  const bool restyled = usesControlsCopy(key) && restyleArCopy(key);
  const ArCopyScale wanted = arCopyScaleFor(key, *widget);
  const auto running = stream_scale_.find(key);
  const double previous_factor = running != stream_scale_.end() ? running->second.factor : 1.0;
  const double previous_render =
    running != stream_scale_.end() ? running->second.render_scale : 1.0;
  const double previous_control =
    running != stream_scale_.end() ? running->second.control_factor : 1.0;
  ArCopyScale next = wanted;
  next.render_scale = sticky_render_scale(previous_render, wanted.render_scale);
  const bool metres_change =
    next.factor != previous_factor || next.render_scale != previous_render;
  if (!metres_change && next.control_factor == previous_control && !restyled) {
    // The stream runs at this scale already; only the reason may have changed.
    stream_scale_[key] = next;
    return;
  }

  // The metres go to the stream at once and the render scale rises at most once per stream: a
  // changed ratio goes through the resize ring (a hidden panel is kept, nothing is closed).
  const double metres = qar_qt_streaming::kDefaultMetersPerLogicalPx * next.factor;
  if (metres_change) {
    const seam::Result changed = panel_manager_->set_panel_scale(key, metres, next.render_scale);
    if (!changed.ok()) {
      appendLog(
        QString("AR PANEL: '%1' could not change its size in AR: %2")
        .arg(QString::fromStdString(key), QString::fromStdString(changed.message)));
      return;
    }
  }
  stream_scale_[key] = next;
  appendLog(
    QString::fromStdString(ar_copy_switch_line(key, next, next.render_scale > previous_render)));

  // The copy keeps its top edge; when the changed height would put its lower edge into the RViz
  // ground, the pose is raised (the ground rule only raises).
  const auto pose = stream_pose_.find(key);
  if (pose != stream_pose_.end()) {
    qar_qt_streaming::PanelStreamOptions sized;
    sized.meters_per_logical_px = metres;
    sized.render_scale = next.render_scale;
    const GroundedPose grounded =
      liftAboveGround(pose->second, panel_manager_->ar_panel_height_m(*widget, sized));
    if (grounded.raised_m > 0.0f &&
      panel_manager_->set_panel_pose(key, to_seam(grounded.pose)).ok())
    {
      pose->second = grounded.pose;
      logGroundRaise(QString::fromStdString(key), grounded);
    }
  }
}

QWidget * QarStreamingPanel::arCopyForDock(
  const std::string & key, QWidget * dock_content, QString & error)
{
  error.clear();
  if (key == kSelfPanelKey) {
    return ensureSelfArCopy(error);
  }
  const auto existing = ar_copy_panels_.find(key);
  if (existing != ar_copy_panels_.end()) {
    // A title used again for a panel of another class must not get the copy of the old class.
    const auto * const dock_panel = qobject_cast<const rviz_common::Panel *>(dock_content);
    const auto made_for = ar_copy_class_ids_.find(key);
    if (dock_panel != nullptr && made_for != ar_copy_class_ids_.end()) {
      const std::string dock_class = dock_panel->getClassId().toStdString();
      if (!dock_class.empty() && dock_class != made_for->second) {
        if (ar_copy_class_mismatch_.insert(key).second) {
          appendLog(
            QString("AR PANEL: '%1' is a '%2' panel, but its AR copy was made for '%3' -- the "
              "panel itself is streamed, enlarged as a whole.")
            .arg(
              QString::fromStdString(key), QString::fromStdString(dock_class),
              QString::fromStdString(made_for->second)));
        }
        return nullptr;
      }
    }
    ar_copy_class_mismatch_.erase(key);
    // The size in force may have changed while the copy did not stream.
    restyleArCopy(key);
    return existing->second.get();
  }
  if (ar_copy_failed_.count(key) > 0) {
    return nullptr;
  }
  rviz_common::Panel * const panel = qobject_cast<rviz_common::Panel *>(dock_content);
  if (panel == nullptr) {
    return nullptr;
  }
  const std::string class_id = panel->getClassId().toStdString();
  const QString key_text = QString::fromStdString(key);
  const ArCopyPanelClass * const cls = ar_copy_panel_class(class_id);
  if (cls == nullptr) {
    if (ar_copy_none_logged_.insert(key).second) {
      appendLog(
        QString("AR PANEL: '%1' ('%2') has no AR copy of its own; it is enlarged as a whole.")
        .arg(key_text, QString::fromStdString(class_id)));
    }
    return nullptr;
  }
  const auto fail = [this, &error, &key, &key_text, &class_id](const QString & reason) {
      ar_copy_failed_.insert(key);
      error = reason;
      appendLog(
        QString("AR PANEL: '%1' could not get an AR copy (class id '%2'): %3 -- the panel itself "
          "is streamed, enlarged as a whole.")
        .arg(key_text, QString::fromStdString(class_id), reason));
      return static_cast<QWidget *>(nullptr);
    };
  rviz_common::DisplayContext * const context = getDisplayContext();
  if (context == nullptr) {
    return fail(QStringLiteral("RViz has not given this panel its display context"));
  }
  HiddenRvizPanel made = create_hidden_rviz_panel(context, *cls);
  if (!made.panel) {
    return fail(QString::fromStdString(made.error));
  }
  // The copy opens with the rows the dock has open, in the style of the size in force.
  copy_panel_view_state(*panel, *made.panel);
  applyArCopyStyle(key, *made.panel);
  const int base_width = dock_content->width();
  const int width = arCopyWidthFor(key, base_width);
  const int height = ar_copy_start_height_px(
    *cls, dock_content->height(), kHiddenDisplaysMinFitHeight, kHiddenDisplaysMaxFitHeight);
  if (!qar_qt_streaming::show_offscreen(made.panel.get(), width, height)) {
    return fail(QStringLiteral("the new panel could not be shown off-screen"));
  }
  ar_copy_fits_[key] = ArCopyFit{nullptr, width, base_width, false, true};
  QWidget * const copy = made.panel.get();
  ar_copy_panels_[key] = std::move(made.panel);
  ar_copy_class_ids_[key] = class_id;
  return copy;
}

QarPanelView QarStreamingPanel::desktopView() const
{
  QarPanelView v;
  v.status_strip = status_strip_;
  v.runtime_state_label = runtime_state_label_;
  v.last_error_label = last_error_label_;
  v.tabs = tabs_;
  v.start_qar_button = start_qar_button_;
  v.stop_qar_button = stop_qar_button_;
  v.hub_widget = hub_widget_;
  v.invite_group = invite_group_;
  v.peer_kind_combo = peer_kind_combo_;
  v.peer_hostname_edit = peer_hostname_edit_;
  v.add_peer_button = add_peer_button_;
  v.ar_control_status_label = ar_control_status_label_;
  v.ar_control_show_button = ar_control_show_button_;
  v.ar_control_copy_button = ar_control_copy_button_;
  v.ar_panel_list = ar_panel_list_;
  v.add_topic_button = add_topic_button_;
  v.remove_topic_button = remove_topic_button_;
  v.topic_watch_list = topic_watch_list_;
  v.exposure_list = exposure_list_;
  v.remove_exposure_button = remove_exposure_button_;
  v.toggle_writable_button = toggle_writable_button_;
  v.reopen_exposure_button = reopen_exposure_button_;
  v.copy_url_button = copy_url_button_;
  v.ar_panel_scale_spin = ar_panel_scale_spin_;
  v.exposure_status_label = exposure_status_label_;
  v.spatial_mode_combo = spatial_mode_combo_;
  v.spatial_target_combo = spatial_target_combo_;
  v.spatial_topic_combo = spatial_topic_combo_;
  v.spatial_frame_edit = spatial_frame_edit_;
  v.spatial_auto_confirm = spatial_auto_confirm_;
  v.spatial_confirm_button = spatial_confirm_button_;
  v.spatial_cancel_button = spatial_cancel_button_;
  v.spatial_close_polygon_button = spatial_close_polygon_button_;
  v.spatial_status_label = spatial_status_label_;
  v.resolution_combo = resolution_combo_;
  v.fps_combo = fps_combo_;
  v.ar_copy_size_combo = ar_copy_size_combo_;
  v.hidden_displays_checkbox = hidden_displays_checkbox_;
  v.ar_control_checkbox = ar_control_checkbox_;
  v.ar_motion_combo = ar_motion_combo_;
  v.ar_shuffle_checkbox = ar_shuffle_checkbox_;
  v.ar_auto_send_checkbox = ar_auto_send_checkbox_;
  v.ar_web_update_combo = ar_web_update_combo_;
  v.show_advanced_checkbox = show_advanced_checkbox_;
  v.advanced_group = advanced_group_;
  v.prime_checkbox = prime_checkbox_;
  v.close_mode_combo = close_mode_combo_;
  v.ar_visibility_checkbox = ar_visibility_checkbox_;
  v.context_status_label = context_status_label_;
  v.refresh_button = refresh_button_;
  v.capture_button = capture_button_;
  v.stereo_capture_button = stereo_capture_button_;
  v.test_markers_button = test_markers_button_;
  v.sim_peers_group = sim_peers_group_;
  v.add_sim_peer_button = add_sim_peer_button_;
  v.remove_peer_button = remove_peer_button_;
  v.peer_list = peer_list_;
  v.start_stream_button = start_stream_button_;
  v.stop_stream_button = stop_stream_button_;
  v.ar_panel_status_scroll = ar_panel_status_scroll_;
  v.ar_panel_status_label = ar_panel_status_label_;
  v.diagnostics_view = diagnostics_view_;
  v.page_contents = page_contents_;
  return v;
}

ArPanelListWidget * QarStreamingPanel::copyArPanelList() const
{
  return self_ar_copy_ ? self_ar_copy_->view().ar_panel_list : nullptr;
}

HubConnectionWidget * QarStreamingPanel::copyHubWidget() const
{
  return self_ar_copy_ ? self_ar_copy_->view().hub_widget : nullptr;
}

QWidget * QarStreamingPanel::ensureSelfArCopy(QString & error)
{
  error.clear();
  if (self_ar_copy_) {
    restyleArCopy(kSelfPanelKey);
    return self_ar_copy_.get();
  }
  if (!self_ar_copy_enabled_) {
    if (!self_ar_copy_off_logged_) {
      self_ar_copy_off_logged_ = true;
      appendLog(
        QString("AR PANEL: '%1' is streamed itself (%2=%3).")
        .arg(
          QString::fromLatin1(kSelfPanelKey), QString::fromLatin1(kSelfArCopyEnv),
          self_ar_copy_env_));
    }
    return nullptr;
  }
  if (self_ar_copy_failed_) {
    return nullptr;
  }
  const auto fail = [this, &error](const QString & reason) {
      self_ar_copy_failed_ = true;
      error = reason;
      appendLog(
        QString("AR PANEL: '%1' could not get an AR copy: %2 -- the panel itself is streamed, "
          "enlarged as a whole.").arg(QString::fromLatin1(kSelfPanelKey), reason));
      return static_cast<QWidget *>(nullptr);
    };
  // The style goes on the root before the view is built: every widget of the copy is made under it.
  QStyle * const style = arCopyStyleFor(kSelfPanelKey);
  auto copy = std::make_unique<QarPanelArCopy>(desktopView(), view_inputs_, style);
  if (!copy->complete()) {
    return fail(
      QString("the AR copy could not bind every control (%1 of %2)")
      .arg(copy->bound_count()).arg(qar_panel_view_bound_count()));
  }
  copy->sync();
  const QSize size = copy->stable_size();
  if (!qar_qt_streaming::show_offscreen(copy.get(), size.width(), size.height())) {
    return fail(QStringLiteral("the AR copy could not be shown off-screen"));
  }
  self_ar_copy_ = std::move(copy);
  {
    const ArCopyText text = ar_copy_text_from_environment(style != nullptr);
    appendLog(QString::fromStdString(ar_copy_text_line(kSelfPanelKey, text.scale, text.hinting)));
  }
  ar_copy_styled_[kSelfPanelKey] = style != nullptr ? arCopyEnlargedFactor() : 0.0;
  ar_copy_fits_[kSelfPanelKey] = ArCopyFit{nullptr, size.width(), size.width(), false, true};

  // What the controls of the copy do reaches the slots of the panel through its own controls (the
  // binder); the signals of the two composite widgets and of the tabs are connected here.
  const QarPanelView & twin = self_ar_copy_->view();
  connect(
    twin.tabs, &QTabWidget::currentChanged, this, &QarStreamingPanel::onSelfArCopyTabChanged);
  connect(
    twin.ar_panel_list, &ArPanelListWidget::primaryRequested, this,
    &QarStreamingPanel::onArPanelListPrimary);
  connect(
    twin.ar_panel_list, &ArPanelListWidget::sizeRequested, this,
    &QarStreamingPanel::onToggleArCopySize);
  connect(
    twin.ar_panel_list, &ArPanelListWidget::reopenRequested, this,
    &QarStreamingPanel::onArPanelListReopen);
  connect(
    twin.ar_panel_list, &ArPanelListWidget::refreshRequested, this,
    &QarStreamingPanel::onRefreshStreamablePanels);
  connect(
    twin.hub_widget, &HubConnectionWidget::cancelRequested, this,
    &QarStreamingPanel::onCancelConnect);
  self_ar_copy_->binder().set_forward_observer(
    [this](QWidget & original, const char * what) {
      QString name;
      if (const auto * button = qobject_cast<const QAbstractButton *>(&original)) {
        name = button->text();
      } else if (const auto * group = qobject_cast<const QGroupBox *>(&original)) {
        name = group->title();
      }
      if (name.isEmpty()) {
        name = original.objectName();
      }
      if (name.isEmpty()) {
        name = QString::fromLatin1(original.metaObject()->className());
      }
      appendLog(
        QString("AR PANEL: '%1' AR copy: '%2' %3 in AR.")
        .arg(QString::fromLatin1(kSelfPanelKey), name, QString::fromLatin1(what)));
    });

  // The two composite widgets are fed the same data as the panel's own, at the same call sites.
  updateArPanelList();
  refreshConnectionView();
  refreshTargetList();
  return self_ar_copy_.get();
}

void QarStreamingPanel::syncSelfArCopy()
{
  if (!self_ar_copy_ || !panel_manager_) {
    return;
  }
  const std::string key = kSelfPanelKey;
  if (!panel_manager_->has_panel(key) || panel_manager_->is_tombstoned(key) ||
    panel_manager_->is_parked(key))
  {
    return;
  }
  self_ar_copy_->sync();
}

void QarStreamingPanel::onSelfArCopyTabChanged(int index)
{
  if (!self_ar_copy_ || self_ar_copy_->view().tabs == nullptr) {
    return;
  }
  const QString name = self_ar_copy_->view().tabs->tabText(index);
  // Queued, as the tab of the panel itself: the page is on show when the census is asked for.
  QMetaObject::invokeMethod(
    this,
    [this, name]() {
      appendLog(
        QString("AR PANEL: '%1' AR copy: tab '%2' selected in AR.")
        .arg(QString::fromLatin1(kSelfPanelKey), name));
      if (panel_manager_) {
        panel_manager_->request_scroll_census(
          kSelfPanelKey, QString("AR copy: tab '%1' selected").arg(name).toStdString());
      }
    },
    Qt::QueuedConnection);
}

bool QarStreamingPanel::arCopyFitWaits(const std::string & key) const
{
  const auto state = ar_copy_fits_.find(key);
  return state != ar_copy_fits_.end() && state->second.fit && state->second.stream_when_done;
}

bool QarStreamingPanel::beginArCopyFit(const std::string & key, bool stream_when_done)
{
  const auto state = ar_copy_fits_.find(key);
  if (state == ar_copy_fits_.end() || ar_copy_fit_timer_ == nullptr ||
    arCopyWidgetFor(key) == nullptr)
  {
    return false;
  }
  if (state->second.fit) {
    // A fit that runs is not started twice; the stream follows its end where one is wanted.
    state->second.stream_when_done = state->second.stream_when_done || stream_when_done;
    return true;
  }
  // Between the least and the most height. A copy of a tree whose rows take less room than it has
  // is made lower, once, with one spare row for the rows that appear later; the copy of this panel
  // has pages instead of rows and takes the need of the pages that are not on show.
  FitPolicy policy;
  if (key == kSelfPanelKey) {
    policy.min_h = kPanelArCopyMinHeightPx;
    policy.max_h = kPanelArCopyMaxHeightPx;
  } else {
    policy.min_h = kHiddenDisplaysMinFitHeight;
    policy.max_h = kHiddenDisplaysMaxFitHeight;
    policy.row_slack = 1;
    policy.trim_to_rows = true;
  }
  state->second.fit = std::make_unique<SettledHeightFit>(policy);
  state->second.stream_when_done = stream_when_done;
  // The first look comes a period from now: the copy was shown or resized a moment ago.
  ar_copy_fit_timer_->start(kFitPeriodMs);
  return true;
}

void QarStreamingPanel::advanceArCopyFits()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: AR copy fit");
  std::vector<std::string> keys;
  for (const auto & copy : ar_copy_fits_) {
    if (copy.second.fit) {
      keys.push_back(copy.first);
    }
  }
  for (const std::string & key : keys) {
    auto state = ar_copy_fits_.find(key);
    if (state == ar_copy_fits_.end() || !state->second.fit) {
      continue;  // ended by an earlier stream of this round
    }
    QWidget * const copy = arCopyWidgetFor(key);
    if (copy == nullptr) {
      state->second.fit.reset();
      continue;
    }
    if (state->second.stream_when_done && !arSessionLive()) {
      cancelArCopyFit(key, QStringLiteral("the QarOS session is not live"));
      continue;
    }
    ExtraNeed extra;
    if (key == kSelfPanelKey && self_ar_copy_) {
      const PageShortfall shortfall = self_ar_copy_->shortfall();
      extra.px = shortfall.px;
      extra.what = shortfall.page;
    }
    const QString key_text = QString::fromStdString(key);
    const SettledHeightFit::Step step =
      state->second.fit->advance(*copy, copy->height(), extra);
    appendLog(
      QString("AR PANEL: '%1' %2")
      .arg(key_text, QString::fromStdString(describe_fit_round(step))));
    if (step.action == SettledHeightFit::Action::Resize) {
      copy->setFixedSize(state->second.width, step.target);
      continue;
    }
    if (step.action == SettledHeightFit::Action::Wait) {
      continue;
    }
    appendLog(
      QString("AR PANEL: '%1' %2")
      .arg(key_text, QString::fromStdString(describe_fit_result(step, copy->height()))));
    const bool stream = state->second.stream_when_done;
    rememberFittedArCopyHeight(key, copy->height());
    state->second.fit.reset();
    state->second.stream_when_done = false;
    state->second.needs_fit = false;
    if (stream) {
      // The stream is added now, like a click that finds the copy fitted. A refusal is the last
      // error, as for any other start; the hook that watched the dock meanwhile goes with it.
      ar_copy_fit_resumed_ = true;
      streamPanelByKey(key_text);
      ar_copy_fit_resumed_ = false;
      if (panel_manager_ && !panel_manager_->has_panel(key)) {
        unwatchDockClose(key);
      }
    }
  }
  for (const auto & copy : ar_copy_fits_) {
    if (copy.second.fit) {
      ar_copy_fit_timer_->start(kFitPeriodMs);
      break;
    }
  }
}

bool QarStreamingPanel::cancelArCopyFit(const std::string & key, const QString & reason)
{
  const auto state = ar_copy_fits_.find(key);
  if (state == ar_copy_fits_.end() || !state->second.fit || !state->second.stream_when_done) {
    return false;
  }
  state->second.fit.reset();
  state->second.stream_when_done = false;
  unwatchDockClose(key);
  ar_control_dirty_ = true;
  appendLog(
    QString("AR PANEL: '%1' start cancelled (%2) while the copy was being fitted.")
    .arg(QString::fromStdString(key), reason));
  return true;
}

void QarStreamingPanel::applyArCopySizeToAll(bool with_own_choices)
{
  std::vector<std::string> keys;
  for (const auto & streamed : streamed_panels_) {
    keys.push_back(streamed.first);
  }
  keys.push_back(kHiddenDisplaysKey);
  for (const std::string & key : keys) {
    if (with_own_choices || ar_copy_choice_.count(key) == 0) {
      applyArCopySize(key);
    }
  }
}

void QarStreamingPanel::lowerArCopiesOverHeightLimit(
  const seam::PanelDiagnosticsSnapshot & snapshot)
{
  // The height a panel has is the one its stream committed after the resize hysteresis. A
  // dock made taller in RViz can put an enlarged copy over the limit; applyArCopySize() lowers
  // the factor through the metres-only path. A copy at factor 1 cannot be lowered further.
  for (const seam::PanelStreamDiagnostics & panel : snapshot.panels) {
    if (!(panel.height_meters > kArCopyMaxHeightM + kArCopyHeightSlackM) || panel.tombstoned ||
      panel.parked || panel.ar_panel_closed)
    {
      continue;
    }
    const auto running = stream_scale_.find(panel.key);
    if (running != stream_scale_.end() && running->second.factor > 1.0) {
      applyArCopySize(panel.key);
    }
  }
}

void QarStreamingPanel::onToggleArCopySize(const QString & panel_key)
{
  const std::string key = panel_key.toStdString();
  if (!ar_copy_scales_key(key)) {
    return;
  }
  const ArCopySize next =
    arCopySizeFor(key) == ArCopySize::Enlarged ? ArCopySize::Native : ArCopySize::Enlarged;
  // A choice equal to the setting is no choice: the panel follows the setting again.
  if (next == globalArCopySize()) {
    ar_copy_choice_.erase(key);
  } else {
    ar_copy_choice_[key] = next;
  }
  if (panel_manager_ && panel_manager_->has_panel(key) && !panel_manager_->is_tombstoned(key)) {
    applyArCopySize(key);
  } else {
    appendLog(
      QString("AR PANEL: '%1' will be %2 in AR when it is streamed (panel choice)")
      .arg(QString::fromStdString(key), QString::fromLatin1(to_string(next))));
  }
  updateArPanelList();
  ar_control_dirty_ = true;
}

std::vector<QarStreamingPanel::StreamableEntry> QarStreamingPanel::collectStreamableEntries()
{
  std::vector<StreamableEntry> entries;

  // This panel first, so the default selection streams this QAR panel.
  entries.push_back(
    {QString::fromLatin1(kSelfPanelKey), "This QAR panel", "QAR desktop panel",
      QPointer<QWidget>(this)});

  // Then every other RViz dock panel that is open. QDockWidget rather than
  // rviz_common::PanelDockWidget: the base class is enough to reach the content
  // widget, and it also picks up RViz's built-in docks (Displays, Views, Tool
  // Properties, Time), not only plugin panels.
  for (const DockEntry & dock : streamableDocks()) {
    entries.push_back({dock.key, dock.title, dock.title, dock.content});
    // Which docks stream an AR copy of their own (the caption of the size of a panel that does not
    // stream yet says so).
    const auto * const dock_panel = qobject_cast<const rviz_common::Panel *>(dock.content.data());
    const std::string dock_key = dock.key.toStdString();
    if (dock_panel != nullptr && ar_copy_panel_class(dock_panel->getClassId().toStdString())) {
      ar_copy_dock_keys_.insert(dock_key);
    } else {
      ar_copy_dock_keys_.erase(dock_key);
    }
  }

  // Then every "Open video in AR" panel a web tool's button has opened. Listed
  // here (rather than a widget of their own) so the list of AR panels
  // is the desktop operator's way to stop one - openVideoPanel()
  // already logs with an "AR VIDEO:" prefix and updateArPanelStatus() already
  // shows it (it walks every panel_manager_ key, not just this list). "Stop streaming"
  // on it closes it like any other panel (QAR_PANEL_CLOSE_MODE): by default
  // the stream is destroyed and the next tickVideoPanels() frees the ROS
  // subscription AND drops the entry from video_panels_, so it leaves this list
  // too (pressing the AR button builds a fresh one). In notice mode it is
  // tombstoned instead, tickVideoPanels() frees only the subscription, and "Stream panel
  // to AR" on the tombstoned entry revives it onto this SAME (now-stale) widget rather
  // than the fresh source pressing the AR button again would build — acceptable, since
  // the AR button remains the fully correct way to revive.
  for (const auto & [video_key, panel] : video_panels_) {
    if (!panel.widget || panel.pending) {
      continue;  // a panel that waits for its first frame has no stream to start or stop yet
    }
    const QString topic = QString::fromStdString(video_key.substr(6));
    const QString key = QString::fromStdString(video_key);
    entries.push_back(
      {key, "Video: " + topic, "Video " + topic, QPointer<QWidget>(panel.widget.get())});
  }

  // Last: the hidden Displays copy. Always offered, whether or not the widget exists yet
  // ("Stream to AR" creates it - streamPanelByKey special-cases this key and
  // never looks it up here), because "Stop streaming" and the operator closing its AR
  // panel both leave the widget alive and "Stream to AR" is how it comes back.
  // QAR_PANEL_HIDDEN_DISPLAYS=off only stops the automatic start on connect.
  entries.push_back(
    {QString::fromLatin1(kHiddenDisplaysKey), hiddenDisplaysLabel(), "Displays (AR copy)",
      QPointer<QWidget>(hidden_displays_.get())});
  return entries;
}

std::vector<DockEntry> QarStreamingPanel::streamableDocks()
{
  std::vector<DockEntry> docks;
  QMainWindow * main = host_main_window(this);
  if (main == nullptr) {
    return docks;
  }
  // A dock whose widget streams keeps the key it streams under, so deleting an earlier dock of
  // the same title never moves a key (the row, the AR page and a saved state name that key).
  std::map<const QWidget *, QString> kept;
  for (const auto & streamed : streamed_panels_) {
    if (!streamed.second.isNull() && streamed.first.rfind("dock:", 0) == 0) {
      kept[streamed.second.data()] = QString::fromStdString(streamed.first);
    }
  }
  for (DockEntry & dock : census_docks(*main, this, kept)) {
    if (dock.content.isNull()) {
      continue;
    }
    // A dock that was closed in RViz stays in the list while its AR panel still streams: the
    // close has not run yet. A parked or retired panel does not stream.
    const std::string key = dock.key.toStdString();
    const bool streams = panel_manager_ && panel_manager_->has_panel(key) &&
      !panel_manager_->is_parked(key) && !panel_manager_->is_tombstoned(key);
    if (dock.open || streams) {
      docks.push_back(std::move(dock));
    }
  }
  return docks;
}

namespace
{

/// @p titles joined by ", " and cut to 200 bytes (the cut never splits a UTF-8 sequence).
QString joinedTitles(const QStringList & titles)
{
  constexpr int kMaxBytes = 200;
  const QByteArray bytes = titles.join(QStringLiteral(", ")).toUtf8();
  if (bytes.size() <= kMaxBytes) {
    return QString::fromUtf8(bytes);
  }
  int end = kMaxBytes - 3;
  while (end > 0 && (static_cast<unsigned char>(bytes[end]) & 0xC0) == 0x80) {
    --end;
  }
  return QString::fromUtf8(bytes.left(end)) + QStringLiteral("...");
}

}  // namespace

void QarStreamingPanel::pollDockCensus(std::chrono::steady_clock::time_point now, bool force)
{
  constexpr double kPollSeconds = 0.5;
  if (!force && dock_census_last_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - dock_census_last_).count() < kPollSeconds)
  {
    return;
  }
  dock_census_last_ = now;

  const std::vector<DockEntry> docks = streamableDocks();
  const QString signature = census_signature(docks);
  if (dock_census_seen_ && signature == dock_census_signature_) {
    return;
  }

  std::vector<std::pair<QString, QString>> listed;
  listed.reserve(docks.size());
  for (const DockEntry & dock : docks) {
    listed.emplace_back(dock.key, dock.title);
  }
  QStringList added;
  QStringList removed;
  if (dock_census_seen_) {
    const auto has_key = [](const std::vector<std::pair<QString, QString>> & list,
        const QString & key) {
        return std::any_of(
          list.begin(), list.end(), [&](const auto & item) {return item.first == key;});
      };
    for (const auto & item : listed) {
      if (!has_key(dock_census_listed_, item.first)) {
        added.push_back(item.second);
      }
    }
    for (const auto & item : dock_census_listed_) {
      if (!has_key(listed, item.first)) {
        removed.push_back(item.second);
      }
    }
  }
  dock_census_seen_ = true;
  dock_census_signature_ = signature;
  dock_census_listed_ = std::move(listed);

  // The desktop's drop-down follows (the selection stays) and the AR control page is rebuilt
  // from the next snapshot.
  refreshStreamablePanels();
  ar_control_dirty_ = true;

  if (!added.isEmpty() || !removed.isEmpty()) {
    appendLog(
      QString("AR PANEL: the RViz panels changed: +%1 -%2")
      .arg(joinedTitles(added), joinedTitles(removed)));
  }
  // The page lists every entry of the desktop's list but the standard Displays dock, at most
  // kMaxListedPanels over its pages.
  std::size_t count = 0;
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    if (entry.key != QString::fromLatin1(ar_control::kStandardDisplaysKey)) {
      ++count;
    }
  }
  const std::size_t on_page = std::min(count, kMaxListedPanels);
  appendLog(
    QString("AR CONTROL PANEL: panels listed: %1 (%2 on the page, %3 more)")
    .arg(static_cast<qulonglong>(count))
    .arg(static_cast<qulonglong>(on_page))
    .arg(static_cast<qulonglong>(count - on_page)));
}

void QarStreamingPanel::refreshStreamablePanels()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: streamable panel list");
  streamable_panels_.clear();
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    streamable_panels_.emplace_back(entry.key, entry.widget);
  }
  updateArPanelList();
}

void QarStreamingPanel::onRefreshStreamablePanels()
{
  refreshStreamablePanels();
  appendLog(
    QString("AR PANEL: %1 streamable panel(s) found.").arg(streamable_panels_.size()));
}

std::vector<ArPanelListInput> QarStreamingPanel::collectArPanelListInput()
{
  seam::PanelDiagnosticsSnapshot diagnostics;
  if (panel_manager_) {
    diagnostics = panel_manager_->diagnostics();
  }
  const bool preview = !live_stream_mode_;

  // What the stream manager and the size choice say about one entry.
  const auto fill = [&](ArPanelListInput & input) {
      input.preview = preview;
      const seam::PanelStreamDiagnostics * panel = findPanelDiagnostics(diagnostics, input.key);
      if (panel != nullptr) {
        input.in_manager = true;
        input.tombstoned = panel->tombstoned;
        input.parked = panel->parked;
        input.ar_hidden = panel->ar_hidden;
        input.ar_closed = panel->ar_panel_closed;
        input.waiting = panel->not_ready_streak > 0;
        input.frames_sent = panel->frames_submitted > 0;
        input.error = panel->last_error;
      } else if (dockStartWaits(input.key)) {
        input.in_manager = true;  // the stream is made when its dock has been fitted
      }
      if (ar_copy_scales_key(input.key)) {
        input.scaled_kind = true;
        input.size_native = arCopySizeFor(input.key) == ArCopySize::Native;
        input.scale = arCopyShownFactor(input.key);
      }
    };

  // The order of the list: this panel and the docks, the dialogs that are streamed, the video
  // panels and the Displays copy, then the AR control panel instances.
  std::vector<ArPanelListInput> inputs;
  std::vector<ArPanelListInput> later;
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    ArPanelListInput input;
    input.key = entry.key.toStdString();
    input.title = entry.label.toStdString();
    input.kind = ar_panel_kind_of_key(input.key);
    fill(input);
    const bool video_or_copy =
      input.kind == ArPanelKind::Video || input.kind == ArPanelKind::DisplaysCopy;
    (video_or_copy ? later : inputs).push_back(std::move(input));
  }
  for (const seam::PanelStreamDiagnostics & panel : diagnostics.panels) {
    if (ar_panel_kind_of_key(panel.key) != ArPanelKind::Dialog) {
      continue;
    }
    ArPanelListInput input;
    input.key = panel.key;
    input.title = panel.display_name.empty() ? panel.key : panel.display_name;
    input.kind = ArPanelKind::Dialog;
    fill(input);
    inputs.push_back(std::move(input));
  }
  for (ArPanelListInput & input : later) {
    inputs.push_back(std::move(input));
  }
  for (const ArControlInstance & instance : control_instances_) {
    ArPanelListInput input;
    input.key = "control:" + instance.key;
    input.title = "AR control panel";
    input.kind = ArPanelKind::ArControl;
    input.preview = preview;
    input.in_manager = true;
    input.frames_sent = static_cast<bool>(instance.adapter);
    input.ar_hidden = instance.adapter && !instance.wanted_visible;
    input.error = instance.adapter ? std::string() : instance.last_error;
    if (!instance.request.everybody) {
      input.seen_by = ("peer " + shortPeerWords(instance.request.peer)).toStdString();
    }
    inputs.push_back(std::move(input));
  }
  // The AR tools come last. A tool has no QarOS panel of its own: it is a tab of the Topics panel
  // or a panel of the pop-out ring, and "hidden" says that the desktop kept it out of the strip.
  for (const ExposedEntity & exposed : exposures_.entries()) {
    const ArToolPanel * tool = findArTool(exposed.panel_id);
    const TopicsTab * tab = tool != nullptr ? topicsTabOf(*tool) : nullptr;
    ArPanelListInput input;
    input.key = "tool:" + exposed.panel_id;
    input.title = exposed.entity.name;
    input.kind = ArPanelKind::ArTool;
    input.preview = preview;
    input.frames_sent = tab != nullptr;
    input.in_manager = !preview && tab != nullptr;
    input.ar_hidden = tab != nullptr && tab->hidden;
    input.error = exposed.last_error;
    input.detail = "AR tool: " + exposed.describe() +
      (tab == nullptr ? "" : tab->hidden ? "; hidden" : tab->ring_slot >= 0 ? "; popped out" :
      "; a tab of the Topics panel") +
      (exposed.writable ? "; can publish (Publish asks for a second press)" : "; read-only");
    inputs.push_back(std::move(input));
  }
  return inputs;
}

void QarStreamingPanel::updateArPanelList()
{
  if (ar_panel_list_ == nullptr) {
    return;
  }
  // Streaming and showing need a QarOS session; hiding and stopping do not.
  ar_panel_list_->set_stream_allowed(static_cast<bool>(qar_factory_) && !attach_pending_);
  refreshExposureWritableButton();  // it follows the session
  // The rows are made once and given to both lists: the one of the panel and the one of its AR
  // copy (each keeps its own selection and page).
  const std::vector<ArPanelRow> rows =
    make_ar_panel_rows(collectArPanelListInput(), arVisibilityHides());
  ar_panel_list_->set_rows(rows);
  if (ArPanelListWidget * const copy_list = copyArPanelList()) {
    copy_list->set_stream_allowed(static_cast<bool>(qar_factory_) && !attach_pending_);
    copy_list->set_rows(rows);
  }
}

void QarStreamingPanel::onArPanelListPrimary(const QString & key)
{
  if (key.isEmpty() || ar_panel_list_ == nullptr) {
    return;
  }
  ArPanelAction action = ArPanelAction::None;
  QString title = key;
  for (const ArPanelRow & row : ar_panel_list_->rows()) {
    if (QString::fromStdString(row.key) == key) {
      action = row.primary;
      title = QString::fromStdString(row.cells[0]);
      break;
    }
  }
  const std::string manager_key = key.toStdString();
  if (key.startsWith(QStringLiteral("tool:"))) {
    // The tab of an AR tool is hidden (kept out of the strip of the Topics panel) or shown
    // again; no QarOS call is made.
    if (action == ArPanelAction::Show || action == ArPanelAction::Hide) {
      QueuedControlCommand command;
      command.kind = ControlPanelCommandKind::SetToolOn;
      command.key = manager_key.substr(5);
      command.title = title.toStdString();
      command.on = action == ArPanelAction::Show;
      runToolSwitch(command);
      ar_control_dirty_ = true;
    }
    updateArPanelList();
    return;
  }
  switch (action) {
    case ArPanelAction::Stream:
    case ArPanelAction::Show:
      {
        bool closed_in_ar = false;
        if (panel_manager_) {
          const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
          const seam::PanelStreamDiagnostics * panel = findPanelDiagnostics(snapshot, manager_key);
          closed_in_ar = panel != nullptr && panel->ar_panel_closed && !panel->parked &&
            !panel->tombstoned;
        }
        if (closed_in_ar) {
          // The way the switch of the AR control panel shows a panel the person closed in AR.
          QueuedControlCommand command;
          command.kind = ControlPanelCommandKind::SetPanelOn;
          command.key = manager_key;
          command.title = title.toStdString();
          command.on = true;
          runPanelSwitch(command, std::chrono::steady_clock::now());
        } else {
          streamPanelByKey(key);
        }
      }
      break;
    case ArPanelAction::Hide:
    case ArPanelAction::Stop:
      // Through the manager's close mode, like every other Qt-side close: with hiding on, the AR
      // panel is hidden and parked; otherwise it is closed (or shows a notice, as the close mode
      // says). Pressed in AR on the very panel it stops, this runs inside that panel's own click
      // delivery; the manager defers the teardown until the click has returned.
      if (panel_manager_) {
        closeStreamedPanel(
          manager_key, "stopped in RViz", "Streaming of this window was stopped in RViz.");
      }
      break;
    case ArPanelAction::None:
      break;
  }
  updateArPanelList();
}

void QarStreamingPanel::onArPanelListReopen(const QString & key)
{
  if (key.startsWith(QStringLiteral("control:"))) {
    onShowArControlPanel();
    return;
  }
  if (key.startsWith(QStringLiteral("tool:"))) {
    const std::string panel_id = key.toStdString().substr(5);
    if (ArToolPanel * tool = findArTool(panel_id)) {
      reopenArTool(*tool);
      updateArPanelList();
    }
  }
}

bool QarStreamingPanel::streamPanelByKey(const QString & key)
{
  if (key.isEmpty()) {
    return false;
  }
  const std::string manager_key = key.toStdString();

  // A dock whose content is being fitted for its stream waits for the layout to settle, at least
  // two looks (growDockBeforeStreaming). Another click on it while it waits does nothing more.
  for (const PendingDockStart & waiting : pending_dock_starts_) {
    if (waiting.key == manager_key) {
      return true;
    }
  }
  // The same while the AR copy of the panel is being fitted for its stream.
  if (arCopyFitWaits(manager_key)) {
    return true;
  }

  // A panel that is hidden in AR is shown again, not made again: its QarOS panel and its video
  // sender are still there. This comes before the special case and the "already streaming"
  // check below, which would both leave it hidden. (A parked panel is hidden too, but it also
  // has to be put back on a window and into the host's lists: it goes the way of a start, and
  // the manager revives it instead of making a second panel.)
  if (panel_manager_ && panel_manager_->has_panel(manager_key) &&
    !panel_manager_->is_tombstoned(manager_key) && !panel_manager_->is_parked(manager_key) &&
    panel_manager_->is_ar_hidden(manager_key))
  {
    if (!requestPanelVisibility(manager_key, true)) {
      setLastError(QString("AR panel: could not show '%1' again.").arg(key));
      return false;
    }
    appendLog(QString("AR PANEL: '%1' was hidden in AR; shown again").arg(key));
    return true;
  }

  // The hidden Displays copy is not an RViz dock to look up: its widget may not exist
  // yet, and "Stream to AR" must also clear a stale stream first (see
  // startHiddenDisplaysStream). "Stop streaming" needs no such case: onArPanelListPrimary's
  // generic close only ever tears the STREAM down, never the widget.
  if (key == QString::fromLatin1(kHiddenDisplaysKey)) {
    const QString hidden_error = startHiddenDisplaysStream();
    if (!hidden_error.isEmpty()) {
      setLastError("AR panel: " + hidden_error);
      return false;
    }
    return true;
  }

  // The window is looked up in a fresh walk, the same one that fills the list, so a dock that
  // was opened since the list was last refreshed can be streamed from the AR control panel.
  QWidget * widget = nullptr;
  QString display_name;
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    if (entry.key == key && !entry.widget.isNull()) {
      widget = entry.widget.data();
      display_name = entry.label;
      break;
    }
  }
  if (widget == nullptr) {
    setLastError("AR panel: that panel no longer exists — press Refresh.");
    refreshStreamablePanels();
    return false;
  }

  const QString error = ensurePanelManager();
  if (!error.isEmpty()) {
    setLastError("AR panel: " + error);
    appendLog("AR PANEL: " + error);
    return false;
  }

  // A TOMBSTONED key is not "already streaming" — it is a retired slot showing
  // the panel-closed notice, and starting it again is exactly how that slot
  // gets re-used instead of a second video sender being minted. A PARKED key is no
  // more "already streaming": its window was closed on the desktop, its AR panel is
  // hidden, and starting it again shows that panel again. See QtPanelStreamManager's
  // lifetime table.
  const bool parked = panel_manager_->is_parked(manager_key);
  if (panel_manager_->has_panel(manager_key) && !panel_manager_->is_tombstoned(manager_key) &&
    !parked)
  {
    appendLog(QString("AR PANEL: %1 is already streaming.").arg(key));
    return true;
  }
  const bool reviving = parked || panel_manager_->is_tombstoned(manager_key);

  // A panel that has an AR copy streams the copy under the key of the panel, and the dock on the
  // desktop is not touched: the copy is fitted instead (made as high as its rows or pages need),
  // and the stream is added when two looks agree (advanceArCopyFits(), which comes back here
  // without fitting). A panel without a copy is streamed as built: its dock is fitted to its
  // content first (made taller where a scroll bar shows), so that its AR copy needs no scroll bar
  // and its QarOS panel is made at the final size. The click returns at once; the stream is added
  // when two looks agree (startPendingDockStreams(), which comes back here without fitting).
  QString copy_error;
  QWidget * captured = widget;
  if (QWidget * const copy = arCopyForDock(manager_key, widget, copy_error)) {
    captured = copy;
    const auto fit = ar_copy_fits_.find(manager_key);
    if (!ar_copy_fit_resumed_ && fit != ar_copy_fits_.end() && fit->second.needs_fit &&
      beginArCopyFit(manager_key, /*stream_when_done=*/true))
    {
      // The X of the dock ends the start while it waits (the hook of a stream is put in only when
      // the stream is added, and the dock can be closed before that).
      watchDockClose(manager_key, widget, /*say=*/false);
      return true;
    }
  } else if (!dock_start_resumed_ && growDockBeforeStreaming(key, widget)) {
    return true;
  }

  qar_qt_streaming::PanelStreamOptions options;
  options.display_name = display_name.toStdString();
  // Hang it at eye height, one metre in front of the room origin, and step each
  // additional panel sideways so several do not stack on top of each other.
  // No call asks QarOS where the operator is: the viewer's pose comes only with a render
  // sender's frame information (qar_ogre_adapter docs/QAROS_INTEGRATION_NOTES.md,
  // "Known SDK limitations"), so a fixed placement is the best available choice.
  // Count only the panels the OPERATOR started. A dialog the library promoted to
  // a panel of its own (qar_qt_streaming docs/ARCHITECTURE.md, "Popups and
  // dialogs") is already placed relative to the panel that opened it, and
  // counting it here would shove the next operator-chosen panel a step further
  // out for no reason.
  options.placement.pose.position =
    to_seam(fixedPanelPosition(panel_slot_x(streamed_panels_.size(), panelSlotStepM()), -1.0f));
  options.placement.pose.orientation = seam::Quaternion{0.0f, 0.0f, 0.0f, 1.0f};
  // An enlarged copy covers more metres per logical pixel and is captured at the same factor as
  // a render scale, so its height - and the ground rule below - is the scaled one. A revived slot
  // keeps the scale its stream has; applyArCopySize() takes it to the choice in force after the
  // add.
  const bool scaled = ar_copy_scales_key(manager_key);
  ArCopyScale copy_scale;
  if (scaled) {
    const auto running = stream_scale_.find(manager_key);
    copy_scale = reviving && running != stream_scale_.end() ?
      running->second : arCopyScaleFor(manager_key, *captured);
    options.meters_per_logical_px =
      qar_qt_streaming::kDefaultMetersPerLogicalPx * copy_scale.factor;
    options.render_scale = copy_scale.render_scale;
  }
  // The lower edge of the panel stays above the RViz ground (the height the manager gives the
  // panel once it is laid out: its video inside the frame of QarOS).
  const GroundedPose grounded = liftAboveGround(
    to_c(options.placement.pose), panel_manager_->ar_panel_height_m(*captured, options));
  options.placement.pose = to_seam(grounded.pose);
  // A dock holding an RViz Image/Camera display carries video (variant b): the
  // 15 fps control-panel default would halve a 30 fps stream, so match openVideoPanel. An AR copy
  // has no render window.
  if (captured == widget && getDisplayContext() != nullptr) {
    std::vector<rviz_common::Display *> video_displays;
    collectVideoDisplays(getDisplayContext()->getRootDisplayGroup(), widget, video_displays);
    if (!video_displays.empty()) {
      options.max_fps = 30;
    }
  }

  // A new QarOS panel goes under a name no earlier QarOS panel of this process used; the
  // revival of a retired slot creates no QarOS panel and keeps the name it has.
  if (!reviving) {
    applyUniqueDisplayName(manager_key, options);
  }

  // The copy of this panel shows what the panel shows when its stream starts; the sync before each
  // capture (tickArPanels()) keeps it so.
  if (captured != widget && self_ar_copy_ && captured == self_ar_copy_.get()) {
    self_ar_copy_->sync();
  }
  const seam::Result added =
    panel_manager_->add_panel(manager_key, captured, options);
  if (!added.ok()) {
    setLastError(QString("AR panel: %1").arg(QString::fromStdString(added.message)));
    return false;
  }
  // One entry per key, whatever the key went through before. The entry keeps the DOCK content,
  // also when an AR copy streams: the census of the docks, the sweep of destroyed widgets and the
  // hook that follows the close of the dock all follow the dock.
  streamed_panels_.erase(
    std::remove_if(
      streamed_panels_.begin(), streamed_panels_.end(),
      [&manager_key](const std::pair<std::string, QPointer<QWidget>> & entry) {
        return entry.first == manager_key;
      }),
    streamed_panels_.end());
  streamed_panels_.emplace_back(manager_key, QPointer<QWidget>(widget));
  if (scaled) {
    stream_pose_[manager_key] = grounded.pose;
    if (reviving) {
      applyArCopySize(manager_key);
    } else {
      stream_scale_[manager_key] = copy_scale;
      appendLog(QString::fromStdString(ar_copy_scale_line(manager_key, copy_scale)));
    }
  }
  // Closing the RViz dock this widget lives in (its X button) closes the AR panel.
  watchDockClose(manager_key, widget);
  if (captured != widget) {
    if (manager_key == kSelfPanelKey) {
      appendLog(
        QString("AR PANEL: '%1' streams an AR copy of this QAR panel (%2x%3 px, shown "
          "off-screen only, %4 controls bound, its own tab); the panel on the desktop does not "
          "change.")
        .arg(key).arg(captured->width()).arg(captured->height()).arg(self_ar_copy_->bound_count()));
    } else {
      const auto * const dock_panel = qobject_cast<const rviz_common::Panel *>(widget);
      // A copy that shows property trees has their item dragging switched off; one that shows
      // text only (the Help panel) has no drag to switch off, and the line does not claim one.
      const ArCopyPanelClass * const copy_class = ar_copy_panel_class(
        dock_panel != nullptr ? dock_panel->getClassId().toStdString() : std::string());
      const QString dragging = copy_class != nullptr && copy_class->has_property_tree ?
        QStringLiteral(", item dragging off") : QString();
      appendLog(
        QString("AR PANEL: '%1' streams an AR copy of RViz's '%2' panel (%3x%4 px, shown "
          "off-screen only%5); the panel on the desktop does not change.")
        .arg(key, dock_panel != nullptr ? dock_panel->getClassId() : QString())
        .arg(captured->width()).arg(captured->height()).arg(dragging));
    }
  } else {
    // Variant (b): substitute ROS video for any RViz Image/Camera display whose
    // render window lives inside this dock - a no-op for every other panel.
    attachVideoRegions(manager_key, widget);
  }
  if (parked) {
    // The show is carried out by the next tick. Recorded like every other show, so that a
    // refusal is reported (hiding is the way of the switch: nothing is closed or made again).
    appendLog(
      QString("AR PANEL: '%1' was parked; QarOS is asked to show it again (no new QarOS panel).")
      .arg(key));
    requestPanelVisibility(manager_key, true);
  } else {
    appendLog(
      reviving
      ? QString("AR PANEL: re-using the retired AR panel for '%1' - same QarOS panel, "
        "same video stream, no new sender.").arg(key)
      : QString("AR PANEL: streaming '%1' as a QarOS GUI panel. The QarOS panel itself "
        "is created on the next tick, off this click.").arg(key));
  }
  logGroundRaise(key, grounded);
  updateArPanelStatus();
  return true;
}

bool QarStreamingPanel::closeStreamedPanel(
  const std::string & manager_key, const QString & short_reason, const QString & notice_text)
{
  const QString key = QString::fromStdString(manager_key);

  // A start that still waits for its dock to be fitted ends here: no stream is added after the
  // operator has stopped it, closed its dock or switched it off.
  const bool cancelled = cancelPendingDockStart(manager_key, short_reason);

  // The host's own bookkeeping first: whatever the manager answers, this key is no
  // longer one the operator is streaming, and its dock hook has nothing left to
  // close.
  unwatchDockClose(manager_key);
  streamed_panels_.erase(
    std::remove_if(
      streamed_panels_.begin(), streamed_panels_.end(),
      [&manager_key](const std::pair<std::string, QPointer<QWidget>> & entry) {
        return entry.first == manager_key;
      }),
    streamed_panels_.end());
  // A hide or show that was still waiting for the manager's tick has nothing left to wait for.
  visibility_requests_.erase(manager_key);
  ar_control_dirty_ = true;

  if (!panel_manager_) {
    return cancelled;
  }
  const bool was_parked = panel_manager_->is_parked(manager_key);
  const seam::Result closed = panel_manager_->close_panel(
    manager_key, short_reason.toStdString(), notice_text.toStdString());
  if (!closed.ok()) {
    // A start that was cancelled had no stream yet: the cancel line is all there is to say.
    if (!cancelled) {
      appendLog(QString("AR PANEL: '%1' was not streaming.").arg(key));
    }
    updateArPanelStatus();
    return cancelled;
  }
  if (was_parked && panel_manager_->is_parked(manager_key)) {
    // A close of a panel that is parked already changes nothing: it stays hidden and kept. When
    // the close mode was switched meanwhile the manager closes it or turns it into a notice, and
    // the line of that mode follows instead.
    appendLog(
      QString("AR PANEL: '%1' (%2): it is parked already; hidden in AR, its QarOS panel and "
        "video sender are kept until the session ends.").arg(key, short_reason));
    updateArPanelStatus();
    return true;
  }

  if (panel_manager_->close_mode() == qar_qt_streaming::PanelCloseMode::Destroy) {
    // "requested", not "done": "Stop streaming" pressed in AR on the very panel it stops
    // runs inside that panel's own click, and the manager finishes the teardown when the
    // click returns. Its own "closed ..." line (each step, frames served) is the
    // record of it having happened.
    appendLog(
      QString("AR PANEL: close requested for '%1' (%2): its AR panel is closed and its "
      "video sender destroyed — the [qt_lib] 'closed' line has each step. Starting it "
      "again makes a new AR panel.")
      .arg(key, short_reason));
  } else if (panel_manager_->close_mode() == qar_qt_streaming::PanelCloseMode::Park) {
    if (panel_manager_->is_parked(manager_key)) {
      appendLog(
        QString("AR PANEL: '%1' parked (%2): hidden in AR; its QarOS panel and video sender "
        "are kept until the session ends.")
        .arg(key, short_reason));
    } else if (panel_manager_->has_panel(manager_key)) {
      // Asked for from inside the panel's own click: the manager parks it when the click
      // returns, and its own line says so.
      appendLog(
        QString("AR PANEL: park requested for '%1' (%2): it is hidden in AR and parked when "
        "the click being delivered has returned; its QarOS panel and video sender are kept "
        "until the session ends.")
        .arg(key, short_reason));
    } else {
      appendLog(
        QString("AR PANEL: '%1' (%2): it had no QarOS panel yet, so there is nothing to "
        "park; starting it again makes one.")
        .arg(key, short_reason));
    }
  } else {
    appendLog(
      QString("AR PANEL: '%1' (%2): its AR panel now shows the window-closed notice and "
      "stays up until you close it in AR (notice mode keeps the video sender until the "
      "session ends).")
      .arg(key, short_reason));
  }
  updateArPanelStatus();
  return true;
}

void QarStreamingPanel::watchDockClose(
  const std::string & manager_key, QWidget * widget, bool say)
{
  unwatchDockClose(manager_key);
  // The dock that hosts a streamed RViz panel, found by walking up from its content
  // widget. rviz_common::PanelDockWidget is what RViz wraps every panel in
  // (rviz_common/panel_dock_widget.hpp), `closed()` is declared there under
  // Q_SIGNALS, and the dock's own X button reaches it through closeEvent. A widget
  // with no such ancestor — an "Open video in AR" panel is parentless — has no dock
  // to close and is simply not hooked.
  for (QWidget * ancestor = widget; ancestor != nullptr; ancestor = ancestor->parentWidget()) {
    auto * dock = qobject_cast<rviz_common::PanelDockWidget *>(ancestor);
    if (dock == nullptr) {
      continue;
    }
    dock_close_connections_[manager_key] = connect(
      dock, &rviz_common::PanelDockWidget::closed, this,
      [this, manager_key]() {
        // The dock was closed in RViz. No automatic reopen when it is shown again:
        // the operator streams it again with "Stream to AR".
        closeStreamedPanel(
          manager_key, "closed in RViz",
          "This window has been closed in RViz, so its picture is no longer live.");
      });
    if (!say) {
      return;
    }
    // What the close comes to is the close mode's answer at the time of the close.
    QString effect = QStringLiteral("closes its AR panel");
    if (panel_manager_) {
      switch (panel_manager_->close_mode()) {
        case qar_qt_streaming::PanelCloseMode::Destroy:
          break;
        case qar_qt_streaming::PanelCloseMode::Notice:
          effect = QStringLiteral("turns its AR panel into a closed-window notice");
          break;
        case qar_qt_streaming::PanelCloseMode::Park:
          effect = QStringLiteral(
            "hides its AR panel and parks it (its QarOS panel is kept until the session ends)");
          break;
      }
    }
    appendLog(
      QString("AR PANEL: '%1' is in the RViz dock '%2'; closing that dock %3.")
      .arg(QString::fromStdString(manager_key), dock->windowTitle(), effect));
    return;
  }
}

void QarStreamingPanel::unwatchDockClose(const std::string & manager_key)
{
  const auto it = dock_close_connections_.find(manager_key);
  if (it == dock_close_connections_.end()) {
    return;
  }
  QObject::disconnect(it->second);
  dock_close_connections_.erase(it);
}

void QarStreamingPanel::applyUniqueDisplayName(
  const std::string & key, qar_qt_streaming::PanelStreamOptions & options)
{
  const std::string wanted = options.display_name;
  options.display_name = process_panel_display_names().claim(wanted);
  if (options.display_name != wanted) {
    appendLog(
      QString("AR PANEL: '%1' gets the QarOS panel name '%2', because an earlier QarOS panel "
        "of this process already used '%3'.")
      .arg(
        QString::fromStdString(key), QString::fromStdString(options.display_name),
        QString::fromStdString(wanted)));
  }
}

// ---------------------------------------------------------------------------
// The hidden RViz Displays panel
// ---------------------------------------------------------------------------

bool QarStreamingPanel::hiddenDisplaysStartWanted() const
{
  const bool setting_on =
    setting_bool(effective_settings_, settings_key::kHiddenDisplaysOnConnect);
  const auto found = effective_settings_.find(settings_key::kHiddenDisplaysOnConnect);
  const bool from_environment =
    found != effective_settings_.end() && found->second.source == SettingSource::Environment;
  // The variable decides; else the RViz config says whether the copy was on in AR; else the
  // setting does.
  return from_environment ? setting_on : hidden_displays_starts(restore_plan_, setting_on);
}

void QarStreamingPanel::startHiddenDisplaysStreamOnConnect()
{
  // The "Hidden Displays On Connect" setting as it stands: QAR_PANEL_HIDDEN_DISPLAYS when it is
  // set and acceptable, else the saved value or the Settings tab's choice, else on; an entry of
  // the RViz config for the copy decides in place of the setting.
  if (!hiddenDisplaysStartWanted()) {
    if (!hidden_displays_disabled_logged_) {
      hidden_displays_disabled_logged_ = true;
      const auto found = effective_settings_.find(settings_key::kHiddenDisplaysOnConnect);
      const bool from_environment =
        found != effective_settings_.end() && found->second.source == SettingSource::Environment;
      const bool setting_on =
        setting_bool(effective_settings_, settings_key::kHiddenDisplaysOnConnect);
      QString why;
      if (from_environment) {
        why = QString("%1=%2").arg(
          QString::fromStdString(found->second.env_name),
          QString::fromStdString(found->second.env_raw).trimmed());
      } else if (setting_on) {
        why = QStringLiteral("the RViz config says the copy was off in AR");
      } else {
        why = QStringLiteral(
          "the setting \"Start the hidden Displays copy when connecting\" is off");
      }
      appendLog(
        QString("AR PANEL: the hidden Displays panel is not started on connect (%1). "
          "'%2' in the panel list still starts it by hand.")
        .arg(why, hiddenDisplaysLabel()));
    }
    return;
  }
  startHiddenDisplaysStream();
}

void QarStreamingPanel::startHiddenDisplaysWhenAPeerStreams()
{
  if (!hidden_displays_start_pending_ || live_peers_.empty()) {
    return;
  }
  // A copy made earlier would sit unserved and show black until the first frame arrives. The
  // setting is checked by startHiddenDisplaysStreamOnConnect().
  hidden_displays_start_pending_ = false;
  if (!hidden_displays_ && hiddenDisplaysStartWanted()) {
    appendLog(
      "AR PANEL: the hidden Displays copy starts now; it waited for the first peer's 3D "
      "stream so that it is not made before anything can receive it.");
  }
  startHiddenDisplaysStreamOnConnect();
  // The entry of the RViz config is used once, at the first start after the load.
  restore_plan_.panels.erase(
    std::remove_if(
      restore_plan_.panels.begin(), restore_plan_.panels.end(),
      [](const ArPanelState & panel) {return panel.key == kHiddenDisplaysKey;}),
    restore_plan_.panels.end());
}

QString QarStreamingPanel::startHiddenDisplaysStream()
{
  const QString key_text = QString::fromLatin1(kHiddenDisplaysKey);

  // A QarOS session first: the panel manager needs a running session, and says so when
  // there is none ("QarOS session is not running — connect to QarOS first (live mode)").
  // Nothing is created before it is known to be useful.
  const QString manager_error = ensurePanelManager();
  if (!manager_error.isEmpty()) {
    appendLog(
      QString("AR PANEL: the hidden Displays panel was not started: %1").arg(manager_error));
    return manager_error;
  }

  // The widget, once. Created on this (the Qt GUI) thread, shown off-screen, and kept for
  // the life of this panel: "Stop streaming", and the operator closing its AR panel, only
  // ever end the STREAM, so "Stream to AR" finds the same widget again.
  if (!hidden_displays_) {
    rviz_common::DisplayContext * context = getDisplayContext();
    if (context == nullptr) {
      const QString reason = "RViz has not given this panel its display context";
      appendLog(QString("AR PANEL: the hidden Displays panel was not started: %1").arg(reason));
      return reason;
    }

    // The size is read here, once, with the widget: it is fixed for the widget's life
    // (a size change would rebuild the sender), so there is nothing to re-read later.
    const qar_qt_streaming::OffscreenSizeChoice size =
      hiddenDisplaysSize(qEnvironmentVariable(kHiddenDisplaysSizeEnv));
    if (!size.warning.empty()) {
      appendLog(QString("AR PANEL: %1").arg(QString::fromStdString(size.warning)));
    }

    HiddenRvizPanel made = create_hidden_displays_panel(context);
    if (!made.panel) {
      const QString reason = QString::fromStdString(made.error);
      appendLog(
        QString("AR PANEL: could not create the hidden Displays panel (class id '%1'%2%3): %4 "
          "-- continuing without it.")
        .arg(
          QString::fromStdString(made.class_id),
          made.factory_type.empty()
          ? QString()
          : QString(", panel factory '%1'").arg(QString::fromStdString(made.factory_type)),
          made.class_name.empty()
          ? QString()
          : QString(", Qt class '%1'").arg(QString::fromStdString(made.class_name)),
          reason));
      return reason;
    }
    // The style of the size in force goes on before the copy is shown, and a copy whose controls
    // are larger is wider (the indentation of its tree grows); a size the operator chose is kept.
    applyArCopyStyle(kHiddenDisplaysKey, *made.panel);
    hidden_displays_base_width_ = size.width;
    hidden_displays_width_explicit_ = size.explicitly_chosen;
    const int shown_width =
      size.explicitly_chosen ? size.width : arCopyWidthFor(kHiddenDisplaysKey, size.width);
    if (!qar_qt_streaming::show_offscreen(made.panel.get(), shown_width, size.height)) {
      const QString reason = "the new panel could not be shown off-screen";
      appendLog(
        QString("AR PANEL: could not create the hidden Displays panel: %1 -- continuing "
          "without it.").arg(reason));
      return reason;
    }
    hidden_displays_ = std::move(made.panel);

    // The size is the operator's when the variable gave a well-formed size; otherwise (no
    // variable, or a value that is not a size) the copy is fitted to its display tree on a
    // member timer before it streams (advanceHiddenDisplaysFit()), so that its first frame is
    // the final size and shows no scroll bar.
    const bool has_tree = hidden_displays_->findChild<QTreeView *>() != nullptr;
    hidden_displays_fit_width_ = shown_width;
    hidden_displays_needs_fit_ = !size.explicitly_chosen && has_tree;

    appendLog(
      QString("AR PANEL: created a hidden RViz '%1' panel (%2): %3x%4 px (%8), shown off-screen "
        "only - it never appears on the desktop - with item dragging off%9 on this copy. It "
        "views RViz's live display tree and will stream as '%5' (\"%6\"). RViz's panel "
        "factory verified by its own RTTI as '%7'.")
      .arg(
        QString::fromStdString(made.class_id), QString::fromStdString(made.class_name))
      .arg(hidden_displays_->width())
      .arg(hidden_displays_->height())
      .arg(key_text, QString::fromLatin1(kHiddenDisplaysPanelName))
      .arg(QString::fromStdString(made.factory_type), hiddenDisplaysFitNote(size, has_tree),
        made.help_area_hidden ? QStringLiteral(" and its help area hidden") : QString()));
  }

  // The size in force may have changed while the copy did not stream.
  restyleArCopy(kHiddenDisplaysKey);

  // The copy is made as high as its display tree needs before its stream is made. A fit that is
  // running already is not started twice: the stream follows its end.
  if (hidden_displays_needs_fit_) {
    hidden_displays_stream_after_fit_ = true;
    if (hidden_displays_fit_) {
      appendLog(
        QString("AR PANEL: the hidden Displays copy is being fitted to its display tree; it "
          "streams when the fit is over."));
      return QString();
    }
    if (beginHiddenDisplaysFit()) {
      return QString();
    }
  }
  return streamHiddenDisplaysPanel();
}

bool QarStreamingPanel::beginHiddenDisplaysFit()
{
  if (!hidden_displays_ || !hidden_displays_needs_fit_ || hidden_displays_fit_ ||
    hidden_displays_fit_timer_ == nullptr)
  {
    return false;
  }
  // Between the least and the most height; a tree whose rows take less room than it has makes the
  // copy lower, once; one spare row of room is kept for the rows that appear later.
  FitPolicy policy;
  policy.min_h = kHiddenDisplaysMinFitHeight;
  policy.max_h = kHiddenDisplaysMaxFitHeight;
  policy.row_slack = 1;
  policy.trim_to_rows = true;
  hidden_displays_fit_ = std::make_unique<SettledHeightFit>(policy);
  // The first look comes a period from now: the copy was shown a moment ago, and its tree has not
  // had a turn of the event loop yet.
  hidden_displays_fit_timer_->start(kFitPeriodMs);
  return true;
}

void QarStreamingPanel::advanceHiddenDisplaysFit()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: hidden Displays fit");
  if (!hidden_displays_ || !hidden_displays_fit_) {
    hidden_displays_fit_.reset();
    return;
  }
  if (!arSessionLive()) {
    cancelHiddenDisplaysFit(QStringLiteral("the QarOS session is not live"));
    return;
  }
  const QString key_text = QString::fromLatin1(kHiddenDisplaysKey);
  const SettledHeightFit::Step step =
    hidden_displays_fit_->advance(*hidden_displays_, hidden_displays_->height());
  appendLog(
    QString("AR PANEL: '%1' %2")
    .arg(key_text, QString::fromStdString(describe_fit_round(step))));

  switch (step.action) {
    case SettledHeightFit::Action::Resize:
      hidden_displays_->setFixedSize(hidden_displays_fit_width_, step.target);
      hidden_displays_fit_timer_->start(kFitPeriodMs);
      return;
    case SettledHeightFit::Action::Wait:
      hidden_displays_fit_timer_->start(kFitPeriodMs);
      return;
    case SettledHeightFit::Action::Done:
    case SettledHeightFit::Action::GaveUp:
      break;
  }

  appendLog(
    QString("AR PANEL: '%1' %2")
    .arg(key_text, QString::fromStdString(describe_fit_result(step, hidden_displays_->height()))));
  rememberFittedArCopyHeight(kHiddenDisplaysKey, hidden_displays_->height());
  hidden_displays_fit_.reset();
  hidden_displays_needs_fit_ = false;
  if (!hidden_displays_stream_after_fit_) {
    // The fit that follows a change of the style of a copy that streams already: no stream to add.
    hidden_displays_stream_after_fit_ = true;
    return;
  }
  const QString error = streamHiddenDisplaysPanel();
  if (!error.isEmpty()) {
    setLastError("AR panel: " + error);
  }
}

bool QarStreamingPanel::cancelHiddenDisplaysFit(const QString & reason)
{
  if (!hidden_displays_fit_) {
    return false;
  }
  hidden_displays_fit_.reset();
  if (hidden_displays_fit_timer_ != nullptr) {
    hidden_displays_fit_timer_->stop();
  }
  ar_control_dirty_ = true;
  appendLog(
    QString("AR PANEL: '%1' start cancelled (%2) while the copy was being fitted.")
    .arg(QString::fromLatin1(kHiddenDisplaysKey), reason));
  return true;
}

void QarStreamingPanel::watchHiddenDisplaysTree()
{
  if (hidden_displays_tree_watched_ || !hidden_displays_) {
    return;
  }
  QTreeView * const tree = hidden_displays_->findChild<QTreeView *>();
  if (tree == nullptr) {
    return;
  }
  hidden_displays_tree_watched_ = true;
  // The panel is the context of every connection: they end with it, whichever of the three lives
  // longer.
  const auto changed = [this]() {onHiddenDisplaysTreeChanged();};
  connect(tree, &QTreeView::expanded, this, changed);
  connect(tree, &QTreeView::collapsed, this, changed);
  if (const QAbstractItemModel * const model = tree->model()) {
    connect(model, &QAbstractItemModel::rowsInserted, this, changed);
    connect(model, &QAbstractItemModel::rowsRemoved, this, changed);
  }
}

void QarStreamingPanel::onHiddenDisplaysTreeChanged()
{
  // Only while the copy streams, and only the first change of a second starts the wait: the census
  // is taken after the changes of a burst have come in, and a burst of rows earns one census.
  if (!panel_manager_ || hidden_displays_census_timer_ == nullptr ||
    hidden_displays_census_timer_->isActive() || !panel_manager_->has_panel(kHiddenDisplaysKey))
  {
    return;
  }
  hidden_displays_census_timer_->start(kHiddenDisplaysCensusPeriodMs);
}

void QarStreamingPanel::requestHiddenDisplaysCensus()
{
  const StallSlotScope stall_slot(stall_watchdog_.get(), "slot: hidden Displays census");
  // The manager asks nothing of a copy that is hidden, parked, closed in AR or a notice.
  if (panel_manager_) {
    panel_manager_->request_scroll_census(kHiddenDisplaysKey, "display tree changed");
  }
}

QString QarStreamingPanel::streamHiddenDisplaysPanel()
{
  const std::string key = kHiddenDisplaysKey;
  const QString key_text = QString::fromLatin1(kHiddenDisplaysKey);
  if (!panel_manager_ || !hidden_displays_) {
    return QStringLiteral("the hidden Displays copy has no panel manager to stream to");
  }

  // The stream's state. A live one is left alone (the idempotent case: "Connect to QarOS"
  // or "Stream to AR" pressed again). A stream the OPERATOR closed in AR is not live
  // and not gone either: capture stopped, but the entry stays because its Qt window never
  // closes - nothing would ever retire it. Hiding as the way of the switch asks QarOS to show
  // that panel again and closes nothing; closing as the way of the switch clears the entry
  // here, which is what lets the add below succeed. A retired notice
  // (QAR_PANEL_CLOSE_MODE=notice) and a parked stream need nothing: add_panel revives that
  // slot.
  bool parked = false;
  if (panel_manager_->has_panel(key)) {
    const bool tombstoned = panel_manager_->is_tombstoned(key);
    parked = panel_manager_->is_parked(key);
    bool closed_in_ar = false;
    const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
    for (const seam::PanelStreamDiagnostics & panel : snapshot.panels) {
      if (panel.key == key) {
        closed_in_ar = panel.ar_panel_closed;
        break;
      }
    }
    if (!tombstoned && !parked && !closed_in_ar) {
      appendLog(QString("AR PANEL: %1 is already streaming.").arg(key_text));
      return QString();
    }
    if (!tombstoned && !parked && arVisibilityHides()) {
      appendLog(
        QString("AR PANEL: '%1' was closed in AR; QarOS is asked to show it again. Hiding is "
          "the way of the switch, so the panel is neither closed nor made again.").arg(key_text));
      if (!requestPanelVisibility(key, true)) {
        return QString("QarOS could not be asked to show the panel again");
      }
      return QString();
    }
    if (!tombstoned && !parked) {
      appendLog(
        QString("AR PANEL: '%1' was closed in AR, which stops its capture but leaves its "
          "stream entry; clearing that entry before starting it again.").arg(key_text));
      panel_manager_->close_panel(key, "restarted after being closed in AR");
    }
  }

  qar_qt_streaming::PanelStreamOptions options;
  options.display_name = kHiddenDisplaysPanelName;
  // Left of and clear of the operator's own panels, which step out from x = 0 in slots of
  // kPanelSlotStepM: no call asks QarOS where the operator is looking (qar_ogre_adapter
  // docs/QAROS_INTEGRATION_NOTES.md, "Known SDK limitations"), so the placement is
  // fixed. The dialogs this panel opens (the Add-display box) are
  // placed by the manager 0.5 m (times the scale of the copy) to its +X, which lands them
  // between this and the rest; an enlarged copy sits farther out by the same factor, so that
  // its dialogs, which are enlarged too, stay clear of the first slot.
  options.placement.pose.position = to_seam(fixedPanelPosition(-1.2f, -1.0f));
  options.placement.pose.orientation = seam::Quaternion{0.0f, 0.0f, 0.0f, 1.0f};
  // The copy is scaled like the Qt panels (see streamPanelByKey()); a revived slot keeps the
  // scale its stream has.
  ArCopyScale copy_scale;
  {
    const bool revived_slot = parked || panel_manager_->is_tombstoned(key);
    const auto running = stream_scale_.find(key);
    copy_scale = revived_slot && running != stream_scale_.end() ?
      running->second : arCopyScaleFor(key, *hidden_displays_);
    options.meters_per_logical_px =
      qar_qt_streaming::kDefaultMetersPerLogicalPx * copy_scale.factor;
    options.render_scale = copy_scale.render_scale;
    options.placement.pose.position =
      to_seam(fixedPanelPosition(-1.2f * static_cast<float>(copy_scale.factor), -1.0f));
  }
  // The lower edge of the copy stays above the RViz ground (its height in metres is the one the
  // manager gives the panel: its video inside the frame of QarOS).
  const GroundedPose grounded = liftAboveGround(
    to_c(options.placement.pose), panel_manager_->ar_panel_height_m(*hidden_displays_, options));
  options.placement.pose = to_seam(grounded.pose);

  // A new QarOS panel goes under a name no earlier QarOS panel of this process used; the
  // revival of a retired or parked slot creates no QarOS panel and keeps the name it has.
  const bool reviving = parked || panel_manager_->is_tombstoned(key);
  if (!reviving) {
    applyUniqueDisplayName(key, options);
  }

  const seam::Result added =
    panel_manager_->add_panel(key, hidden_displays_.get(), options);
  if (!added.ok()) {
    const QString reason = QString::fromStdString(added.message);
    appendLog(
      QString("AR PANEL: could not stream the hidden Displays panel as '%1': %2")
      .arg(key_text, reason));
    return reason;
  }
  stream_pose_[key] = grounded.pose;
  if (reviving) {
    applyArCopySize(key);
  } else {
    stream_scale_[key] = copy_scale;
    appendLog(QString::fromStdString(ar_copy_scale_line(key, copy_scale)));
  }
  watchHiddenDisplaysTree();
  // Deliberately NOT added to streamed_panels_: that list drives the destroyed-widget
  // sweep and the dock-closed hooks, and this widget has neither a dock nor an RViz close
  // to follow. Its stream ends only through "Stop streaming", the operator closing it in
  // AR, or the session ending.
  refreshStreamablePanels();
  if (parked) {
    // The show is carried out by the next tick; recorded so that a refusal is reported.
    appendLog(
      QString("AR PANEL: '%1' was parked; QarOS is asked to show it again (no new QarOS panel).")
      .arg(key_text));
    requestPanelVisibility(key, true);
  }
  appendLog(
    QString("AR PANEL: streaming the hidden Displays panel as '%1' (\"%2\", %3x%4 px) at "
      "room (%5) m. The QarOS panel itself is created on the next tick, off "
      "this call. 'Stop streaming' and 'Stream to AR' act on the stream only: the widget "
      "stays shown off-screen.")
    .arg(key_text, QString::fromLatin1(kHiddenDisplaysPanelName))
    .arg(hidden_displays_->width())
    .arg(hidden_displays_->height())
    .arg(vector3Words(to_c(options.placement.pose.position))));
  logGroundRaise(key_text, grounded);
  updateArPanelStatus();
  return QString();
}

void QarStreamingPanel::keepArCopiesShown()
{
  if (hidden_displays_ && !hidden_displays_->isVisible()) {
    // Something hid it (a close() or hide() on its window). A hidden Qt widget is not painted,
    // so the stream would go on sending a blank rectangle; the same call that showed it the first
    // time puts it back, at the size it already has.
    qar_qt_streaming::show_offscreen(
      hidden_displays_.get(), hidden_displays_->width(), hidden_displays_->height());
    if (!hidden_displays_reshown_logged_) {
      hidden_displays_reshown_logged_ = true;
      appendLog(
        "AR PANEL: the hidden Displays panel had been hidden by something (a hide() or "
        "close() on it); it is shown off-screen again. Said once: a hidden widget would "
        "have streamed a blank rectangle.");
    }
  }
  // The same for the AR copies of the docks and of this panel.
  const auto show_again = [this](const std::string & key, QWidget * copy) {
      if (copy == nullptr || copy->isVisible()) {
        return;
      }
      qar_qt_streaming::show_offscreen(copy, copy->width(), copy->height());
      if (!ar_copies_reshown_logged_) {
        ar_copies_reshown_logged_ = true;
        appendLog(
          QString("AR PANEL: the AR copy of '%1' had been hidden by something (a hide() or "
            "close() on it); it is shown off-screen again. Said once: a hidden widget would "
            "have streamed a blank rectangle.").arg(QString::fromStdString(key)));
      }
    };
  for (const auto & copy : ar_copy_panels_) {
    show_again(copy.first, copy.second.get());
  }
  show_again(kSelfPanelKey, self_ar_copy_.get());
}

void QarStreamingPanel::tickArPanels()
{
  if (!panel_manager_) {
    return;
  }

  // Before anything is captured: a copy that was hidden is put back first.
  stallStep("AR panels: housekeeping");
  keepArCopiesShown();

  // Retire any stream whose source widget has been destroyed BEFORE capturing:
  // QtPanelStream holds a raw QWidget*, so a closed dock panel would otherwise be
  // painted through a dangling pointer. QPointer is what makes this detectable.
  // The keys are collected first: closing one edits streamed_panels_.
  std::vector<std::string> destroyed_widgets;
  for (const auto & entry : streamed_panels_) {
    if (entry.second.isNull()) {
      destroyed_widgets.push_back(entry.first);
    }
  }
  for (const std::string & key : destroyed_widgets) {
    closeStreamedPanel(
      key, "closed in RViz",
      "This window has been closed in RViz, so its picture is no longer live.");
  }

  // Adopt each live video panel's aspect ratio before the capture tick reads
  // it, and stop any ROS subscription whose panel has since been tombstoned.
  stallStep("AR panels: video panels");
  tickVideoPanels();
  // Variant (b)'s own throttled upkeep (~0.5 s, self-paced inside the call) —
  // same per-tick hook as tickVideoPanels() just above, for the same reason.
  maintainVideoRegions();

  // Same Qt GUI thread as the widgets themselves — the only thread allowed to
  // paint a QWidget — so there is no handoff and no lock here, unlike the Ogre path.
  stallStep("AR panels: panel manager tick (capture, submit, drain results)");
  syncSelfArCopy();
  panel_manager_->tick();
  // A hide or show asked for since the last tick has been carried out, or refused, by now.
  stallStep("AR panels: visibility and diagnostics");
  checkVisibilityOutcomes();
  // Rate-limited per-panel/per-region breakdown (~2 s) — this tick's counters
  // are current now that panel_manager_->tick() just ran.
  logVideoDiagnostics();

  // The status line is a LIVE readout and has to be refreshed from here. Rebuilt
  // only when a panel is started, stopped, or the operator hits Refresh, it would
  // show "0x0 px, 0.00 x 0.00 m, sent 0" for as long as the panel streams: the
  // start-time rebuild happens BEFORE the first tick has run, i.e. before the
  // stream has an adapter, a buffer or a size. Paced to a few Hz: at the 60 Hz
  // tick rate a QLabel::setText per frame is a relayout per frame, for a line
  // nobody reads that fast.
  const auto status_now = std::chrono::steady_clock::now();
  if (ar_status_last_.time_since_epoch().count() == 0 ||
    std::chrono::duration<double>(status_now - ar_status_last_).count() >= 0.25)
  {
    ar_status_last_ = status_now;
    updateArPanelStatus();
  }
}

void QarStreamingPanel::scheduleArPanelInputPump()
{
  if (panel_manager_ == nullptr || ar_input_pump_pending_) {
    return;
  }
  ar_input_pump_pending_ = true;
  // Coalesced: at 60 Hz a pump is posted every tick, and a pump stuck inside a
  // modal dialog's event loop must not accumulate a queue of duplicates behind
  // it. The flag is cleared BEFORE the drain, so the tick that runs inside that
  // nested loop can post the next one — which is what carries the operator's AR
  // clicks into the dialog.
  QMetaObject::invokeMethod(
    this,
    [this]() {
      ar_input_pump_pending_ = false;
      const StallSlotScope stall_slot(stall_watchdog_.get(), "AR panel input (posted)");
      if (panel_manager_ != nullptr) {
        panel_manager_->pump_input();
      }
    },
    Qt::QueuedConnection);
}

void QarStreamingPanel::updateArPanelStatus()
{
  updateArPanelList();
  if (ar_panel_status_label_ == nullptr) {
    return;
  }
  // The text of the box is shortened for the width of each view that shows it: the panel's own
  // window and, where there is one, its AR copy, which is as wide as its own style makes it.
  const auto show_readout = [this](
    const QStringList & head, const QStringList & items, const QString & more_format) {
      const int dropped = set_view_readout(desktopView(), head, items, more_format);
      if (self_ar_copy_) {
        set_view_readout(self_ar_copy_->view(), head, items, more_format);
      }
      return dropped;
    };
  if (!panel_manager_) {
    show_readout({QStringLiteral("AR panels: none")}, {}, QString());
    return;
  }

  const auto snapshot = panel_manager_->diagnostics();
  lowerArCopiesOverHeightLimit(snapshot);
  if (snapshot.panels.empty()) {
    // Nothing is streaming. In the default close mode the panels that were are not
    // kept anywhere, so say how many were closed rather than a bare "none".
    show_readout(
      {snapshot.panels_closed > 0
        ? QString("AR panels: none (live=0 closed=%1)")
          .arg(static_cast<qulonglong>(snapshot.panels_closed))
        : QString("AR panels: none")},
      {}, QString());
    return;
  }

  // What the box shows: the manager-wide input line, the life line and one short line per panel;
  // the group box around it already carries the title. The long counters of every panel (its size
  // in metres, the supersample ratio, the input it received and delivered, ...) are in the
  // heartbeat of the log: the box holds ten lines and may not scroll, so a line that is not
  // needed at the desktop is not shown.
  QStringList head;
  // Manager-wide input FIRST: this is the line that says whether any pointer
  // sample reached the library at all. "in" counts everything drained from the
  // input source, "missed" the ones that resolved to no panel (pointing at
  // nothing), "dropped" the ones the state machine refused (a release with no
  // press, ...). in 0 means the runtime is sending us nothing, and then no
  // per-panel number below it can be anything but zero either -- that is exactly
  // the distinction this line exists to make.
  QString input_line = QString("input: in %1, missed %2, dropped %3")
    .arg(static_cast<qulonglong>(snapshot.input_samples))
    .arg(static_cast<qulonglong>(snapshot.input_samples_missed))
    .arg(static_cast<qulonglong>(snapshot.input_samples_dropped));
  if (!snapshot.last_input_drop_reason.empty()) {
    input_line += " (" +
      QString::fromStdString(printableText(snapshot.last_input_drop_reason, 60)) + ")";
  }
  head.append(input_line);

  // Live / closed / notice, before the per-panel lines. `live` is what is being
  // streamed now. `closed` is how many panels were closed and their video senders
  // destroyed this session (the default close mode keeps no entry to count them
  // by). `notice` is how many rectangles in the room are closed-window notices
  // instead (QAR_PANEL_CLOSE_MODE=notice) — a tombstoned panel is still a panel
  // QarOS holds a video sender for (qar_ogre_adapter
  // docs/QAROS_INTEGRATION_NOTES.md, "Teardown and destroy order"), so the
  // operator has to be able to see how many are notices and how many are real.
  {
    // `hidden` panels are among the live (or notice) ones: hidden in AR, nothing closed. A
    // `parked` panel is one whose window closed on the desktop; it counts among the live ones
    // and, once QarOS has accepted the hide, among the hidden ones.
    QString life = QString("panels: live=%1").arg(snapshot.live_panels);
    if (snapshot.hidden_panels > 0) {
      life += QString(" (hidden %1)").arg(snapshot.hidden_panels);
    }
    if (snapshot.parked_panels > 0) {
      life += QString(" (parked %1)").arg(snapshot.parked_panels);
    }
    life += QString(" closed=%1 (destroyed) notice=%2")
      .arg(static_cast<qulonglong>(snapshot.panels_closed))
      .arg(snapshot.tombstoned_panels);
    if (snapshot.ar_closed_panels > 0) {
      life += QString(" arclosed=%1").arg(snapshot.ar_closed_panels);
    }
    if (snapshot.close_panel_skipped > 0) {
      life += QString(" (%1 already closed in AR, close_panel skipped)")
        .arg(static_cast<qulonglong>(snapshot.close_panel_skipped));
    }
    if (snapshot.tombstones_created > 0) {
      life += QString(" — %1 retired as notices this session, %2 slot(s) re-used")
        .arg(static_cast<qulonglong>(snapshot.tombstones_created))
        .arg(static_cast<qulonglong>(snapshot.tombstones_revived));
    }
    if (snapshot.close_panel_failures > 0) {
      life += QString("  [%1 close_panel FAILED — see the log]")
        .arg(static_cast<qulonglong>(snapshot.close_panel_failures));
    }
    if (snapshot.tombstone_cap_refusals > 0) {
      life += QString("  [CAP REACHED — %1 panel(s) refused]")
        .arg(static_cast<qulonglong>(snapshot.tombstone_cap_refusals));
    }
    head.append(life);
  }

  // One short line per panel: its key, the size of its buffer and the frames sent, then only the
  // flags that apply. "waiting for a receiver" is a STATE, not an error, and the log does not say
  // it at 60 Hz, so it has to be legible here or a panel that is streaming to nobody looks
  // identical to one that is working. "rebuilds" counts the new senders a panel needed: 1 is a
  // panel that started once, a climbing number is resize churn.
  QStringList panel_lines;
  for (const auto & panel : snapshot.panels) {
    QString line = QString("%1: %2x%3 px, sent %4")
      .arg(QString::fromStdString(panel.key))
      .arg(panel.buffer_width).arg(panel.buffer_height)
      .arg(static_cast<qulonglong>(panel.frames_submitted));
    QStringList flags;
    if (panel.tombstoned) {
      flags.append(QStringLiteral("notice"));
    }
    if (panel.ar_panel_closed) {
      flags.append(QStringLiteral("closed in AR"));
    }
    if (panel.parked) {
      flags.append(QStringLiteral("parked"));
    } else if (panel.ar_hidden) {
      flags.append(QStringLiteral("hidden"));
    }
    if (!panel.widget_visible && !panel.tombstoned && !panel.parked) {
      flags.append(QStringLiteral("widget hidden"));
    }
    if (panel.not_ready_streak > 0) {
      flags.append(QStringLiteral("waiting for a receiver"));
    }
    if (panel.adapter_rebuilds > 1 || panel.resize_pending) {
      flags.append(QString("rebuilds %1").arg(static_cast<qulonglong>(panel.adapter_rebuilds)));
    }
    if (panel.key == kSelfPanelKey && self_ar_copy_) {
      const qar_qt_streaming::WidgetTwinBinder::Counters twin = self_ar_copy_->binder().counters();
      flags.append(
        QString("copy sync %1/%2, fwd %3, refused %4")
        .arg(static_cast<qulonglong>(twin.passes)).arg(static_cast<qulonglong>(twin.writes))
        .arg(static_cast<qulonglong>(twin.forwarded)).arg(static_cast<qulonglong>(twin.refused)));
    }
    if (!panel.last_error.empty()) {
      flags.append(
        QString("error: %1").arg(QString::fromStdString(printableText(panel.last_error, 48))));
    }
    if (!flags.isEmpty()) {
      line += ", " + flags.join(", ");
    }
    panel_lines.append(line);
  }

  show_readout(
    head, panel_lines, QStringLiteral("... and %1 more panel(s); all counters are in the log"));
}


// ===========================================================================
//  The ROS graph as AR tools
// ===========================================================================
//
// This is where the three reusable libraries meet, and the join is deliberately
// thin: qar_ros_ui turns a live topic/service/action into a UiValue and back,
// qar_ui_model is the model both sides speak, qar_web_panels serves the page
// QarOS's browser loads, and qar_qar_adapter opens the panel in the room. This
// file only sequences them; every rule with an edge case (schema -> UiModel,
// control event -> ROS action, what may be exposed) lives in the pure units
// next door, which the plain-CMake test project compiles and tests.
//
// Nothing here calls QarOS from the click: introspection and generation are
// in-process work on already-loaded typesupport, add_panel performs no runtime
// call, and every QarOS-facing step runs on a later onRenderTick(), on the GUI thread.

QString QarStreamingPanel::ensureRosBridges()
{
  if (graph_discovery_) {
    return QString();
  }
  if (getDisplayContext() == nullptr) {
    return "no RViz DisplayContext";
  }
  // The panel may not have needed a node yet (geolocation is opt-out), so
  // resolve it here rather than relying on setupGeoSubscription having run.
  if (!ros_node_) {
    auto ros_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
    if (!ros_abstraction) {
      return "RViz has no ROS node abstraction";
    }
    ros_node_ = ros_abstraction->get_raw_node();
  }
  if (!ros_node_) {
    return "RViz has no ROS node";
  }

  // RViz's own node, deliberately: it is already spun with spin_some(10 ms) ON
  // THIS THREAD by VisualizationManager::onUpdate, so every bridge callback
  // lands on the Qt GUI thread and no executor of our own is needed. That is
  // exactly the host qar_ros_ui was designed against
  // (docs/ARCHITECTURE.md, "Threading: nothing waits").
  // Dereferenced on purpose: NodeHandles::from has both a `NodeT&` and a
  // `shared_ptr<NodeT>` overload, and a non-const shared_ptr lvalue binds the
  // first with NodeT = shared_ptr<Node>, which has none of the interfaces.
  qar_ros_ui::NodeHandles handles = qar_ros_ui::NodeHandles::from(*ros_node_);
  if (!handles.valid()) {
    return "RViz's ROS node did not yield the interfaces qar_ros_ui needs";
  }
  try {
    // Every entity of the bridges joins the panel's own group (see ros_callback_group_).
    handles.callback_group = rosCallbackGroup();
    graph_discovery_ = std::make_unique<qar_ros_ui::GraphDiscovery>(handles);
    topic_bridge_ = std::make_unique<qar_ros_ui::TopicBridge>(handles, nullptr, this);
    service_bridge_ = std::make_unique<qar_ros_ui::ServiceBridge>(handles, nullptr, this);
    action_bridge_ = std::make_unique<qar_ros_ui::ActionBridge>(handles, nullptr, this);
  } catch (const std::exception & e) {
    graph_discovery_.reset();
    topic_bridge_.reset();
    service_bridge_.reset();
    action_bridge_.reset();
    return QString("could not start the ROS bridges: %1").arg(e.what());
  }
  appendLog("ROS UI: graph discovery + topic/service/action bridges live on RViz's node.");
  return QString();
}

std::vector<RosGraphEntry> QarStreamingPanel::queryRosGraph()
{
  std::vector<RosGraphEntry> entries;
  const QString error = ensureRosBridges();
  if (!error.isEmpty()) {
    appendLog("GRAPH: " + error);
    return entries;
  }

  // refresh() never waits on discovery: it reports what the middleware knows
  // now, and recovers actions from their five protocol entities (an action is
  // not a graph entity of its own).
  const auto graph_read_began = std::chrono::steady_clock::now();
  const qar_ros_ui::Result refreshed = graph_discovery_->refresh();
  noteGraphRead(graph_read_began, graph_discovery_->current().topics.size());
  if (!refreshed.ok()) {
    appendLog(QString("GRAPH: refresh failed — %1")
      .arg(QString::fromStdString(refreshed.message)));
  }

  const qar_ros_ui::GraphSnapshot & snapshot = graph_discovery_->current();
  const auto append = [&entries](RosEntityKind kind,
      const std::vector<qar_ros_ui::GraphEntity> & source) {
      for (const qar_ros_ui::GraphEntity & item : source) {
        RosGraphEntry entry;
        entry.kind = kind;
        entry.name = QString::fromStdString(item.name);
        for (const std::string & type : item.types) {
          entry.types.append(QString::fromStdString(type));
        }
        entries.push_back(std::move(entry));
      }
    };
  append(RosEntityKind::Topic, snapshot.topics);
  append(RosEntityKind::Service, snapshot.services);
  append(RosEntityKind::Action, snapshot.actions);
  return entries;
}

const qar_web_panels::UrlPanelSizing & QarStreamingPanel::urlPanelSizing()
{
  if (url_panel_sizing_loaded_) {
    return url_panel_sizing_;
  }
  url_panel_sizing_loaded_ = true;
  // Same family and spelling as QAR_PANEL_WEB_HOST / QAR_PANEL_WEB_PORT:
  //   QAR_PANEL_WEB_SIZE=<w>x<h>  metres, pins the size outright
  //   QAR_PANEL_WEB_SCALE=<f>     multiplier on the derived size
  // Read ONCE, because the derived default is the answer for a session that
  // does not care; the spin box next to "Re-open in AR" is the live knob (it shows the
  // "Web Panel Scale" setting, so QAR_PANEL_WEB_SCALE reaches the sizing through that box).
  // No logging here: the note is kept and reported by ensureWebPanelServer(), where the
  // operator can actually read it.
  qar_web_panels::apply_sizing_overrides(
    url_panel_sizing_, qar_web_panels::process_environment(), url_panel_sizing_note_);
  return url_panel_sizing_;
}

QString QarStreamingPanel::ensureWebPanelServer()
{
  if (web_panel_server_ && web_panel_server_->is_running()) {
    return QString();
  }
  if (!web_panel_server_) {
    qar_web_panels::WebPanelServerConfig config;
    // Defaults on purpose: bind every interface (the headset has to reach us) on
    // an OS-assigned port (two RViz instances on one machine must not collide),
    // with the 128-bit token in each URL as the gate. Both are overridable for a
    // firewall rule or a machine with several networks — "which network is the
    // headset on?" has no right automatic answer, only a good default.
    const QByteArray host = qgetenv("QAR_PANEL_WEB_HOST");
    if (!host.isEmpty()) {
      config.advertised_host = host.toStdString();
    }
    const QByteArray port = qgetenv("QAR_PANEL_WEB_PORT");
    if (!port.isEmpty()) {
      config.port = static_cast<quint16>(port.toUShort());
    }
    web_panel_server_ = std::make_unique<qar_web_panels::WebPanelServer>(config);
  }

  std::string error;
  if (!web_panel_server_->start(&error)) {
    return QString::fromStdString(error);
  }
  appendLog(
    QString("AR TOOL: panel server listening on %1:%2 (a wrong or missing token is a 404).")
    .arg(QString::fromStdString(web_panel_server_->advertised_host()))
    .arg(web_panel_server_->port()));
  // Reported here rather than where it was read: urlPanelSizing() keeps its note and has no
  // log of its own.
  urlPanelSizing();
  if (!url_panel_sizing_note_.empty()) {
    appendLog("AR TOOL: " + QString::fromStdString(url_panel_sizing_note_) + ".");
    url_panel_sizing_note_.clear();
  }
  return QString();
}

QString QarStreamingPanel::exposeEntity(const AddTopicSelection & selection)
{
  RosEntityRef entity;
  entity.kind = selection.kind;
  entity.name = selection.name.toStdString();
  entity.type_name = selection.message_type.toStdString();
  if (entity.type_name.empty()) {
    return "the graph reports no type for " + selection.name;
  }
  if (exposures_.contains(entity.kind, entity.name)) {
    return selection.name + " is already exposed";
  }
  // Every tool is a tab of the Topics panel; a tool that is made again keeps the tab it has.
  if (!reexposing_ && topics_.state.count() >= ar_topics::kMaxTopics) {
    return QString::fromLatin1(ar_topics::kRefusalFull);
  }

  QString error = ensureRosBridges();
  if (!error.isEmpty()) {
    return error;
  }

  // Introspection needs no generated header and no compile-time knowledge of the
  // type: it reads the interface package's own introspection typesupport.
  PanelGenerationRequest request;
  request.entity = entity;
  request.writable = selection.allow_publish;
  qar_ros_ui::Result introspected;
  switch (entity.kind) {
    case RosEntityKind::Topic:
      introspected = qar_ros_ui::introspect_message(entity.type_name, request.message);
      break;
    case RosEntityKind::Service:
      introspected = qar_ros_ui::introspect_service(entity.type_name, request.service);
      break;
    case RosEntityKind::Action:
      introspected = qar_ros_ui::introspect_action(entity.type_name, request.action);
      break;
  }
  if (!introspected.ok()) {
    return QString("could not introspect %1: %2")
           .arg(selection.message_type, QString::fromStdString(introspected.message));
  }

  // THE gate of the rule of keyboard-free types: every way to a writable page (the dialog, the
  // desktop button, the AR switches, a restored configuration) ends here, so one that was missed
  // upstream cannot publish. A service or an action whose request or goal needs a keyboard is not
  // offered in AR at all.
  const WriteRule write_rule = write_rule_for(entity.kind, entity.type_name, request.primary());
  if (entity.kind == RosEntityKind::Topic) {
    request.writable = selection.allow_publish && write_rule.may_write;
  } else if (!write_rule.may_write) {
    return QString("cannot be used from AR: %1").arg(QString::fromStdString(write_rule.reason));
  }

  // The template seam. The registry holds the semantic layouts and the generic
  // form; a semantic template outscores the generic form for the types it claims.
  const PanelGenerationResult generated = panel_templates_.generate(request);
  if (!generated.ok) {
    return QString::fromStdString(generated.error);
  }

  error = ensureWebPanelServer();
  if (!error.isEmpty()) {
    return "panel server: " + error;
  }

  std::string add_error;
  // The page of the tool carries the bar of a popped-out topic (hidden until the topic is popped
  // out); the router and the composed page of the Topics panel use the model without it.
  std::shared_ptr<qar_web_panels::PanelSession> session =
    web_panel_server_->add_panel(with_popout_back_bar(generated.model), &add_error);
  if (!session) {
    return QString("panel server refused the model: %1").arg(QString::fromStdString(add_error));
  }
  session->set_control_sink(this);
  // The page measures the viewport it was actually given and tells us; that is
  // the only source of the number, because the SDK does not state the rule
  // (docs/SDK_COMPATIBILITY.md, "The QarOS in-AR browser"). The number is logged and
  // shown; the size of the panel does not depend on it. Direct
  // connection: the session lives on this thread, which is also the thread that
  // may touch the QarOS panel.
  const std::string session_panel_id = generated.model.root.id;
  connect(
    session.get(), &qar_web_panels::PanelSession::viewport_reported, this,
    [this, session_panel_id](const qar_web_panels::PanelViewportReport & report) {
      onArToolViewport(session_panel_id, report);
    });
  // A ring panel that is given this page reports it when its browser has connected.
  connect(
    session.get(), &qar_web_panels::PanelSession::client_count_changed, this,
    [this, session_panel_id, viewers = ViewerRise{}](std::size_t count) mutable {
      if (!viewers.update(count)) {
        return;
      }
      if (const ArToolPanel * connected = findArTool(session_panel_id)) {
        onPopOutPageConnected(connected->content_id);
      }
    });

  auto tool = std::make_unique<ArToolPanel>();
  tool->panel_id = generated.model.root.id;
  tool->entity = entity;
  tool->writable = request.writable;
  tool->may_act = entity.kind == RosEntityKind::Topic ? request.writable : write_rule.may_write;
  tool->session = session;
  tool->router = std::make_unique<ArControlRouter>(
    entity, generated.model, generated.document_schema);
  tool->page_model = generated.model;
  tool->exposed_at = std::chrono::steady_clock::now();
  // The switch of the message that the page sends by itself: the value the tool had, else the
  // setting for new pages.
  tool->auto_send_label = generated.auto_send_label;
  tool->auto_send = selection.auto_send.value_or(
    setting_bool(effective_settings_, settings_key::kArAutoSend));
  // What the plugin fills when this tool's page sends: the message of the section the page
  // stages, and the frame pickers of the page.
  {
    const char * const outgoing_key =
      entity.kind == RosEntityKind::Topic ? ar_doc::kDraft
      : entity.kind == RosEntityKind::Service ? ar_doc::kRequest : ar_doc::kGoal;
    if (generated.document_schema) {
      if (const qar_ui_model::FieldDescription * section =
        generated.document_schema->find_field(outgoing_key))
      {
        tool->outgoing_description = section->message;
      }
    }
    qar_ui_model::walk_widgets(
      generated.model.root,
      [&tool](const qar_ui_model::Widget & widget, const qar_ui_model::Widget *, std::size_t) {
        if (widget.type == qar_ui_model::WidgetType::ListPicker && !widget.binding.empty()) {
          tool->frame_bindings.push_back(widget.binding);
        }
        return qar_ui_model::WalkControl::Continue;
      });
    const std::string canonical = qar_ui_model::normalize_type_name(entity.type_name);
    tool->velocity_command = entity.kind == RosEntityKind::Topic && request.writable &&
      (canonical == "geometry_msgs/msg/Twist" || canonical == "geometry_msgs/msg/TwistStamped");
    tool->velocity_prefix = canonical == "geometry_msgs/msg/TwistStamped" ? "twist" : "";
    tool->jog_table = generated.jog;
  }

  if (entity.kind == RosEntityKind::Topic) {
    // PULL, not push: the subscription keeps the newest serialized message and
    // the panel converts it on its own refresh tick, so a 500 Hz topic shown at
    // 5 Hz costs five conversions a second — on the GUI thread, which is also
    // the executor thread here.
    qar_ros_ui::TopicSubscriptionOptions options;  // Adaptive QoS by default
    const qar_ros_ui::Result subscribed = topic_bridge_->subscribe(
      entity.name, entity.type_name, options, tool->subscription);
    if (!subscribed.ok()) {
      appendLog(QString("AR TOOL: %1 has no live subscription — %2")
        .arg(selection.name, QString::fromStdString(subscribed.message)));
    }
  }

  ExposedEntity row;
  row.entity = entity;
  row.writable = request.writable;
  row.panel_id = tool->panel_id;
  row.template_name = generated.template_name;
  row.token = session->token();
  row.page_url = web_panel_server_->page_url(*session);
  row.subscribed = static_cast<bool>(tool->subscription);
  row.refresh_hz = tool->refresh_hz;
  row.ar_panel_open = true;  // a tab of the Topics panel: there is nothing else to wait for

  std::string registry_error;
  if (!exposures_.add(row, &registry_error)) {
    web_panel_server_->remove_panel(session->token());
    return QString::fromStdString(registry_error);
  }
  ar_tools_.push_back(std::move(tool));
  const QString tab_error = addTopicsTab(*ar_tools_.back());
  if (!tab_error.isEmpty()) {
    // Not reachable after the check above; a tool without a tab must not stay behind.
    appendLog(QString("AR TOOL: %1 has no tab - %2").arg(selection.name, tab_error));
    retireExposure(entity.kind, selection.name);
    return tab_error;
  }
  refreshExposureList();
  if (!ar_tools_.back()->auto_send_label.empty()) {
    // The page shows the value of its switch from the start (the schema default is off).
    ArToolPanel & switched = *ar_tools_.back();
    const std::string option = std::string(ar_doc::kOptions) + "." + ar_doc::kAutoSend;
    switched.router->set_document_value(option, qar_ui_model::UiValue(switched.auto_send));
    setToolValue(switched, option, qar_ui_model::UiValue(switched.auto_send));
    appendLog(QString("AR TOOL: %1 page switch '%2' is %3")
      .arg(selection.name, QString::fromStdString(switched.auto_send_label),
        switched.auto_send ? QStringLiteral("on") : QStringLiteral("off")));
  }
  if (!ar_tools_.back()->jog_table.empty()) {
    // The pad starts on its default speed, and the page shows that chip from the start.
    ArToolPanel & padded = *ar_tools_.back();
    const std::string option = std::string(ar_doc::kOptions) + "." + ar_doc::kJogSpeed;
    const qar_ui_model::UiValue speed(padded.jog_table.default_speed);
    padded.router->set_document_value(option, speed);
    setToolValue(padded, option, speed);
  }
  if (!ar_tools_.back()->frame_bindings.empty()) {
    // A page with a frame picker lists the frames of TF: the bridge is started here (it is the
    // same one the TF tab uses), and the list and the default frame are set from what it knows.
    const QString bridge_error = ensureTfBridge();
    if (!bridge_error.isEmpty()) {
      appendLog(QString("AR TOOL: %1 lists only the fixed frame - %2")
        .arg(selection.name, bridge_error));
    }
    updateFrameOptions(
      *ar_tools_.back(),
      topics_.tf_bridge ? topics_.tf_bridge->snapshot(kTfMaxFrames).model : TfTreeModel{},
      fixedFrameName());
  }

  // Whether the tool can publish, and why: the rule of the type (a service or an action has its
  // own form), and whether the operator changed the box of the dialog from it.
  const bool exposed_writable =
    entity.kind == RosEntityKind::Topic ? request.writable : write_rule.may_write;
  appendLog(
    QString("AR TOOL: %1 [%2] exposed %3 (%4; %5)")
    .arg(selection.name, selection.message_type,
      exposed_writable ? QString("writable") : QString("read-only"),
      QString::fromStdString(write_rule.reason),
      selection.write_chosen ? QString("chosen") : QString("default")));
  appendLog(
    QString("AR TOOL: exposed %1 as '%2' (%3) at %4. It is a tab of the Topics panel; "
    "no QarOS panel is made for it.")
    .arg(selection.name, QString::fromStdString(row.panel_id),
      QString::fromStdString(row.template_name), QString::fromStdString(row.page_url)));
  return QString();
}

QarStreamingPanel::ArToolPanel * QarStreamingPanel::findArTool(const std::string & panel_id)
{
  for (auto & tool : ar_tools_) {
    if (tool->panel_id == panel_id) {
      return tool.get();
    }
  }
  return nullptr;
}

void QarStreamingPanel::onArToolViewport(
  const std::string & panel_id, const qar_web_panels::PanelViewportReport & report)
{
  ArToolPanel * tool = findArTool(panel_id);
  if (tool == nullptr || !tool->session || !web_panel_server_) {
    return;
  }
  const std::string described = report.describe();
  appendLog(QString("[qar-web] %1").arg(QString::fromStdString(described)));

  const bool first = !tool->viewport.has_value();
  tool->viewport = report.viewport;

  qar_web_panels::UrlPanelSizing sizing = urlPanelSizing();
  if (ar_panel_scale_spin_ != nullptr) {
    sizing.scale = ar_panel_scale_spin_->value();
  }
  // The report is logged; the size comes from the design viewport (see arControlPanelSize()).
  qar_web_panels::use_design_viewport(sizing);
  const qar_web_panels::UrlPanelSizeResult sized = qar_web_panels::size_url_panel_for(
    tool->session->model(), web_panel_server_->config().render.theme, sizing);

  // The entity name, not the panel id: the status line is read by an operator
  // who knows /scan, not the UUID we minted for it. It carries the panel the
  // design viewport produced as well as the viewport the page reported, because "the panel
  // is too small" is the problem this whole path solves and the metres are the answer to it.
  const QString fitted = QString(" -> panel %1x%2 m, theme x%3, %4")
    .arg(static_cast<double>(sized.size.width_meters), 0, 'f', 2)
    .arg(static_cast<double>(sized.size.height_meters), 0, 'f', 2)
    .arg(sized.theme_scale, 0, 'f', 2)
    .arg(sized.columns == 1 ? QStringLiteral("1 column")
      : QStringLiteral("%1 columns").arg(static_cast<int>(sized.columns)));
  ar_viewport_note_ = tool->entity.name + ": " + described + fitted.toStdString();
  if (first) {
    appendLog(QString("AR TOOL: %1 — %2.")
      .arg(QString::fromStdString(tool->entity.name), QString::fromStdString(sized.note)));
  }
  refreshExposureList();
}

void QarStreamingPanel::retireExposure(RosEntityKind kind, const QString & name)
{
  const std::string entity_name = name.toStdString();
  const ExposedEntity * row = exposures_.find(kind, entity_name);
  if (row == nullptr) {
    return;
  }
  const std::string panel_id = row->panel_id;

  QString outcome = QString("AR TOOL: retired %1.").arg(name);
  for (auto it = ar_tools_.begin(); it != ar_tools_.end(); ++it) {
    if ((*it)->panel_id != panel_id) {
      continue;
    }
    ArToolPanel & tool = **it;
    if (tool.velocity_command) {
      pageLeft(tool, reexposing_ ? "its page is replaced" : "its tool is retired");
    }
    // A tool that is made again keeps its tab; any other leaves the Topics panel with its tool.
    if (!reexposing_ && !tool.content_id.empty()) {
      removeTopicsTab(tool.content_id);
      outcome = QString("AR TOOL: retired %1; its tab left the Topics panel.").arg(name);
    }
    if (tool.session && web_panel_server_) {
      // Forgets the token BEFORE closing the viewers, so a viewer's automatic
      // reconnect meets a 404 rather than a half-removed session.
      web_panel_server_->remove_panel(tool.session->token());
    }
    // Dropping the tool drops the subscription / publisher / goal handle with
    // it: every qar_ros_ui entity is RAII and leaves the node when released.
    ar_tools_.erase(it);
    break;
  }
  exposures_.remove(kind, entity_name);
  refreshExposureList();
  ar_control_dirty_ = true;
  appendLog(outcome);
}

void QarStreamingPanel::refreshExposureList()
{
  if (exposure_list_ == nullptr) {
    return;
  }
  const QString previous =
    exposure_list_->currentItem() == nullptr
    ? QString()
    : exposure_list_->currentItem()->data(Qt::UserRole).toString();

  exposure_list_->clear();
  for (const ExposedEntity & row : exposures_.entries()) {
    QString label = QString::fromStdString(row.describe());
    const ArToolPanel * tool = findArTool(row.panel_id);
    const TopicsTab * tab = tool != nullptr ? topicsTabOf(*tool) : nullptr;
    if (tab == nullptr) {
      label += "  [pending]";
    } else if (tab->hidden) {
      label += "  [hidden]";
    } else if (tab->ring_slot >= 0) {
      label += "  [popped out]";
    } else {
      label += "  [tab]";
    }
    if (row.writable) {
      label += " [writable]";
    }
    auto * item = new QListWidgetItem(label, exposure_list_);
    item->setData(Qt::UserRole, QString::fromStdString(row.panel_id));
    QString tip = QString::fromStdString(row.page_url);
    tip += QString("\ntemplate: %1").arg(QString::fromStdString(row.template_name));
    if (!row.last_error.empty()) {
      tip += "\n" + QString::fromStdString(row.last_error);
    }
    item->setToolTip(tip);
    if (!previous.isEmpty() && QString::fromStdString(row.panel_id) == previous) {
      exposure_list_->setCurrentItem(item);
    }
  }
  refreshExposureWritableButton();

  if (exposure_status_label_ == nullptr) {
    return;
  }
  if (exposures_.empty()) {
    exposure_status_label_->setText("AR tools: none");
    return;
  }
  QString status = QString("AR tools: %1").arg(exposures_.size());
  if (web_panel_server_ && web_panel_server_->is_running()) {
    status += QString(" — served on %1:%2")
      .arg(QString::fromStdString(web_panel_server_->advertised_host()))
      .arg(web_panel_server_->port());
  }
  // What the page says about the box it was given. Until one has loaded there
  // is nothing to say, and saying so is better than an assumed number.
  status += ar_viewport_note_.empty()
    ? QString("\nviewport: no page has reported one yet")
    : QString("\n%1").arg(QString::fromStdString(ar_viewport_note_));
  exposure_status_label_->setText(status);
}

ExposedEntity * QarStreamingPanel::selectedExposure()
{
  if (exposure_list_ == nullptr || exposure_list_->currentItem() == nullptr) {
    return nullptr;
  }
  const QString panel_id = exposure_list_->currentItem()->data(Qt::UserRole).toString();
  return exposures_.find_by_panel_id(panel_id.toStdString());
}

void QarStreamingPanel::onRemoveExposure()
{
  const ExposedEntity * row = selectedExposure();
  if (row == nullptr) {
    return;
  }
  retireExposure(row->entity.kind, QString::fromStdString(row->entity.name));
  Q_EMIT configChanged();  // the tools are saved in the RViz config
}

namespace
{

// The rule of keyboard-free types for a topic, asked with the fields of its message: a type
// without a row of the table is decided by them, the same way the gate of exposeEntity() decides.
// The description is read from the cache of the introspection (a type that is known to the graph
// has been described before); when it cannot be read the verdict stays the open one.
WriteRule topic_write_rule(const std::string & type_name)
{
  qar_ui_model::MessageDescriptionPtr message;
  if (!qar_ros_ui::introspect_message(type_name, message).ok()) {
    message.reset();
  }
  return write_rule_for(RosEntityKind::Topic, type_name, message.get());
}

}  // namespace

void QarStreamingPanel::refreshExposureWritableButton()
{
  if (toggle_writable_button_ == nullptr) {
    return;
  }
  // Only a topic has a publish flag; a service or an action has its request or goal form.
  const ExposedEntity * row = selectedExposure();
  const bool topic = row != nullptr && row->entity.kind == RosEntityKind::Topic;
  const QString text = topic && row->writable ? QStringLiteral("Make read-only")
                                              : QStringLiteral("Allow publishing");
  if (toggle_writable_button_->text() != text) {
    toggle_writable_button_->setText(text);
  }
  // The rule of keyboard-free types: "Make read-only" always works, "Allow publishing" only for a
  // type that can be set without a keyboard; a type that cannot says why.
  const WriteRule rule = topic && !row->writable ? topic_write_rule(row->entity.type_name)
                                                 : WriteRule{};
  const bool enabled = topic && (row->writable || rule.may_write);
  if (toggle_writable_button_->isEnabled() != enabled) {
    toggle_writable_button_->setEnabled(enabled);
  }
  QString tip = QString::fromLatin1(kWritableToggleToolTip);
  if (topic && !enabled) {
    tip += QString("\n%1: %2").arg(
      QString::fromStdString(row->entity.type_name), QString::fromStdString(rule.reason));
  }
  if (toggle_writable_button_->toolTip() != tip) {
    toggle_writable_button_->setToolTip(tip);
  }
}

QString QarStreamingPanel::reexposeWithWritable(const ExposedEntity & row, bool writable)
{
  // The row is gone after the retirement, so everything is copied first.
  AddTopicSelection selection;
  selection.kind = row.entity.kind;
  selection.name = QString::fromStdString(row.entity.name);
  selection.message_type = QString::fromStdString(row.entity.type_name);
  selection.expose_as_ar_tool = true;
  selection.allow_publish = writable;
  selection.write_chosen = true;
  const bool previous_writable = row.writable;

  // What the tool had before: its place in both lists (the order of the lists comes from it) and
  // its tab, which the tool that is made again takes over.
  const std::string old_panel_id = row.panel_id;
  const std::string entity_name = row.entity.name;
  const std::size_t tool_index = arToolIndex(old_panel_id);
  const std::size_t row_index = exposureIndex(old_panel_id);
  std::string content_id;
  if (const ArToolPanel * old_tool = findArTool(old_panel_id)) {
    content_id = old_tool->content_id;
    selection.auto_send = old_tool->auto_send;  // the switch of the page stays what it was
  }
  // The tool that is made again has a page of its own: a ring panel that shows the old one is
  // given up, and the tab returns to the strip.
  returnPopOut(content_id, std::chrono::steady_clock::now());

  reexposing_ = !content_id.empty();
  reexpose_content_id_ = content_id;
  retireExposure(selection.kind, selection.name);
  QString result;
  const QString error = exposeEntity(selection);
  if (error.isEmpty()) {
    putExposureBack(selection.kind, entity_name, tool_index, row_index);
  } else {
    // Leave the operator the tool they had, as it was chosen: a flag that is the rule of the type
    // was not a choice.
    selection.allow_publish = previous_writable;
    selection.write_chosen = previous_writable !=
      write_rule_for(selection.kind, selection.message_type.toStdString()).default_on;
    const QString restore_error = exposeEntity(selection);
    if (restore_error.isEmpty()) {
      putExposureBack(selection.kind, entity_name, tool_index, row_index);
      result = error + "; the tool is back as it was";
    } else {
      result = error + "; and the tool could not be made again: " + restore_error;
    }
  }
  reexposing_ = false;
  reexpose_content_id_.clear();
  // A tab whose tool could not be made again goes with it.
  if (!content_id.empty() && findArToolByContent(content_id) == nullptr) {
    removeTopicsTab(content_id);
  }
  return result;
}

std::size_t QarStreamingPanel::arToolIndex(const std::string & panel_id) const
{
  for (std::size_t i = 0; i < ar_tools_.size(); ++i) {
    if (ar_tools_[i]->panel_id == panel_id) {
      return i;
    }
  }
  return ar_tools_.size();
}

std::size_t QarStreamingPanel::exposureIndex(const std::string & panel_id) const
{
  const auto & entries = exposures_.entries();
  for (std::size_t i = 0; i < entries.size(); ++i) {
    if (entries[i].panel_id == panel_id) {
      return i;
    }
  }
  return entries.size();
}

void QarStreamingPanel::putExposureBack(
  RosEntityKind kind, const std::string & name, std::size_t tool_index, std::size_t row_index)
{
  (void)kind;
  (void)name;
  // A tool that is made again is the last of both lists; it goes back to the place it had, so that
  // the list and the AR control panel keep their order.
  if (tool_index < ar_tools_.size() - 1) {
    std::rotate(ar_tools_.begin() + static_cast<std::ptrdiff_t>(tool_index),
      ar_tools_.end() - 1, ar_tools_.end());
  }
  if (row_index < exposures_.size() - 1) {
    std::vector<ExposedEntity> rows = exposures_.entries();
    std::rotate(rows.begin() + static_cast<std::ptrdiff_t>(row_index), rows.end() - 1, rows.end());
    exposures_.clear();
    for (const ExposedEntity & entry : rows) {
      std::string add_error;
      if (!exposures_.add(entry, &add_error)) {
        appendLog(QString("AR TOOL: could not keep the order of the tools - %1")
          .arg(QString::fromStdString(add_error)));
      }
    }
  }
  refreshExposureList();
  ar_control_dirty_ = true;
}

void QarStreamingPanel::onToggleExposureWritable()
{
  const ExposedEntity * row = selectedExposure();
  if (row == nullptr || row->entity.kind != RosEntityKind::Topic) {
    return;
  }
  const bool writable = !row->writable;
  const RosEntityKind kind = row->entity.kind;
  const std::string name = row->entity.name;
  if (writable) {
    // The button may be stale: the rule of the type is asked again before the tool is made again.
    const WriteRule rule = topic_write_rule(row->entity.type_name);
    if (!rule.may_write) {
      setLastError(
        QString("AR tool: %1 cannot publish: %2").arg(
          QString::fromStdString(name), QString::fromStdString(rule.reason)));
      appendLog(QString("AR TOOL: %1 cannot publish: %2").arg(
        QString::fromStdString(name), QString::fromStdString(rule.reason)));
      refreshExposureWritableButton();
      return;
    }
  }
  // The AR list keeps the selection by key, and the remade tool has another panel id.
  const QString old_key = QString("tool:") + QString::fromStdString(row->panel_id);
  const bool list_selected = ar_panel_list_ != nullptr && ar_panel_list_->selected_key() == old_key;
  ArPanelListWidget * const copy_list = copyArPanelList();
  const bool copy_list_selected = copy_list != nullptr && copy_list->selected_key() == old_key;
  const QString error = reexposeWithWritable(*row, writable);
  if (!error.isEmpty()) {
    setLastError("AR tool: " + error);
    appendLog(QString("AR TOOL: could not make %1 %2 - %3")
      .arg(QString::fromStdString(name),
        writable ? QStringLiteral("writable") : QStringLiteral("read-only"), error));
  } else if (const ExposedEntity * remade = exposures_.find(kind, name);
    writable && remade != nullptr && !remade->writable)
  {
    // The gate of exposeEntity() decided against the flag: say so instead of reporting success.
    const QString message = QString("%1 cannot publish: it is not a keyboard-free command type")
      .arg(QString::fromStdString(name));
    setLastError("AR tool: " + message);
    appendLog("AR TOOL: " + message);
  }
  // The remade tool has another panel id: the selection follows the entity.
  if (const ExposedEntity * made = exposures_.find(kind, name);
    made != nullptr && exposure_list_ != nullptr)
  {
    const QString panel_id = QString::fromStdString(made->panel_id);
    for (int i = 0; i < exposure_list_->count(); ++i) {
      if (exposure_list_->item(i)->data(Qt::UserRole).toString() == panel_id) {
        exposure_list_->setCurrentRow(i);
        break;
      }
    }
  }
  refreshExposureWritableButton();
  updateArPanelList();
  if (list_selected || copy_list_selected) {
    if (const ExposedEntity * made = exposures_.find(kind, name)) {
      const QString new_key = QString("tool:") + QString::fromStdString(made->panel_id);
      if (list_selected) {
        ar_panel_list_->select_key(new_key);
      }
      if (copy_list_selected) {
        copy_list->select_key(new_key);
      }
    }
  }
  // The flag is saved in the RViz config, so RViz is told that the config changed.
  Q_EMIT configChanged();
}

void QarStreamingPanel::onReopenExposure()
{
  ExposedEntity * row = selectedExposure();
  if (row == nullptr) {
    return;
  }
  ArToolPanel * tool = findArTool(row->panel_id);
  if (tool == nullptr) {
    return;
  }
  reopenArTool(*tool);
}

void QarStreamingPanel::reopenArTool(ArToolPanel & tool)
{
  // The tab is shown again (a hidden tab comes back as the active tab) or made the active tab, and
  // the Topics panel is shown. The page and its token are untouched, and no QarOS call is made
  // here: the tick that follows shows the panel.
  const TopicsTab * tab = topicsTabOf(tool);
  if (tab == nullptr) {
    return;
  }
  const std::string content_id = tab->content_id;
  if (tab->hidden) {
    topics_.state.set_hidden(content_id, false);
  } else if (tab->ring_slot < 0) {
    topics_.state.set_active(content_id);
  }
  wantTopicsPanel(true);
  appendLog(QString("AR TOOL: %1 is shown in the Topics panel.")
    .arg(QString::fromStdString(tool.entity.name)));
  refreshExposureList();
}

void QarStreamingPanel::onCopyExposureUrl()
{
  const ExposedEntity * row = selectedExposure();
  if (row == nullptr || row->page_url.empty()) {
    return;
  }
  if (QClipboard * clipboard = QApplication::clipboard()) {
    clipboard->setText(QString::fromStdString(row->page_url));
  }
  appendLog(QString("AR TOOL: copied %1").arg(QString::fromStdString(row->page_url)));
}

void QarStreamingPanel::ensureUrlPanelFactory()
{
  if (!url_panel_factory_ && qar_factory_) {
    // Borrows the QarSession the render path already owns: a panel belongs to a
    // session, and that is the session the headset is attached to.
    url_panel_factory_ =
      std::make_shared<qar_qar_adapter::QarCApiUrlPanelFactory>(qar_factory_.get());
  }
}

void QarStreamingPanel::pushArToolData(
  ArToolPanel & tool, std::chrono::steady_clock::time_point now)
{
  if (!tool.session) {
    return;
  }
  // Coalesce to the panel's cadence rather than pushing per message: a sensor
  // topic at 500 Hz and a panel a human reads at 5 Hz are different clocks, and
  // the subscription's mailbox converts on demand precisely so this is the cheap
  // direction.
  const double hz = tool.refresh_hz > 0.0 ? tool.refresh_hz : 5.0;
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / hz));
  if (tool.last_push.time_since_epoch().count() != 0 && (now - tool.last_push) < period) {
    return;
  }
  tool.last_push = now;

  if (tool.entity.kind == RosEntityKind::Topic && tool.subscription) {
    qar_ui_model::UiValue value;
    if (tool.subscription->take_latest(value)) {
      // An Image's `data` is megabytes and a LaserScan's `ranges` thousands
      // of floats. No template binds them, but the host pushes the WHOLE message,
      // so "not bound" alone would still put them on the socket to be ignored by
      // the page. Capped here, once, before either copy is taken.
      elide_large_arrays(value);
      // The router's document is what a later publish stages against, so both
      // copies move together.
      tool.router->set_document_value(ar_doc::kMessage, value);
      tool.last_data_at = now;
      setToolValue(tool, ar_doc::kMessage, value);
    }
    return;
  }

  if (tool.entity.kind == RosEntityKind::Action && tool.goal) {
    qar_ui_model::UiValue feedback;
    if (tool.goal->take_feedback(feedback)) {
      setToolValue(tool, ar_doc::kFeedback, feedback);
    }
    // +1 so "never published" (0) is distinguishable from GoalStatus::Unknown.
    const auto status = static_cast<std::uint64_t>(tool.goal->status()) + 1;
    if (status != tool.last_status_published) {
      tool.last_status_published = status;
      setToolValue(
        tool, ar_doc::kStatus,
        qar_ui_model::UiValue(std::string(qar_ros_ui::to_string(tool.goal->status()))));
    }
    if (!tool.result_published && tool.goal->finished()) {
      qar_ui_model::UiValue result;
      if (tool.goal->result(result)) {
        setToolValue(tool, ar_doc::kResult, result);
      }
      tool.result_published = true;
    }
  }
}

void QarStreamingPanel::setToolValue(
  ArToolPanel & tool, const std::string & path, const qar_ui_model::UiValue & value)
{
  if (tool.session) {
    tool.session->set_value(path, value);
  }
  // The composed page shows the content of its active tab only: the other contents keep their
  // last values and get the whole document when their tab is switched to.
  if (!tool.content_id.empty() && topics_.state.active() == tool.content_id &&
    !topicsFramesMode())
  {
    publishTopics({qar_ui_model::PatchEntry{prefix_path(tool.content_id, path), value}});
  }
}

void QarStreamingPanel::tickArToolPanels()
{
  if (ar_tools_.empty()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();

  // Expire overdue calls/goals and send deferred ones. Both are cheap when
  // nothing is pending, and this is the tick qar_ros_ui asks a host for instead
  // of a thread of its own.
  if (service_bridge_) {
    service_bridge_->poll();
  }
  if (action_bridge_) {
    action_bridge_->poll();
  }
  // Adaptive QoS has to follow the publishers that come and go; once a second is
  // what `ros2 topic echo` effectively does by hand.
  if (topic_bridge_ &&
    (last_qos_reconcile_.time_since_epoch().count() == 0 ||
    (now - last_qos_reconcile_) >= std::chrono::seconds(1)))
  {
    topic_bridge_->reconcile();
    last_qos_reconcile_ = now;
  }

  for (auto & tool : ar_tools_) {
    pushArToolData(*tool, now);
  }
}

// --- Control in -------------------------------------------------------------

void QarStreamingPanel::on_control(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event)
{
  if (session.panel_id() == ar_control::kPanelId) {
    onArControlEvent(session, event);
    return;
  }
  if (session.panel_id() == ar_topics::kPanelId || session.panel_id() == kTfPopOutPanelId) {
    onTopicsEvent(session, event);
    return;
  }
  ArToolPanel * tool = findArTool(session.panel_id());
  if (tool == nullptr) {
    session.ack(event, false, "this panel is no longer bound to a ROS entity");
    return;
  }
  if (event.control.control == ar_topics::kIdBack) {
    // The back bar of a popped-out topic is the host's, not the tool's: the router never sees it.
    handlePopOutBack(tool->content_id, session, event);
    return;
  }
  const ControlRouting routing = tool->router->route(event.control);
  if (!routing.ok) {
    session.ack(event, false, routing.error);
    appendLog(QString("AR CONTROL: refused '%1' on %2 — %3")
      .arg(QString::fromStdString(event.control.control),
        QString::fromStdString(tool->entity.name),
        QString::fromStdString(routing.error)));
    return;
  }
  executeControlIntent(*tool, routing.intent, event, session);
}

bool QarStreamingPanel::refuseUnwritable(
  const ArToolPanel & tool, const qar_web_panels::PanelControlEvent & event,
  qar_web_panels::PanelSession & origin)
{
  if (tool.may_act) {
    return false;
  }
  const std::string name = tool.entity.name;
  origin.ack(event, false, name + " is read-only");
  appendLog(QString("AR CONTROL: refused an outgoing call on %1 - it is read-only")
    .arg(QString::fromStdString(name)));
  return true;
}

void QarStreamingPanel::executeControlIntent(
  ArToolPanel & tool, const ControlIntent & intent,
  const qar_web_panels::PanelControlEvent & event, qar_web_panels::PanelSession & origin)
{
  // Deferred callbacks capture the panel id, never a pointer into ar_tools_: a
  // service response or a goal event arrives later, by which time the tool may
  // have been retired. The page the event came from is found again by its token the same way
  // (the tool's own page, or the composed page of the Topics panel), and a page that is gone
  // gets no answer.
  const std::string panel_id = tool.panel_id;
  const std::string origin_token = origin.token();
  const std::uint64_t client_id = event.client_id;
  const std::uint64_t event_seq = event.seq;
  const auto answer_origin = [this, origin_token, client_id, event_seq](
    bool ok, const std::string & text) {
      if (!web_panel_server_) {
        return;
      }
      if (const auto page = web_panel_server_->find_panel(origin_token)) {
        page->ack(client_id, event_seq, ok, text);
      }
    };

  switch (intent.kind) {
    case RosActionKind::SetField:
      // The page applied it optimistically; echoing it makes every OTHER viewer
      // of this panel see the edit at once, which the protocol leaves to the host.
      if (std::find(
          tool.frame_bindings.begin(), tool.frame_bindings.end(), intent.document_path) !=
        tool.frame_bindings.end())
      {
        tool.frame_chosen = true;  // a frame the person picked is never replaced by a default
      }
      if (intent.document_path == std::string(ar_doc::kOptions) + "." + ar_doc::kAutoSend &&
        intent.value.is_bool())
      {
        setToolAutoSend(tool, intent.value.as_bool());
      }
      setToolValue(tool, intent.document_path, intent.value);
      origin.ack(event, true, "staged");
      return;

    case RosActionKind::PublishTopic: {
      if (refuseUnwritable(tool, event, origin)) {
        return;
      }
      const std::string advertise_error = ensureToolPublisher(tool);
      if (!advertise_error.empty()) {
        origin.ack(event, false, advertise_error);
        return;
      }
      // The stamp and an empty frame are the plugin's: a page has no clock and no keyboard.
      qar_ui_model::UiValue payload = intent.payload;
      prepareOutgoing(tool, payload);
      const qar_ros_ui::Result published = tool.publisher->publish(payload);
      origin.ack(
        event, published.ok(), published.ok() ? "published" : published.message);
      QString outcome = published.ok() ? QString("ok") : QString::fromStdString(published.message);
      if (published.ok() && tool.velocity_command) {
        // Every message of AR on a velocity topic is noted, zero or not: the guard sends the zero
        // of a page leave when the last one was not zero. A publish replaces a running jog.
        outcome += QString(" - %1").arg(
          QString::fromStdString(velocity_summary(payload, tool.velocity_prefix)));
        JogFacts jog_facts;
        if (tool.jog.cancel(std::chrono::steady_clock::now(), &jog_facts)) {
          appendLog(QString("AR VELOCITY: %1 jog %2 replaced by a publish after %3 s (%4 messages)")
            .arg(QString::fromStdString(tool.entity.name),
              QString::fromStdString(jog_facts.direction),
              QString::number(jog_facts.elapsed.count() / 1000.0, 'f', 1))
            .arg(jog_facts.messages));
        }
        disarmJogDeadline(tool);  // the publish is the command now; no zero of a jog follows it
        noteVelocitySent(tool, payload, origin_token, client_id);
      }
      appendLog(QString("AR CONTROL: publish to %1 %2")
        .arg(QString::fromStdString(tool.entity.name), outcome));
      return;
    }

    case RosActionKind::JogTopic: {
      if (refuseUnwritable(tool, event, origin)) {
        return;
      }
      if (!tool.velocity_command || tool.jog_table.empty() || !tool.outgoing_description) {
        origin.ack(event, false, tool.entity.name + " has no jog pad");
        return;
      }
      const std::string direction = intent.value.is_string() ? intent.value.as_string() : "";
      const qar_ui_model::UiValue & document = tool.router->document();
      const qar_ui_model::UiValue * options = document.find(ar_doc::kOptions);
      const qar_ui_model::UiValue * speed_word =
        options != nullptr ? options->find(ar_doc::kJogSpeed) : nullptr;
      const JogSpeed * row = tool.jog_table.find_or_default(
        speed_word != nullptr && speed_word->is_string() ? speed_word->as_string() : "");
      if (row == nullptr) {
        origin.ack(event, false, "the jog pad has no speed");
        return;
      }
      qar_ui_model::UiValue payload;
      std::string jog_error;
      if (!jog_command(
          *tool.outgoing_description, tool.jog_table.prefix, direction,
          JogSpeeds{row->forward, row->strafe, row->turn}, document.find(ar_doc::kDraft), payload,
          jog_error))
      {
        origin.ack(event, false, jog_error);
        appendLog(QString("AR VELOCITY: %1 jog refused - %2")
          .arg(QString::fromStdString(tool.entity.name), QString::fromStdString(jog_error)));
        return;
      }
      const std::string advertise_error = ensureToolPublisher(tool);
      if (!advertise_error.empty()) {
        origin.ack(event, false, advertise_error);
        return;
      }
      prepareOutgoing(tool, payload);
      const qar_ros_ui::Result published = tool.publisher->publish(payload);
      origin.ack(event, published.ok(), published.ok() ? "jog " + direction : published.message);
      if (!published.ok()) {
        appendLog(QString("AR VELOCITY: %1 jog %2 could not send (%3)")
          .arg(QString::fromStdString(tool.entity.name), QString::fromStdString(direction),
            QString::fromStdString(published.message)));
        return;
      }
      noteVelocitySent(tool, payload, origin_token, client_id);
      tool.jog_payload = payload;
      const JogStart started = tool.jog.start(direction, std::chrono::steady_clock::now());
      // The worker thread sends the zero 0.5 s after the planned end if this thread has not.
      armJogDeadline(tool, started != JogStart::Extended);
      if (started != JogStart::Extended) {
        // One line per start or change of direction; a repeated tap or a re-send adds none.
        const bool turning = direction == ar_jog::kTurnLeft || direction == ar_jog::kTurnRight;
        const bool strafing = direction == ar_jog::kStrafeLeft || direction == ar_jog::kStrafeRight;
        const bool curving = direction == ar_jog::kCurveLeft || direction == ar_jog::kCurveRight;
        QString speed = QString("%1 %2")
          .arg(QString::number(turning ? row->turn : strafing ? row->strafe : row->forward, 'f', 2),
            turning ? QStringLiteral("rad/s") : QStringLiteral("m/s"));
        if (curving) {
          speed += QString(", turn %1 rad/s").arg(QString::number(row->turn / 2.0, 'f', 2));
        }
        appendLog(QString("AR VELOCITY: %1 jog %2 at %3 (%4)")
          .arg(QString::fromStdString(tool.entity.name), QString::fromStdString(direction),
            QString::fromStdString(row->name), speed));
      }
      return;
    }

    case RosActionKind::CallService: {
      if (refuseUnwritable(tool, event, origin)) {
        return;
      }
      qar_ros_ui::ServiceCallOptions options;
      qar_ui_model::UiValue request = intent.payload;
      prepareOutgoing(tool, request);
      const qar_ros_ui::Result queued = service_bridge_->call(
        tool.entity.name, tool.entity.type_name, request, options,
        [this, panel_id, answer_origin](const qar_ros_ui::ServiceCallOutcome & outcome) {
          ArToolPanel * live = findArTool(panel_id);
          if (live == nullptr || !live->session) {
            return;  // the tool was retired while the call was in flight
          }
          if (outcome.ok()) {
            live->router->set_document_value(ar_doc::kResponse, outcome.response);
            setToolValue(*live, ar_doc::kResponse, outcome.response);
          }
          answer_origin(
            outcome.ok(), outcome.ok() ? std::string("responded") : outcome.status.message);
        });
      if (!queued.ok()) {
        origin.ack(event, false, queued.message);
      }
      // Otherwise the ack is the callback's job: nothing here waits.
      return;
    }

    case RosActionKind::SendGoal: {
      if (refuseUnwritable(tool, event, origin)) {
        return;
      }
      qar_ros_ui::ActionGoalOptions options;
      options.on_event =
        [this, panel_id, answer_origin](
        const std::shared_ptr<qar_ros_ui::ActionGoalHandle> &,
        const qar_ros_ui::GoalEvent & goal_event) {
          ArToolPanel * live = findArTool(panel_id);
          if (live == nullptr || !live->session) {
            return;
          }
          switch (goal_event.kind) {
            case qar_ros_ui::GoalEventKind::Accepted:
              answer_origin(true, "goal accepted");
              break;
            case qar_ros_ui::GoalEventKind::Rejected:
              answer_origin(false, "goal rejected");
              break;
            case qar_ros_ui::GoalEventKind::Error:
              answer_origin(false, goal_event.error.message);
              break;
            default:
              break;  // feedback / status / result reach the page on the tick
          }
        };
      tool.last_status_published = 0;
      tool.result_published = false;
      qar_ui_model::UiValue goal = intent.payload;
      prepareOutgoing(tool, goal);
      const qar_ros_ui::Result sent = action_bridge_->send_goal(
        tool.entity.name, tool.entity.type_name, goal, options, tool.goal);
      if (!sent.ok()) {
        origin.ack(event, false, sent.message);
      }
      return;
    }

    case RosActionKind::CancelGoal: {
      if (!tool.goal) {
        origin.ack(event, false, "no goal is in flight");
        return;
      }
      const qar_ros_ui::Result cancelled = action_bridge_->cancel(tool.goal);
      origin.ack(
        event, cancelled.ok(), cancelled.ok() ? std::string("cancel requested")
        : cancelled.message);
      return;
    }

    case RosActionKind::None:
      origin.ack(event, false, "nothing to do");
      return;

    case RosActionKind::OpenVideoPanel:
      openVideoPanel(tool, event, origin);
      return;
  }
}

std::shared_ptr<RosImageFrameSource> QarStreamingPanel::acquireFrameSource(
  const std::string & topic, ImageTransport transport)
{
  auto it = video_frame_sources_.find(topic);
  if (it != video_frame_sources_.end()) {
    if (auto existing = it->second.lock()) {
      appendLog(
        QString("AR VIDEO: '%1' reusing its existing ROS subscription — no second "
          "subscribe/decode for the same topic.")
        .arg(QString::fromStdString(topic)));
      return existing;
    }
  }
  // The subscription itself is on video_executor_'s dedicated node/thread,
  // NOT ros_node_ (RViz's own node, spun with spin_some only when the Qt GUI
  // thread is idle) — see video_source_executor.hpp. ros_node_ is still used
  // elsewhere (get_topic_names_and_types() / transport choice above): graph
  // introspection has no such starvation problem.
  if (!video_executor_) {
    auto executor = std::make_unique<VideoSourceExecutor>();
    if (executor->error().empty()) {
      video_executor_ = std::move(executor);
      appendLog(
        "AR VIDEO: video topics are received in their own ROS context (a DDS participant "
        "separate from RViz's), so RViz's own displays of the same topic cannot starve them.");
    } else {
      // Not kept: video_executor_ stays null so the next open retries. This source
      // gets a null node and says "No ROS node available" instead of subscribing.
      appendLog(
        QString("AR VIDEO: could not create the private ROS context for video topics (%1) — "
          "'%2' will show no frames.")
        .arg(QString::fromStdString(executor->error()), QString::fromStdString(topic)));
    }
  }
  // The new context's participant has discovered nothing yet, so the QoS decision
  // (reliable vs best-effort, from the topic's current publishers) must read the
  // graph from RViz's long-lived node instead — see RosImageFrameSource's graph_node.
  auto source = std::make_shared<RosImageFrameSource>(
    video_executor_ ? video_executor_->node() : nullptr, topic, transport, ros_node_);
  if (video_executor_) {
    video_frame_sources_[topic] = source;
  }
  return source;
}

void QarStreamingPanel::openVideoPanel(
  ArToolPanel & tool, const qar_web_panels::PanelControlEvent & event,
  qar_web_panels::PanelSession & origin)
{
  if (!ros_node_ && getDisplayContext() != nullptr) {
    auto ros_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
    if (ros_abstraction) {
      ros_node_ = ros_abstraction->get_raw_node();
    }
  }
  if (!ros_node_) {
    origin.ack(event, false, "no ROS node available");
    return;
  }
  const QString manager_error = ensurePanelManager();
  if (!manager_error.isEmpty()) {
    origin.ack(event, false, manager_error.toStdString());
    return;
  }

  const std::string & topic = tool.entity.name;
  const std::string key = "video:" + topic;

  if (panel_manager_->is_parked(key)) {
    // The window and its ROS source were kept with the parked panel (tickVideoPanels()): the
    // panel is shown again on them, with the QarOS panel and the sender it already has.
    if (streamPanelByKey(QString::fromStdString(key))) {
      origin.ack(event, true, "video panel shown again");
    } else {
      origin.ack(event, false, last_error_text_.toStdString());
    }
    return;
  }
  if (panel_manager_->has_panel(key) && !panel_manager_->is_tombstoned(key)) {
    origin.ack(event, true, "video panel already open");
    return;
  }
  const auto waiting = video_panels_.find(key);
  if (waiting != video_panels_.end() && waiting->second.pending) {
    origin.ack(event, true, "video panel opens when the video arrives");
    return;
  }
  // A tombstoned key cannot be revived onto its OLD widget: reviving means a
  // fresh ROS subscription, and VideoPanelWidget's LatestVideoFrame is fixed at
  // construction (see ros_image_frame_source.hpp). So every path here (first
  // open or revival) builds a brand new {source, widget} pair; add_panel (in
  // startPendingVideoPanel) is what actually revives the tombstoned SLOT (same
  // sender, same QarOS panel) onto this new widget rather than minting a second sender.
  const bool reviving = panel_manager_->is_tombstoned(key);

  std::vector<std::string> advertised_types;
  const auto graph_read_began = std::chrono::steady_clock::now();
  const auto topic_types = ros_node_->get_topic_names_and_types();
  noteGraphRead(graph_read_began, topic_types.size());
  const auto found_topic = topic_types.find(topic);
  if (found_topic != topic_types.end()) {
    advertised_types = found_topic->second;
  }
  const ImageTransport transport = choose_image_transport(topic, advertised_types);

  VideoPanel entry;
  entry.source = acquireFrameSource(topic, transport);
  entry.widget = std::make_unique<qar_qt_streaming::VideoPanelWidget>(
    entry.source->frames(), QString::fromStdString(topic));
  // The AR panel is made by tickVideoPanels() once the first frame has given the widget the
  // aspect ratio of the camera (startPendingVideoPanel). A panel made now would have the 16:9
  // of a widget that has not seen a frame, and the first frame would resize it: the library
  // then closes the QarOS panel and creates it again, a close in the middle of a session.
  // Replaces (and destroys) any stale entry of this key: a retired slot streams its notice
  // widget, so nothing of the manager refers to the stale video widget.
  entry.pending = true;
  entry.reviving = reviving;
  entry.transport = transport;
  entry.since = std::chrono::steady_clock::now();
  video_panels_[key] = std::move(entry);

  // The page's button is answered at once; the panel follows with the video.
  origin.ack(event, true, "video panel opens when the video arrives");
}

QarStreamingPanel::VideoPanelStart QarStreamingPanel::startPendingVideoPanel(
  const std::string & key, VideoPanel & panel)
{
  const std::string topic = key.substr(std::string("video:").size());
  const QString topic_text = QString::fromStdString(topic);
  const std::shared_ptr<qar_qt_streaming::LatestVideoFrame> & frames =
    panel.widget->source();
  const std::shared_ptr<const QImage> frame =
    frames ? frames->latest() : std::shared_ptr<const QImage>();
  if (!frame || frame->isNull()) {
    if (!panel.waiting_logged &&
      std::chrono::steady_clock::now() - panel.since >= std::chrono::seconds(5))
    {
      panel.waiting_logged = true;
      appendLog(
        QString("AR VIDEO: '%1' is waiting for its first frame; its AR panel is made when it "
          "arrives.").arg(topic_text));
    }
    return VideoPanelStart::Waiting;
  }

  // The widget takes the aspect ratio of the camera before the AR panel exists, so that the
  // panel has its final size from its creation.
  panel.widget->sync_to_frame();
  appendLog(
    QString("AR VIDEO: '%1' got its first frame (%2x%3 px); its AR panel is made now.")
    .arg(topic_text).arg(frame->width()).arg(frame->height()));

  qar_qt_streaming::PanelStreamOptions options;
  options.display_name = topic;
  // Actual video, not a status form: the 15 Hz control-panel default would
  // visibly stutter a camera feed.
  options.max_fps = 30;
  // Same placement rule streamPanelByKey uses: no call asks QarOS where the operator
  // is looking, only a render sender reports the viewer's pose (qar_ogre_adapter
  // docs/QAROS_INTEGRATION_NOTES.md, "Known SDK limitations"), so a fixed spot, stepped
  // sideways per already-streamed panel, is the best available choice.
  // Placing this beside the web tool's OWN AR panel would need translating
  // qar_ar_core::UrlPanelPlacement into this manager's room-space
  // PanelPlacement, which are two different subsystems' placement types with
  // no existing conversion — not the "straightforward" case, so this uses the
  // same fallback slot logic rather than inventing that conversion here.
  options.placement.pose.position =
    to_seam(fixedPanelPosition(panel_slot_x(streamed_panels_.size(), panelSlotStepM()), -1.0f));
  options.placement.pose.orientation = seam::Quaternion{0.0f, 0.0f, 0.0f, 1.0f};
  // The lower edge stays above the RViz ground. The widget has the aspect ratio of the video
  // now, so the height the manager gives the panel (its video inside the frame of QarOS) is the
  // one the panel keeps.
  const GroundedPose grounded = liftAboveGround(
    to_c(options.placement.pose), panel_manager_->ar_panel_height_m(*panel.widget, options));
  options.placement.pose = to_seam(grounded.pose);

  // A new QarOS panel goes under a name no earlier QarOS panel of this process used; the
  // revival of a retired slot creates no QarOS panel and keeps the name it has.
  if (!panel.reviving) {
    applyUniqueDisplayName(key, options);
  }

  const seam::Result added = panel_manager_->add_panel(key, panel.widget.get(), options);
  if (!added.ok()) {
    appendLog(
      QString("AR VIDEO: '%1' could not make its AR panel: %2")
      .arg(topic_text, QString::fromStdString(added.message)));
    setLastError(
      QString("AR video: the AR panel of '%1' could not be made (%2).")
      .arg(topic_text, QString::fromStdString(added.message)));
    return VideoPanelStart::Failed;  // the caller drops the entry, and with it source and widget
  }
  logGroundRaise(QString::fromStdString(key), grounded);

  // Drop any stale streamed_panels_ entry for this key AFTER add_panel succeeded, so a failure
  // above leaves bookkeeping exactly as it was.
  streamed_panels_.erase(
    std::remove_if(
      streamed_panels_.begin(), streamed_panels_.end(),
      [&key](const std::pair<std::string, QPointer<QWidget>> & entry) {
        return entry.first == key;
      }),
    streamed_panels_.end());
  streamed_panels_.emplace_back(key, QPointer<QWidget>(panel.widget.get()));
  // Variant (b)'s own attachment: harmless no-op here (a VideoPanelWidget
  // hosts no RViz render window), kept only for uniformity with every other
  // add_panel() call site — see attachVideoRegions()'s header comment.
  attachVideoRegions(key, panel.widget.get());
  panel.pending = false;

  refreshStreamablePanels();
  appendLog(
    QString("AR VIDEO: %1 video panel for '%2' (%3).")
    .arg(panel.reviving ? QString("revived the") : QString("opened a new"))
    .arg(topic_text)
    .arg(QString::fromLatin1(to_string(panel.transport))));
  return VideoPanelStart::Made;
}

void QarStreamingPanel::tickVideoPanels()
{
  if (!panel_manager_) {
    return;
  }
  bool dropped_one = false;
  for (auto it = video_panels_.begin(); it != video_panels_.end(); ) {
    const std::string key = it->first;
    VideoPanel & panel = it->second;
    if (panel.pending) {
      // No stream of the manager yet (or only the retired notice of this key): the entry waits
      // for its first frame. The checks below are about streams that exist.
      const VideoPanelStart start = startPendingVideoPanel(key, panel);
      if (start == VideoPanelStart::Waiting) {
        ++it;
        continue;
      }
      if (start == VideoPanelStart::Failed) {
        it = video_panels_.erase(it);
        dropped_one = true;
        continue;
      }
      // Made: the panel is a stream of the manager like any other from here on.
    }
    if (!panel_manager_->has_panel(key)) {
      // The stream is GONE from the manager: in the default close mode that is what
      // closing the video panel does (its AR panel is closed, its sender destroyed,
      // the key forgotten). Nothing streams this widget any more, so the ROS
      // subscription + worker thread go now and the entry with them — pressing the
      // AR button again builds a fresh {source, widget} pair (see openVideoPanel),
      // and a stale entry left in the panel list would restream a widget
      // whose source is dead. (A panel that was never added, or a deferred close
      // still waiting on its own click, is still HELD by the manager and is not
      // seen here.)
      if (panel.source) {
        appendLog(
          QString("AR VIDEO: '%1' closed; stopping its ROS subscription.")
          .arg(QString::fromStdString(key)));
      }
      it = video_panels_.erase(it);
      dropped_one = true;
      continue;
    }
    if (panel_manager_->is_tombstoned(key)) {
      // Notice mode: free the ROS subscription + worker thread once, the moment the
      // panel stops being live — pressing the AR button again builds a fresh one
      // (see openVideoPanel). The widget itself is kept: the manager may still
      // reference it, and it costs nothing idle.
      if (panel.source) {
        appendLog(
          QString("AR VIDEO: '%1' closed; stopping its ROS subscription.")
          .arg(QString::fromStdString(key)));
        panel.source.reset();
      }
      ++it;
      continue;
    }
    if (panel_manager_->is_parked(key)) {
      // A parked video panel keeps its ROS subscription and its widget, which are bound to each
      // other for life (RosImageFrameSource has no pause), so that showing the panel again needs
      // no new QarOS panel, no new sender and no new window size. Nothing captures it while it
      // is parked, so its aspect ratio is not followed until it is shown again.
      ++it;
      continue;
    }
    if (panel.widget) {
      panel.widget->sync_to_frame();
    }
    ++it;
  }
  if (dropped_one) {
    // The "Video: <topic>" rows of the panel list follow video_panels_.
    refreshStreamablePanels();
  }
}

void QarStreamingPanel::collectVideoDisplays(
  rviz_common::DisplayGroup * group, QWidget * widget,
  std::vector<rviz_common::Display *> & out) const
{
  if (group == nullptr) {
    return;
  }
  for (int i = 0; i < group->numDisplays(); ++i) {
    rviz_common::Display * child = group->getDisplayAt(i);
    if (auto * nested_group = dynamic_cast<rviz_common::DisplayGroup *>(child)) {
      collectVideoDisplays(nested_group, widget, out);
    }
    QWidget * associated = child->getAssociatedWidget();
    // "equal to or a descendant of" — the same phrasing
    // QtPanelStreamManager::set_panel_region_source uses for what it will
    // match against the streamed widget at capture time.
    if (associated != nullptr && (associated == widget || widget->isAncestorOf(associated)) &&
      is_video_display_class(child->getClassId().toStdString()))
    {
      out.push_back(child);
    }
  }
}

namespace
{
/// Every Image/Camera display under @p group, however deeply nested — unlike
/// QarStreamingPanel::collectVideoDisplays, with no widget to be inside of.
void collect_all_video_displays(
  rviz_common::DisplayGroup * group, std::vector<rviz_common::Display *> & out)
{
  if (group == nullptr) {
    return;
  }
  for (int i = 0; i < group->numDisplays(); ++i) {
    rviz_common::Display * child = group->getDisplayAt(i);
    if (child == nullptr) {
      continue;
    }
    if (auto * nested_group = dynamic_cast<rviz_common::DisplayGroup *>(child)) {
      collect_all_video_displays(nested_group, out);
    }
    if (is_video_display_class(child->getClassId().toStdString())) {
      out.push_back(child);
    }
  }
}
}  // namespace

QString QarStreamingPanel::videoDisplayHealthField() const
{
  rviz_common::DisplayContext * context = getDisplayContext();
  if (context == nullptr) {
    return QString();
  }
  std::vector<rviz_common::Display *> displays;
  collect_all_video_displays(context->getRootDisplayGroup(), displays);
  if (displays.empty()) {
    return QString();
  }

  // RViz's own node: the publisher count it reports is RViz's view of the graph,
  // which is what the Image display's subscription is matched against.
  rclcpp::Node::SharedPtr node = ros_node_;
  if (!node) {
    if (auto abstraction = context->getRosNodeAbstraction().lock()) {
      node = abstraction->get_raw_node();
    }
  }

  QStringList fields;
  for (rviz_common::Display * display : displays) {
    // subProp() on a missing row returns an inert property, so the chain is safe.
    // The Image display's topic row is "Topic", the Camera display's "Image Topic".
    QString topic = display->subProp("Topic")->getValue().toString();
    if (topic.isEmpty()) {
      topic = display->subProp("Image Topic")->getValue().toString();
    }
    std::size_t publishers = 0;
    if (node && !topic.isEmpty()) {
      try {
        publishers = node->get_publishers_info_by_topic(topic.toStdString()).size();
      } catch (const std::exception &) {
        // An invalid topic name has no publishers; the display's own row says why.
      }
    }
    // The Status list renames itself "Status: Ok" / "Status: Warn" / "Status: Error"
    // (StatusList::updateLabel), so subProp("Status") would never find it: take the
    // child whose name starts with "Status", then its "Topic" row.
    QString status;
    for (int i = 0; i < display->numChildren(); ++i) {
      rviz_common::properties::Property * child = display->childAt(i);
      if (child != nullptr && child->getName().startsWith(QStringLiteral("Status"))) {
        status = child->subProp("Topic")->getValue().toString();
        break;
      }
    }
    fields << QString::fromStdString(
      format_video_display_health(
        display->getName().toStdString(), topic.toStdString(), publishers,
        status.toStdString(), display->isEnabled()));
  }
  return fields.join(' ');
}

void QarStreamingPanel::attachVideoRegions(const std::string & manager_key, QWidget * widget)
{
  if (!panel_manager_ || widget == nullptr || getDisplayContext() == nullptr) {
    return;
  }
  if (!ros_node_) {
    auto ros_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
    if (ros_abstraction) {
      ros_node_ = ros_abstraction->get_raw_node();
    }
  }
  if (!ros_node_) {
    // No ROS node yet to subscribe with. Not fatal: the next successful
    // add_panel() for this dock ("Stop streaming", then "Stream to AR") retries.
    return;
  }

  std::vector<rviz_common::Display *> found;
  collectVideoDisplays(getDisplayContext()->getRootDisplayGroup(), widget, found);
  if (found.empty()) {
    return;  // the common case: an ordinary dock with no RViz render window in it
  }

  std::vector<VideoRegionAttachment> attachments;
  for (rviz_common::Display * display : found) {
    QWidget * region = display->getAssociatedWidget();
    const std::string topic = display->subProp("Topic")->getValue().toString().toStdString();
    if (topic.empty()) {
      appendLog(
        QString("AR PANEL: '%1' has no Topic set — its render window will show blank in AR "
          "until one is.").arg(display->getName()));
      // Tracked with no source: maintainVideoRegions() subscribes the moment
      // the operator sets a Topic, with no need to re-stream the dock.
      attachments.push_back(
        VideoRegionAttachment{
          QPointer<rviz_common::Display>(display), QPointer<QWidget>(region), std::string(),
          nullptr});
      continue;
    }

    std::vector<std::string> advertised_types;
    const auto graph_read_began = std::chrono::steady_clock::now();
    const auto topic_types = ros_node_->get_topic_names_and_types();
    noteGraphRead(graph_read_began, topic_types.size());
    const auto found_topic = topic_types.find(topic);
    if (found_topic != topic_types.end()) {
      advertised_types = found_topic->second;
    }
    const ImageTransport transport = choose_image_transport(topic, advertised_types);

    auto source = acquireFrameSource(topic, transport);
    panel_manager_->set_panel_region_source(manager_key, region, source->frames());

    const std::string caveat = video_display_class_caveat(display->getClassId().toStdString());
    appendLog(
      QString("AR PANEL: '%1' is an RViz %2 display — its render window cannot be captured, "
        "so '%3' is streamed into the AR panel directly.%4")
      .arg(display->getName())
      .arg(display->getClassId())
      .arg(QString::fromStdString(topic))
      .arg(caveat.empty() ? QString() : QString(" ") + QString::fromStdString(caveat)));

    attachments.push_back(
      VideoRegionAttachment{
        QPointer<rviz_common::Display>(display), QPointer<QWidget>(region), topic,
        std::move(source)});
  }
  // Overwrites any previous entry for manager_key: the natural full-rebuild a
  // first stream and a revive both want, since either way add_panel() (the
  // caller) just succeeded — see this method's header comment.
  video_regions_[manager_key] = std::move(attachments);
}

void QarStreamingPanel::maintainVideoRegions()
{
  if (video_regions_.empty() || !panel_manager_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (video_regions_last_maintained_.time_since_epoch().count() != 0 &&
    now - video_regions_last_maintained_ < std::chrono::milliseconds(500))
  {
    return;
  }
  video_regions_last_maintained_ = now;

  for (auto key_it = video_regions_.begin(); key_it != video_regions_.end(); ) {
    const std::string key = key_it->first;
    if (!panel_manager_->has_panel(key)) {
      // Panel gone from the manager some other way — nothing left to maintain.
      key_it = video_regions_.erase(key_it);
      continue;
    }

    auto & attachments = key_it->second;

    if (panel_manager_->is_tombstoned(key) || panel_manager_->is_parked(key)) {
      // Free the ROS subscriptions while the panel shows the closed notice or is parked.
      // The manager's own contract (qt_panel_stream_manager.hpp
      // set_panel_region_source) is that a tombstoned stream's regions simply
      // stop matching and match again on revive, so the registration itself
      // is left alone here. Entries are KEPT (not erased) so the topic/
      // display bookkeeping survives to the next "Stream to AR", which
      // subscribes again (attachVideoRegions()).
      const QString what = panel_manager_->is_parked(key)
        ? QStringLiteral("parked") : QStringLiteral("closed");
      for (auto & attachment : attachments) {
        if (attachment.source) {
          appendLog(
            QString("AR PANEL: '%1' %2; stopping its AR video region's ROS subscription.")
            .arg(
              attachment.display ? attachment.display->getName() : QString("(display gone)"),
              what));
          attachment.source.reset();
        }
      }
      ++key_it;
      continue;
    }

    // Drop any attachment whose display (or its render window) is gone. Only
    // a clear-everything-then-re-add-the-survivors path exists for one key —
    // clear_panel_region_sources has no single-region form.
    bool lost_one = false;
    for (auto att_it = attachments.begin(); att_it != attachments.end(); ) {
      if (!att_it->display || !att_it->region) {
        att_it = attachments.erase(att_it);
        lost_one = true;
      } else {
        ++att_it;
      }
    }
    if (lost_one) {
      panel_manager_->clear_panel_region_sources(key);
      for (auto & attachment : attachments) {
        if (attachment.source) {
          panel_manager_->set_panel_region_source(
            key, attachment.region.data(), attachment.source->frames());
        }
      }
    }

    // Re-subscribe anything whose Topic property changed, was just revived
    // (source dropped by an earlier tombstoned pass above), or newly has a
    // topic where it had none before.
    for (auto & attachment : attachments) {
      const std::string current_topic =
        attachment.display->subProp("Topic")->getValue().toString().toStdString();
      if (current_topic.empty()) {
        if (attachment.source) {
          appendLog(
            QString("AR PANEL: '%1' Topic property was cleared; its AR video region stopped.")
            .arg(attachment.display->getName()));
          attachment.source.reset();
        }
        attachment.topic.clear();
        continue;
      }
      if (attachment.source && current_topic == attachment.topic) {
        continue;  // unchanged, already subscribed
      }
      if (!ros_node_) {
        continue;  // try again next sweep
      }
      std::vector<std::string> advertised_types;
      const auto graph_read_began = std::chrono::steady_clock::now();
      const auto topic_types = ros_node_->get_topic_names_and_types();
      noteGraphRead(graph_read_began, topic_types.size());
      const auto found_topic = topic_types.find(current_topic);
      if (found_topic != topic_types.end()) {
        advertised_types = found_topic->second;
      }
      const ImageTransport transport = choose_image_transport(current_topic, advertised_types);
      const bool topic_changed = !attachment.topic.empty() && attachment.topic != current_topic;
      attachment.source = acquireFrameSource(current_topic, transport);
      attachment.topic = current_topic;
      panel_manager_->set_panel_region_source(
        key, attachment.region.data(), attachment.source->frames());
      appendLog(
        QString("AR PANEL: '%1' AR video region %2 '%3'.")
        .arg(attachment.display->getName())
        .arg(topic_changed ? QString("re-subscribed to") : QString("subscribed to"))
        .arg(QString::fromStdString(current_topic)));
    }

    if (attachments.empty()) {
      key_it = video_regions_.erase(key_it);
    } else {
      ++key_it;
    }
  }
}

void QarStreamingPanel::logVideoDiagnostics()
{
  if (video_panels_.empty() && video_regions_.empty()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (video_diagnostics_last_logged_.time_since_epoch().count() != 0 &&
    now - video_diagnostics_last_logged_ < std::chrono::milliseconds(2000))
  {
    return;
  }
  video_diagnostics_last_logged_ = now;

  if (!panel_manager_) {
    return;
  }
  const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
  auto find_diag =
    [&snapshot](const std::string & key) -> const seam::PanelStreamDiagnostics *
    {
      for (const auto & panel : snapshot.panels) {
        if (panel.key == key) {
          return &panel;
        }
      }
      return nullptr;
    };

  // Smoothness vs. occlusion, read off the same line: the interval between the
  // frames actually submitted since the previous line (max and average, ms), and
  // whether RViz's window is the foreground one (fg=1) or something — the QarOS
  // Visualizer — has taken over the screen (fg=0; '?' when it cannot be told).
  const char * fg_text = "?";
  {
    QWidget * top = window();
    QWindow * handle = top != nullptr ? top->windowHandle() : nullptr;
    switch (foreground_state(
        handle != nullptr ? static_cast<std::uintptr_t>(handle->winId()) : 0))
    {
      case ForegroundState::kForeground: fg_text = "1"; break;
      case ForegroundState::kBackground: fg_text = "0"; break;
      case ForegroundState::kUnknown: break;
    }
  }
  const auto pacing_fields =
    [fg_text](const seam::PanelStreamDiagnostics * d) -> QString
    {
      const QString max_gap = d ? QString::number(d->submit_gap_max_ms, 'f', 1) : QStringLiteral("-");
      const QString avg_gap = d
        ? QString::number(
          d->submit_gap_count > 0 ? d->submit_gap_sum_ms / static_cast<double>(d->submit_gap_count)
                                  : 0.0, 'f', 1)
        : QStringLiteral("-");
      return QString("submit_gap_max_ms=%1 submit_gap_avg_ms=%2 fg=%3")
             .arg(max_gap, avg_gap, QString::fromLatin1(fg_text));
    };

  // Variant (a): one stand-alone AR video panel per topic.
  for (const auto & [key, panel] : video_panels_) {
    if (!panel.source) {
      continue;
    }
    const auto * diag = find_diag(key);
    // Two short lines rather than one with a dozen %N placeholders — safer
    // than relying on QString::arg's multi-digit placeholder parsing.
    appendLog(
      QString("AR VIDEO: '%1' msgs=%2 decoded=%3 dropped=%4 mailbox_pub=%5 avg_decode_ms=%6")
      .arg(QString::fromStdString(key))
      .arg(panel.source->received())
      .arg(panel.source->decoded())
      .arg(panel.source->dropped())
      .arg(panel.source->frames()->sequence())
      .arg(panel.source->avg_decode_ms(), 0, 'f', 1));
    appendLog(
      QString("AR VIDEO: '%1' tick: captures=%2 unchanged=%3 not_ready=%4 submitted=%5 "
        "avg_capture_ms=%6 %7")
      .arg(QString::fromStdString(key))
      .arg(diag ? QString::number(diag->frames_captured) : QStringLiteral("-"))
      .arg(diag ? QString::number(diag->frames_skipped_unchanged) : QStringLiteral("-"))
      .arg(diag ? QString::number(diag->frames_skipped_not_ready) : QStringLiteral("-"))
      .arg(diag ? QString::number(diag->frames_submitted) : QStringLiteral("-"))
      .arg(diag ? QString::number(diag->avg_capture_ms, 'f', 1) : QStringLiteral("-"))
      .arg(pacing_fields(diag)));
  }

  // Variant (b): every region source, grouped by the dock (manager_key) whose
  // capture/submit counters they share.
  for (const auto & [key, attachments] : video_regions_) {
    const auto * diag = find_diag(key);
    for (const auto & attachment : attachments) {
      if (!attachment.source) {
        continue;
      }
      appendLog(
        QString("AR VIDEO: '%1' region '%2' msgs=%3 decoded=%4 dropped=%5 mailbox_pub=%6 "
          "avg_decode_ms=%7")
        .arg(QString::fromStdString(key))
        .arg(QString::fromStdString(attachment.topic))
        .arg(attachment.source->received())
        .arg(attachment.source->decoded())
        .arg(attachment.source->dropped())
        .arg(attachment.source->frames()->sequence())
        .arg(attachment.source->avg_decode_ms(), 0, 'f', 1));
      appendLog(
        QString("AR VIDEO: '%1' region '%2' dock tick: captures=%3 unchanged=%4 not_ready=%5 "
          "submitted=%6 avg_capture_ms=%7 %8")
        .arg(QString::fromStdString(key))
        .arg(QString::fromStdString(attachment.topic))
        .arg(diag ? QString::number(diag->frames_captured) : QStringLiteral("-"))
        .arg(diag ? QString::number(diag->frames_skipped_unchanged) : QStringLiteral("-"))
        .arg(diag ? QString::number(diag->frames_skipped_not_ready) : QStringLiteral("-"))
        .arg(diag ? QString::number(diag->frames_submitted) : QStringLiteral("-"))
        .arg(diag ? QString::number(diag->avg_capture_ms, 'f', 1) : QStringLiteral("-"))
        .arg(pacing_fields(diag)));
    }
  }

  // The gap statistics describe the period since the previous line.
  panel_manager_->reset_submit_gap_windows();
}

void QarStreamingPanel::on_message(
  qar_ros_ui::DiagnosticSeverity severity,
  const std::string & category,
  const std::string & message)
{
  const QString line = QString("[ros_ui:%1:%2] %3")
    .arg(QString::fromLatin1(qar_ros_ui::to_string(severity)),
      QString::fromStdString(category), QString::fromStdString(message));
  // In RViz these arrive on the GUI thread (it is the executor thread), but the
  // library makes no such promise to its hosts, so marshal like the Ogre sink.
  if (QThread::currentThread() == this->thread()) {
    appendLog(line);
  } else {
    QMetaObject::invokeMethod(
      this, [this, line]() { appendLog(line); }, Qt::QueuedConnection);
  }
}

// ---------------------------------------------------------------------------
// Spatial AR interaction
// ---------------------------------------------------------------------------

void QarStreamingPanel::submitSpatialSample(const qar_ar_core::PanelPointerSample & sample)
{
  // Queue only. The producer may be the QarOS gesture callback thread; every
  // decision happens on the Qt thread when the render tick drains this, which
  // is the same discipline the panel-input seam uses.
  spatial_input_.push(sample);
}

void QarStreamingPanel::startSpatialGestureSource()
{
  // The wire from QarOS to the spatial picker behind submitSpatialSample():
  // app-volume CLICK and HOVER gestures, converted by the seam's own
  // pointer_sample_from_gesture_event, queued on the QarOS callback thread and
  // drained below on the Qt thread.
  //
  // The subscription is per app volume, and the session's volume is created by
  // the render factory at connect. Without one (a session configured with
  // create_app_volume off) there is simply nothing to subscribe to, and the
  // picker keeps working off whatever else feeds it.
  spatial_gesture_source_.reset();
  spatial_subscription_attempted_ = true;
  if (!qar_factory_) {
    spatial_subscription_note_ = "no QarOS session";
    return;
  }
  QarAppVolumeId volume{};
  if (!qar_factory_->app_volume(volume)) {
    spatial_subscription_note_ = "no app volume";
    appendLog("SPATIAL: no app volume in this session — AR pointer gestures are not subscribed.");
    return;
  }
  auto source = std::make_unique<qar_qar_adapter::QarCApiSpatialGestureSource>(
    qar_factory_->session(), qar_factory_->release_lane());
  if (!source->subscribe(volume)) {
    spatial_subscription_note_ = QString::fromStdString(source->last_error());
    appendLog(QString("SPATIAL: could not subscribe to AR pointer gestures — %1")
      .arg(QString::fromStdString(source->last_error())));
    return;
  }
  spatial_gesture_source_ = std::move(source);
  // The FALLBACK aiming ray. The gesture carries its own aim -- its start point (the
  // hand) through its action point -- and that is what a plane or fixed-depth target
  // normally intersects. This wire is for
  // the one case the header still allows: the runtime intersected nothing, so
  // it hands the start point back as the action point, and without a ray
  // "Ground plane (z = 0)" cannot be an intersection at all and degrades to
  // projecting the reported point straight down.
  spatial_gesture_source_->set_pointing_ray_slot(qar_factory_->pointing_ray_slot());
  spatial_subscription_note_.clear();
  appendLog("SPATIAL: subscribed to the session's AR pointer gestures (click + hover).");
  // WHERE QarOS is actually displaying our scene, read back from the volume
  // rather than assumed from what we passed at create. A DIAGNOSTIC, not part
  // of the pick map (see refreshScenePlacement): logged once here so the first
  // line of a spatial log is the placement itself, and refreshed every tick
  // below, because the operator's own grab/pinch gestures change it.
  refreshScenePlacement();
  appendLog(QString("SPATIAL: scene placement %1")
    .arg(QString::fromStdString(
      qar_ar_core::describe_scene_placement(scene_placement_))));
  appendLog(
    "SPATIAL: that placement is REPORTED, not applied. Gesture points, the view pose and "
    "the hand joints are reported in APP space (eye-to-fingertip measures "
    "0.500 m at app_scale=1.0 and 5.002 m at app_scale=0.1, so those numbers are app units, "
    "not metres), so a pick takes the room->ROS basis change and nothing else.");
  if (!scene_placement_.known) {
    appendLog(
      "SPATIAL: the app volume would not report its placement — the line above is an "
      "assumption, not a measurement. Picks are unaffected: they never use it.");
  }
  appendLog(
    "SPATIAL: target 'Action Point (QarOS scene intersect)' is the default and needs no "
    "ray - it publishes the runtime's own scene intersection verbatim.");
  appendLog(
    "SPATIAL: aiming ray = the SDK's own, start point -> action point (the runtime's header "
    "says: "
    "'from the start point to the action point is the ray the user is pointing along'). "
    "It falls back to OUR straight eye-through-hand line, from qar_render_sender_last_hands "
    "+ the frame's eye pose, only when the runtime intersected nothing and the two points "
    "coincide. The gesture trace prints ray_src=SDK(...) or ray_src=FALLBACK(...) on every "
    "line, and 'aim_off' is that fallback's own error against the runtime's action point.");
}

void QarStreamingPanel::refreshScenePlacement()
{
  // The placement is NOT ours after the volume is created: our own gesture
  // configuration hands the runtime grab-to-move (-> app_pose) and
  // pinch-to-zoom (-> app_scale), and the QarOS session publishes
  // `appVolume/appPose/updated` / `appScale/updated` for our volume as the
  // operator uses them. So it is re-read here, on the Qt thread, once per tick
  // and recorded in scene_placement_ as a DIAGNOSTIC. The read is the factory's cache: it is
  // filled by the owner's thread (a query at attach, the volume's update subscription and a
  // slow refresh), because each query to the session takes seconds. Read the block below before
  // wiring it into anything.
  if (!qar_factory_) {
    return;
  }
  qar_ar_core::ScenePlacement placement;
  if (!qar_factory_->scene_placement(placement)) {
    return;  // keep whatever we had; a failed read is not "identity".
  }
  const qar_ar_core::ScenePlacement & current = scene_placement_;
  const bool changed = !current.known ||
    std::abs(current.app_scale - placement.app_scale) > 1e-4f ||
    std::abs(current.volume_pose.position.x - placement.volume_pose.position.x) > 1e-3f ||
    std::abs(current.volume_pose.position.y - placement.volume_pose.position.y) > 1e-3f ||
    std::abs(current.volume_pose.position.z - placement.volume_pose.position.z) > 1e-3f ||
    std::abs(current.app_pose.position.x - placement.app_pose.position.x) > 1e-3f ||
    std::abs(current.app_pose.position.y - placement.app_pose.position.y) > 1e-3f ||
    std::abs(current.app_pose.position.z - placement.app_pose.position.z) > 1e-3f;
  scene_placement_ = placement;
  // DELIBERATELY NOT `transform.placement = placement`.
  //
  // A gesture's `action_point` does NOT arrive in ROOM metres, so the volume's
  // scale and offset must not be divided back out of it. QarOS reports gesture
  // action points, the render view pose and the hand joints in APP space — our
  // own scene's frame — which the arm-length invariant settles: the same
  // operator's eye-to-fingertip distance measures 0.500 m at app_scale=1.0 and
  // 5.002 m at app_scale=0.1, i.e. exactly 1/app_scale, because those numbers
  // are app units and not metres. Undoing the placement on top of that puts
  // picks metres away from the point the operator aims at (a median 14 m,
  // against 0.74 m for the basis change alone; qar_ar_core's spatial_frames.hpp,
  // "The SDK reports gesture points in APP content space", and the tests named
  // there).
  //
  // So the placement is READ and LOGGED — it is the diagnostic that shows this,
  // it is the first thing a spatial investigation should see, and it stays the
  // right model for anything genuinely stated in room metres — but it does NOT
  // enter the pick transform. `spatial_pick.cpp` derives the ray origin and
  // direction through the same RoomToRosTransform, so leaving it identity is
  // also what keeps the straight-ray plane/depth targets correct: the eye and
  // the hand joints they are built from are in app space too.
  //
  // Belt and braces: if anything else ever sets a placement on the picker, take
  // it straight back out rather than let it reach a published pick.
  if (!qar_ar_core::scene_placement_is_identity(spatial_.transform().placement)) {
    qar_ar_core::RoomToRosTransform transform = spatial_.transform();
    transform.placement = qar_ar_core::ScenePlacement{};
    spatial_.set_transform(transform);
  }
  if (changed) {
    // Only when it MOVES, so a steady session does not drown the log — but
    // every move is recorded, because "the operator grabbed or pinched the
    // scene at this moment" is the context a later pick reading needs, even
    // though the pick maths itself does not depend on it.
    appendLog(QString("SPATIAL: scene placement changed — %1")
      .arg(QString::fromStdString(
        qar_ar_core::describe_scene_placement(placement))));
  }
}

void QarStreamingPanel::tickSpatialInteraction()
{
  // The topics of the ROS graph for the pick topics: at most every five seconds, and only while a
  // mode is armed or a pick tool's page is open.
  refreshPickGraphTopics(std::chrono::steady_clock::now(), false);
  // Hand whatever the runtime reported since the last tick to the same queue the
  // rest of the panel pushes into, so everything downstream sees one ordered
  // stream and one thread. Draining here rather than in the callback is what
  // keeps the QarOS thread out of the controller entirely.
  if (spatial_gesture_source_) {
    // Before the drain, not after: every sample below must be resolved against
    // the placement the operator is looking at right now.
    refreshScenePlacement();
    spatial_drain_buffer_.clear();
    spatial_gesture_source_->drain(spatial_drain_buffer_);
    for (const auto & sample : spatial_drain_buffer_) {
      // Rate-limited, and on the Qt thread: the first 20 samples plus one in 50
      // thereafter, with BOTH the raw room point and the ROS-frame point the
      // transform produced. A pick that lands in the wrong place is then a
      // reading rather than an investigation — the transform is the one
      // step between the runtime's numbers and the published message that
      // nothing else in the log shows.
      ++spatial_samples_drained_;
      if (spatial_samples_drained_ <= 20 || (spatial_samples_drained_ % 50) == 0) {
        const auto pointer =
          qar_ar_core::spatial_pointer_from_sample(sample, spatial_.transform());
        // The whole chain in one line, so a log is a READING and not an
        // investigation:
        //   room=   the raw action point the runtime gave us (metres, +Y up)
        //   ros=    the same point after the room -> ROS frame change
        //   ray=    the aiming ray, only when the sample actually carried one
        //   pick=   what the armed target resolved it to -- the point that
        //           would be published -- and HOW it got there:
        //             QarOS action point  the runtime's own curved-ray scene
        //                                 intersection, published verbatim (the default)
        //             ray/plane           the aiming ray intersected with the target.
        //                                 Normally the SDK's own start->action
        //                                 line; OUR straight reconstruction, a
        //                                 local approximation, when the runtime
        //                                 intersected nothing. The [qar-spatial]
        //                                 trace's ray_src= says which.
        //             projected           a bare position flattened onto the target
        //   commits= whether this gesture may commit at all (tap yes, hover no)
        const qar_ar_core::SpatialPoint resolved =
          qar_ar_core::resolve_pick_point(spatial_.target(), pointer);
        // ONE phrase for how the answer was reached -- see PickMethod. It is
        // the field to read first: "QarOS action point" is the runtime's own
        // intersection taken at face value (the authoritative answer),
        // "ray/plane" and "ray/depth" intersect the aiming ray with the armed
        // target, and "projected" is the degraded no-ray fallback. Note that
        // from_scene_hit is FALSE when the runtime intersected nothing and
        // handed its start point back as the action point -- that point is the
        // operator's hand, and the phrase below deliberately does not claim it
        // is an intersection.
        QString how = QString::fromUtf8(qar_ar_core::to_string(resolved.method));
        if (resolved.from_scene_hit && !resolved.from_ray) {
          how += " (the runtime's own curved-ray scene intersection)";
        }
        // The ray and the plane it is being intersected with, both in the ROS
        // frame the pick is published in, so a log can be checked with
        // arithmetic instead of an instrumented run.
        QString ray = " ray=none (no hand ray this sample)";
        if (pointer.has_ray) {
          ray = QString(" ray=(%1, %2, %3)->(%4, %5, %6)")
            .arg(pointer.ray_origin.x, 0, 'f', 3).arg(pointer.ray_origin.y, 0, 'f', 3)
            .arg(pointer.ray_origin.z, 0, 'f', 3).arg(pointer.ray_direction.x, 0, 'f', 3)
            .arg(pointer.ray_direction.y, 0, 'f', 3).arg(pointer.ray_direction.z, 0, 'f', 3);
        }
        const auto & pick_target = spatial_.target();
        QString plane;
        if (pick_target.kind == qar_ar_core::PickTargetKind::GroundPlane ||
          pick_target.kind == qar_ar_core::PickTargetKind::Plane)
        {
          plane = QString(" plane=point(%1, %2, %3) normal(%4, %5, %6)")
            .arg(pick_target.plane_point.x, 0, 'f', 3)
            .arg(pick_target.plane_point.y, 0, 'f', 3)
            .arg(pick_target.plane_point.z, 0, 'f', 3)
            .arg(pick_target.plane_normal.x, 0, 'f', 3)
            .arg(pick_target.plane_normal.y, 0, 'f', 3)
            .arg(pick_target.plane_normal.z, 0, 'f', 3);
        } else if (pick_target.kind == qar_ar_core::PickTargetKind::Depth) {
          plane = QString(" depth=%1 m").arg(pick_target.depth_m, 0, 'f', 3);
        }
        appendLog(
          QString("SPATIAL: sample #%1 %2/%3 commits=%4 room=(%5, %6, %7) -> ros=(%8, %9, %10)%11")
          .arg(static_cast<qulonglong>(spatial_samples_drained_))
          .arg(QString::fromUtf8(qar_ar_core::to_string(sample.gesture)),
            QString::fromUtf8(qar_ar_core::to_string(sample.phase)),
            qar_ar_core::gesture_commits_pick(sample.gesture) ? "yes" : "no (preview only)")
          .arg(sample.room_point.x, 0, 'f', 3)
          .arg(sample.room_point.y, 0, 'f', 3)
          .arg(sample.room_point.z, 0, 'f', 3)
          .arg(pointer.point.x, 0, 'f', 3)
          .arg(pointer.point.y, 0, 'f', 3)
          .arg(pointer.point.z, 0, 'f', 3)
          .arg(sample.has_room_point ? QString() : QString(" (no room point)")));
        // NOT the transform that took `room=` to `ros=` on the line above —
        // that is the basis change alone. This is where QarOS was displaying
        // our scene at the moment of the sample, printed alongside it because
        // it CHANGES mid-session (grab/pinch) and because anyone doubting the
        // pick maths wants the two side by side: that comparison is what shows
        // the placement does not belong in the pick transform.
        appendLog(QString("SPATIAL: ... scene displayed at (not applied to the pick) %1")
          .arg(QString::fromStdString(
            qar_ar_core::describe_scene_placement(scene_placement_))));
        // The trailing clause says what the number before it MEANS, which is
        // different per method: travel along the ray for a real intersection,
        // and how far off the plane the answer would have been for the
        // no-ray projection -- i.e. the error the projection just removed.
        QString detail;
        if (!resolved.valid) {
          detail = QString(" - %1").arg(QString::fromStdString(resolved.error));
        } else if (resolved.method == qar_ar_core::PickMethod::RayPlane) {
          detail = QString(", %1 m along OUR STRAIGHT ray to the plane (local "
            "approximation: QarOS aims along a curve)").arg(resolved.distance_m, 0, 'f', 3);
        } else if (resolved.method == qar_ar_core::PickMethod::RayDepth) {
          detail = QString(", %1 m along OUR STRAIGHT ray (local approximation: QarOS aims "
            "along a curve)").arg(resolved.distance_m, 0, 'f', 3);
        } else if (resolved.method == qar_ar_core::PickMethod::ProjectedPoint) {
          detail = QString(", NO RAY: the action point sat %1 m off the plane and was "
            "projected onto it").arg(resolved.distance_m, 0, 'f', 3);
        } else {
          detail = ", QarOS's own scene intersection, published verbatim";
        }
        appendLog(
          QString("SPATIAL: sample #%1%2 pick=%3 via %4 on '%5'%6")
          .arg(static_cast<qulonglong>(spatial_samples_drained_))
          .arg(ray)
          .arg(resolved.valid
            ? QString("(%1, %2, %3)").arg(resolved.position.x, 0, 'f', 3)
              .arg(resolved.position.y, 0, 'f', 3).arg(resolved.position.z, 0, 'f', 3)
            : QString("none"))
          .arg(how)
          .arg(QString::fromStdString(resolved.target_name))
          .arg(detail));
      }
      submitSpatialSample(sample);
    }
  }

  if (spatial_input_.pending() == 0 && !spatial_.pending_ready()) {
    return;  // nothing arrived and nothing is waiting to go out
  }
  spatial_drain_buffer_.clear();
  spatial_input_.drain(spatial_drain_buffer_);

  bool changed = false;
  for (const auto & sample : spatial_drain_buffer_) {
    changed = spatial_.handle_sample(sample) || changed;
    if (spatial_.pending_ready()) {
      // "Publish without confirming" is on: send it and keep draining, so a
      // burst of samples cannot pile up behind one pick.
      const SpatialPublishRequest request = spatial_.confirm();
      const QString error = publishSpatialPick(request);
      if (!error.isEmpty()) {
        setLastError(error);
      }
      changed = true;
    }
  }
  if (changed) {
    refreshSpatialUi();
  }
}

void QarStreamingPanel::refreshSpatialUi()
{
  // The AR control panel shows the pick state: it follows within one tick.
  ar_control_dirty_ = true;
  if (spatial_status_label_ == nullptr) {
    return;
  }
  const SpatialInteractionStatus status = spatial_.status();
  QString text = QString("Spatial: %1").arg(QString::fromUtf8(to_string(status.mode)));
  if (status.mode != SpatialMode::Off) {
    // The topic that a confirmed pick of this mode goes to.
    text += QString(" -> %1").arg(
      QString::fromStdString(spatial_.publish_config(status.mode).topic));
  }
  if (!status.summary.empty()) {
    text += QString(" - %1").arg(QString::fromStdString(status.summary));
  } else if (status.mode != SpatialMode::Off) {
    text += " - waiting for an AR pointer";
  }
  if (!status.error.empty()) {
    text += QString(" [%1]").arg(QString::fromStdString(status.error));
  }
  text += "\n" + spatialCountersLine();
  spatial_status_label_->setText(text);

  const bool armed = status.mode != SpatialMode::Off;
  spatial_confirm_button_->setEnabled(status.has_pending);
  spatial_cancel_button_->setEnabled(armed);
  spatial_close_polygon_button_->setEnabled(
    armed && status.mode == SpatialMode::Area &&
    spatial_.area_shape() == qar_ar_core::AreaShape::Polygon);
  spatial_target_combo_->setEnabled(armed);
  spatial_frame_edit_->setEnabled(armed);
  refreshPickTopicCombo(false);
}

QString QarStreamingPanel::spatialCountersLine() const
{
  // Subscription state first: a zero rx count means one of two completely
  // different things depending on whether we are even subscribed, and without
  // the subscription state the two cannot be told apart.
  QString text;
  if (spatial_gesture_source_) {
    const auto gs = spatial_gesture_source_->stats();
    text = QString("AR gestures: rx=%1 (click=%2 hover=%3 other=%4) queued=%5 dropped=%6")
      .arg(static_cast<qulonglong>(gs.events_received))
      .arg(static_cast<qulonglong>(gs.events_click))
      .arg(static_cast<qulonglong>(gs.events_hover))
      .arg(static_cast<qulonglong>(gs.events_other_kind))
      .arg(static_cast<qulonglong>(gs.events_queued))
      .arg(static_cast<qulonglong>(gs.events_unmapped));
    if (gs.events_no_action_point > 0) {
      text += QString(" no_point=%1").arg(static_cast<qulonglong>(gs.events_no_action_point));
    }
    if (gs.events_other_volume > 0) {
      text += QString(" other_volume=%1").arg(static_cast<qulonglong>(gs.events_other_volume));
    }
    if (!gs.last_drop_reason.empty()) {
      text += QString(" last=%1").arg(QString::fromStdString(gs.last_drop_reason));
    }
  } else if (spatial_subscription_attempted_) {
    text = QString("AR gestures: NOT SUBSCRIBED (%1)")
      .arg(spatial_subscription_note_.isEmpty() ? QString("reason not recorded")
                                                : spatial_subscription_note_);
  } else {
    text = "AR gestures: not subscribed yet (connect to QarOS first)";
  }

  const auto & in = spatial_.input_stats();
  text += QString(" | picker: seen=%1 used=%2 picks=%3 ignored=%4")
    .arg(static_cast<qulonglong>(in.samples_seen))
    .arg(static_cast<qulonglong>(in.samples_accepted))
    .arg(static_cast<qulonglong>(in.picks_committed))
    .arg(static_cast<qulonglong>(
      in.ignored_mode_off + in.ignored_not_spatial + in.ignored_pending +
      in.ignored_by_session));
  // How often the ROS graph was read for the pick topics: at most once in five seconds.
  text += QString(" pick_graph_queries=%1").arg(static_cast<qulonglong>(pick_graph_queries_));
  // Its own number, not folded into ignored= above (of which it is a part): a
  // click the runtime resolved to NOTHING is the operator aiming at empty space,
  // and it must read as that rather than as a silent drop.
  if (in.refused_no_intersection > 0) {
    text += QString(" clicks-on-nothing=%1")
      .arg(static_cast<qulonglong>(in.refused_no_intersection));
  }
  if (!in.last_drop_reason.empty()) {
    text += QString(" [%1]").arg(QString::fromStdString(in.last_drop_reason));
  }
  return text;
}

QString QarStreamingPanel::publishSpatialPick(const SpatialPublishRequest & request)
{
  if (!request.ok) {
    return QString::fromStdString(
      request.error.empty() ? std::string("nothing to publish") : request.error);
  }
  const QString bridge_error = ensureRosBridges();
  if (!bridge_error.isEmpty()) {
    return bridge_error;
  }
  // One publisher, re-created only when the destination actually changes: a
  // publisher that comes and goes takes its discovery with it, and a subscriber
  // that joined late would miss the next pick.
  if (!spatial_publisher_ || spatial_publisher_topic_ != request.topic ||
    spatial_publisher_type_ != request.type_name)
  {
    qar_ros_ui::TopicPublisherOptions options;
    const qar_ros_ui::Result advertised = topic_bridge_->advertise(
      request.topic, request.type_name, options, spatial_publisher_);
    if (!advertised.ok()) {
      spatial_publisher_.reset();
      return QString("Spatial publish failed: %1").arg(QString::fromStdString(advertised.message));
    }
    spatial_publisher_topic_ = request.topic;
    spatial_publisher_type_ = request.type_name;
  }
  const qar_ros_ui::Result published = spatial_publisher_->publish(request.message);
  if (!published.ok()) {
    return QString("Spatial publish failed: %1").arg(QString::fromStdString(published.message));
  }
  appendLog(
    QString("SPATIAL: published %1 to %2")
    .arg(QString::fromStdString(request.type_name), QString::fromStdString(request.topic)));
  return QString();
}

void QarStreamingPanel::onSpatialModeChanged(int index)
{
  const int encoded = spatial_mode_combo_->itemData(index).toInt();
  const auto mode = static_cast<SpatialMode>(encoded % 100);
  const auto shape = static_cast<qar_ar_core::AreaShape>(encoded / 100);
  spatial_.set_frame_id(spatial_frame_edit_->text().trimmed().toStdString());
  spatial_.set_mode(mode);
  if (mode == SpatialMode::Area) {
    spatial_.set_area_shape(shape);
  }
  pick_topic_dropped_ = false;
  // The options of the mode come from the graph as it is when the mode is armed.
  refreshPickGraphTopics(std::chrono::steady_clock::now(), true);
  appendLog(QString("SPATIAL: mode = %1%2")
    .arg(
      QString::fromUtf8(to_string(mode)),
      spatial_mode_from_control_ ? QString(" (from the AR control panel)") : QString()));
  refreshSpatialUi();
}

void QarStreamingPanel::onSpatialTargetChanged(int index)
{
  const int id = spatial_target_combo_->itemData(index).toInt();
  spatial_.set_target(spatial_target_from_id(id));
  onSettingEdited(settings_key::kPickTarget, QString::fromLatin1(pick_target_word(id)));
  // Say WHICH of the two kinds of answer the operator just armed, because the
  // difference is not cosmetic: one is the runtime's own scene intersection,
  // published verbatim, and the other resolves the aiming ray against a
  // geometry of our choosing.
  for (const SpatialTargetOption & option : spatial_target_options()) {
    if (option.id == id) {
      appendLog(
        QString("SPATIAL: target = %1 - %2")
        .arg(QString::fromUtf8(option.label),
          option.straight_ray_approximation
            ? QString("the aiming ray intersected with a geometry of our choosing - the "
              "SDK's own start->action line where the runtime intersected something, OUR "
              "straight eye-through-hand reconstruction where it did not; a local "
              "approximation either way, and the gesture trace's ray_src= says which")
            : QString("QarOS's own scene intersection, published verbatim in the chosen "
              "frame")));
      break;
    }
  }
  refreshSpatialUi();
}

void QarStreamingPanel::onSpatialConfirm()
{
  confirmSpatialPick(nullptr);
}

QString QarStreamingPanel::confirmSpatialPick(std::string * published_topic)
{
  const SpatialPublishRequest request = spatial_.confirm();
  pick_topic_dropped_ = false;
  if (published_topic != nullptr) {
    *published_topic = request.topic;
  }
  const QString error = publishSpatialPick(request);
  if (!error.isEmpty()) {
    setLastError(error);
  }
  refreshSpatialUi();
  return error;
}

void QarStreamingPanel::onSpatialCancel()
{
  spatial_.cancel();
  pick_topic_dropped_ = false;
  appendLog("SPATIAL: pick canceled");
  refreshSpatialUi();
}

void QarStreamingPanel::onSpatialClosePolygon()
{
  if (!spatial_.close_polygon()) {
    setLastError("Close polygon: need at least three vertices in polygon area mode.");
  }
  refreshSpatialUi();
}

// ===========================================================================
//  The topic a pick is published to
// ===========================================================================
//
// The rules are in pick_topic_choice.hpp. The panel keeps the topic in force of a mode as an
// override of the controller, reads the topics of the ROS graph (the graph cache of the node: no
// QarOS call) at most every five seconds while a mode is armed, and writes the choice into the
// "Pick Topics" setting.

namespace
{

constexpr double kPickGraphPeriodSeconds = 5.0;
constexpr SpatialMode kPickModes[] = {
  SpatialMode::Point, SpatialMode::NavGoal, SpatialMode::InitialPose, SpatialMode::Area};

std::string pickModeName(SpatialMode mode)
{
  return mode == SpatialMode::Off ? std::string("off") : std::string(pick_mode_word(mode));
}

/// The modes of the tools with controls, in the order of ControlPanelSnapshot::pick_modes.
constexpr ArPickMode kPageModes[] = {
  ArPickMode::Point, ArPickMode::NavGoal, ArPickMode::InitialPose};

/// The page's name of a controller mode; Off for Off and for the area mode that only the desktop
/// arms.
ArPickMode arPickModeOf(SpatialMode mode)
{
  switch (mode) {
    case SpatialMode::Point:
      return ArPickMode::Point;
    case SpatialMode::NavGoal:
      return ArPickMode::NavGoal;
    case SpatialMode::InitialPose:
      return ArPickMode::InitialPose;
    case SpatialMode::Off:
    case SpatialMode::Area:
      break;
  }
  return ArPickMode::Off;
}

SpatialMode spatialModeOf(ArPickMode mode)
{
  switch (mode) {
    case ArPickMode::Point:
      return SpatialMode::Point;
    case ArPickMode::NavGoal:
      return SpatialMode::NavGoal;
    case ArPickMode::InitialPose:
      return SpatialMode::InitialPose;
    case ArPickMode::Off:
      break;
  }
  return SpatialMode::Off;
}

/// The name of the RViz tool of @p mode as the snapshot lists it, else RViz's own default name.
std::string pickToolNameOf(const ControlPanelSnapshot & snapshot, ArPickMode mode)
{
  const std::string class_id = tool_class_for_pick_mode(mode);
  for (const ControlPanelRvizToolEntry & tool : snapshot.rviz_tools) {
    if (tool.class_id == class_id && !tool.name.empty()) {
      return tool.name;
    }
  }
  return mode == ArPickMode::Point ? "Publish Point"
         : mode == ArPickMode::NavGoal ? "2D Goal Pose" : "2D Pose Estimate";
}

}  // namespace

void QarStreamingPanel::refreshPickGraphTopics(
  std::chrono::steady_clock::time_point now, bool force)
{
  if (spatial_.mode() == SpatialMode::Off && !pickToolPageOpen()) {
    return;
  }
  if (!force && pick_graph_last_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - pick_graph_last_).count() < kPickGraphPeriodSeconds)
  {
    return;
  }
  pick_graph_last_ = now;
  ++pick_graph_queries_;
  std::vector<GraphTopic> topics;
  {
    QAR_GUI_TIMED("pick_graph_query");
    for (const RosGraphEntry & entry : queryRosGraph()) {
      if (entry.kind != RosEntityKind::Topic) {
        continue;
      }
      GraphTopic topic;
      topic.name = entry.name.toStdString();
      for (const QString & type : entry.types) {
        topic.types.push_back(type.toStdString());
      }
      topics.push_back(std::move(topic));
    }
  }
  if (topics == pick_graph_topics_) {
    return;
  }
  pick_graph_topics_ = std::move(topics);

  // A topic in force whose type the graph reports differently is not acceptable: its mode goes
  // back to the conventional topic. One whose type is another of the mode's types takes that type.
  bool saved_changed = false;
  for (auto it = pick_topic_chosen_.begin(); it != pick_topic_chosen_.end();) {
    const SpatialMode mode = it->first;
    const std::string topic = it->second;
    const std::string type = pick_type_for_topic(mode, topic, pick_graph_topics_);
    std::string reason;
    if (!pick_topic_acceptable(mode, topic, type, pick_graph_topics_, reason)) {
      appendLog(
        QString("SPATIAL: topic %1 refused for %2: %3")
        .arg(
          QString::fromStdString(printableText(topic, kMaxPickTopicBytes)),
          QString::fromStdString(pickModeName(mode)), QString::fromStdString(reason)));
      spatial_.clear_publish_override(mode);
      if (mode == spatial_.mode() && spatial_.has_pending()) {
        spatial_.cancel();
        pick_topic_dropped_ = true;
      }
      it = pick_topic_chosen_.erase(it);
      saved_changed = true;
      continue;
    }
    SpatialPublishConfig config = spatial_.publish_config(mode);
    if (config.type_name != type) {
      config.type_name = type;
      spatial_.set_publish_override(mode, config);
      if (mode == spatial_.mode() && spatial_.has_pending()) {
        spatial_.cancel();
        pick_topic_dropped_ = true;
      }
      appendLog(
        QString("SPATIAL: topic of %1 = %2 [%3] (graph)")
        .arg(
          QString::fromStdString(pickModeName(mode)),
          QString::fromStdString(printableText(topic, kMaxPickTopicBytes)),
          QString::fromStdString(type)));
    }
    ++it;
  }
  if (saved_changed) {
    savePickTopics();
  }
  ar_control_dirty_ = true;
  refreshSpatialUi();
}

bool QarStreamingPanel::pickToolPageOpen() const
{
  ArPickMode mode = ArPickMode::Off;
  for (const ArControlInstance & instance : control_instances_) {
    if (instance.session && pick_mode_for_tool(instance.page.view.open_tool, mode)) {
      return true;
    }
  }
  return ar_control_session_ &&
         pick_mode_for_tool(ar_control_preview_.view.open_tool, mode);
}

std::vector<PickTopicOption> QarStreamingPanel::pickTopicOptionsFor(SpatialMode mode) const
{
  const auto configured = pick_topics_configured_.find(mode);
  const auto chosen = pick_topic_chosen_.find(mode);
  return pick_topic_options(
    mode, configured != pick_topics_configured_.end() ? configured->second :
    std::vector<std::string>(),
    pick_graph_topics_, chosen != pick_topic_chosen_.end() ? chosen->second : std::string());
}

bool QarStreamingPanel::setPickTopic(
  SpatialMode mode, const std::string & topic, PickTopicSource source, bool save,
  std::string * out_reason)
{
  const std::string type = pick_type_for_topic(mode, topic, pick_graph_topics_);
  std::string reason;
  if (!pick_topic_acceptable(mode, topic, type, pick_graph_topics_, reason)) {
    if (out_reason != nullptr) {
      *out_reason = reason;
    }
    appendLog(
      QString("SPATIAL: topic %1 refused for %2: %3")
      .arg(
        QString::fromStdString(printableText(topic, kMaxPickTopicBytes)),
        QString::fromStdString(pickModeName(mode)), QString::fromStdString(reason)));
    return false;
  }
  const SpatialPublishConfig current = spatial_.publish_config(mode);
  if (current.topic == topic && current.type_name == type) {
    return true;  // already in force: nothing changes and nothing is dropped
  }

  // A pick that waits was made for the topic of the page, so it goes with that topic.
  bool dropped = false;
  if (mode == spatial_.mode() && spatial_.has_pending()) {
    spatial_.cancel();
    dropped = true;
  }
  const SpatialPublishConfig conventional = default_publish_config(publish_target_for(mode));
  if (topic == conventional.topic && type == conventional.type_name) {
    spatial_.clear_publish_override(mode);
    pick_topic_chosen_.erase(mode);
  } else {
    SpatialPublishConfig config = conventional;
    config.target = SpatialPublishTarget::Custom;
    config.topic = topic;
    config.type_name = type;
    spatial_.set_publish_override(mode, config);
    pick_topic_chosen_[mode] = topic;
  }
  pick_topic_dropped_ = dropped;
  appendLog(
    QString("SPATIAL: topic of %1 = %2 [%3] (%4)")
    .arg(
      QString::fromStdString(pickModeName(mode)), QString::fromStdString(topic),
      QString::fromStdString(type), QString::fromLatin1(to_string(source))));
  if (save) {
    savePickTopics();
  }
  ar_control_dirty_ = true;
  refreshSpatialUi();
  return true;
}

void QarStreamingPanel::applyPickTopicsSetting()
{
  // What an earlier read of the setting did is undone first: the setting is the whole truth.
  for (const SpatialMode mode : kPickModes) {
    spatial_.clear_publish_override(mode);
  }
  pick_topic_chosen_.clear();
  pick_topic_dropped_ = false;

  std::vector<std::string> warnings;
  pick_topics_configured_ =
    parse_pick_topics(setting_text(effective_settings_, settings_key::kPickTopics), warnings);
  for (const std::string & warning : warnings) {
    appendLog(QString("SETTINGS: %1").arg(QString::fromStdString(warning)));
  }
  // The first topic of a mode is the one in force; the graph is not known yet, so a name is
  // judged by its form and the type of its mode, and judged again when the graph is read.
  for (const auto & entry : pick_topics_configured_) {
    if (!entry.second.empty()) {
      setPickTopic(entry.first, entry.second.front(), PickTopicSource::Setting, false);
    }
  }
}

void QarStreamingPanel::savePickTopics()
{
  // The variable decides the setting: a choice made here holds for this RViz session only, and
  // the operator's own value in the RViz config stays as it was.
  if (!setting_edit_is_kept(effective_settings_, settings_key::kPickTopics)) {
    const auto in_force = effective_settings_.find(settings_key::kPickTopics);
    appendLog(
      QString(
        "SETTINGS: %1 is decided by the environment variable %2; the topic chosen holds for this "
        "RViz session and is not written to the RViz config")
      .arg(
        QString::fromLatin1(settings_key::kPickTopics),
        in_force != effective_settings_.end() ?
        QString::fromStdString(in_force->second.env_name) : QString()));
    return;
  }
  // A mode that holds a list of topics in the setting but publishes to its conventional topic
  // writes that topic first, so that reading the setting does not mistake the list's first
  // topic for the choice.
  std::map<SpatialMode, std::string> chosen;
  for (const SpatialMode mode : kPickModes) {
    const auto found = pick_topic_chosen_.find(mode);
    const auto listed = pick_topics_configured_.find(mode);
    if (found != pick_topic_chosen_.end()) {
      chosen[mode] = found->second;
    } else if (listed != pick_topics_configured_.end() && !listed->second.empty()) {
      chosen[mode] = default_publish_config(publish_target_for(mode)).topic;
    }
  }
  onSettingEdited(
    settings_key::kPickTopics,
    QString::fromStdString(format_pick_topics(chosen, pick_topics_configured_)));
}

void QarStreamingPanel::refreshPickTopicCombo(bool force)
{
  if (spatial_topic_combo_ == nullptr) {
    return;
  }
  const SpatialMode armed = spatial_.mode();
  // While nothing is armed the row shows the topic of Point, greyed.
  const SpatialMode mode = armed != SpatialMode::Off ? armed : SpatialMode::Point;
  const std::vector<PickTopicOption> options = pickTopicOptionsFor(mode);
  QLineEdit * edit = spatial_topic_combo_->lineEdit();
  const bool typing = edit != nullptr && edit->hasFocus() && !force;
  const QString typed = typing ? edit->text() : QString();

  bool same = mode == pick_combo_mode_ && options.size() == pick_combo_options_.size();
  for (std::size_t i = 0; same && i < options.size(); ++i) {
    same = options[i].topic == pick_combo_options_[i].topic;
  }
  {
    const QSignalBlocker blocker(spatial_topic_combo_);
    if (!same) {
      spatial_topic_combo_->clear();
      for (const PickTopicOption & option : options) {
        spatial_topic_combo_->addItem(QString::fromStdString(option.topic));
      }
      pick_combo_options_ = options;
      pick_combo_mode_ = mode;
    }
    if (typing) {
      edit->setText(typed);
    } else {
      const QString in_force = QString::fromStdString(spatial_.publish_config(mode).topic);
      const int index = spatial_topic_combo_->findText(in_force, Qt::MatchExactly);
      if (index >= 0) {
        spatial_topic_combo_->setCurrentIndex(index);
      } else {
        spatial_topic_combo_->setEditText(in_force);
      }
    }
  }
  spatial_topic_combo_->setEnabled(
    armed != SpatialMode::Off &&
    setting_edit_is_kept(effective_settings_, settings_key::kPickTopics));
}

void QarStreamingPanel::onPickTopicEntered(const QString & text)
{
  const SpatialMode mode = spatial_.mode();
  if (mode == SpatialMode::Off) {
    refreshPickTopicCombo(true);
    return;
  }
  const std::string topic = text.trimmed().toStdString();
  PickTopicSource source = PickTopicSource::Typed;
  for (const PickTopicOption & option : pickTopicOptionsFor(mode)) {
    if (option.topic == topic) {
      source = option.source;
      break;
    }
  }
  std::string reason;
  if (!setPickTopic(mode, topic, source, true, &reason)) {
    // The topic in force stays; the reason is the last error of the panel.
    setLastError(QString::fromStdString(reason));
    refreshPickTopicCombo(true);
  }
}

// ===========================================================================
//  The AR control panel
// ===========================================================================
//
// One web page with the panel's main controls (pick mode, Confirm and Cancel, a switch for each
// streamed panel, a button for each AR tool), shown in AR as a QarOS URL panel in front of each
// user. The page is a qar_ui_model page served by the panel server, like an AR tool; its data
// follows the desktop (ArControlPanelState), and its commands come back through on_control().
//
// The rule that shapes the code: no control event and no click makes a QarOS call. A pick
// command acts at once, because it touches no QarOS state. A panel or tool command is queued, and
// tickArControlPanel() carries it out on the next render tick, together with every other QarOS
// call of the feature (making an instance, hiding it, resizing it).

QString QarStreamingPanel::ensureArControlPage()
{
  if (ar_control_session_) {
    return QString();
  }
  const QString error = ensureWebPanelServer();
  if (!error.isEmpty()) {
    return "panel server: " + error;
  }
  std::string url;
  std::string add_error;
  std::shared_ptr<qar_web_panels::PanelSession> session =
    addControlSession("preview", url, add_error);
  if (!session) {
    return QString("panel server refused the page: %1").arg(QString::fromStdString(add_error));
  }

  // How the instances are placed: one per peer, or one for everybody; and whether the yaw is
  // turned by half a turn for a panel that shows its back. Both are read when the page is made.
  QString note;
  const bool per_peer = environmentSwitch("QAR_PANEL_AR_CONTROL_PER_PEER", true, note);
  if (!note.isEmpty()) {
    appendLog("AR CONTROL PANEL: " + note);
    note.clear();
  }
  control_flip_facing_ = environmentSwitch("QAR_PANEL_AR_CONTROL_FLIP", false, note);
  if (!note.isEmpty()) {
    appendLog("AR CONTROL PANEL: " + note);
  }
  control_policy_ = ControlPanelPlacementPolicy(20.0, per_peer);

  ar_control_session_ = session;
  ar_control_preview_ = ArControlPage();
  seedControlView(ar_control_preview_);
  ar_control_page_url_ = url;
  ar_control_dirty_ = true;
  ar_control_snapshot_last_ = SteadyTime{};
  appendLog(
    QString("AR CONTROL PANEL: page served at %1 - %2, facing flip %3")
    .arg(
      QString::fromStdString(ar_control_page_url_),
      per_peer ? QStringLiteral("one panel in front of each peer")
      : QStringLiteral("one shared panel"),
      control_flip_facing_ ? QStringLiteral("on") : QStringLiteral("off")));
  return QString();
}

void QarStreamingPanel::onArControlViewers(std::size_t count)
{
  constexpr double kRestartGapS = 2.0;
  const std::size_t before = ar_control_viewers_;
  const SteadyTime now = std::chrono::steady_clock::now();
  ar_control_viewers_ = count;
  ar_control_status_dirty_ = true;
  appendLog(QString("AR CONTROL PANEL: page viewers %1").arg(static_cast<qulonglong>(count)));
  if (before > 0 && count == 0) {
    ar_control_viewers_zero_at_ = now;
    return;
  }
  if (before != 0 || count == 0) {
    return;
  }
  // A page that connects again after a short gap is a reload or a dropped connection. A viewer
  // that was away for longer, or a stream that came back from a stall in the meantime, is what a
  // restarted Visualizer looks like.
  const bool dropped = ar_control_viewers_zero_at_.time_since_epoch().count() != 0;
  const double away_s =
    dropped ? std::chrono::duration<double>(now - ar_control_viewers_zero_at_).count() : 0.0;
  const bool stalled = ar_control_stall_at_zero_;
  ar_control_viewers_zero_at_ = SteadyTime{};
  ar_control_stall_at_zero_ = false;
  if (stalled || away_s > kRestartGapS) {
    requestArControlRecords(
      stalled ? QStringLiteral("page viewers 0 -> %1 after a stream stall")
        .arg(static_cast<qulonglong>(count)) :
      QStringLiteral("page viewers 0 -> %1 after %2 s").arg(static_cast<qulonglong>(count))
      .arg(away_s, 0, 'f', 1), true, now);
  }
}

void QarStreamingPanel::onArControlViewport(const qar_web_panels::PanelViewportReport & report)
{
  const bool changed = !ar_control_viewport_ ||
    ar_control_viewport_->css_width != report.viewport.css_width ||
    ar_control_viewport_->css_height != report.viewport.css_height;
  ar_control_viewport_ = report.viewport;
  // The next tick works the size out again from the design viewport, the page and the size box,
  // and resizes the QarOS panels only when that size moves. The report itself does not enter it.
  ar_control_resize_pending_ = true;
  if (changed) {
    // The reason is a text the page chose; the rest of the line is numbers.
    qar_web_panels::PanelViewportReport shown = report;
    shown.viewport.reason = printableText(report.viewport.reason);
    appendLog("AR CONTROL PANEL: " + QString::fromStdString(shown.describe()));
  }
}

std::shared_ptr<qar_web_panels::PanelSession> QarStreamingPanel::addControlSession(
  const std::string & key, std::string & url, std::string & error)
{
  std::shared_ptr<qar_web_panels::PanelSession> session =
    web_panel_server_->add_panel(
      make_ar_control_page_model(), &error, qar_ui_model::PageChrome::Overlay);
  if (!session) {
    return nullptr;
  }
  session->set_control_sink(this);
  // Direct connections: the session lives on this thread, which is also the thread that may
  // touch the QarOS panels. The slots only record what they were told; the tick acts on it.
  connect(
    session.get(), &qar_web_panels::PanelSession::viewport_reported, this,
    [this](const qar_web_panels::PanelViewportReport & report) {onArControlViewport(report);});
  connect(
    session.get(), &qar_web_panels::PanelSession::client_count_changed, this,
    [this](std::size_t) {onArControlViewers(controlViewerTotal());});
  connect(
    session.get(), &qar_web_panels::PanelSession::probe_reported, this,
    [this, key](const qar_web_panels::PanelProbeReport & report) {onArControlProbe(key, report);});
  url = web_panel_server_->page_url(*session);
  return session;
}

bool QarStreamingPanel::ensureControlInstanceSession(ArControlInstance & instance)
{
  if (instance.session) {
    return true;
  }
  if (!web_panel_server_ || !ar_control_session_) {
    return false;
  }
  std::string url;
  std::string error;
  std::shared_ptr<qar_web_panels::PanelSession> session =
    addControlSession(instance.key, url, error);
  if (!session) {
    instance.last_error = "panel server refused the page: " + error;
    return false;
  }
  instance.session = std::move(session);
  instance.page_url = url;
  instance.page = ArControlPage();
  seedControlView(instance.page);
  appendLog(
    QString("AR CONTROL PANEL: instance '%1' has a page of its own")
    .arg(QString::fromStdString(instance.key)));
  return true;
}

QarStreamingPanel::ArControlPage * QarStreamingPanel::controlPageOf(
  const qar_web_panels::PanelSession & session, std::string * key)
{
  for (ArControlInstance & instance : control_instances_) {
    if (instance.session.get() == &session) {
      if (key != nullptr) {
        *key = instance.key;
      }
      return &instance.page;
    }
  }
  if (ar_control_session_.get() == &session) {
    if (key != nullptr) {
      *key = "preview";
    }
    return &ar_control_preview_;
  }
  return nullptr;
}

std::size_t QarStreamingPanel::controlViewerTotal() const
{
  std::size_t total = ar_control_session_ ? ar_control_session_->client_count() : 0;
  for (const ArControlInstance & instance : control_instances_) {
    total += instance.session ? instance.session->client_count() : 0;
  }
  return total;
}

void QarStreamingPanel::onArControlProbe(
  const std::string & key, const qar_web_panels::PanelProbeReport & report)
{
  ArControlPage * page = nullptr;
  if (key == "preview") {
    page = &ar_control_preview_;
  } else if (ArControlInstance * instance = findControlInstance(key)) {
    page = &instance->page;
  }
  if (page == nullptr) {
    return;
  }
  if (std::find(page->probed_clients.begin(), page->probed_clients.end(), report.client_id) !=
    page->probed_clients.end())
  {
    return;  // one line for each browser, not for each report it repeats
  }
  page->probed_clients.push_back(report.client_id);
  appendLog(
    QString("AR BROWSER PROBE: %1 %2")
    .arg(
      QString::fromStdString(printableText(key, 60)),
      QString::fromStdString(printableText(report.describe(), 300))));
}

ConnectionState QarStreamingPanel::controlConnectionState() const
{
  if (!live_stream_mode_) {
    return qar_running_ ? ConnectionState::Preview : ConnectionState::Offline;
  }
  // The Hub is gone (the owner joins it again) or does not answer: nothing on the page can act.
  if (connection_phase_ == ConnectionPhase::Lost ||
    connection_phase_ == ConnectionPhase::Reconnecting)
  {
    return ConnectionState::HubLost;
  }
  if (connection_phase_ == ConnectionPhase::Loading ||
    connection_phase_ == ConnectionPhase::WaitingForApproval)
  {
    return ConnectionState::Connecting;
  }
  if (live_connected_) {
    return ConnectionState::Live;
  }
  return streamingPaused() ? ConnectionState::Paused : ConnectionState::Offline;
}

void QarStreamingPanel::fillRvizTools(ControlPanelSnapshot & snapshot)
{
  snapshot.rviz_tools.clear();
  rviz_common::DisplayContext * const context = getDisplayContext();
  rviz_common::ToolManager * const tools = context != nullptr ? context->getToolManager() : nullptr;
  if (tools == nullptr) {
    return;
  }
  // The class above is a partial declaration: before the two calls bind to the library's members,
  // the object must be the class that the library defines. A different class name (an RViz whose
  // tool list changed) gives an empty census and one log line, not a call on the wrong object.
  if (std::strcmp(tools->metaObject()->className(), "rviz_common::ToolManager") != 0) {
    if (!rviz_tool_census_refused_) {
      rviz_tool_census_refused_ = true;
      appendLog(
        QString("AR TOOLS: the RViz tool list is a '%1', not an 'rviz_common::ToolManager'; the "
          "tool census stays empty").arg(QString::fromLatin1(tools->metaObject()->className())));
    }
    return;
  }
  // RViz's own list, in the order of its tool bar: no ROS and no QarOS call, read on this thread.
  const int count = tools->numTools();
  for (int i = 0; i < count; ++i) {
    rviz_common::Tool * const tool = tools->getTool(i);
    if (tool == nullptr) {
      continue;
    }
    ControlPanelRvizToolEntry entry;
    entry.class_id = tool->getClassId().toStdString();
    entry.name = tool->getName().toStdString();
    if (entry.class_id.empty()) {
      entry.class_id = "plugin:" + entry.name;
    }
    snapshot.rviz_tools.push_back(std::move(entry));
  }
}

void QarStreamingPanel::refreshTopicCensus(SteadyTime now)
{
  bool wanted = topic_census_due_;
  if (!wanted) {
    bool shown = ar_control_preview_.view.tab == ControlTab::Topics;
    for (const ArControlInstance & instance : control_instances_) {
      shown = shown || instance.page.view.tab == ControlTab::Topics;
    }
    // The tabs of the Topics panel say when a topic has left the graph: the graph is read for
    // them as well while the panel is on show.
    shown = shown || (topics_.shown && topics_.state.count() > 0);
    wanted = shown && (topic_census_at_.time_since_epoch().count() == 0 ||
      std::chrono::duration<double>(now - topic_census_at_).count() >= 5.0);
  }
  if (!wanted) {
    return;
  }
  topic_census_due_ = false;
  topic_census_at_ = now;
  const QString error = ensureRosBridges();
  if (!error.isEmpty() || !graph_discovery_) {
    if (!topic_census_failed_logged_) {
      topic_census_failed_logged_ = true;
      appendLog(
        "AR CONTROL PANEL: the Topics tab cannot read the ROS graph - " +
        (error.isEmpty() ? QStringLiteral("no graph discovery") : error));
    }
    return;
  }
  topic_census_failed_logged_ = false;
  // refresh() never waits on discovery: it reports what the middleware knows at this moment.
  const auto graph_read_began = std::chrono::steady_clock::now();
  const qar_ros_ui::Result refreshed = graph_discovery_->refresh();
  noteGraphRead(graph_read_began, graph_discovery_->current().topics.size());
  if (!refreshed.ok()) {
    appendLog(
      QString("AR CONTROL PANEL: reading the ROS graph failed - %1")
      .arg(QString::fromStdString(refreshed.message)));
  }
  topic_census_.clear();
  for (const qar_ros_ui::GraphEntity & item : graph_discovery_->current().topics) {
    ChooserTopicRow row;
    row.name = item.name;
    row.type = item.types.empty() ? std::string() : item.types.front();
    topic_census_.push_back(std::move(row));
  }
  // A topic of a tab that nothing publishes or subscribes any more says so.
  for (const std::string & content_id : topics_.state.composition()) {
    const TopicsTab * tab = topics_.state.find(content_id);
    if (tab == nullptr || tab->is_tf || tab->kind != "topic") {
      continue;
    }
    const bool present = std::any_of(
      topic_census_.begin(), topic_census_.end(),
      [tab](const ChooserTopicRow & row) {return row.name == tab->name;});
    topics_.state.set_in_graph(content_id, present);
  }
}

void QarStreamingPanel::fillViewEntries(
  ControlPanelSnapshot & snapshot, const ArControlPanelView & view)
{
  // The census of the graph and the tools that have a tab: a chosen topic that is missing from
  // the graph stays on the list, marked as not in the graph. The tools are taken in the order of
  // their tabs, which is the order of the flat list of the chosen topics.
  std::vector<ChooserTopic> topics;
  topics.reserve(topic_census_.size() + topics_.state.count());
  for (const ChooserTopicRow & row : topic_census_) {
    topics.push_back(make_chooser_topic(row.name, row.type, false, true));
  }
  const std::size_t in_graph = topics.size();
  std::vector<ChooserTopic> chosen;
  for (const std::string & content_id : topics_.state.composition()) {
    const TopicsTab * tab = topics_.state.find(content_id);
    if (tab == nullptr || tab->is_tf) {
      continue;
    }
    if (tab->kind != "topic") {
      // A service or an action is no topic of the graph census: it is listed as chosen only.
      RosEntityKind other = RosEntityKind::Service;
      ros_entity_kind_from_string(tab->kind, other);
      chosen.push_back(make_chooser_topic(tab->name, tab->type, true, true, tab->writable, other));
      continue;
    }
    const auto found = std::find_if(
      topics.begin(), topics.begin() + static_cast<std::ptrdiff_t>(in_graph),
      [tab](const ChooserTopic & topic) {return topic.name == tab->name;});
    if (found != topics.begin() + static_cast<std::ptrdiff_t>(in_graph)) {
      // The census row is a topic of the graph; the tab knows whether its view can publish.
      found->chosen = true;
      found->writable = tab->writable;
      chosen.push_back(*found);
      continue;
    }
    topics.push_back(make_chooser_topic(tab->name, tab->type, true, false, tab->writable));
    chosen.push_back(topics.back());
  }
  snapshot.topics_in_graph = in_graph;
  if (view.filter == TopicsFilter::Chosen && view.group_path.empty()) {
    // The first level of the filter `Chosen` is the flat list of the chosen topics.
    snapshot.topic_entries = chosen_entries(chosen);
    snapshot.topic_heading = chosen.empty() ? std::string("No topics chosen yet") :
      "Chosen (" + std::to_string(chosen.size()) + ")";
    return;
  }
  snapshot.topic_entries =
    chooser_entries(topics, view.filter, view.group_path, snapshot.topic_heading);
}

// ---------------------------------------------------------------------------
// The Topics panel
// ---------------------------------------------------------------------------
//
// The topics that were chosen are the tabs of ONE web panel. Its page is composed of the pages
// of the tools (ar_topics_page.hpp): a change of the tabs needs another page, which the buffer of
// ar_topics_buffer.hpp brings to the panel (a second panel taking turns, or a navigate in
// place); a switch of the tab changes one value of the document and nothing else. Every QarOS
// call is queued by the buffer for the thread that owns the session; nothing here waits.

namespace
{

/// How long a topic may stay silent before its tab says so.
constexpr std::chrono::seconds kTopicStaleAfter(5);
/// The TF section is filled at this pace while its tab is on show, and its counters are logged at
/// the second pace.
constexpr std::chrono::milliseconds kTfPeriod(200);
constexpr std::chrono::seconds kTfStatsPeriod(10);
/// How long the Topics panel waits for the head of a person before it hangs at the fixed place.
constexpr std::chrono::seconds kTopicsAnchorWait(25);
/// How long the host waits for the pose of a panel to be read back before it goes on with the
/// pose it set, and how long a pose that was read back stays the reference of a pop-out.
constexpr std::chrono::milliseconds kPoseReadWait(500);
constexpr std::chrono::seconds kPoseReadFresh(10);
/// A press that comes within this time of the reads of an earlier press uses them (a burst).
constexpr std::chrono::milliseconds kPoseReadReuse(1000);
/// Ring panels whose pose a press reads back, besides the Topics panel: the newest pop-outs.
constexpr std::size_t kPopOutPoseReadsMax = 2;
/// The name on the back bar of a popped-out page is cut at the left to this many characters.
constexpr std::size_t kPopOutNameChars = 30;

/// The first name of a document path: "c3.message.x" -> "c3".
std::string firstPathName(const std::string & path)
{
  const std::size_t end = path.find_first_of(".[");
  return end == std::string::npos ? path : path.substr(0, end);
}

}  // namespace

void QarStreamingPanel::readTopicsPolicy()
{
  // The default is one page with a frame for every topic (Frames); the browser of that page
  // decides at its first probe whether it can load frames (fallBackFromFrames()).
  WebPanelUpdate update = WebPanelUpdate::Frames;
  bool from_environment = false;
  const auto found = effective_settings_.find(settings_key::kArWebPanelUpdate);
  if (found != effective_settings_.end()) {
    from_environment = found->second.source == SettingSource::Environment;
    if (!web_panel_update_from_string(found->second.value, update)) {
      update = WebPanelUpdate::Frames;
    }
  }
  QString note;
  // The Topics panel is 1.5 times as tall as it is wide (the design viewport 500 x 750 CSS
  // pixels); QAR_PANEL_TOPICS_TALL=off gives the square page.
  const bool tall = environmentSwitch("QAR_PANEL_TOPICS_TALL", true, note);
  if (!note.isEmpty()) {
    appendLog("AR TOPICS: " + note);
  }
  // With inplace, a ring panel that exists is shown first and navigated while it is visible: the
  // experiment of the risk that a navigate of a visible web panel crashes the QarOS browser.
  note.clear();
  const bool nav_visible = environmentSwitch("QAR_PANEL_RING_NAV_VISIBLE", false, note);
  if (!note.isEmpty()) {
    appendLog("AR POP-OUT: " + note);
  }
  topics_.policy_read = true;
  if (topics_.buffer) {
    // The panels of this session were made the way they were; a change waits for the next one.
    appendLog("AR TOPICS: the page change of the running session is kept; a change of the setting "
      "or of QAR_PANEL_WEB_UPDATE takes effect at the next connect");
    return;
  }
  topics_.update = update;
  topics_.tall = tall;
  topics_.frames_fallback = false;
  // The word in force and where it came from, in one fixed line that a check can read.
  const SettingSource policy_source = found != effective_settings_.end() ?
    found->second.source : SettingSource::Default;
  appendLog(
    QString("AR TOPICS: policy %1 (from %2)")
    .arg(
      QString::fromLatin1(to_string(update)),
      policy_source == SettingSource::Environment ? QStringLiteral("env")
      : policy_source == SettingSource::Saved ? QStringLiteral("setting")
      : QStringLiteral("default")));
  // The document of the frames page differs from the one of the composed page, and a page that
  // was served for the other policy is not reused.
  topics_.state.set_frames_enabled(update == WebPanelUpdate::Frames);
  if (topics_.page_is_frames != (update == WebPanelUpdate::Frames)) {
    topics_.composed = false;
  }
  topics_.ring_nav_visible = nav_visible && update == WebPanelUpdate::InPlace;
  // The ring panels move as the setting "AR Motion" says (QAR_PANEL_MOTION decides when it is
  // set); the stack of windows does not follow it.
  topics_.ring_motion = setting_text(effective_settings_, settings_key::kArMotion) == "step"
    ? RingMotion::Step : RingMotion::Animated;
  appendLog(
    QString("AR POP-OUT: the panels of the ring move %1 (%2), %3")
    .arg(
      topics_.ring_motion == RingMotion::Step ? QStringLiteral("in one step")
      : QStringLiteral("in five steps"),
      topics_.ring_motion == RingMotion::Step ? QStringLiteral("step") : QStringLiteral("animated"),
      update != WebPanelUpdate::InPlace
      ? QStringLiteral("a spare panel is made ahead and kept hidden")
      : topics_.ring_nav_visible
      ? QStringLiteral("a panel is made at the first pop-out and reused, navigated while visible "
          "(QAR_PANEL_RING_NAV_VISIBLE=on)")
      : QStringLiteral("a panel is made at the first pop-out and reused, navigated while hidden")));
  appendLog(
    QString("AR TOPICS: the page of the Topics panel changes %1 (%2), viewport %3")
    .arg(
      update == WebPanelUpdate::Frames
      ? QStringLiteral("without a panel change: one page holds a frame for every topic (frames)")
      : update == WebPanelUpdate::Buffer
      ? QStringLiteral("by a second panel taking turns (buffer)")
      : QStringLiteral("in place, by a navigate of the panel on show (inplace)"),
      from_environment && found != effective_settings_.end()
      ? QString::fromStdString(found->second.env_name)
      : QStringLiteral("setting AR Web Panel Update"),
      tall ? QStringLiteral("tall, 500 x 750 CSS px (QAR_PANEL_TOPICS_TALL=off gives the square "
        "page)") : QStringLiteral("square (QAR_PANEL_TOPICS_TALL=off)")));
}

const TopicsTab * QarStreamingPanel::topicsTabOf(const ArToolPanel & tool) const
{
  return tool.content_id.empty() ? nullptr : topics_.state.find(tool.content_id);
}

QarStreamingPanel::ArToolPanel * QarStreamingPanel::findArToolByContent(
  const std::string & content_id)
{
  if (content_id.empty()) {
    return nullptr;
  }
  for (auto & tool : ar_tools_) {
    if (tool->content_id == content_id) {
      return tool.get();
    }
  }
  return nullptr;
}

QarStreamingPanel::ArControlPage * QarStreamingPanel::controlPageByKey(const std::string & key)
{
  if (key == "preview") {
    return &ar_control_preview_;
  }
  if (ArControlInstance * instance = findControlInstance(key)) {
    return &instance->page;
  }
  return nullptr;
}

void QarStreamingPanel::answerArControlPage(const std::string & page_key, const std::string & text)
{
  appendLog(QString("AR CONTROL PANEL: %1").arg(QString::fromStdString(text)));
  if (ArControlPage * page = controlPageByKey(page_key)) {
    page->answer = text;
    page->answer_until = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::refuseArControlPage(const std::string & page_key, const std::string & text)
{
  appendLog(QString("AR CONTROL PANEL: refused - %1").arg(QString::fromStdString(text)));
  if (ArControlPage * page = controlPageByKey(page_key)) {
    // The switch that was flipped springs back: the page gets its whole document again.
    page->refusal = text;
    page->refusal_until = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    page->resync = true;
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::logWebPanelsMade()
{
  const std::size_t total = web_panels_made_.main + web_panels_made_.topics +
    web_panels_made_.ring + web_panels_made_.tools;
  appendLog(
    QString("AR PANELS: web panels made this session %1 (main %2, topics %3, ring %4, tools %5), "
      "reattached %6")
    .arg(static_cast<qulonglong>(total))
    .arg(static_cast<qulonglong>(web_panels_made_.main))
    .arg(static_cast<qulonglong>(web_panels_made_.topics))
    .arg(static_cast<qulonglong>(web_panels_made_.ring))
    .arg(static_cast<qulonglong>(web_panels_made_.tools))
    .arg(static_cast<qulonglong>(web_panels_made_.reattached)));
}

QString QarStreamingPanel::addTopicsTab(ArToolPanel & tool)
{
  if (reexposing_ && !reexpose_content_id_.empty()) {
    // The tool is made again with another publish flag: it takes its tab over, in its place.
    tool.content_id = reexpose_content_id_;
    topics_.state.set_writable(tool.content_id, tool.writable);
    topics_.state.touch_composition();
    return QString();
  }
  TopicsTab tab;
  tab.content_id = topics_.state.next_content_id();
  tab.tool_panel_id = tool.panel_id;
  tab.name = tool.entity.name;
  tab.type = tool.entity.type_name;
  tab.kind = to_string(tool.entity.kind);
  tab.writable = tool.writable;
  std::string why;
  if (!topics_.state.add(tab, why)) {
    return QString::fromStdString(why);
  }
  tool.content_id = tab.content_id;
  if (!restoring_tab_) {
    wantTopicsPanel(true);
  }
  return QString();
}

void QarStreamingPanel::removeTopicsTab(const std::string & content_id)
{
  // The page keeps the content of the tab until the next page is composed; a ring panel that shows
  // the tab is hidden at once.
  dropPopOut(content_id, std::chrono::steady_clock::now());
  if (const TopicsTab * tab = topics_.state.find(content_id);
    tab != nullptr && tab->frame_slot >= 0 && topicsFramesMode())
  {
    appendLog(
      QString("AR TOPICS: frame %1 freed (%2 removed)")
      .arg(tab->frame_slot).arg(QString::fromStdString(printableText(tab->name, 80))));
  }
  topics_.state.remove(content_id);
  ar_control_dirty_ = true;
}

void QarStreamingPanel::wantTopicsPanel(bool shown)
{
  const SteadyTime now = std::chrono::steady_clock::now();
  // A panel that was hidden and is switched on by a person is placed again beside the AR control
  // panel as that person stands now, and shown there; with pop-outs about, the reference of their
  // places would move, so the panel stays where it is.
  const bool place_again = shown && !topics_.shown && topics_.placed && topics_.buffer &&
    !topics_.command_page.empty() && topics_.state.popped_count() == 0 &&
    (!topics_.ring || topics_.ring->in_use() == 0);
  topics_.shown = shown;
  if (!shown) {
    topics_.replace_pending = false;
  }
  if (place_again) {
    topics_.placed = false;
    topics_.reference_asked = false;
    topics_.anchor = topics_.command_page;
    topics_.replace_pending = true;
    topics_.replace_since = now;
  } else if (topics_.buffer && !topics_.replace_pending) {
    topics_.buffer->set_shown(shown, now);
  }
  ar_control_dirty_ = true;
}

QString QarStreamingPanel::ensureTfBridge()
{
  if (topics_.tf_bridge) {
    return QString();
  }
  QString error = ensureRosBridges();
  if (!error.isEmpty()) {
    return error;
  }
  if (!ros_node_) {
    return "RViz has no ROS node";
  }
  // Its subscriptions live in a callback group that RViz's executor never runs, on a thread of
  // the bridge: the traffic of /tf does not land on the Qt thread.
  auto bridge = std::make_unique<TfTreeBridge>(ros_node_);
  if (!bridge->error().empty()) {
    return QString::fromStdString(bridge->error());
  }
  topics_.tf_bridge = std::move(bridge);
  appendLog("TF: the bridge listens to /tf and /tf_static on a thread of its own.");
  return QString();
}

void QarStreamingPanel::runTopicSwitch(const QueuedControlCommand & command)
{
  const std::string & name = command.key;
  if (command.on) {
    if (topics_.anchor.empty() && !topics_.placed) {
      topics_.anchor = command.page_key;
    }
    AddTopicSelection selection;
    selection.kind = RosEntityKind::Topic;
    selection.name = QString::fromStdString(name);
    selection.message_type = QString::fromStdString(command.type);
    selection.expose_as_ar_tool = true;
    // Only Bool, Empty, Twist and TwistStamped start with a publish form: the rule of the type.
    selection.allow_publish = write_rule_for(RosEntityKind::Topic, command.type).default_on;
    selection.write_chosen = false;
    topics_.command_page = command.page_key;  // a panel that was hidden is shown for this person
    const QString error = exposeEntity(selection);
    topics_.command_page.clear();
    if (!error.isEmpty()) {
      const std::string text = error.startsWith(QStringLiteral("could not introspect"))
        ? "Cannot show " + name + ": the type " + command.type +
        " is not installed on the RViz machine"
        : error.toStdString();
      refuseArControlPage(command.page_key, text);
      return;
    }
    answerArControlPage(command.page_key, "Added " + name + " to Topics");
    Q_EMIT configChanged();  // the tools are saved in the RViz config
    return;
  }
  const RosEntityKind kinds[] = {RosEntityKind::Topic, RosEntityKind::Service,
    RosEntityKind::Action};
  for (const RosEntityKind kind : kinds) {
    if (exposures_.contains(kind, name)) {
      retireExposure(kind, QString::fromStdString(name));
      answerArControlPage(command.page_key, "Removed " + name);
      Q_EMIT configChanged();
      return;
    }
  }
  answerArControlPage(command.page_key, name + " is not in Topics");
}

void QarStreamingPanel::runTopicWritableSwitch(const QueuedControlCommand & command)
{
  const std::string & name = command.key;
  const char * const view_word = command.on ? "writable" : "read-only";
  const ExposedEntity * row = exposures_.find(RosEntityKind::Topic, name);
  if (row == nullptr) {
    if (!command.on) {
      answerArControlPage(command.page_key, name + " is not in Topics");
      return;
    }
    // Not in the Topics panel: it is added with the publish form when its type may publish from
    // AR (the chooser offers the switch for such a type only; the census may have changed).
    const WriteRule rule = topic_write_rule(command.type);
    if (!rule.may_write) {
      refuseArControlPage(
        command.page_key, name + " cannot publish: " + rule.reason);
      return;
    }
    if (topics_.anchor.empty() && !topics_.placed) {
      topics_.anchor = command.page_key;
    }
    AddTopicSelection selection;
    selection.kind = RosEntityKind::Topic;
    selection.name = QString::fromStdString(name);
    selection.message_type = QString::fromStdString(command.type);
    selection.expose_as_ar_tool = true;
    selection.allow_publish = true;
    selection.write_chosen = !rule.default_on;
    topics_.command_page = command.page_key;
    const QString error = exposeEntity(selection);
    topics_.command_page.clear();
    if (!error.isEmpty()) {
      refuseArControlPage(command.page_key, "Cannot show " + name + ": " + error.toStdString());
      return;
    }
    if (const ExposedEntity * added = exposures_.find(RosEntityKind::Topic, name);
      added != nullptr && !added->writable)
    {
      // The gate of exposeEntity() decided against the flag: the tool is in Topics, read-only.
      refuseArControlPage(
        command.page_key, "Added " + name + " to Topics, but it cannot publish: it is not a "
        "keyboard-free command type");
      Q_EMIT configChanged();
      return;
    }
    appendLog(QString("AR TOPICS: %1 added with its writable view").arg(
      QString::fromStdString(printableText(name, 80))));
    answerArControlPage(command.page_key, "Added " + name + " to Topics (writable)");
    Q_EMIT configChanged();
    return;
  }
  if (row->writable == command.on) {
    answerArControlPage(command.page_key, name + " is " + view_word + " already");
    return;
  }
  if (command.on) {
    const WriteRule rule = topic_write_rule(row->entity.type_name);
    if (!rule.may_write) {
      refuseArControlPage(command.page_key, name + " cannot publish: " + rule.reason);
      return;
    }
  }
  // The tool is made again with the other publish flag and takes its tab over, in its place; a
  // ring panel that showed the old page is given up first (reexposeWithWritable()).
  const QString error = reexposeWithWritable(*row, command.on);
  if (!error.isEmpty()) {
    setLastError("AR tool: " + error);
    refuseArControlPage(
      command.page_key, std::string("Cannot make ") + name + " " + view_word + ": " +
      error.toStdString());
    return;
  }
  if (command.on) {
    if (const ExposedEntity * remade = exposures_.find(RosEntityKind::Topic, name);
      remade != nullptr && !remade->writable)
    {
      // The gate of exposeEntity() decided against the flag: say so instead of "is writable".
      refuseArControlPage(
        command.page_key, name + " cannot publish: it is not a keyboard-free command type");
      Q_EMIT configChanged();
      return;
    }
  }
  appendLog(QString("AR TOPICS: %1 is %2 in the Topics panel").arg(
    QString::fromStdString(printableText(name, 80)), QString(view_word)));
  refreshExposureWritableButton();
  updateArPanelList();
  answerArControlPage(command.page_key, name + " is " + view_word);
  Q_EMIT configChanged();
}

void QarStreamingPanel::runTfSwitch(const QueuedControlCommand & command)
{
  const bool on_now = topics_.state.find(ar_topics::kTfContentId) != nullptr;
  if (command.on == on_now) {
    return;
  }
  if (!command.on) {
    dropPopOut(ar_topics::kTfContentId, std::chrono::steady_clock::now());
    topics_.state.remove(ar_topics::kTfContentId);
    answerArControlPage(command.page_key, "Removed the TF tree from Topics");
    return;
  }
  const QString error = ensureTfBridge();
  if (!error.isEmpty()) {
    refuseArControlPage(command.page_key, "Cannot show the TF tree: " + error.toStdString());
    return;
  }
  TopicsTab tab;
  tab.content_id = ar_topics::kTfContentId;
  tab.is_tf = true;
  tab.name = "TF tree";
  std::string why;
  if (!topics_.state.add(tab, why)) {
    refuseArControlPage(command.page_key, why);
    return;
  }
  if (topics_.anchor.empty() && !topics_.placed) {
    topics_.anchor = command.page_key;
  }
  topics_.command_page = command.page_key;
  wantTopicsPanel(true);
  topics_.command_page.clear();
  answerArControlPage(command.page_key, "Added the TF tree to Topics");
}

void QarStreamingPanel::runTopicsPanelSwitch(const QueuedControlCommand & command, SteadyTime now)
{
  (void)now;
  if (command.on && topics_.anchor.empty() && !topics_.placed) {
    topics_.anchor = command.page_key;
  }
  topics_.command_page = command.page_key;
  wantTopicsPanel(command.on);
  topics_.command_page.clear();
  answerArControlPage(
    command.page_key, command.on ? "Topics panel shown" : "Topics panel hidden");
}

bool QarStreamingPanel::currentHeadOf(const QarPeerId & peer, QarVector3 & head, QarVector3 & gaze)
{
  if (!manager_) {
    return false;
  }
  qar_ogre_streaming::OgreQarStereoStream * stream = manager_->get_stream(peer);
  QarPose left{};
  QarPose right{};
  return stream != nullptr && stream->last_eye_poses(left, right) &&
         head_from_eye_poses(left, right, scene_placement_, head, gaze);
}

void QarStreamingPanel::placeTopicsBesideControlPanel(
  const ArControlInstance * reference, const QarGuiPanelSize & size)
{
  if (reference == nullptr) {
    appendLog(
      "AR LAYOUT: the Topics panel has no AR control panel to stand beside yet; it keeps its "
      "place on the circle");
    return;
  }
  // The head of the person NOW: their stream's latest eye poses. The head that the instance was
  // made with is only the fallback, for a stream that reports none.
  const QarPose control = reference->read_pose.value_or(reference->placement.pose);
  QarVector3 head{};
  QarVector3 gaze{};
  bool have_head = false;
  if (!reference->request.everybody) {
    have_head = currentHeadOf(reference->request.peer, head, gaze);
  } else {
    // The instance of everybody: the head that is nearest to it.
    double nearest = 0.0;
    for (const QarPeerId & id : live_peers_) {
      QarVector3 candidate{};
      QarVector3 candidate_gaze{};
      if (!currentHeadOf(id, candidate, candidate_gaze)) {
        continue;
      }
      const double dx = static_cast<double>(candidate.x - control.position.x);
      const double dz = static_cast<double>(candidate.z - control.position.z);
      const double distance = std::sqrt(dx * dx + dz * dz);
      if (!have_head || distance < nearest) {
        nearest = distance;
        head = candidate;
        gaze = candidate_gaze;
        have_head = true;
      }
    }
  }
  const bool from_eye_pose = have_head;
  if (!have_head && reference->has_head) {
    head = reference->head;
    have_head = true;
  }
  const QString key = QString::fromStdString(reference->key);
  if (!have_head) {
    appendLog(
      QString("AR LAYOUT: Topics beside '%1': no head is known; it keeps its place on the circle")
      .arg(key));
    return;
  }
  const double control_width =
    reference->placement.size.width_meters > 0.05f ? reference->placement.size.width_meters
                                                   : size.width_meters;
  QarPose beside{};
  if (!place_beside(
      head, control, control_width, size.width_meters, BesideSide::Left, beside))
  {
    appendLog(
      QString("AR LAYOUT: Topics beside '%1': the head (%2) is at the panel's axis; it keeps its "
        "place on the circle").arg(key, vector3Words(head)));
    return;
  }
  topics_.layout[0] = beside;
  const GroundedPose grounded = liftAboveGround(beside, size.height_meters);
  appendLog(
    QString("AR LAYOUT: Topics left of '%1' for %2 head (%3) (%4): (%5) yaw %6; control panel at "
      "(%7) (%8)")
    .arg(
      key,
      reference->request.everybody ? QStringLiteral("the nearest")
      : QString("peer %1").arg(shortPeerWords(reference->request.peer)),
      vector3Words(head),
      from_eye_pose ? QStringLiteral("eye pose") : QStringLiteral("creation head"),
      vector3Words(grounded.pose.position))
    .arg(yawDegrees(grounded.pose.orientation), 0, 'f', 1)
    .arg(
      vector3Words(control.position),
      reference->read_pose.has_value() ? QStringLiteral("read back")
      : QStringLiteral("as set")));
}

bool QarStreamingPanel::placeTopicsPanel(SteadyTime now)
{
  if (!topics_.session) {
    return false;
  }
  // The size comes from the design viewport, square or tall, and the pose is lifted above the
  // RViz ground for that height.
  qar_web_panels::UrlPanelSizing sizing = urlPanelSizing();
  if (ar_panel_scale_spin_ != nullptr) {
    sizing.scale = ar_panel_scale_spin_->value();
  }
  if (topics_.tall) {
    qar_web_panels::use_design_viewport(
      sizing, 0.0, qar_web_panels::kDesignViewportCss,
      qar_web_panels::kTallDesignViewportCssHeight);
  } else {
    qar_web_panels::use_design_viewport(sizing);
  }
  const qar_web_panels::UrlPanelSizeResult sized = qar_web_panels::size_url_panel_for(
    topics_.session->model(), web_panel_server_->config().render.theme, sizing);
  bool first = false;
  if (!topics_.placed) {
    // The AR control panel that the Topics panel stands beside: the instance of the person whose
    // command showed the panel, else the first one that is made. Its place is read back from the
    // runtime (the person may have moved it) and waited for at most 500 ms.
    ArControlInstance * reference =
      topics_.anchor.empty() ? nullptr : findControlInstance(topics_.anchor);
    if (reference == nullptr || !reference->adapter) {
      reference = nullptr;
      for (ArControlInstance & instance : control_instances_) {
        if (instance.adapter) {
          reference = &instance;
          break;
        }
      }
    }
    if (reference != nullptr && !topics_.reference_asked) {
      topics_.reference_asked = true;
      topics_.reference_asked_at = now;
      reference->read_pose.reset();
      reference->read_open = reference->adapter->request_pose_read();
    }
    if (reference != nullptr && reference->read_open && !reference->read_pose.has_value() &&
      now - topics_.reference_asked_at < kPoseReadWait)
    {
      return false;
    }
    // The circle round the head of the anchor: the person whose command first showed the panel
    // if their head is known, else the first person whose head is.
    const ArControlInstance * anchor = nullptr;
    if (!topics_.anchor.empty()) {
      const ArControlInstance * named = findControlInstance(topics_.anchor);
      anchor = named != nullptr && named->has_head ? named : nullptr;
    }
    if (anchor == nullptr) {
      for (const ArControlInstance & instance : control_instances_) {
        if (instance.has_head) {
          anchor = &instance;
          break;
        }
      }
    }
    if (topics_.anchor_wait_since.time_since_epoch().count() == 0) {
      topics_.anchor_wait_since = now;
    }
    // An instance without a head hangs at the fixed place: the Topics panel follows it there.
    // Without any instance the panel waits for a head, for a while.
    const bool no_head_known = anchor == nullptr;
    if (no_head_known && control_instances_.empty() &&
      now - topics_.anchor_wait_since < kTopicsAnchorWait)
    {
      if (!topics_.anchor_wait_logged) {
        topics_.anchor_wait_logged = true;
        appendLog(
          "AR LAYOUT: the Topics panel waits for the head of a person to be placed by (at most "
          "25 s, then it hangs at the fixed place).");
      }
      return false;
    }
    const auto & slots = ar_layout_slots();
    bool fallback = no_head_known;
    for (std::size_t i = 0; i < slots.size() && !fallback; ++i) {
      // A place that the configuration holds replaces the circle slot.
      ControlPanelPlacementParams params = saved_places_[i].has_value()
        ? circle_params(
        saved_places_[i]->azimuth_deg, saved_places_[i]->radius_m,
        saved_places_[i]->top_below_eyes_m)
        : circle_params(slots[i].azimuth_deg);
      params.flip_facing = control_flip_facing_;
      QarPose pose{};
      if (place_in_front_of(anchor->head, anchor->gaze, params, pose)) {
        topics_.layout[i] = pose;
      } else {
        fallback = true;  // a gaze that is too steep has no direction to place along
      }
    }
    if (fallback) {
      for (std::size_t i = 0; i < slots.size(); ++i) {
        topics_.layout[i] = fallback_layout_pose(i, control_policy_.fallback_top_y());
      }
    }
    QString words = fallback
      ? QStringLiteral("AR LAYOUT: no head pose: fixed places; ")
      : QString("AR LAYOUT: anchor %1 head (%2); ")
        .arg(QString::fromStdString(anchor->key), vector3Words(anchor->head));
    for (std::size_t i = 0; i < slots.size(); ++i) {
      words += QString("%1 at az %2 -> (%3)%4")
        .arg(QString::fromLatin1(slots[i].name))
        .arg(saved_places_[i].has_value() ? saved_places_[i]->azimuth_deg : slots[i].azimuth_deg,
          0, 'f', 0)
        .arg(vector3Words(topics_.layout[i].position))
        .arg(i + 1 < slots.size() ? QStringLiteral("; ") : QStringLiteral(""));
    }
    appendLog(words);
    // The Topics panel stands left of the AR control panel as the person who switched it on sees
    // it, facing that person: the circle slot above stays for a place that a saved layout holds.
    if (!saved_places_[0].has_value()) {
      placeTopicsBesideControlPanel(reference, sized.size);
    }
    topics_.anchor = anchor != nullptr ? anchor->key : std::string();
    topics_.placed = true;
    first = true;
  }

  const GroundedPose grounded = liftAboveGround(topics_.layout[0], sized.size.height_meters);
  topics_.placement.pose = grounded.pose;
  topics_.placement.size = sized.size;
  if (first) {
    appendLog(QString("AR TOPICS: panel size %1 x %2 m - %3.")
      .arg(static_cast<double>(sized.size.width_meters), 0, 'f', 2)
      .arg(static_cast<double>(sized.size.height_meters), 0, 'f', 2)
      .arg(QString::fromStdString(sized.note)));
    logGroundRaise("topics", grounded);
  }
  return true;
}

std::vector<qar_ui_model::PatchEntry> QarStreamingPanel::topicsFullPatch()
{
  std::vector<qar_ui_model::PatchEntry> patch;
  for (const qar_ui_model::UiObjectEntry & entry : topics_.state.full_document().entries()) {
    patch.push_back({entry.key, entry.value});
  }
  for (const std::string & content_id : topics_.state.composition()) {
    if (content_id == ar_topics::kTfContentId) {
      for (const qar_ui_model::UiObjectEntry & entry : topics_.tf_view.full_document().entries()) {
        patch.push_back({entry.key, entry.value});
      }
      continue;
    }
    if (topicsFramesMode()) {
      continue;  // a tool's data reaches its own page, which its frame shows
    }
    const ArToolPanel * tool = findArToolByContent(content_id);
    if (tool != nullptr && tool->session) {
      patch.push_back({prefix_path(content_id, std::string()), tool->session->document()});
    }
  }
  return patch;
}

void QarStreamingPanel::publishTopics(const std::vector<qar_ui_model::PatchEntry> & patch)
{
  if (patch.empty()) {
    return;
  }
  const auto deliver = [&](
    qar_web_panels::PanelSession * session, const std::set<std::string> & contents) {
      if (session == nullptr) {
        return;
      }
      std::vector<qar_ui_model::PatchEntry> own;
      own.reserve(patch.size());
      for (const qar_ui_model::PatchEntry & entry : patch) {
        const std::string name = firstPathName(entry.path);
        // The data of a content that this page lacks (an older page) has no place in it, and a tab
        // that the page cannot show is not made the active one: the older page keeps showing the
        // tab it has until the new page takes over.
        const bool is_content = name == ar_topics::kTfContentId ||
          (name.size() > 1 && name[0] == 'c' && std::all_of(
            name.begin() + 1, name.end(), [](char c) {return c >= '0' && c <= '9';}));
        if (is_content && contents.count(name) == 0) {
          continue;
        }
        if (entry.path == ar_topics::kPathActive && entry.value.is_string() &&
          !entry.value.as_string().empty() && contents.count(entry.value.as_string()) == 0)
        {
          continue;
        }
        own.push_back(entry);
      }
      if (own.empty()) {
        return;
      }
      std::string error;
      if (!session->publish(std::move(own), &error)) {
        appendLog(
          QString("AR TOPICS: a page of the Topics panel could not be updated - %1")
          .arg(QString::fromStdString(error)));
      }
    };
  deliver(topics_.session.get(), topics_.session_contents);
  deliver(topics_.previous.get(), topics_.previous_contents);
  // The page of the popped-out TF tree holds the TF section and nothing else.
  if (topics_.tf_page) {
    std::vector<qar_ui_model::PatchEntry> own;
    for (const qar_ui_model::PatchEntry & entry : patch) {
      if (firstPathName(entry.path) == ar_topics::kTfContentId) {
        own.push_back(entry);
      }
    }
    std::string error;
    if (!own.empty() && !topics_.tf_page->publish(std::move(own), &error)) {
      appendLog(
        QString("AR TOPICS: the page of the popped-out TF tree could not be updated - %1")
        .arg(QString::fromStdString(error)));
    }
  }
}

std::vector<qar_ui_model::PatchEntry> QarStreamingPanel::topicsActiveContent()
{
  std::vector<qar_ui_model::PatchEntry> patch;
  const std::string active = topics_.state.active();
  topics_.active_published = active;
  if (active == ar_topics::kTfContentId) {
    for (const qar_ui_model::UiObjectEntry & entry : topics_.tf_view.full_document().entries()) {
      patch.push_back({entry.key, entry.value});
    }
  } else if (const ArToolPanel * tool = findArToolByContent(active);
    tool != nullptr && tool->session && !topicsFramesMode())
  {
    patch.push_back({prefix_path(active, std::string()), tool->session->document()});
  }
  return patch;
}

void QarStreamingPanel::publishTopicsChrome(bool with_content)
{
  std::vector<qar_ui_model::PatchEntry> patch = topics_.state.update();
  if (with_content) {
    for (qar_ui_model::PatchEntry & entry : topicsActiveContent()) {
      patch.push_back(std::move(entry));
    }
  }
  publishTopics(patch);
}

void QarStreamingPanel::composeTopicsPage(SteadyTime now)
{
  (void)now;
  if (!web_panel_server_) {
    return;
  }
  std::vector<TopicsPageContent> contents;
  bool with_tf = false;
  std::set<std::string> held;
  const bool frames = topicsFramesMode();
  qar_ui_model::UiModel model;
  if (frames) {
    // One page for the whole session: the strip, the action row and a frame for every topic. It
    // holds the TF section whether or not the tree is a tab, so its data is always accepted.
    model = make_topics_frames_page_model();
    held.insert(ar_topics::kTfContentId);
  } else {
    for (const std::string & content_id : topics_.state.composition()) {
      if (content_id == ar_topics::kTfContentId) {
        with_tf = true;
        held.insert(content_id);
        continue;
      }
      const ArToolPanel * tool = findArToolByContent(content_id);
      if (tool == nullptr) {
        continue;
      }
      contents.push_back({content_id, &tool->page_model});
      held.insert(content_id);
    }
    model = make_topics_page_model(contents, with_tf);
  }
  std::string error;
  std::shared_ptr<qar_web_panels::PanelSession> session =
    web_panel_server_->add_panel(model, &error, qar_ui_model::PageChrome::Overlay);
  if (!session) {
    appendLog(
      QString("AR TOPICS: could not serve the page - %1").arg(QString::fromStdString(error)));
    topics_.compose_retry_at = now + std::chrono::seconds(5);
    return;
  }
  session->set_control_sink(this);
  qar_web_panels::PanelSession * const raw = session.get();
  connect(
    raw, &qar_web_panels::PanelSession::client_count_changed, this,
    [this, raw, viewers = ViewerRise{}](std::size_t count) mutable {
      if (viewers.update(count) && raw == topics_.session.get() && topics_.buffer) {
        topics_.buffer->page_connected(std::chrono::steady_clock::now());
      }
    });
  connect(
    raw, &qar_web_panels::PanelSession::viewport_reported, this,
    [this](const qar_web_panels::PanelViewportReport & report) {
      qar_web_panels::PanelViewportReport shown = report;
      shown.viewport.reason = printableText(report.viewport.reason);
      appendLog("AR TOPICS: " + QString::fromStdString(shown.describe()));
      // The tall panel is 1.5 times as tall as wide; the browser lays the page out into about
      // 1.44 times (the square panel's 312 x 325 CSS pixels at the same scale): off by more than
      // 3 % says the viewport does not follow the panel's shape (go back to the square page).
      if (topics_.tall && report.viewport.reason == "connect" &&
        report.viewport.css_width > 0.0 && report.viewport.css_height > 0.0)
      {
        const double ratio = report.viewport.css_height / report.viewport.css_width;
        appendLog(
          QString("AR TOPICS: viewport height / width %1 (tall panel, expected 1.44 +- 3 %): %2")
          .arg(ratio, 0, 'f', 2)
          .arg(std::abs(ratio - 1.44) <= 0.03 * 1.44 ? QStringLiteral("as expected")
            : QStringLiteral("off: QAR_PANEL_TOPICS_TALL=off gives the square page")));
      }
    });
  connect(
    raw, &qar_web_panels::PanelSession::probe_reported, this,
    [this](const qar_web_panels::PanelProbeReport & report) {onTopicsProbe(report);});

  // The page before the last is not shown by any panel any more: its address is forgotten.
  if (topics_.previous) {
    topics_.previous->set_control_sink(nullptr);
    disconnect(topics_.previous.get(), nullptr, this, nullptr);
    web_panel_server_->remove_panel(topics_.previous->token());
  }
  topics_.previous = std::move(topics_.session);
  topics_.previous_contents = std::move(topics_.session_contents);
  topics_.session = session;
  topics_.session_contents = held;
  topics_.composed_version = topics_.state.composition_version();
  topics_.composed = true;
  topics_.page_is_frames = frames;

  // What the host knows is written into the new page before it loads: its first document is the
  // one of an empty panel.
  std::string publish_error;
  if (!session->publish(topicsFullPatch(), &publish_error)) {
    appendLog(
      QString("AR TOPICS: the new page could not be filled - %1")
      .arg(QString::fromStdString(publish_error)));
  }

  qar_ui_model::HtmlRenderOptions options = web_panel_server_->config().render;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> problems;
  qar_ui_model::render_html_page(model, options, html, problems);
  TopicsPageInfo info;
  info.url = web_panel_server_->page_url(*session);
  info.topics = contents.size();
  info.tf = with_tf;
  info.bytes = html.size();
  info.session = session->token().substr(0, 8);
  topics_.page = info;
  if (frames) {
    appendLog(
      QString("AR TOPICS: the page with %1 frames is served (%2 bytes); it is made once and the "
        "panel is never navigated, swapped or made again for a topic")
      .arg(static_cast<qulonglong>(ar_topics::kFrameSlots))
      .arg(static_cast<qulonglong>(info.bytes)));
  }
}

void QarStreamingPanel::onTopicsProbe(const qar_web_panels::PanelProbeReport & report)
{
  if (std::find(topics_.probed_clients.begin(), topics_.probed_clients.end(), report.client_id) !=
    topics_.probed_clients.end())
  {
    return;  // one line for each browser, not for each report it repeats
  }
  topics_.probed_clients.push_back(report.client_id);
  appendLog(
    QString("AR BROWSER PROBE: topics %1")
    .arg(QString::fromStdString(printableText(report.describe(), 300))));
  // The page of the Frames policy tests whether its browser loads a frame at all; one that does
  // not gets the composed page instead.
  if (report.probe.frame_load == qar_ui_model::FrameLoad::No) {
    fallBackFromFrames();
  }
}

void QarStreamingPanel::fallBackFromFrames()
{
  if (!topicsFramesMode() || topics_.frames_fallback) {
    return;
  }
  const WebPanelUpdate chosen = topics_policy_for_probe(topics_.update, true);
  if (chosen == topics_.update) {
    return;
  }
  topics_.frames_fallback = true;
  appendLog(
    QString("AR TOPICS: the browser cannot load frames; using %1")
    .arg(QString::fromLatin1(to_string(chosen))));
  topics_.update = chosen;
  topics_.state.set_frames_enabled(false);
  topics_.frame_given.clear();
  topics_.frame_ready_logged.clear();
  // The composed page is made at the next tick. The buffer that runs keeps its panel and takes the
  // new policy: the panel is not detached and made again (no second life of the QarOS panel), and
  // the composed page reaches it by a hidden panel that is navigated and swapped in.
  topics_.composed = false;
  topics_.noted_version = 0;
  if (topics_.buffer) {
    topics_.buffer->switch_policy(chosen, std::chrono::steady_clock::now());
    for (const std::string & line : topics_.buffer->take_log()) {
      appendLog(QString::fromStdString(line));
    }
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::tickTfTree(SteadyTime now)
{
  if (!topics_.tf_bridge) {
    return;
  }
  const TopicsTab * tab = topics_.state.find(ar_topics::kTfContentId);
  if (tab == nullptr) {
    return;
  }
  // On show: the active tab of a panel that is wanted, or a pop-out (which stays when the panel
  // is hidden).
  const bool on_show = tab->ring_slot >= 0 ||
    (topics_.shown && topics_.state.active() == ar_topics::kTfContentId);
  if (!on_show) {
    return;
  }
  if (topics_.tf_last.time_since_epoch().count() != 0 && now - topics_.tf_last < kTfPeriod) {
    return;
  }
  topics_.tf_last = now;
  const TfTreeBridge * bridge = topics_.tf_bridge.get();
  const TfSnapshot snapshot = bridge->snapshot(kTfMaxFrames);
  topics_.state.set_tf_frames(snapshot.total_frames);
  publishTopics(topics_.tf_view.document(
      snapshot,
      [bridge](const std::string & target, const std::string & source) {
        return bridge->lookup(target, source);
      },
      snapshot.now_s));
  if (topics_.tf_stats_at.time_since_epoch().count() == 0 ||
    now - topics_.tf_stats_at >= kTfStatsPeriod)
  {
    topics_.tf_stats_at = now;
    appendLog(QString::fromStdString(topics_.tf_bridge->stats().describe()));
  }
}

std::string QarStreamingPanel::fixedFrameName()
{
  // The name is kept: the display context of RViz may be gone when the panel is torn down, and a
  // zero velocity that is sent then must not ask it.
  if (rviz_common::DisplayContext * const context = getDisplayContext()) {
    fixed_frame_seen_ = tf_normalize_name(context->getFixedFrame().toStdString());
  }
  return fixed_frame_seen_;
}

void QarStreamingPanel::updateFrameOptions(
  ArToolPanel & tool, const TfTreeModel & model, const std::string & fixed)
{
  if (tool.frame_bindings.empty()) {
    return;
  }
  // What the pickers show now: the list, and the default frame while the person has not chosen.
  const std::string default_frame = default_draft_frame(tool.velocity_command, model, fixed);
  std::vector<std::string> frames = offered_frames(model, fixed);
  const auto draft_frame = [&tool](const std::string & binding) {
      qar_ui_model::FieldPath path;
      std::string error;
      if (!qar_ui_model::FieldPath::parse(binding, path, error)) {
        return std::string();
      }
      const qar_ui_model::UiValue * value = qar_ui_model::get_path(tool.router->document(), path);
      return value != nullptr && value->is_string() ? value->as_string() : std::string();
    };
  if (!tool.frame_chosen && !default_frame.empty()) {
    for (const std::string & binding : tool.frame_bindings) {
      if (draft_frame(binding) != default_frame) {
        tool.router->set_document_value(binding, qar_ui_model::UiValue(default_frame));
        setToolValue(tool, binding, qar_ui_model::UiValue(default_frame));
      }
    }
  }
  // A value the draft holds is listed even when TF does not know it (a frame of the person's
  // choice that has left the tree).
  for (const std::string & binding : tool.frame_bindings) {
    const std::string held = draft_frame(binding);
    if (!held.empty() && std::find(frames.begin(), frames.end(), held) == frames.end()) {
      frames.push_back(held);
    }
  }
  qar_ui_model::UiValue list = qar_ui_model::UiValue::array();
  for (const std::string & frame : frames) {
    list.push_back(qar_ui_model::UiValue(frame));
  }
  const std::string path = std::string(ar_doc::kOptions) + "." + ar_doc::kFrames;
  tool.router->set_document_value(path, list);
  setToolValue(tool, path, list);
}

void QarStreamingPanel::tickFrameOptions(SteadyTime now)
{
  // Once a second, and only while a tool has a frame picker: the copy of the tree is the cost.
  static constexpr std::chrono::seconds kFramePeriod(1);
  if (frame_options_at_.time_since_epoch().count() != 0 &&
    now - frame_options_at_ < kFramePeriod)
  {
    return;
  }
  frame_options_at_ = now;
  const std::string fixed = fixedFrameName();
  const bool wanted = std::any_of(
    ar_tools_.begin(), ar_tools_.end(),
    [](const std::unique_ptr<ArToolPanel> & tool) { return !tool->frame_bindings.empty(); });
  if (!wanted) {
    return;
  }
  // Without the TF bridge the list is the fixed frame alone, and a change of the fixed frame
  // still reaches it.
  TfTreeModel model;
  std::uint64_t version = 0;
  if (topics_.tf_bridge) {
    TfSnapshot snapshot = topics_.tf_bridge->snapshot(kTfMaxFrames);
    version = snapshot.model.structure_version();
    model = std::move(snapshot.model);
  }
  if (frame_options_valid_ && version == frame_options_version_ && fixed == frame_options_fixed_) {
    return;
  }
  frame_options_valid_ = true;
  frame_options_version_ = version;
  frame_options_fixed_ = fixed;
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    updateFrameOptions(*tool, model, fixed);
  }
}

OutgoingFacts QarStreamingPanel::outgoingFacts(const ArToolPanel & tool) const
{
  OutgoingFacts facts;
  // The clock of RViz's node, so a simulated clock (use_sim_time) is followed.
  std::int64_t nanoseconds = 0;
  if (ros_node_) {
    nanoseconds = ros_node_->get_clock()->now().nanoseconds();
  } else {
    nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }
  facts.stamp_sec = static_cast<std::int32_t>(nanoseconds / 1000000000);
  facts.stamp_nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000);
  // The frame of a header that was left empty: the one the person picked, else the default of the
  // tool (base_link for a velocity command when TF has it, otherwise the fixed frame).
  for (const std::string & binding : tool.frame_bindings) {
    qar_ui_model::FieldPath path;
    std::string error;
    if (!qar_ui_model::FieldPath::parse(binding, path, error)) {
      continue;
    }
    const qar_ui_model::UiValue * value = qar_ui_model::get_path(tool.router->document(), path);
    if (value != nullptr && value->is_string() && !value->as_string().empty()) {
      facts.default_frame = value->as_string();
      return facts;
    }
  }
  // TF decides the default only for a velocity command whose message has a header; any other
  // tool takes the fixed frame, and the copy of the tree is skipped.
  bool header_to_fill = false;
  if (tool.velocity_command && tool.outgoing_description) {
    for (const qar_ui_model::FieldDescription & field : tool.outgoing_description->fields) {
      if (field.is_message() && !field.is_array() &&
        qar_ui_model::normalize_type_name(field.type_name) == "std_msgs/msg/Header")
      {
        header_to_fill = true;
        break;
      }
    }
  }
  const TfTreeModel model = header_to_fill && topics_.tf_bridge
    ? topics_.tf_bridge->snapshot(kTfMaxFrames).model : TfTreeModel{};
  facts.default_frame = default_draft_frame(tool.velocity_command, model, fixed_frame_seen_);
  return facts;
}

void QarStreamingPanel::prepareOutgoing(ArToolPanel & tool, qar_ui_model::UiValue & payload)
{
  if (!tool.outgoing_description) {
    return;
  }
  fixedFrameName();  // refreshes the name that outgoingFacts() reads
  const std::vector<std::string> changes =
    prepare_outgoing(payload, *tool.outgoing_description, outgoingFacts(tool));
  if (changes.empty()) {
    return;
  }
  QStringList lines;
  for (const std::string & change : changes) {
    lines << QString::fromStdString(change);
  }
  appendLog(QString("AR OUTGOING: %1 filled %2")
    .arg(QString::fromStdString(tool.entity.name), lines.join(QStringLiteral("; "))));
}

std::string QarStreamingPanel::ensureToolPublisher(ArToolPanel & tool)
{
  if (tool.publisher) {
    return {};
  }
  qar_ros_ui::TopicPublisherOptions options;
  const qar_ros_ui::Result advertised = topic_bridge_->advertise(
    tool.entity.name, tool.entity.type_name, options, tool.publisher);
  return advertised.ok() ? std::string() : advertised.message;
}

std::string QarStreamingPanel::sendVelocityZero(ArToolPanel & tool)
{
  if (!tool.publisher || !tool.outgoing_description) {
    return "no publisher";
  }
  qar_ui_model::UiValue zero = qar_ui_model::make_default_value(*tool.outgoing_description);
  OutgoingFacts facts = outgoingFacts(tool);
  if (!tool.drive_frame.empty()) {
    facts.default_frame = tool.drive_frame;
  }
  prepare_outgoing(zero, *tool.outgoing_description, facts);
  // One message, written by the thread that asks: nothing here waits for a page or for QarOS.
  std::string failure;
  try {
    const qar_ros_ui::Result published = tool.publisher->publish(zero);
    if (!published.ok()) {
      failure = published.message;
    }
  } catch (const std::exception & error) {
    failure = error.what();
  } catch (...) {
    failure = "unknown error";
  }
  if (failure.empty()) {
    tool.velocity_guard.on_sent(false, std::string(), 0);
    tool.jog.zero_sent();
    disarmJogDeadline(tool);
  }
  return failure;
}

void QarStreamingPanel::disarmJogDeadline(ArToolPanel & tool)
{
  if (tool.jog_deadline) {
    tool.jog_deadline->disarm();
  }
}

JogDeadline::Action QarStreamingPanel::jogZeroAction(const ArToolPanel & tool) const
{
  if (!tool.publisher || !tool.outgoing_description) {
    return {};
  }
  // Everything the worker thread touches is a copy or a shared pointer to something that is only
  // read: no member of the panel, no Qt object. The publisher serialises its own publishes.
  OutgoingFacts facts = outgoingFacts(tool);
  if (!tool.drive_frame.empty()) {
    facts.default_frame = tool.drive_frame;
  }
  const std::shared_ptr<rclcpp::Clock> clock = ros_node_ ? ros_node_->get_clock() : nullptr;
  return [publisher = tool.publisher, description = tool.outgoing_description,
      zero = qar_ui_model::make_default_value(*tool.outgoing_description), facts, clock]()
    {
      OutgoingFacts at_fire = facts;
      const std::int64_t nanoseconds = clock ? clock->now().nanoseconds() :
        std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      at_fire.stamp_sec = static_cast<std::int32_t>(nanoseconds / 1000000000);
      at_fire.stamp_nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000);
      qar_ui_model::UiValue message = zero;
      prepare_outgoing(message, *description, at_fire);
      const qar_ros_ui::Result published = publisher->publish(message);
      return published.ok() ? std::string() : published.message;
    };
}

void QarStreamingPanel::armJogDeadline(ArToolPanel & tool, bool rebuild)
{
  if (!tool.publisher || !tool.outgoing_description) {
    return;
  }
  if (!tool.jog_deadline) {
    tool.jog_deadline = std::make_unique<JogDeadline>();
  }
  tool.jog_deadline->arm(
    tool.jog.deadline(), rebuild ? jogZeroAction(tool) : JogDeadline::Action());
}

void QarStreamingPanel::noteVelocitySent(
  ArToolPanel & tool, const qar_ui_model::UiValue & payload, const std::string & page,
  std::uint64_t client)
{
  const bool nonzero = !is_zero_command(payload);
  tool.velocity_guard.on_sent(nonzero, page, client);
  if (nonzero) {
    const qar_ui_model::UiValue * header = payload.find("header");
    const qar_ui_model::UiValue * frame = header != nullptr ? header->find("frame_id") : nullptr;
    tool.drive_frame = frame != nullptr && frame->is_string() ? frame->as_string() : std::string();
  }
}

void QarStreamingPanel::watchVelocityPanel(ArToolPanel & tool, SteadyTime now)
{
  // The panel that shows the page: the panel of the tab's ring slot while that slot is on show,
  // or the panel of the Topics panel that is on show while the tab is the active one of the
  // strip. A slot that is loading, spare or returning, a Topics panel that is switched off, being
  // placed again or changing its page (one panel hidden by the plugin itself, the other not yet
  // shown), another tab on show and a tab that is gone watch nothing.
  int key = kVelocityPlaceNone;
  const char * where = "pop-out";
  std::shared_ptr<ObservedUrlPanel> panel;
  const TopicsTab * tab = topicsTabOf(tool);
  if (tab != nullptr && !tab->hidden && tab->ring_slot >= 0 && topics_.ring &&
    topics_.observed_factory)
  {
    const RingSlotState slot_state = topics_.ring->state(tab->ring_slot);
    if (slot_state == RingSlotState::Showing || slot_state == RingSlotState::Shown) {
      key = tab->ring_slot;
      panel = topics_.observed_factory->find(
        panelCommonName("topics-ring:" + std::to_string(tab->ring_slot + 1)));
    }
  } else if (tab != nullptr && !tab->hidden && tab->ring_slot < 0 && topics_.shown &&
    !topics_.replace_pending && topics_.buffer && topics_.observed_factory &&
    !topics_.buffer->swapping() && topics_.state.active() == tool.content_id)
  {
    const char current = topics_.buffer->current_buffer();
    const std::size_t index = current == 'b' ? 1 : 0;
    if ((current == 'a' || current == 'b') && topics_.buffer->visible(index)) {
      key = kPanelWatchTopicsKey + static_cast<int>(index);
      where = "Topics";
      panel = topics_.observed_factory->find(panelCommonName(index == 0 ? "topics:a" : "topics:b"));
    }
  }
  PanelSeen reported = PanelSeen::Unknown;
  QarGuiPanelState state = QAR_GUI_PANEL_STATE_VISIBLE;
  if (panel && panel->reported_state(state)) {
    switch (state) {
      case QAR_GUI_PANEL_STATE_VISIBLE:
        reported = PanelSeen::Visible;
        break;
      case QAR_GUI_PANEL_STATE_MINIMIZED:
        reported = PanelSeen::Minimized;
        break;
      case QAR_GUI_PANEL_STATE_HIDDEN:
        reported = PanelSeen::Hidden;
        break;
      case QAR_GUI_PANEL_STATE_CLOSED:
        reported = PanelSeen::Closed;
        break;
    }
  }
  const std::optional<PanelWatch::Change> change = tool.panel_watch.update(key, reported, now);
  if (change) {
    appendLog(QString::fromStdString(panel_watch_line(tool.entity.name, where, *change)));
  }
}

VelocityPlace QarStreamingPanel::velocityPlace(const ArToolPanel & tool, SteadyTime now) const
{
  // The page is its tab: in the strip of the Topics panel (shown while the panel is shown and the
  // tab is the active one) or popped out into a panel of its own.
  VelocityPlaceFacts facts;
  const TopicsTab * tab = topicsTabOf(tool);
  if (tab != nullptr) {
    facts.tab_found = true;
    facts.tab_hidden = tab->hidden;
    facts.ring_slot = tab->ring_slot;
    facts.topics_shown = topics_.shown;
    // The watch follows one panel: the pop-out panel of a popped-out tab, else the Topics panel.
    (tab->ring_slot >= 0 ? facts.panel_seen : facts.topics_panel_seen) =
      tool.panel_watch.effective(now);
    facts.tab_active = topics_.state.active() == tool.content_id;
    const TopicsTab * shown = topics_.state.find(topics_.state.active());
    if (shown != nullptr) {
      facts.active_name = shown->name;
    }
  }
  return velocity_place(facts);
}

VelocityContext QarStreamingPanel::velocityContext(const ArToolPanel & tool) const
{
  VelocityContext context;
  context.switch_on = tool.auto_send;
  context.has_publisher = tool.publisher && tool.outgoing_description;
  context.jog_running = tool.jog.running();
  return context;
}

void QarStreamingPanel::settleVelocityLeave(ArToolPanel & tool, const VelocityLeave & leave)
{
  JogFacts jog_facts;
  tool.jog.cancel(std::chrono::steady_clock::now(), &jog_facts);
  disarmJogDeadline(tool);  // this decision owns the zero; the worker would only repeat it
  const std::string failure =
    leave.owed == VelocityOwed::SendZero ? sendVelocityZero(tool) : std::string();
  if (!failure.empty() && (leave.jog_running || tool.velocity_guard.jog_zero_owed())) {
    // The zero of a jog is always owed: it is tried again from the tick, then left to the next
    // page leave.
    tool.velocity_guard.set_jog_zero_owed(true);
    tool.jog.owe_zero(std::chrono::steady_clock::now());
  }
  appendLog(QString::fromStdString(velocity_leave_line(tool.entity.name, leave, failure)));
}

void QarStreamingPanel::pageLeft(ArToolPanel & tool, const std::string & why)
{
  settleVelocityLeave(tool, tool.velocity_guard.on_event(why, velocityContext(tool)));
}

void QarStreamingPanel::pageLeftAll(const std::string & why)
{
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    if (tool && tool->velocity_command) {
      pageLeft(*tool, why);
    }
  }
}

void QarStreamingPanel::tickVelocityJog(ArToolPanel & tool, SteadyTime now)
{
  JogFacts facts;
  const QString name = QString::fromStdString(tool.entity.name);
  if (tool.jog_deadline) {
    // The worker thread may have sent the zero while this thread was away: a stalled GUI thread
    // is the case it exists for. Taking the result never waits.
    const JogDeadline::Fired fired = tool.jog_deadline->take_fired();
    if (fired.fired && fired.failure.empty()) {
      tool.velocity_guard.on_sent(false, std::string(), 0);
      tool.jog.cancel(now, &facts);
      tool.jog.zero_sent();
      appendLog(QString("AR VELOCITY: %1 jog deadline passed without the GUI thread - sent one "
        "zero velocity from the ROS thread").arg(name));
    } else if (fired.fired) {
      appendLog(QString("AR VELOCITY: %1 jog deadline passed without the GUI thread - could not "
        "send the zero velocity from the ROS thread (%2)")
        .arg(name, QString::fromStdString(fired.failure)));
    }
  }
  switch (tool.jog.tick(now, &facts)) {
    case JogStep::None:
      return;
    case JogStep::Resend: {
      // The same message with a fresh stamp, at 10 Hz: a base controller that stops on a command
      // timeout keeps moving, and a lost event can only stop the motion early.
      qar_ui_model::UiValue payload = tool.jog_payload;
      std::string failure;
      if (!tool.publisher || !tool.outgoing_description) {
        failure = "no publisher";
      } else {
        OutgoingFacts out = outgoingFacts(tool);
        if (!tool.drive_frame.empty()) {
          out.default_frame = tool.drive_frame;
        }
        prepare_outgoing(payload, *tool.outgoing_description, out);
        try {
          const qar_ros_ui::Result published = tool.publisher->publish(payload);
          if (!published.ok()) {
            failure = published.message;
          }
        } catch (const std::exception & error) {
          failure = error.what();
        } catch (...) {
          failure = "unknown error";
        }
      }
      if (!failure.empty()) {
        // The motion ends here and its own zero is still owed: it is tried again from the tick (and
        // by the worker thread at the deadline), then left to the next page leave.
        tool.jog.cancel(now, &facts);
        tool.jog.owe_zero(now);
        tool.velocity_guard.set_jog_zero_owed(true);
        appendLog(QString("AR VELOCITY: %1 jog %2 stopped - could not re-send (%3)")
          .arg(name, QString::fromStdString(facts.direction), QString::fromStdString(failure)));
      }
      return;
    }
    case JogStep::End: {
      // A jog is a bounded motion: its own zero goes out whatever the page switch says.
      const std::string failure = sendVelocityZero(tool);
      const QString seconds = QString::number(facts.elapsed.count() / 1000.0, 'f', 1);
      if (failure.empty()) {
        appendLog(QString("AR VELOCITY: %1 jog %2 ended after %3 s (%4 messages) - "
          "sent one zero velocity").arg(name, QString::fromStdString(facts.direction), seconds)
          .arg(facts.messages));
      } else {
        tool.jog.owe_zero(now);
        tool.velocity_guard.set_jog_zero_owed(true);
        appendLog(QString("AR VELOCITY: %1 jog %2 ended after %3 s (%4 messages) - "
          "could not send the zero velocity (%5)")
          .arg(name, QString::fromStdString(facts.direction), seconds)
          .arg(facts.messages).arg(QString::fromStdString(failure)));
      }
      return;
    }
    case JogStep::RetryZero: {
      const std::string failure = sendVelocityZero(tool);
      if (failure.empty()) {
        appendLog(QString("AR VELOCITY: %1 jog zero velocity sent at try %2")
          .arg(name).arg(facts.tries));
      } else if (facts.tries >= kJogZeroTries) {
        // The guard keeps the debt: the next page leave sends the zero whatever the switch says.
        appendLog(QString("AR VELOCITY: %1 jog zero velocity could not be sent in %2 tries (%3)")
          .arg(name).arg(facts.tries).arg(QString::fromStdString(failure)));
      }
      return;
    }
  }
}

void QarStreamingPanel::setToolAutoSend(ArToolPanel & tool, bool on)
{
  if (tool.auto_send == on) {
    return;
  }
  tool.auto_send = on;
  appendLog(QString("AR TOOL: %1 page switch '%2' turned %3")
    .arg(QString::fromStdString(tool.entity.name), QString::fromStdString(tool.auto_send_label),
      on ? QStringLiteral("on") : QStringLiteral("off")));
}

void QarStreamingPanel::tickVelocityGuard(SteadyTime now)
{
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    if (!tool || !tool->velocity_command) {
      continue;
    }
    // The browser that sent the last not-zero message: gone (a crash of the viewer, a closed page)
    // while the session stays, also when another viewer of the page is still connected. Looking
    // it up never waits for the page.
    bool browser_present = true;
    if (tool->velocity_guard.wants_browser_check() && web_panel_server_ &&
      !tool->velocity_guard.last_page().empty())
    {
      const std::shared_ptr<qar_web_panels::PanelSession> page =
        web_panel_server_->find_panel(tool->velocity_guard.last_page());
      browser_present = page && page->has_client(tool->velocity_guard.last_client());
    }
    watchVelocityPanel(*tool, now);
    const std::optional<VelocityLeave> leave = tool->velocity_guard.on_tick(
      velocityPlace(*tool, now), browser_present, velocityContext(*tool));
    if (leave) {
      settleVelocityLeave(*tool, *leave);
    }
    tickVelocityJog(*tool, now);
  }
}

qar_ar_core::IQarUrlPanelFactory & QarStreamingPanel::topicsPanelFactory()
{
  if (!topics_.observed_factory) {
    topics_.observed_factory = std::make_unique<ObservedUrlPanelFactory>(*url_panel_factory_);
  }
  return *topics_.observed_factory;
}

std::shared_ptr<ObservedUrlPanel> QarStreamingPanel::observedTopicsPanel()
{
  return topics_.observed_factory ? topics_.observed_factory->find(panelCommonName("topics:a"))
                                  : nullptr;
}

void QarStreamingPanel::feedTopicsFrames(SteadyTime now)
{
  if (!topicsFramesMode() || !web_panel_server_) {
    return;
  }
  const auto words_of = [](double ms) {
      return ms < 0.0 ? QStringLiteral("none") : QString::number(ms, 'f', 0);
    };
  const double now_s = std::chrono::duration<double>(now.time_since_epoch()).count();
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    const TopicsTab * tab = topicsTabOf(*tool);
    if (tab == nullptr || tab->is_tf || !tool->session) {
      continue;
    }
    const std::string & cid = tool->content_id;
    const std::size_t viewers = tool->session->client_count();
    // The frame loads the page of the tool's own session; a tool that is made again (another
    // publish flag) has another page, and its frame restarts with it.
    const std::string path =
      ar_topics::frame_path_of_url(web_panel_server_->page_url(*tool->session));
    const std::string attempt = cid + " " + path;
    if (topics_.state.frame_source(cid) != path && topics_.frame_given.insert(attempt).second) {
      if (topics_.state.set_frame_source(cid, path, viewers, now_s)) {
        topics_.frame_ready_logged.erase(cid);
        appendLog(
          QString("AR TOPICS: tab %1 (%2) in frame %3")
          .arg(
            QString::fromStdString(cid), QString::fromStdString(printableText(tab->name, 80)))
          .arg(tab->frame_slot));
      } else {
        appendLog(
          QString("AR TOPICS: tab %1 (%2) got no frame: the address of its page is not "
            "acceptable").arg(
            QString::fromStdString(cid), QString::fromStdString(printableText(tab->name, 80))));
      }
    }
    // A service or an action sends no stream of messages: its page is ready once it is loaded.
    std::optional<double> last_data;
    if (tool->entity.kind != RosEntityKind::Topic) {
      last_data = now_s;
    } else if (tool->last_data_at.time_since_epoch().count() != 0) {
      last_data = std::chrono::duration<double>(tool->last_data_at.time_since_epoch()).count();
    }
    topics_.state.observe_frame(cid, viewers, last_data, now_s);
    const FrameReadiness * readiness = topics_.state.frame_readiness(cid);
    if (readiness != nullptr && readiness->phase() == FramePhase::Ready &&
      topics_.frame_ready_logged.insert(cid).second)
    {
      appendLog(
        QString("AR TOPICS: frame %1 %2 ready after %3 ms (viewer %4 ms, first data %5 ms)")
        .arg(tab->frame_slot)
        .arg(
          QString::fromStdString(printableText(tab->name, 80)), words_of(readiness->ready_ms()),
          words_of(readiness->viewer_ms()), words_of(readiness->data_ms())));
    }
  }
  // What the log remembers of a tab that is gone goes with it.
  const auto gone = [this](const std::string & cid) {return topics_.state.find(cid) == nullptr;};
  for (auto it = topics_.frame_given.begin(); it != topics_.frame_given.end();) {
    it = gone(it->substr(0, it->find(' '))) ? topics_.frame_given.erase(it) : std::next(it);
  }
  for (auto it = topics_.frame_ready_logged.begin(); it != topics_.frame_ready_logged.end();) {
    it = gone(*it) ? topics_.frame_ready_logged.erase(it) : std::next(it);
  }
}

void QarStreamingPanel::drainTopicsGestures()
{
  if (!topics_.observed_factory) {
    return;
  }
  const std::shared_ptr<ObservedUrlPanel> panel = observedTopicsPanel();
  if (!panel) {
    return;
  }
  // One mutex and a copy: no QarOS call.
  if (!topics_.gestures_subscribed) {
    topics_.gestures_subscribed = panel->subscribe_gestures();
  }
  std::vector<qar_ar_core::UrlPanelGesture> fresh;
  panel->drain_gestures(fresh);
  for (const qar_ar_core::UrlPanelGesture & gesture : fresh) {
    if (gesture.kind != qar_ar_core::UrlPanelGestureKind::Hover) {
      topics_.gestures.push_back(gesture);
    }
  }
  // Only the last seconds count: a press looks for a gesture within 600 ms before it.
  const double clock = qar_ar_core::url_panel_gesture_clock_seconds();
  topics_.gestures.erase(
    std::remove_if(
      topics_.gestures.begin(), topics_.gestures.end(),
      [clock](const qar_ar_core::UrlPanelGesture & gesture) {
        return clock - gesture.arrival_seconds > 5.0;
      }),
    topics_.gestures.end());
}

void QarStreamingPanel::collectTopicsPoseReads(SteadyTime now)
{
  if (!topics_.observed_factory) {
    return;
  }
  drainTopicsGestures();
  if (const std::shared_ptr<ObservedUrlPanel> panel = observedTopicsPanel()) {
    qar_ar_core::PanelOpResult read;
    while (panel->take_pose_read(read)) {
      if (topics_.pose_reads_open > 0) {
        --topics_.pose_reads_open;
      }
      if (read.ok) {
        topics_.topics_read_pose = read.pose;
        topics_.topics_read_at = now;
        appendLog(
          QString("AR POP-OUT: the Topics panel reads back its place (%1)")
          .arg(vector3Words(read.pose.position)));
      } else {
        appendLog(
          QString("AR POP-OUT: the place of the Topics panel could not be read (%1); the place it "
            "was given stands").arg(QString::fromStdString(printableText(read.error, 120))));
      }
    }
  }
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const std::shared_ptr<ObservedUrlPanel> panel = topics_.observed_factory->find(
      panelCommonName("topics-ring:" + std::to_string(slot + 1)));
    if (!panel) {
      continue;
    }
    qar_ar_core::PanelOpResult read;
    while (panel->take_pose_read(read)) {
      if (topics_.pose_reads_open > 0) {
        --topics_.pose_reads_open;
      }
      if (read.ok && topics_.ring) {
        topics_.ring_read_pose[static_cast<std::size_t>(slot)] = read.pose;
        topics_.ring->note_pose_read(slot, read.pose);
        appendLog(
          QString("AR POP-OUT: ring panel %1 reads back its place (%2)")
          .arg(slot + 1).arg(vector3Words(read.pose.position)));
      }
    }
  }
}

std::size_t QarStreamingPanel::requestPopOutPoseReads()
{
  topics_.pose_reads_open = 0;
  if (!topics_.observed_factory) {
    return 0;
  }
  std::size_t asked = 0;
  if (const std::shared_ptr<ObservedUrlPanel> panel = observedTopicsPanel()) {
    asked += panel->request_pose_read() ? 1 : 0;
  }
  if (topics_.ring) {
    // The next pop-out stands left of the left-most panel, which is the newest pop-out unless a
    // person moved panels: the newest ones are read, not every panel on show (a press must not
    // make a dozen Hub reads).
    std::vector<int> on_show;
    for (int slot = 0; slot < kRingPanels; ++slot) {
      const RingSlotState state = topics_.ring->state(slot);
      if (state == RingSlotState::Loading || state == RingSlotState::Showing ||
        state == RingSlotState::Shown)
      {
        on_show.push_back(slot);
      }
    }
    std::stable_sort(
      on_show.begin(), on_show.end(),
      [this](int a, int b) {
        return topics_.ring_started_at[static_cast<std::size_t>(a)] >
               topics_.ring_started_at[static_cast<std::size_t>(b)];
      });
    if (on_show.size() > kPopOutPoseReadsMax) {
      on_show.resize(kPopOutPoseReadsMax);
    }
    for (const int slot : on_show) {
      const std::shared_ptr<ObservedUrlPanel> panel = topics_.observed_factory->find(
        panelCommonName("topics-ring:" + std::to_string(slot + 1)));
      asked += panel && panel->request_pose_read() ? 1 : 0;
    }
  }
  topics_.pose_reads_open = asked;
  return asked;
}

bool QarStreamingPanel::choosePopOutPresser()
{
  // The tap of the press itself sits in the adapter's queue until the next tick: take it first.
  drainTopicsGestures();
  std::vector<PresserCandidate> candidates;
  for (const QarPeerId & id : live_peers_) {
    PresserCandidate candidate;
    candidate.peer = id;
    QarVector3 gaze{};
    if (!currentHeadOf(id, candidate.head, gaze)) {
      continue;
    }
    candidate.gaze = gaze;
    double newest = -1.0;
    for (const qar_ar_core::UrlPanelGesture & gesture : topics_.gestures) {
      if (qar_ogre_streaming::peer_id_equal(gesture.source_peer, id) &&
        gesture.arrival_seconds > newest)
      {
        newest = gesture.arrival_seconds;
      }
    }
    if (newest >= 0.0) {
      candidate.last_gesture_s = newest;
    }
    candidates.push_back(candidate);
  }
  const PresserChoice choice = choose_presser(
    candidates, topics_.placement.pose.position, qar_ar_core::url_panel_gesture_clock_seconds());
  if (choice.index < 0) {
    topics_.presser.reset();
    return false;
  }
  const PresserCandidate & who = candidates[static_cast<std::size_t>(choice.index)];
  TopicsHost::Presser presser;
  presser.head = who.head;
  presser.who = "peer " + shortPeerWords(who.peer).toStdString() + " (" +
    to_string(choice.source) + ")";
  topics_.presser = presser;
  if (topics_.ring) {
    topics_.ring->set_presser(presser.head, presser.who);
  }
  return true;
}

void QarStreamingPanel::tickTopicsPanel(SteadyTime now)
{
  // A topic with no message for 5 s is stale: its tab says so, and the page keeps the last values.
  for (const std::unique_ptr<ArToolPanel> & tool : ar_tools_) {
    const TopicsTab * tab = topicsTabOf(*tool);
    if (tab == nullptr || tool->entity.kind != RosEntityKind::Topic || !tool->subscription) {
      continue;
    }
    const SteadyTime since = tool->last_data_at.time_since_epoch().count() != 0
      ? tool->last_data_at : tool->exposed_at;
    const bool stale = now - since > kTopicStaleAfter;
    if (tab->stale != stale) {
      topics_.state.set_stale(tool->content_id, stale);
    }
  }
  if (!topics_.policy_read) {
    readTopicsPolicy();
  }
  tickTfTree(now);
  tickFrameOptions(now);
  tickVelocityGuard(now);
  feedTopicsFrames(now);
  // What changed in the chrome goes to every page that is served; a page that is made now takes
  // the whole document.
  const std::vector<qar_ui_model::PatchEntry> chrome = topics_.state.update();

  const bool ready = live_stream_mode_ && sessionReadyForPanels() && web_panel_server_ &&
    web_panel_server_->is_running();
  // The QarOS panels are made in the order they were queued: the AR control panel comes first.
  bool control_made = ar_control_session_ == nullptr;
  for (const ArControlInstance & instance : control_instances_) {
    control_made = control_made || static_cast<bool>(instance.adapter);
  }

  if (!topics_.buffer) {
    // A hidden panel is made as well when a tab is popped out: its ring panels need its place.
    if (ready && control_made && (topics_.shown || topics_.state.popped_count() > 0) &&
      now >= topics_.compose_retry_at)
    {
      // The page of the Frames policy is made once and holds every topic; the composed page is
      // made again for each change of the tabs.
      if (!topics_.composed ||
        (!topicsFramesMode() && topics_.composed_version != topics_.state.composition_version()))
      {
        composeTopicsPage(now);
      }
      if (topics_.composed && placeTopicsPanel(now)) {
        ensureUrlPanelFactory();
        if (url_panel_factory_) {
          TopicsBufferConfig config;
          config.policy = topics_.update;
          config.common_name_a = panelCommonName("topics:a");
          config.common_name_b = panelCommonName("topics:b");
          topics_.buffer = std::make_unique<ArTopicsBuffer>(topicsPanelFactory(), config);
          topics_.buffer->set_shown(topics_.shown, now);
          topics_.buffer->set_placement(topics_.placement);
          topics_.noted_version = topics_.state.composition_version();
          topics_.buffer->show_page(topics_.page, now);
        }
      }
    }
  } else {
    const std::uint64_t version = topics_.state.composition_version();
    if (version != topics_.noted_version) {
      topics_.noted_version = version;
      topics_.buffer->note_composition_change(now);
    }
    if (topics_.buffer->compose_due(now) && now >= topics_.compose_retry_at) {
      composeTopicsPage(now);
      if (topics_.composed_version == version && placeTopicsPanel(now)) {
        topics_.buffer->set_placement(topics_.placement);
        topics_.buffer->show_page(topics_.page, now);
      }
    }
    if (topics_.replace_pending) {
      // The panel was hidden and is switched on: it is placed beside the AR control panel as the
      // person stands now, and shown there. It is shown where it hangs when that takes 2 s.
      const bool late = now - topics_.replace_since >= std::chrono::seconds(2);
      const bool placed_now = placeTopicsPanel(now);
      if (placed_now || late) {
        topics_.placed = true;
        topics_.replace_pending = false;
        topics_.buffer->set_placement(topics_.placement);
        topics_.buffer->set_shown(topics_.shown, now);
      }
    }
    topics_.buffer->tick(now);
    for (const std::string & line : topics_.buffer->take_log()) {
      appendLog(QString::fromStdString(line));
    }
    foldBufferCounters();
  }
  tickPopOutRing(now);
  // The active tab changed without a press on the page (a tab was added, removed or hidden): the
  // pages get the whole document of the tab that is on show now.
  std::vector<qar_ui_model::PatchEntry> patch = chrome;
  if (topics_.state.active() != topics_.active_published) {
    for (qar_ui_model::PatchEntry & entry : topicsActiveContent()) {
      patch.push_back(std::move(entry));
    }
  }
  publishTopics(patch);
}

void QarStreamingPanel::onTopicsEvent(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event)
{
  const auto started = std::chrono::steady_clock::now();
  const std::string & id = event.control.control;
  const auto refuse = [this, &session, &event](const std::string & text) {
      session.ack(event, false, text);
      appendLog(
        QString("AR TOPICS: refused '%1' - %2")
        .arg(
          QString::fromStdString(printableText(event.control.control)),
          QString::fromStdString(text)));
    };

  switch (classify_topics_event(id)) {
    case TopicsEventTarget::Chrome: {
      const TopicsRouting routing = route_topics_panel_event(event.control);
      if (!routing.ok) {
        refuse(routing.error);
        return;
      }
      const TopicsCommand & command = routing.command;
      switch (command.kind) {
        case TopicsCommandKind::SelectTab: {
          const std::string content_id = topics_.state.tab_in_slot(command.slot);
          if (content_id.empty()) {
            refuse("no tab in this slot");
            return;
          }
          topics_.state.set_active(content_id);
          // The tab shows within a blink: the active tab and the whole document of its content go
          // out in one frame, and no QarOS call is made.
          publishTopicsChrome(true);
          session.ack(event, true, "tab " + content_id);
          const TopicsTab * tab = topics_.state.find(content_id);
          appendLog(
            QString("AR TOPICS: tab -> %1 (%2) in %3 ms")
            .arg(
              QString::fromStdString(content_id),
              QString::fromStdString(tab != nullptr ? tab->name : std::string()))
            .arg(
              std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - started).count(), 0, 'f', 1));
          return;
        }
        case TopicsCommandKind::Scroll:
          topics_.state.scroll(command.step);
          publishTopicsChrome(false);
          session.ack(event, true, command.step < 0 ? "tabs to the left" : "tabs to the right");
          return;
        case TopicsCommandKind::Remove: {
          const std::string content_id = topics_.state.active();
          const TopicsTab * tab = topics_.state.find(content_id);
          if (tab == nullptr) {
            refuse("no topic is on show");
            return;
          }
          const std::string name = tab->name;
          if (tab->is_tf) {
            topics_.state.remove(content_id);
          } else if (const ArToolPanel * tool = findArToolByContent(content_id)) {
            retireExposure(tool->entity.kind, QString::fromStdString(tool->entity.name));
            Q_EMIT configChanged();
          } else {
            topics_.state.remove(content_id);
          }
          publishTopicsChrome(true);
          session.ack(event, true, "removed " + name);
          appendLog(QString("AR TOPICS: removed %1 from the Topics panel")
            .arg(QString::fromStdString(name)));
          ar_control_dirty_ = true;
          return;
        }
        case TopicsCommandKind::PopOut:
          handlePopOutPress(session, event);
          return;
        case TopicsCommandKind::Back:
          // The back bar of the popped-out TF tree; a topic has its own page and its own bar.
          if (&session == topics_.tf_page.get()) {
            handlePopOutBack(ar_topics::kTfContentId, session, event);
          } else {
            refuse("this topic is not popped out");
          }
          return;
        case TopicsCommandKind::None:
          break;
      }
      refuse("nothing to do");
      return;
    }

    case TopicsEventTarget::Tf: {
      const TfRouting routing = route_tf_event(event.control);
      if (!routing.ok) {
        refuse(routing.error);
        return;
      }
      const TfTreeBridge * bridge = topics_.tf_bridge.get();
      const TfSnapshot snapshot = bridge != nullptr ? bridge->snapshot(kTfMaxFrames)
        : TfSnapshot{};
      const TfApplyResult applied = topics_.tf_view.apply(routing.command, snapshot.now_s);
      if (!applied.ok) {
        refuse(applied.refusal);
        return;
      }
      session.ack(event, true, "TF");
      // The press acts on the rows at once: the document goes out without waiting for the tick.
      const TfLookupFn lookup = [bridge](const std::string & target, const std::string & source) {
          if (bridge == nullptr) {
            TfLookupResult none;
            none.reason = "not connected";
            return none;
          }
          return bridge->lookup(target, source);
        };
      publishTopics(topics_.tf_view.document(snapshot, lookup, snapshot.now_s));
      return;
    }

    case TopicsEventTarget::Content: {
      std::string content_id;
      qar_ui_model::ControlBody inner;
      if (!split_content_event(event.control, topics_.state.composition(), content_id, inner)) {
        refuse("unknown control '" + printableText(id) + "'");
        return;
      }
      ArToolPanel * tool = findArToolByContent(content_id);
      if (tool == nullptr) {
        refuse("this tool has been removed");
        return;
      }
      qar_web_panels::PanelControlEvent inner_event = event;
      inner_event.control = inner;
      const ControlRouting routing = tool->router->route(inner);
      if (!routing.ok) {
        refuse(routing.error);
        return;
      }
      executeControlIntent(*tool, routing.intent, inner_event, session);
      return;
    }

    case TopicsEventTarget::Unknown:
      break;
  }
  refuse("unknown control '" + printableText(id) + "'");
}

// ---------------------------------------------------------------------------
// The pop-out ring
// ---------------------------------------------------------------------------
// A tab of the Topics panel can leave the strip and be shown by a web panel of its own, one of
// twelve (one for every tab). The ring (ar_popout_ring.hpp) makes and moves those panels; this
// part gives it the topics, their pages and the poses of the circle, and keeps the state of the
// Topics panel and the back bar of the popped-out page in step with it. A ring panel is made
// hidden, ahead of its use or at the first pop-out that needs it, and is never closed in a
// session. Every call on its panels is queued by the ring for the thread that owns the QarOS
// session; nothing here waits.

qar_ar_core::UrlPanelPlacement QarStreamingPanel::ringTopicsPlacement(SteadyTime now) const
{
  qar_ar_core::UrlPanelPlacement placement = topics_.placement;
  if (topics_.topics_read_pose.has_value() && now - topics_.topics_read_at < kPoseReadFresh) {
    placement.pose = *topics_.topics_read_pose;
  }
  return placement;
}

void QarStreamingPanel::tickPopOutRing(SteadyTime now)
{
  if (!topics_.buffer || !url_panel_factory_ || !web_panel_server_) {
    return;
  }
  if (!topics_.ring) {
    RingConfig config;
    config.policy = topics_.update;
    config.navigate_visible = topics_.ring_nav_visible;
    for (int slot = 0; slot < kRingPanels; ++slot) {
      config.common_names[static_cast<std::size_t>(slot)] =
        panelCommonName("topics-ring:" + std::to_string(slot + 1));
    }
    topics_.ring = std::make_unique<ArPopoutRing>(topicsPanelFactory(), config);
    topics_.ring_made_seen = 0;
    topics_.ring_reattached_seen = 0;
    topics_.ring_spare_wanted = false;
  }
  // The page that a spare shows until it is given a topic's: served once, for the whole run.
  if (topics_.update != WebPanelUpdate::InPlace && !topics_.ring_spare_url_given &&
    now >= topics_.spare_retry_at)
  {
    if (!topics_.spare_page) {
      qar_ui_model::UiModel model;
      model.root = qar_ui_model::widgets::panel(kRingSparePanelId, "Topic");
      model.root.add(qar_ui_model::widgets::label("rs_text", "Topic"));
      std::string error;
      topics_.spare_page = web_panel_server_->add_panel(model, &error);
      if (!topics_.spare_page) {
        topics_.spare_retry_at = now + std::chrono::seconds(5);
        appendLog(
          QString("AR PANELS: the page of the spare ring panels could not be served - %1; trying "
            "again every 5 s").arg(QString::fromStdString(error)));
      }
    }
    if (topics_.spare_page) {
      topics_.ring->set_spare_url(web_panel_server_->page_url(*topics_.spare_page));
      topics_.ring_spare_url_given = true;
    }
  }
  // The place the Topics panel was last read at (by a press on `Pop out`) is where it stands; until
  // then, and again after ten seconds, the place it was given.
  topics_.ring->set_topics_placement(ringTopicsPlacement(now));
  collectTopicsPoseReads(now);
  // The pop-outs lie on the left of the Topics panel as the head of the person who pressed `Pop
  // out` sees it, and while nobody has pressed (a restore) as the nearest head sees it: the same
  // head that the window shuffle is pushed away from.
  if (topics_.presser.has_value()) {
    topics_.ring->set_presser(topics_.presser->head, topics_.presser->who);
  } else {
    const qar_qt_streaming::seam::Vector3 at_topics{
      topics_.placement.pose.position.x, topics_.placement.pose.position.y,
      topics_.placement.pose.position.z};
    qar_qt_streaming::seam::Vector3 head{};
    double metres = 0.0;
    std::optional<QarVector3> viewer;
    if (nearestHead(at_topics, head, metres)) {
      viewer = QarVector3{head.x, head.y, head.z};
    }
    topics_.ring->set_viewer(viewer);
  }
  // The first spare is made when the Topics panel has its panel on show; the next right after one
  // was taken (the ring asks for it itself).
  if (!topics_.ring_spare_wanted && (topics_.buffer->visible(0) || topics_.buffer->visible(1))) {
    topics_.ring_spare_wanted = true;
    topics_.ring->want_spare(now);
  }
  servePopOuts(now);
  topics_.ring->tick(now, topics_.ring_motion);
  for (const std::string & line : topics_.ring->take_log()) {
    appendLog(QString::fromStdString(line));
  }
  foldRingCounters();
}

void QarStreamingPanel::foldBufferCounters()
{
  if (!topics_.buffer) {
    return;
  }
  const WebPanelCounters & counters = topics_.buffer->counters();
  if (counters.made == topics_.made_seen && counters.reattached == topics_.reattached_seen) {
    return;
  }
  web_panels_made_.topics += counters.made - topics_.made_seen;
  web_panels_made_.reattached += counters.reattached - topics_.reattached_seen;
  topics_.made_seen = counters.made;
  topics_.reattached_seen = counters.reattached;
  logWebPanelsMade();
}

void QarStreamingPanel::foldRingCounters()
{
  if (!topics_.ring) {
    return;
  }
  const WebPanelCounters & counters = topics_.ring->counters();
  if (counters.made == topics_.ring_made_seen &&
    counters.reattached == topics_.ring_reattached_seen)
  {
    return;
  }
  web_panels_made_.ring += counters.made - topics_.ring_made_seen;
  web_panels_made_.reattached += counters.reattached - topics_.ring_reattached_seen;
  topics_.ring_made_seen = counters.made;
  topics_.ring_reattached_seen = counters.reattached;
  logWebPanelsMade();
}

void QarStreamingPanel::releasePopOutRing()
{
  for (const TopicsHost::PendingPopOut & pending : topics_.pending_popouts) {
    answerPressLater(
      pending.origin_token, pending.client_id, pending.seq, false, "the QarOS session ended");
  }
  topics_.pending_popouts.clear();
  topics_.presser.reset();
  topics_.state.set_popout_pending(false);
  if (!topics_.ring) {
    return;
  }
  // Hidden and let go, so that the Hub keeps the panels by name. A tab that is popped out stays
  // so in the state: the ring that the next session makes is given it again.
  foldRingCounters();
  topics_.ring->detach_all();
  for (const std::string & line : topics_.ring->take_log()) {
    appendLog(QString::fromStdString(line));
  }
  topics_.ring.reset();
  topics_.ring_made_seen = 0;
  topics_.ring_reattached_seen = 0;
  topics_.ring_spare_wanted = false;
  topics_.ring_spare_url_given = false;
}

void QarStreamingPanel::answerPressLater(
  const std::string & origin_token, std::uint64_t client_id, std::uint64_t seq, bool ok,
  const std::string & text)
{
  if (!web_panel_server_) {
    return;
  }
  // The page is found again by its token: it may have been replaced since the press.
  if (const auto page = web_panel_server_->find_panel(origin_token)) {
    page->ack(client_id, seq, ok, text);
  }
}

QarPose QarStreamingPanel::ringSlotPose(int slot, bool log_raise)
{
  // Only the first slots have a circle slot (topics_.layout holds the Topics panel and those).
  const int clamped = std::clamp(slot, 0, kArRingPlaces - 1);
  const GroundedPose grounded = liftAboveGround(
    topics_.layout[static_cast<std::size_t>(clamped) + 1], topics_.placement.size.height_meters);
  if (log_raise) {
    logGroundRaise(QString("ring %1").arg(clamped + 1), grounded);
  }
  return grounded.pose;
}

std::optional<QarPose> QarStreamingPanel::keptPlaceOfSlot(int slot, bool log_raise)
{
  if (slot < 0 || slot >= kArRingPlaces ||
    !saved_places_[static_cast<std::size_t>(slot) + 1].has_value())
  {
    return std::nullopt;
  }
  return ringSlotPose(slot, log_raise);
}

bool QarStreamingPanel::popOutIsPending(const std::string & content_id) const
{
  return std::any_of(
    topics_.pending_popouts.begin(), topics_.pending_popouts.end(),
    [&content_id](const TopicsHost::PendingPopOut & pending) {
      return pending.content_id == content_id;
    });
}

bool QarStreamingPanel::popOutSlotIsPending(int slot) const
{
  return std::any_of(
    topics_.pending_popouts.begin(), topics_.pending_popouts.end(),
    [slot](const TopicsHost::PendingPopOut & pending) {return pending.slot == slot;});
}

bool QarStreamingPanel::ensureTfPopOutPage(std::string & url, std::string & why)
{
  if (!web_panel_server_ || !web_panel_server_->is_running()) {
    why = "the page server is not running";
    return false;
  }
  if (!topics_.tf_page) {
    // The TF section as a page of its own: the back bar, then the section with the paths of the
    // composed page, so that one document feeds both.
    qar_ui_model::UiModel model;
    model.root = qar_ui_model::widgets::panel(kTfPopOutPanelId, ar_topics::kTextTf);
    model.root.add(make_tf_section());
    model.initial_data = make_tf_initial_document();
    std::string error;
    std::shared_ptr<qar_web_panels::PanelSession> session =
      web_panel_server_->add_panel(with_popout_back_bar(model), &error);
    if (!session) {
      why = "the page of the TF tree could not be served: " + error;
      return false;
    }
    session->set_control_sink(this);
    connect(
      session.get(), &qar_web_panels::PanelSession::client_count_changed, this,
      [this, viewers = ViewerRise{}](std::size_t count) mutable {
        if (viewers.update(count)) {
          onPopOutPageConnected(ar_topics::kTfContentId);
        }
      });
    // What the section holds now: the page takes the changes that follow.
    std::vector<qar_ui_model::PatchEntry> patch;
    for (const qar_ui_model::UiObjectEntry & entry : topics_.tf_view.full_document().entries()) {
      patch.push_back({entry.key, entry.value});
    }
    if (!patch.empty() && !session->publish(std::move(patch), &error)) {
      appendLog(
        QString("AR TOPICS: the page of the popped-out TF tree could not be filled - %1")
        .arg(QString::fromStdString(error)));
    }
    topics_.tf_page = std::move(session);
  }
  url = web_panel_server_->page_url(*topics_.tf_page);
  return true;
}

void QarStreamingPanel::setPopOutBar(const std::string & content_id, bool shown)
{
  // Written to the page of the tab itself, never to the composed page: the bar belongs to the page
  // that a ring panel shows.
  std::shared_ptr<qar_web_panels::PanelSession> session;
  std::string name;
  if (content_id == ar_topics::kTfContentId) {
    session = topics_.tf_page;
    name = ar_topics::kTextTf;
  } else if (const ArToolPanel * tool = findArToolByContent(content_id)) {
    session = tool->session;
    name = tool->entity.name;
  }
  if (!session) {
    return;
  }
  if (shown) {
    session->set_value(
      ar_topics::kPathPopOutName, qar_ui_model::UiValue(cut_left(name, kPopOutNameChars)));
  }
  session->set_value(ar_topics::kPathPopOutShow, qar_ui_model::UiValue(shown));
}

PopOutResult QarStreamingPanel::startPopOut(
  const std::string & content_id, int slot, SteadyTime now, bool restore, std::string & why)
{
  why.clear();
  // A refusal before the ring is asked gives the place the press reserved back.
  const auto refuse = [this, &content_id, &why](const std::string & text) {
      why = text;
      if (topics_.ring) {
        topics_.ring->cancel_reservation(content_id);
      }
      return PopOutResult::Refused;
    };
  const TopicsTab * tab = topics_.state.find(content_id);
  if (tab == nullptr) {
    return refuse("no such topic");
  }
  if (!topics_.ring || !web_panel_server_) {
    return refuse(kRefusalPopOutNotReady);
  }
  const std::string name = tab->name;
  std::string url;
  if (tab->is_tf) {
    if (!ensureTfPopOutPage(url, why)) {
      return refuse(why);
    }
  } else {
    const ArToolPanel * tool = findArToolByContent(content_id);
    if (tool == nullptr || !tool->session) {
      return refuse("this tool has been removed");
    }
    url = web_panel_server_->page_url(*tool->session);
  }
  // A place that the configuration holds for the slot is kept; every other pop-out is placed by
  // the ring, left of the left-most panel on show and of the places reserved for earlier presses.
  // (A start that is asked again every tick does not log: the raise is logged once, at the start.)
  const std::optional<QarPose> kept = keptPlaceOfSlot(slot, false);
  qar_ar_core::UrlPanelPlacement from = topics_.placement;
  if (topics_.topics_read_pose.has_value() && now - topics_.topics_read_at < kPoseReadFresh) {
    from.pose = *topics_.topics_read_pose;  // the panel moves out of where it stands
  }
  if (restore && kept.has_value()) {
    from.pose = *kept;  // the panel appears where it belongs: no motion to see
  }
  // A restore (nobody pressed) has no 3 s refusal: the ring waits for its panel up to its own
  // bound.
  const PopOutResult result = topics_.ring->pop_out(
    slot, content_id, url, name, from, kept, now, why, restore);
  if (result != PopOutResult::Started) {
    return result;
  }
  if (kept.has_value()) {
    keptPlaceOfSlot(slot, true);  // the same pose again, to log its ground raise once
  }
  if (!restore) {
    std::string state_why;
    if (topics_.state.pop_out(content_id, state_why, slot) < 0) {
      topics_.ring->remove(content_id, now);
      why = state_why;
      return PopOutResult::Refused;
    }
  }
  topics_.ring_started_at[static_cast<std::size_t>(slot)] = now;
  setPopOutBar(content_id, true);
  ar_control_dirty_ = true;
  refreshExposureList();
  return PopOutResult::Started;
}

void QarStreamingPanel::handlePopOutPress(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event)
{
  const SteadyTime now = std::chrono::steady_clock::now();
  const auto refuse = [this, &session, &event](const std::string & text) {
      session.ack(event, false, text);
      appendLog(QString("AR TOPICS: refused 'tp_popout' - %1").arg(QString::fromStdString(text)));
    };
  const std::string content_id = topics_.state.active();
  const TopicsTab * tab = topics_.state.find(content_id);
  if (tab == nullptr) {
    refuse("no topic is on show");
    return;
  }
  // A burst of presses is allowed: every topic has its own slot and its own reserved place. The
  // same topic twice is one press too many.
  if (popOutIsPending(content_id)) {
    refuse("This topic is opening: wait a moment");
    return;
  }
  if (!topics_.ring) {
    refuse(kRefusalPopOutNotReady);
    return;
  }
  // A hidden spare first, else the lowest slot that is free (its panel is made by the next tick,
  // and the press asks again). A slot that neither the state nor the ring holds, and that no
  // earlier press waits for, is free; a panel that is still on its way back is not.
  const int slot = topics_.ring->pick_slot(
    [this](int candidate) {
      return topics_.state.ring_content(candidate).empty() && !popOutSlotIsPending(candidate);
    });
  if (slot < 0) {
    refuse(
      topics_.state.popped_count() + topics_.pending_popouts.size() >=
      static_cast<std::size_t>(kRingPanels)
      ? std::string(ar_topics::kRefusalRingFull)
      : std::string("A pop-out panel is still returning: press again"));
    return;
  }
  const std::string name = tab->name;
  // The pop-out stands left of the left-most panel as the person who pressed sees it, facing that
  // person: who pressed is found now. Its place is reserved now, before anything is waited for, so
  // that the next press stands beside it, even before its panel is on show.
  choosePopOutPresser();
  topics_.ring->set_topics_placement(ringTopicsPlacement(now));
  topics_.ring->reserve_place(content_id, keptPlaceOfSlot(slot, false), now);
  // The places of the panels it is placed by are read back first (up to 500 ms; the places the host
  // set stand when a read does not come). The reads of an earlier press of a burst are used while
  // they are open or fresh. When the reads end, servePopOuts() reserves the places of the waiting
  // presses again from what was read.
  bool reading = topics_.pose_reads_open > 0 && now < topics_.reads_until;
  if (!reading && now - topics_.reads_asked_at >= kPoseReadReuse && requestPopOutPoseReads() > 0) {
    topics_.reads_asked_at = now;
    topics_.reads_until = now + kPoseReadWait;
    reading = true;
  }
  const auto wait_for_it = [&](bool reads) {
      TopicsHost::PendingPopOut pending;
      pending.content_id = content_id;
      pending.slot = slot;
      pending.origin_token = session.token();
      pending.client_id = event.client_id;
      pending.seq = event.seq;
      pending.reading = reads;
      pending.reads_until = topics_.reads_until;
      topics_.pending_popouts.push_back(pending);
      topics_.state.set_popout_pending(true);
      publishTopicsChrome(false);
    };
  if (reading) {
    wait_for_it(true);
    appendLog(
      QString("AR POP-OUT: pressed on %1 (%2): slot %3, place reserved (%4 reserved), reading the "
        "places of the panels first (at most 500 ms)")
      .arg(QString::fromStdString(content_id), QString::fromStdString(name)).arg(slot + 1)
      .arg(static_cast<qulonglong>(topics_.ring->reserved_count())));
    return;
  }
  std::string why;
  const PopOutResult result = startPopOut(content_id, slot, now, false, why);
  switch (result) {
    case PopOutResult::Started:
      if (topics_.pending_popouts.empty()) {
        topics_.presser.reset();
      }
      appendLog(
        QString("AR POP-OUT: pressed on %1 (%2): slot %3")
        .arg(QString::fromStdString(content_id), QString::fromStdString(name)).arg(slot + 1));
      publishTopicsChrome(true);
      session.ack(event, true, "popped out");
      return;
    case PopOutResult::NotReady:
      // The press is answered when the panel takes the topic, or after 3 s: the button reads
      // `Opening ...` meanwhile, and the place stays reserved.
      wait_for_it(false);
      appendLog(
        QString("AR POP-OUT: pressed on %1 (%2): the panel of slot %3 is not made yet, asked "
          "again at every tick")
        .arg(QString::fromStdString(content_id), QString::fromStdString(name)).arg(slot + 1));
      return;
    case PopOutResult::Refused:
      break;
  }
  topics_.ring->cancel_reservation(content_id);
  if (topics_.pending_popouts.empty()) {
    topics_.presser.reset();
  }
  refuse(why);
}

void QarStreamingPanel::handlePopOutBack(
  const std::string & content_id, qar_web_panels::PanelSession & session,
  const qar_web_panels::PanelControlEvent & event)
{
  const TopicsTab * tab = content_id.empty() ? nullptr : topics_.state.find(content_id);
  if (tab == nullptr || tab->ring_slot < 0) {
    session.ack(event, false, "this topic is not popped out");
    appendLog(QString("AR TOPICS: refused 'tp_back' - this topic is not popped out"));
    return;
  }
  returnPopOut(content_id, std::chrono::steady_clock::now());
  publishTopicsChrome(true);
  session.ack(event, true, "back");
}

void QarStreamingPanel::returnPopOut(const std::string & content_id, SteadyTime now)
{
  const TopicsTab * tab = content_id.empty() ? nullptr : topics_.state.find(content_id);
  if (tab == nullptr || tab->ring_slot < 0) {
    return;
  }
  // The tab is in the strip at once, as the active tab; the panel moves back to the Topics panel
  // and is hidden. The Topics panel is shown if it was hidden.
  topics_.state.back(content_id);
  if (topics_.ring) {
    topics_.ring->back(content_id, topics_.placement.pose, now);
  }
  setPopOutBar(content_id, false);
  if (!topics_.shown) {
    wantTopicsPanel(true);
  }
  ar_control_dirty_ = true;
  refreshExposureList();
}

void QarStreamingPanel::dropPopOut(const std::string & content_id, SteadyTime now)
{
  if (content_id.empty()) {
    return;
  }
  if (topics_.ring) {
    topics_.ring->remove(content_id, now);  // nothing when the ring does not hold the tab
  }
  const TopicsTab * tab = topics_.state.find(content_id);
  if (tab != nullptr && tab->ring_slot >= 0) {
    setPopOutBar(content_id, false);
  }
}

void QarStreamingPanel::onPopOutPageConnected(const std::string & content_id)
{
  if (topics_.ring && !content_id.empty()) {
    topics_.ring->on_page_connected(content_id, std::chrono::steady_clock::now());
  }
}

void QarStreamingPanel::servePopOuts(SteadyTime now)
{
  // 1. The presses that wait: for the pose reads, or for their panel. They start in the order of
  //    the presses; each has its place reserved and its slot, so none depends on another.
  if (!topics_.pending_popouts.empty()) {
    const bool reads_open = topics_.pose_reads_open > 0 && now < topics_.reads_until;
    // The first tick after the reads that the presses asked for are over: the places that were
    // reserved at the presses were worked out from the poses known then. A Topics panel or a
    // pop-out that the person moved is read back by now (collectTopicsPoseReads() ran earlier in
    // this tick), so every waiting press gives its place up and reserves it again, in the order of
    // the presses, from the poses that were read.
    const bool reads_ended = !reads_open && std::any_of(
      topics_.pending_popouts.begin(), topics_.pending_popouts.end(),
      [](const TopicsHost::PendingPopOut & pending) {return pending.reading;});
    if (reads_ended) {
      topics_.ring->set_topics_placement(ringTopicsPlacement(now));
      for (const TopicsHost::PendingPopOut & pending : topics_.pending_popouts) {
        topics_.ring->cancel_reservation(pending.content_id);
      }
      std::size_t reserved_again = 0;
      for (const TopicsHost::PendingPopOut & pending : topics_.pending_popouts) {
        const TopicsTab * tab = topics_.state.find(pending.content_id);
        if (tab != nullptr && !tab->hidden && tab->ring_slot < 0 &&
          topics_.ring->reserve_place(
            pending.content_id, keptPlaceOfSlot(pending.slot, false), now))
        {
          ++reserved_again;
        }
      }
      appendLog(
        QString("AR POP-OUT: the places of the panels were read: %1 waiting press(es) reserved "
          "their places again").arg(static_cast<qulonglong>(reserved_again)));
    }
    std::vector<TopicsHost::PendingPopOut> waiting;
    for (TopicsHost::PendingPopOut pending : topics_.pending_popouts) {
      const TopicsTab * tab = topics_.state.find(pending.content_id);
      bool done = false;
      bool ok = false;
      std::string text;
      if (tab == nullptr || tab->hidden || tab->ring_slot >= 0) {
        done = true;
        text = "the topic has left the Topics panel";
        topics_.ring->cancel_reservation(pending.content_id);
      } else if (pending.reading && reads_open) {
        // The places of the panels are being read back: the press waits for them, 500 ms at most.
      } else {
        pending.reading = false;
        const PopOutResult result = startPopOut(pending.content_id, pending.slot, now, false, text);
        done = result != PopOutResult::NotReady;
        ok = result == PopOutResult::Started;
        if (ok) {
          text = "popped out";
        }
      }
      if (!done) {
        waiting.push_back(pending);
        continue;
      }
      answerPressLater(pending.origin_token, pending.client_id, pending.seq, ok, text);
      if (!ok) {
        appendLog(QString("AR TOPICS: refused 'tp_popout' - %1").arg(QString::fromStdString(text)));
      }
    }
    topics_.pending_popouts = std::move(waiting);
    if (topics_.pending_popouts.empty()) {
      topics_.presser.reset();
      topics_.state.set_popout_pending(false);
    }
  }
  // 2. A tab that is popped out in the state and that the ring does not hold: a restore, or a ring
  //    that was made again after the session was joined again. It is placed at its slot; its panel
  //    may take long (the ring makes one at a time), so it waits up to kRestoreWait, not 3 s.
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const std::string content_id = topics_.state.ring_content(slot);
    if (content_id.empty() || topics_.ring->slot_of(content_id) >= 0) {
      continue;
    }
    // The pop-outs of a restore come one a second, a calm pace on purpose.
    if (restore_popouts_open_ && now < restore_popout_at_) {
      break;
    }
    std::string why;
    const PopOutResult result = startPopOut(content_id, slot, now, true, why);
    if (result == PopOutResult::Started && restore_popouts_open_) {
      restore_popout_at_ = now + kRestorePopOutSpacing;
    }
    if (result == PopOutResult::Refused) {
      appendLog(
        QString("AR POP-OUT: %1 could not be popped out into slot %2 - %3; its tab is back in the "
          "strip")
        .arg(QString::fromStdString(content_id)).arg(slot + 1).arg(QString::fromStdString(why)));
      returnPopOut(content_id, now);
    } else if (result == PopOutResult::NotReady) {
      break;  // the panels are made one at a time: the next tab waits for this one
    }
  }
  // 3. A panel that was to be made at the press, or that a restore waited for, and could not be.
  for (const std::string & content_id : topics_.ring->take_failed()) {
    appendLog(
      QString("AR POP-OUT: %1 got no panel; its tab is back in the strip")
      .arg(QString::fromStdString(content_id)));
    returnPopOut(content_id, now);
  }
}

// ---------------------------------------------------------------------------
// Hiding panels in AR instead of closing them
// ---------------------------------------------------------------------------
bool QarStreamingPanel::arVisibilityHides() const
{
  return setting_text(effective_settings_, settings_key::kArVisibility) != "close";
}

bool QarStreamingPanel::requestPanelVisibility(const std::string & key, bool visible)
{
  if (!panel_manager_) {
    return false;
  }
  // Only records the request on the stream: the manager's next tick makes the QarOS call.
  const seam::Result result = panel_manager_->set_panel_ar_visible(key, visible);
  if (!result.ok()) {
    appendLog(
      QString("AR VISIBILITY: could not ask for '%1' to be %2: %3")
      .arg(
        QString::fromStdString(key),
        visible ? QStringLiteral("shown") : QStringLiteral("hidden"),
        QString::fromStdString(result.message)));
    return false;
  }
  VisibilityRequest request;
  request.visible = visible;
  request.since = std::chrono::steady_clock::now();
  const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
  if (const auto * panel = findPanelDiagnostics(snapshot, key)) {
    request.changes_seen = panel->visibility_changes;
    request.failures_seen = panel->visibility_failures;
  }
  visibility_requests_[key] = request;
  ar_control_dirty_ = true;
  return true;
}

QString QarStreamingPanel::streamableTitle(const std::string & key)
{
  const QString wanted = QString::fromStdString(key);
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    if (entry.key == wanted) {
      return entry.title;
    }
  }
  return wanted;
}

void QarStreamingPanel::checkVisibilityOutcomes()
{
  if (visibility_requests_.empty() || !panel_manager_) {
    return;
  }
  // The answer is there one tick after the request; a request that has to wait (the panel has
  // no QarOS sender yet) must not make this copy the manager's diagnostics on every tick.
  const SteadyTime now = std::chrono::steady_clock::now();
  if (visibility_checked_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - visibility_checked_).count() < 0.02)
  {
    return;
  }
  visibility_checked_ = now;
  struct Failure
  {
    std::string key;
    bool visible = true;
    std::string reason;
  };
  std::vector<Failure> failures;
  std::vector<std::string> settled;
  const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
  for (const auto & [key, request] : visibility_requests_) {
    const seam::PanelStreamDiagnostics * panel = findPanelDiagnostics(snapshot, key);
    if (panel == nullptr) {
      settled.push_back(key);  // the panel is gone: nothing left to judge
    } else if (std::chrono::duration<double>(now - request.since).count() > 30.0 &&
      panel->visibility_failures <= request.failures_seen &&
      panel->visibility_changes <= request.changes_seen)
    {
      appendLog(
        QString("AR VISIBILITY: '%1' was asked to be %2 and the manager has not carried it out "
          "in 30 s; the request is dropped")
        .arg(
          QString::fromStdString(key),
          request.visible ? QStringLiteral("shown") : QStringLiteral("hidden")));
      settled.push_back(key);
    } else if (panel->visibility_failures > request.failures_seen) {
      failures.push_back(Failure{key, request.visible, panel->last_visibility_error});
      settled.push_back(key);
    } else if (panel->visibility_changes > request.changes_seen) {
      appendLog(
        request.visible
        ? QString("AR VISIBILITY: '%1' shown again in AR (no new QarOS panel)")
          .arg(QString::fromStdString(key))
        : QString("AR VISIBILITY: '%1' hidden in AR; its QarOS panel and video sender are kept")
          .arg(QString::fromStdString(key)));
      settled.push_back(key);
    } else if (panel->ar_hidden == !request.visible &&
      !(request.visible && panel->ar_panel_closed))
    {
      settled.push_back(key);  // already in that state: the manager asked QarOS for nothing
    }
  }
  for (const std::string & key : settled) {
    visibility_requests_.erase(key);
  }
  if (!settled.empty()) {
    ar_control_dirty_ = true;
  }

  // A hide or show that QarOS refused. While hiding is the way of the switch nothing is closed and
  // nothing is made again (closing a QarOS panel mid-session crashed the desktop Visualizer): the
  // panel stays as it is and the failure is reported. With closing as the way of the switch it
  // falls back to the close setting: a panel that cannot be hidden is closed, and one that cannot
  // be shown is made again (except in close mode notice, where a close keeps the QarOS panel and
  // the panel is left as it is).
  for (const Failure & failure : failures) {
    const QString key = QString::fromStdString(failure.key);
    const QString title = streamableTitle(failure.key);
    const QString reason = failure.reason.empty()
      ? QStringLiteral("QarOS refused the request") : QString::fromStdString(failure.reason);
    bool done = false;
    if (arVisibilityHides()) {
      if (!failure.visible) {
        appendLog(
          QString("AR VISIBILITY: set_state(HIDDEN) failed for '%1': %2 - left visible (hiding "
            "is the way of the switch: nothing is closed)").arg(key, reason));
        setLastError(
          QString("AR panel: could not hide '%1' in AR (%2); it stays visible.")
          .arg(title, reason));
      } else {
        appendLog(
          QString("AR VISIBILITY: set_state(VISIBLE) failed for '%1': %2 - left as it is (hiding "
            "is the way of the switch: no panel is closed or made again)").arg(key, reason));
        setLastError(
          QString("AR panel: could not show '%1' again (%2); it was not re-created.")
          .arg(title, reason));
      }
    } else if (!failure.visible) {
      appendLog(
        QString("AR VISIBILITY: set_state(HIDDEN) failed for '%1': %2 - closed it instead "
          "(close mode %3)")
        .arg(
          key, reason,
          QString::fromLatin1(qar_qt_streaming::to_string(panel_manager_->close_mode()))));
      done = closeStreamedPanel(
        failure.key, "could not be hidden in AR",
        "Streaming of this window was stopped because it could not be hidden in AR.");
      setLastError(
        QString("AR panel: could not hide '%1' in AR (%2); it was closed instead.")
        .arg(title, reason));
    } else if (panel_manager_->close_mode() != qar_qt_streaming::PanelCloseMode::Destroy) {
      // In close mode notice (and park, which hiding selects) a close keeps the QarOS panel, so
      // closing the panel and starting it again would find the very panel that QarOS would not
      // show. The panel is left as it is, and the page is told so.
      const QString mode =
        QString::fromLatin1(qar_qt_streaming::to_string(panel_manager_->close_mode()));
      appendLog(
        QString("AR VISIBILITY: set_state(VISIBLE) failed for '%1': %2 - left as it is "
          "(close mode %3 keeps the QarOS panel)")
        .arg(key, reason, mode));
      setLastError(
        QString("AR panel: could not show '%1' again (%2); close mode %3 keeps the panel, "
          "so it was left as it is.")
        .arg(title, reason, mode));
    } else {
      // Destroy mode: the panel is closed and started again, which makes a new QarOS panel. A
      // close that is asked for while a pointer is being delivered into the panel is queued by
      // the manager: the panel is then still there, and starting it would only find it streaming.
      // So "re-created" is only said of a panel that was closed and then started again.
      QString outcome;
      QString consequence;
      const bool closed = closeStreamedPanel(
        failure.key, "could not be shown again in AR",
        "Streaming of this window was stopped because it could not be shown again in AR.");
      if (closed && !panel_manager_->has_panel(failure.key)) {
        done = streamPanelByKey(key);
        if (done) {
          outcome = QStringLiteral("re-created it");
          consequence = QStringLiteral(
            "it was re-created, which has crashed the desktop Visualizer before.");
        } else {
          outcome = QStringLiteral("closed it, but starting it again failed");
          consequence = QStringLiteral("it was closed, but starting it again failed.");
        }
      } else if (closed) {
        outcome = QStringLiteral("not re-created: its close is still under way");
        consequence = QStringLiteral("its close is still under way, so it was not re-created.");
      } else {
        outcome = QStringLiteral("not re-created: it could not be closed");
        consequence = QStringLiteral("it could not be closed, so it was not re-created.");
      }
      appendLog(
        QString("AR VISIBILITY: set_state(VISIBLE) failed for '%1': %2 - %3")
        .arg(key, reason, outcome));
      setLastError(
        QString("AR panel: could not show '%1' again (%2); %3").arg(title, reason, consequence));
    }
    if (!done) {
      // The page may still show the switch the way the operator turned it.
      for (PendingToggle & toggle : control_toggles_) {
        if (toggle.key == failure.key) {
          toggle.failed = true;
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Control events of the page
// ---------------------------------------------------------------------------
void QarStreamingPanel::refuseArControl(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event,
  const std::string & error)
{
  session.ack(event, false, error);
  // The AR tools log their refusals under another prefix; this panel has one of its own, so that
  // a refusal of the control panel is not read as a refusal of an AR tool.
  appendLog(
    QString("AR CONTROL PANEL: refused '%1' - %2")
    .arg(
      QString::fromStdString(printableText(event.control.control)),
      QString::fromStdString(error)));
  ArControlPage * const page = controlPageOf(session, nullptr);
  if (page == nullptr) {
    return;
  }
  // The page that sent the event says why, as its notice, for a few seconds.
  constexpr std::chrono::seconds kRefusalShown(6);
  page->refusal = error;
  page->refusal_until = std::chrono::steady_clock::now() + kRefusalShown;
  ar_control_dirty_ = true;
  // The page writes the value it was given into its own copy of the data before it asks, so a
  // refused switch would go on showing the new value. The whole document says what is true.
  const std::vector<qar_ui_model::PatchEntry> truth = page->state.resync_patch();
  if (!truth.empty()) {
    session.publish(truth);
  }
}

void QarStreamingPanel::acceptArControl(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event,
  const std::string & text, bool as_answer)
{
  session.ack(event, true, text);
  appendLog(
    QString("AR CONTROL PANEL: '%1' - %2")
    .arg(
      QString::fromStdString(printableText(event.control.control)),
      QString::fromStdString(text)));
  if (as_answer) {
    // Only the page that sent the command is answered.
    constexpr std::chrono::seconds kAnswerShown(6);
    if (ArControlPage * const page = controlPageOf(session, nullptr)) {
      page->answer = text;
      page->answer_until = std::chrono::steady_clock::now() + kAnswerShown;
    }
  }
  ar_control_dirty_ = true;
}

bool QarStreamingPanel::setPickModeFromControl(ArPickMode mode)
{
  // InitialPose publishes to /initialpose the way RViz's 2D Pose Estimate does: the controller
  // builds the PoseWithCovarianceStamped of the pick and the topic choice holds the options.
  const SpatialMode wanted = spatialModeOf(mode);
  const int index = spatial_mode_combo_->findData(static_cast<int>(wanted));
  if (index < 0) {
    return false;
  }
  // Through the desktop's own combo: onSpatialModeChanged() arms the controller, and the combo
  // and the controller stay one. The flag only adds the origin to its log line.
  spatial_mode_from_control_ = true;
  spatial_mode_combo_->setCurrentIndex(index);
  spatial_mode_from_control_ = false;
  return true;
}

void QarStreamingPanel::onArControlEvent(
  qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event)
{
  const ControlPanelRouting routing = route_control_panel_event(event.control);
  if (!routing.ok) {
    refuseArControl(session, event, routing.error);
    return;
  }
  const ControlPanelCommand & command = routing.command;
  const bool has_session = qar_factory_ && qar_factory_->ready();
  ArControlPage * const page_of_event = controlPageOf(session, nullptr);
  if (page_of_event == nullptr) {
    session.ack(event, false, "this page is not served");
    return;
  }
  ArControlPage & page = *page_of_event;
  std::string page_key;
  controlPageOf(session, &page_key);
  const SteadyTime now = std::chrono::steady_clock::now();
  const ConnectionState connection = controlConnectionState();

  // The words of a pick mode in an answer.
  const auto pick_words = [](ArPickMode mode) {
      return mode == ArPickMode::Point ? "Point armed"
             : mode == ArPickMode::NavGoal ? "Nav goal armed"
             : mode == ArPickMode::InitialPose ? "Pose estimate armed" : "picking off";
    };
  // A press on a slot whose content changed in the last half second was aimed at the old content.
  const auto list_changed = [&](ControlList list, std::size_t slot) {
      return page.state.slot_changed_within(list, slot, now);
    };
  // Why the commands that need a QarOS session cannot run now; empty = they can.
  const auto session_refusal = [&]() -> std::string {
      if (connection == ConnectionState::Connecting) {
        return ar_control::kRefusalNotConnectedYet;
      }
      if (connection == ConnectionState::HubLost) {
        return ar_control::kRefusalHubLost;
      }
      return std::string();
    };

  // A command that only moves the view of this page: the plugin holds the view, and the next
  // publish writes it into the document of this page alone.
  if (is_view_command(command)) {
    if (command.kind == ControlPanelCommandKind::OpenTool &&
      list_changed(ControlList::Tools, command.slot))
    {
      refuseArControl(session, event, ar_control::kRefusalListChanged);
      return;
    }
    if (command.kind == ControlPanelCommandKind::OpenGroup &&
      list_changed(command.from_list ? ControlList::Entries : ControlList::Groups, command.slot))
    {
      refuseArControl(session, event, ar_control::kRefusalListChanged);
      return;
    }
    // The lists are judged as the snapshot of the last publish and the topics of this view held.
    ControlPanelSnapshot snapshot = ar_control_base_valid_ ? ar_control_base_ :
      controlPanelSnapshot();
    fillViewEntries(snapshot, page.view);
    const bool topics_were_shown = page.view.tab == ControlTab::Topics;
    std::string why;
    if (!apply_view_command(command, snapshot, page.view, why)) {
      refuseArControl(session, event, why.empty() ? std::string("nothing to do") : why);
      return;
    }
    if (!topics_were_shown && page.view.tab == ControlTab::Topics) {
      topic_census_due_ = true;
    }
    noteControlViewSeeds(page.view);
    acceptArControl(session, event, viewCommandWords(command, page.view), false);
    return;
  }

  switch (command.kind) {
    case ControlPanelCommandKind::SetPickMode: {
      if (!setPickModeFromControl(command.pick_mode)) {
        refuseArControl(session, event, "the pick mode is not in the desktop's list");
        return;
      }
      acceptArControl(session, event, pick_words(command.pick_mode));
      return;
    }

    case ControlPanelCommandKind::ArmTool: {
      // The pick mode of the tool that is open on this page.
      ArPickMode mode = ArPickMode::Off;
      if (!pick_mode_for_tool(page.view.open_tool, mode)) {
        refuseArControl(session, event, "no tool with controls is open");
        return;
      }
      if (!command.on) {
        // Off disarms this tool's mode; a mode that another tool armed is left as it is.
        SpatialMode armed = SpatialMode::Off;
        if (mode == ArPickMode::Point) {
          armed = SpatialMode::Point;
        } else if (mode == ArPickMode::NavGoal) {
          armed = SpatialMode::NavGoal;
        } else if (mode == ArPickMode::InitialPose) {
          armed = SpatialMode::InitialPose;
        }
        if (spatial_.mode() == armed && !setPickModeFromControl(ArPickMode::Off)) {
          refuseArControl(session, event, "the pick mode is not in the desktop's list");
          return;
        }
        acceptArControl(session, event, "picking off");
        return;
      }
      // Arming another tool ends the armed mode and drops a pick that waits: refused first, as the
      // topic switches of the page refuse it.
      PickTopicSwitchFacts arm_facts;
      arm_facts.tool_mode = mode;
      const SpatialInteractionStatus arm_live = spatial_.status();
      arm_facts.armed_mode = arPickModeOf(arm_live.mode);
      arm_facts.armed_other = arm_live.mode == SpatialMode::Area;
      arm_facts.pick_pending = arm_live.has_pending;
      const std::string waiting = pick_arm_refusal(arm_facts);
      if (!waiting.empty()) {
        refuseArControl(session, event, waiting);
        return;
      }
      // Arming needs the 3D picture: gestures come from QarOS.
      if (connection == ConnectionState::Paused) {
        refuseArControl(session, event, ar_control::kRefusalPaused);
        return;
      }
      const std::string reason = session_refusal();
      if (!reason.empty()) {
        refuseArControl(session, event, reason);
        return;
      }
      if (!setPickModeFromControl(mode)) {
        refuseArControl(session, event, "the pick mode is not in the desktop's list");
        return;
      }
      acceptArControl(session, event, pick_words(mode));
      return;
    }

    case ControlPanelCommandKind::ConfirmPick: {
      if (!spatial_.has_pending()) {
        refuseArControl(session, event, ar_control::kRefusalNoPickWaiting);
        return;
      }
      std::string topic;
      const QString error = confirmSpatialPick(&topic);
      if (!error.isEmpty()) {
        refuseArControl(session, event, error.toStdString());
        return;
      }
      acceptArControl(session, event, "published to " + topic);
      return;
    }

    case ControlPanelCommandKind::CancelPick: {
      const SpatialInteractionStatus pick = spatial_.status();
      if (!pick.has_pending && pick.state == qar_ar_core::PickState::Idle && pick.error.empty()) {
        acceptArControl(session, event, "nothing to cancel");
        return;
      }
      onSpatialCancel();
      acceptArControl(session, event, "pick dropped");
      return;
    }

    case ControlPanelCommandKind::SetPanelOn: {
      if (list_changed(ControlList::Panels, command.slot)) {
        refuseArControl(session, event, ar_control::kRefusalListChanged);
        return;
      }
      const std::string key = page.state.panel_key(command.slot);
      if (key.empty()) {
        refuseArControl(session, event, "no panel in this slot");
        return;
      }
      const std::string title = page.state.panel_title(command.slot);
      PanelArState state = PanelArState::Off;
      if (panel_manager_) {
        const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
        state = arStateOf(findPanelDiagnostics(snapshot, key));
      }
      if (command.on) {
        if (panel_state_is_on(state)) {
          acceptArControl(session, event, title + " is already on");
          return;
        }
        const std::string reason = session_refusal();
        if (!reason.empty()) {
          refuseArControl(session, event, reason);
          return;
        }
        if (!has_session) {
          refuseArControl(session, event, "connect to QarOS first");
          return;
        }
      } else if (!panel_state_is_on(state)) {
        acceptArControl(session, event, title + " is already off");
        return;
      }
      // The change is carried out by the next render tick; the outcome reaches the page as its
      // state, and a failure as its last error.
      QueuedControlCommand queued;
      queued.kind = ControlPanelCommandKind::SetPanelOn;
      queued.key = key;
      queued.title = title;
      queued.on = command.on;
      control_commands_.push_back(queued);
      const bool shows = state == PanelArState::Hidden ||
        (state == PanelArState::ClosedInAr && arVisibilityHides()) ||
        (panel_manager_ && panel_manager_->is_parked(key));
      acceptArControl(
        session, event,
        (command.on ? (shows ? "showing " : "starting ")
         : (arVisibilityHides() ? "hiding " : "stopping ")) + title);
      return;
    }

    case ControlPanelCommandKind::SetTfOn: {
      const std::string reason = session_refusal();
      if (!reason.empty()) {
        refuseArControl(session, event, reason);
        return;
      }
      const bool on_now = topics_.state.find(ar_topics::kTfContentId) != nullptr;
      if (command.on == on_now) {
        acceptArControl(
          session, event, command.on ? "The TF tree is already in Topics" : "The TF tree is off");
        return;
      }
      if (command.on && topics_.state.count() >= ar_topics::kMaxTopics) {
        refuseArControl(session, event, ar_topics::kRefusalFull);
        return;
      }
      QueuedControlCommand queued;
      queued.kind = ControlPanelCommandKind::SetTfOn;
      queued.on = command.on;
      queued.page_key = page_key;
      control_commands_.push_back(queued);
      acceptArControl(
        session, event, command.on ? "adding the TF tree" : "removing the TF tree", false);
      return;
    }

    case ControlPanelCommandKind::SetTopicsPanelShown: {
      const std::string reason = session_refusal();
      if (!reason.empty()) {
        refuseArControl(session, event, reason);
        return;
      }
      QueuedControlCommand queued;
      queued.kind = ControlPanelCommandKind::SetTopicsPanelShown;
      queued.on = command.on;
      queued.page_key = page_key;
      control_commands_.push_back(queued);
      acceptArControl(
        session, event, command.on ? "showing the Topics panel" : "hiding the Topics panel",
        false);
      return;
    }

    case ControlPanelCommandKind::SetTopicOn: {
      if (list_changed(ControlList::Entries, command.slot)) {
        refuseArControl(session, event, ar_control::kRefusalListChanged);
        return;
      }
      const std::string name = page.state.entry_key(command.slot);
      if (name.empty()) {
        refuseArControl(session, event, "no topic in this slot");
        return;
      }
      const std::string reason = session_refusal();
      if (!reason.empty()) {
        refuseArControl(session, event, reason);
        return;
      }
      const RosEntityKind kinds[] = {RosEntityKind::Topic, RosEntityKind::Service,
        RosEntityKind::Action};
      const ExposedEntity * chosen = nullptr;
      for (const RosEntityKind kind : kinds) {
        chosen = chosen != nullptr ? chosen : exposures_.find(kind, name);
      }
      QueuedControlCommand queued;
      queued.kind = ControlPanelCommandKind::SetTopicOn;
      queued.key = name;
      queued.title = name;
      queued.on = command.on;
      queued.page_key = page_key;
      if (command.on) {
        if (chosen != nullptr) {
          acceptArControl(session, event, name + " is already in Topics");
          return;
        }
        const auto census = std::find_if(
          topic_census_.begin(), topic_census_.end(),
          [&name](const ChooserTopicRow & row) {return row.name == name;});
        if (census == topic_census_.end()) {
          refuseArControl(session, event, name + " has left the ROS graph");
          return;
        }
        if (topics_.state.count() >= ar_topics::kMaxTopics) {
          refuseArControl(session, event, ar_topics::kRefusalFull);
          return;
        }
        queued.type = census->type;
      } else if (chosen == nullptr) {
        acceptArControl(session, event, name + " is not in Topics");
        return;
      }
      control_commands_.push_back(queued);
      acceptArControl(
        session, event, (command.on ? "adding " : "removing ") + name, false);
      return;
    }

    case ControlPanelCommandKind::SetTopicWritable: {
      // The `Writable` switch of a topic of the list: the topic is added with its writable view, or
      // its view in the Topics panel is changed. The plan is made from what the page showed.
      if (list_changed(ControlList::Entries, command.slot)) {
        refuseArControl(session, event, ar_control::kRefusalListChanged);
        return;
      }
      const std::string name = page.state.entry_key(command.slot);
      const TopicWritablePlan plan =
        plan_topic_writable(page.state.topic_writable_facts(command.slot), command.on);
      if (!plan.ok) {
        refuseArControl(session, event, plan.error);
        return;
      }
      if (plan.resync) {
        // Nothing changes: the page is told what is true.
        ar_control_resync_ = true;
        ar_control_dirty_ = true;
        acceptArControl(session, event, name + " stays as it is");
        return;
      }
      const std::string reason = session_refusal();
      if (!reason.empty()) {
        refuseArControl(session, event, reason);
        return;
      }
      QueuedControlCommand queued;
      queued.kind = ControlPanelCommandKind::SetTopicWritable;
      queued.key = name;
      queued.title = name;
      queued.on = command.on;
      queued.page_key = page_key;
      if (plan.action == TopicWritableAction::AddWritable) {
        const auto census = std::find_if(
          topic_census_.begin(), topic_census_.end(),
          [&name](const ChooserTopicRow & row) {return row.name == name;});
        if (census == topic_census_.end()) {
          refuseArControl(session, event, name + " has left the ROS graph");
          return;
        }
        if (topics_.state.count() >= ar_topics::kMaxTopics) {
          refuseArControl(session, event, ar_topics::kRefusalFull);
          return;
        }
        queued.type = census->type;
      } else if (exposures_.find(RosEntityKind::Topic, name) == nullptr) {
        refuseArControl(session, event, name + " is not in Topics");
        return;
      }
      control_commands_.push_back(queued);
      acceptArControl(
        session, event,
        (plan.action == TopicWritableAction::AddWritable ? "adding " + name + " (writable)"
         : plan.action == TopicWritableAction::MakeWritable ? "making " + name + " writable"
         : "making " + name + " read-only"),
        false);
      return;
    }

    case ControlPanelCommandKind::SetAutoConfirm: {
      // One setting for the AR switch and the desktop's box: the controller follows at once, and a
      // variable that decides the setting refuses the press.
      AutoConfirmFacts facts;
      facts.pick_pending = spatial_.has_pending();
      facts.environment_decides =
        !setting_edit_is_kept(effective_settings_, settings_key::kPickAutoConfirm);
      const std::string why = auto_confirm_refusal(facts, command.on);
      if (!why.empty()) {
        refuseArControl(session, event, why);
        return;
      }
      if (spatial_auto_confirm_ != nullptr) {
        const QSignalBlocker blocker(spatial_auto_confirm_);
        spatial_auto_confirm_->setChecked(command.on);
      }
      spatial_.set_auto_confirm(command.on);
      onSettingEdited(settings_key::kPickAutoConfirm, boolWord(command.on));
      refreshSpatialUi();
      acceptArControl(
        session, event, command.on ? "auto-confirm on: a pick is published at once"
        : "auto-confirm off: a pick waits for Confirm");
      return;
    }

    case ControlPanelCommandKind::SetToolOn:
      break;  // no widget of the page sends it any more

    case ControlPanelCommandKind::SetPickTopic: {
      // The switches of a pick tool's page are the topics of that tool's own mode; the slots stand
      // for the options the last snapshot held for it. Turning one on in the page of a tool that
      // is not armed arms that tool and ends the mode that was armed (the desktop's combo holds
      // one mode), so the switch of the other tool goes off with the next publish.
      const ControlPanelSnapshot judged = ar_control_base_valid_ ? ar_control_base_ :
        controlPanelSnapshot();
      PickTopicSwitchFacts facts = pick_topic_switch_facts(judged, page.view.open_tool);
      // The armed mode is read from the controller: the snapshot can be a tick old.
      const SpatialInteractionStatus live = spatial_.status();
      facts.armed_mode = arPickModeOf(live.mode);
      facts.armed_other = live.mode == SpatialMode::Area;
      facts.pick_pending = live.has_pending;
      const PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, command.slot, command.on);
      if (!plan.ok) {
        refuseArControl(session, event, plan.error);
        return;
      }
      const SpatialMode mode = spatialModeOf(plan.mode);
      // The slot stands for the topic the page showed (the snapshot of its last publish); the
      // options of the host can have changed since, so the topic is found again by its name.
      ControlPanelPickTopics shown;
      if (mode == SpatialMode::Off || !pick_topics_of(judged, plan.mode, shown) ||
        plan.option >= shown.options.size())
      {
        refuseArControl(session, event, ar_control::kRefusalNoTopicInSlot);
        return;
      }
      const std::vector<PickTopicOption> & options =
        pick_page_options_[pick_mode_slot(plan.mode)];
      const std::string & shown_topic = shown.options[plan.option];
      const auto found = std::find_if(
        options.begin(), options.end(),
        [&shown_topic](const PickTopicOption & candidate) {
          return candidate.topic == shown_topic;
        });
      if (found == options.end()) {
        refuseArControl(session, event, ar_control::kRefusalListChanged);
        return;
      }
      const PickTopicOption option = *found;
      if (plan.resync) {
        // Off is not a choice: the switch of the topic in force stays on, and the page is told.
        ar_control_resync_ = true;
        ar_control_dirty_ = true;
        acceptArControl(session, event, "publishes to " + spatial_.publish_config(mode).topic);
        return;
      }
      if (plan.arm) {
        // Arming needs the 3D picture, like the Armed button.
        if (connection == ConnectionState::Paused) {
          refuseArControl(session, event, ar_control::kRefusalPaused);
          return;
        }
        const std::string reason = session_refusal();
        if (!reason.empty()) {
          refuseArControl(session, event, reason);
          return;
        }
      }
      // The topic is made the mode's own first (nothing changes when it is in force already), then
      // the mode is armed.
      std::string reason;
      if (!setPickTopic(mode, option.topic, option.source, true, &reason)) {
        refuseArControl(session, event, reason);
        return;
      }
      if (!plan.arm) {
        acceptArControl(session, event, "publishes to " + option.topic);
        return;
      }
      if (!setPickModeFromControl(plan.mode)) {
        refuseArControl(session, event, "the pick mode is not in the desktop's list");
        return;
      }
      const std::string armed_tool = pickToolNameOf(judged, plan.mode);
      const std::string was = plan.disarm != ArPickMode::Off ? pickToolNameOf(judged, plan.disarm) :
        plan.disarm_desktop_mode ? "the desktop mode" : "none";
      acceptArControl(
        session, event, "topic " + option.topic + " -> armed " + armed_tool + " (was " + was + ")");
      return;
    }

    case ControlPanelCommandKind::SetArCopySize: {
      // The global setting, exactly as the desktop's Settings row sets it: the copies that have no
      // choice of their own follow at once. A variable that decides it is refused.
      if (!setting_edit_is_kept(effective_settings_, settings_key::kArCopySize)) {
        const auto in_force = effective_settings_.find(settings_key::kArCopySize);
        refuseArControl(
          session, event,
          "the size of the Qt panels is set by the environment variable " +
          (in_force != effective_settings_.end() ? in_force->second.env_name : std::string()));
        return;
      }
      onSettingEdited(
        settings_key::kArCopySize, QString::fromLatin1(to_string(command.ar_copy_size)));
      acceptArControl(
        session, event, std::string("Qt panels: ") + to_string(command.ar_copy_size));
      return;
    }

    case ControlPanelCommandKind::SetTab:
    case ControlPanelCommandKind::PageStep:
    case ControlPanelCommandKind::OpenTool:
    case ControlPanelCommandKind::ToolBack:
    case ControlPanelCommandKind::SetToolView:
    case ControlPanelCommandKind::SetTopicsFilter:
    case ControlPanelCommandKind::OpenGroup:
    case ControlPanelCommandKind::GroupBack:  // the view commands were handled above
    case ControlPanelCommandKind::None:
      break;
  }
  refuseArControl(session, event, "nothing to do");
}

// ---------------------------------------------------------------------------
// The render tick
// ---------------------------------------------------------------------------
void QarStreamingPanel::tickArControlPanel()
{
  if (!ar_control_session_) {
    return;
  }
  const SteadyTime now = std::chrono::steady_clock::now();
  // Commands first, so that what they did reaches the page with this very tick's state.
  runArControlCommands(now);
  tickArControlPlacement(now);
  applyArControlShow(now);
  applyArControlResize();
  publishArControlState(now);
  refreshArControlStatus(false);
}

void QarStreamingPanel::runArControlCommands(SteadyTime now)
{
  if (control_commands_.empty()) {
    return;
  }
  std::vector<QueuedControlCommand> commands;
  commands.swap(control_commands_);
  for (const QueuedControlCommand & command : commands) {
    if (command.kind == ControlPanelCommandKind::SetPanelOn) {
      runPanelSwitch(command, now);
    } else if (command.kind == ControlPanelCommandKind::SetTopicOn) {
      runTopicSwitch(command);
    } else if (command.kind == ControlPanelCommandKind::SetTopicWritable) {
      runTopicWritableSwitch(command);
    } else if (command.kind == ControlPanelCommandKind::SetTfOn) {
      runTfSwitch(command);
    } else if (command.kind == ControlPanelCommandKind::SetTopicsPanelShown) {
      runTopicsPanelSwitch(command, now);
    }
  }
  ar_control_dirty_ = true;
}

void QarStreamingPanel::runToolSwitch(const QueuedControlCommand & command)
{
  ArToolPanel * tool = findArTool(command.key);
  if (tool == nullptr) {
    return;  // the tool has been retired since the command was queued
  }
  // Switching a tool on shows its tab again and switching it off keeps it out of the strip; the
  // exposure, the page and the ROS entity stay either way. Nothing here makes a QarOS call.
  if (command.on) {
    reopenArTool(*tool);
    return;
  }
  const TopicsTab * tab = topicsTabOf(*tool);
  if (tab != nullptr && !tab->hidden) {
    // A popped-out tab is returned first: its ring panel is hidden, then the tab is kept out of
    // the strip.
    const std::string content_id = tab->content_id;
    dropPopOut(content_id, std::chrono::steady_clock::now());
    topics_.state.set_hidden(content_id, true);
    appendLog(QString("AR TOOL: %1 is hidden in the Topics panel; its tab is kept.")
      .arg(QString::fromStdString(tool->entity.name)));
    refreshExposureList();
  }
}

void QarStreamingPanel::runPanelSwitch(const QueuedControlCommand & command, SteadyTime now)
{
  const std::string & key = command.key;
  const QString title = QString::fromStdString(command.title);
  PanelArState state = PanelArState::Off;
  if (panel_manager_) {
    const seam::PanelDiagnosticsSnapshot snapshot = panel_manager_->diagnostics();
    state = arStateOf(findPanelDiagnostics(snapshot, key));
  }

  bool done = true;
  if (command.on) {
    switch (state) {
      case PanelArState::Starting:
      case PanelArState::Streaming:
        break;  // it came on while the command waited
      case PanelArState::Hidden:
        done = requestPanelVisibility(key, true);
        break;
      case PanelArState::ClosedInAr:
        if (arVisibilityHides()) {
          // Can QarOS show a panel that was closed in AR? If it cannot, the answer comes back
          // through checkVisibilityOutcomes(), which reports it and leaves the panel as it is:
          // while hiding is the way of the switch nothing is closed or made again.
          done = requestPanelVisibility(key, true);
        } else {
          closeStreamedPanel(
            key, "restarted from the AR control panel",
            "Streaming of this window was stopped to start it again from the AR control panel.");
          done = streamPanelByKey(QString::fromStdString(key));
        }
        break;
      case PanelArState::Off:
        done = streamPanelByKey(QString::fromStdString(key));
        break;
    }
    if (!done && state != PanelArState::Off) {
      setLastError(QString("AR panel: could not show '%1' again.").arg(title));
    }
  } else if (panel_state_is_on(state)) {
    if (arVisibilityHides()) {
      done = requestPanelVisibility(key, false);
      if (!done) {
        setLastError(QString("AR panel: could not hide '%1' in AR.").arg(title));
      }
    } else {
      done = closeStreamedPanel(
        key, "stopped from the AR control panel",
        "Streaming of this window was stopped from the AR control panel.");
    }
  } else if (dockStartWaits(key)) {
    // The panel is not made yet: its dock is being fitted first. Switched off, it is not made.
    cancelPendingDockStart(key, QStringLiteral("switched off from the AR control panel"));
  }

  // The page has already drawn the switch the way the operator turned it: remember it, and tell
  // the page the truth if the panel does not end up that way.
  control_toggles_.erase(
    std::remove_if(
      control_toggles_.begin(), control_toggles_.end(),
      [&key](const PendingToggle & toggle) {return toggle.key == key;}),
    control_toggles_.end());
  PendingToggle toggle;
  toggle.key = key;
  toggle.on = command.on;
  toggle.failed = !done;
  toggle.at = now;
  control_toggles_.push_back(toggle);
}

// ---------------------------------------------------------------------------
// Where the instances go, and for whom
// ---------------------------------------------------------------------------
QarStreamingPanel::ArControlInstance * QarStreamingPanel::findControlInstance(
  const std::string & key)
{
  for (ArControlInstance & instance : control_instances_) {
    if (instance.key == key) {
      return &instance;
    }
  }
  return nullptr;
}

void QarStreamingPanel::tickArControlPlacement(SteadyTime now)
{
  // An instance that could not be made is tried again, slowly: each attempt queues a QarOS call
  // for the owner's thread.
  for (ArControlInstance & instance : control_instances_) {
    drainArControlResults(instance, now);
    if (!instance.adapter && now >= instance.next_attempt) {
      createArControlInstance(instance, now);
    }
  }

  // Placement is for a connected QarOS session with a peer that is being streamed to.
  if (!live_stream_mode_ || !live_connected_ || !manager_ || !qar_factory_) {
    return;
  }
  if (control_placement_last_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - control_placement_last_).count() < 0.1)
  {
    return;
  }
  control_placement_last_ = now;

  ControlPanelPlacementParams params;
  params.flip_facing = control_flip_facing_;
  const bool shared = control_policy_.mode() == ControlPanelMode::Shared;

  struct Head
  {
    QarPeerId peer{};
    QarVector3 head{};
    QarVector3 gaze{};
  };
  std::vector<Head> heads;
  std::vector<ControlPanelPeer> peers;
  bool placement_read = false;
  for (const QarPeerId & id : live_peers_) {
    qar_ogre_streaming::OgreQarStereoStream * stream = manager_->get_stream(id);
    if (stream == nullptr) {
      continue;
    }
    ControlPanelPeer peer;
    peer.peer = id;
    // The pose only decides where a NEW instance goes: once the instance of a peer (or the
    // shared one) exists there is nothing left to compute for it.
    const bool has_instance =
      findControlInstance(shared ? std::string(kSharedControlPanelKey)
        : control_panel_instance_key(id)) != nullptr;
    QarPose left{};
    QarPose right{};
    if (!has_instance && stream->last_eye_poses(left, right)) {
      if (!placement_read && !spatial_gesture_source_) {
        // The gesture source reads the placement every tick; without it, read it now.
        refreshScenePlacement();
        placement_read = true;
      }
      if (!scene_placement_.known && !control_scene_unknown_logged_) {
        control_scene_unknown_logged_ = true;
        appendLog(
          "AR CONTROL PANEL: the app volume has not reported its placement; the head pose is "
          "taken as it is (identity placement)");
      }
      Head head;
      head.peer = id;
      QarPose pose{};
      if (head_from_eye_poses(left, right, scene_placement_, head.head, head.gaze) &&
        place_in_front_of(head.head, head.gaze, params, pose))
      {
        peer.has_pose = true;
        peer.panel_pose = pose;
        heads.push_back(head);
      }
    }
    peers.push_back(peer);
  }
  // A peer whose 3D sender is being made again still counts as present: it has no pose to place
  // an instance by, but the instance it has stays shown.
  if (!remade_stream_peers_.peers().empty()) {
    remade_stream_peers_.keep_if_target_stays(
      [this](const QarPeerId & id) {return targetStaysOnline(id);});
    for (const QarPeerId & id : remade_stream_peers_.peers()) {
      ControlPanelPeer peer;
      peer.peer = id;
      peers.push_back(peer);
    }
  }

  // An instance that is created without the pose of a viewer hangs from a fixed place as well.
  if (fixed_pose_mode_ == FixedPoseMode::Ground) {
    control_policy_.set_fallback_top_y(fixedPanelPosition(0.7f, -1.2f).y);
  }
  const std::vector<ControlPanelInstanceRequest> requests =
    control_policy_.tick(steadySeconds(), peers);
  for (const ControlPanelInstanceRequest & request : requests) {
    ArControlInstance instance;
    instance.key = request.instance_key;
    instance.request = request;
    for (const Head & head : heads) {
      if (qar_ogre_streaming::peer_id_equal(head.peer, request.peer)) {
        instance.has_head = true;
        instance.head = head.head;
        instance.gaze = head.gaze;
        break;
      }
    }
    control_instances_.push_back(std::move(instance));
    createArControlInstance(control_instances_.back(), now);
  }

  // A peer whose stream closed has its panel hidden, and shown again when the stream returns. In
  // the "close" way of the switch the panel simply stays.
  for (const ControlPanelVisibilityChange & change : control_policy_.take_visibility_changes()) {
    ArControlInstance * instance = findControlInstance(change.instance_key);
    if (instance == nullptr) {
      continue;
    }
    instance->wanted_visible = change.visible;
    if (instance->adapter && arVisibilityHides()) {
      applyInstanceVisibility(*instance, change.visible);
    }
  }
}

qar_web_panels::UrlPanelSizeResult QarStreamingPanel::arControlPanelSize()
{
  // From the page's model, the size box and the design viewport. The viewport that the page
  // reports is not an input: a runtime may derive that viewport from the panel's size, and a size
  // computed from it would then chase itself. The size is therefore the same before and after
  // the first report.
  qar_web_panels::UrlPanelSizing sizing = urlPanelSizing();
  if (ar_panel_scale_spin_ != nullptr) {
    sizing.scale = ar_panel_scale_spin_->value();
  }
  qar_web_panels::use_design_viewport(sizing);
  return qar_web_panels::size_url_panel_for(
    ar_control_session_->model(), web_panel_server_->config().render.theme, sizing);
}

void QarStreamingPanel::requestArControlRecords(
  const QString & reason, bool visualizer_restart, SteadyTime now)
{
  constexpr std::chrono::seconds kLeastBetweenReads(10);
  QString note;
  const bool reassert = environmentSwitch("QAR_AR_CONTROL_REASSERT", false, note);
  bool announced = false;
  for (ArControlInstance & instance : control_instances_) {
    if (!instance.adapter || instance.adapter->pending() ||
      (instance.record_asked_at.time_since_epoch().count() != 0 &&
      now - instance.record_asked_at < kLeastBetweenReads))
    {
      continue;
    }
    if (visualizer_restart && !announced) {
      announced = true;
      appendLog(
        QString("AR CONTROL PANEL: Visualizer restart suspected (%1); re-reading the panel "
          "record").arg(reason));
    }
    instance.record_asked_at = now;
    if (!instance.adapter->log_runtime_record()) {
      continue;
    }
    if (reassert && visualizer_restart && instance.wanted_visible) {
      // The pose again, then the panel off and on, in the order the owner runs the calls.
      appendLog(
        QString("AR CONTROL PANEL: instance '%1' placed again and hidden and shown again "
          "(QAR_AR_CONTROL_REASSERT=on)").arg(QString::fromStdString(instance.key)));
      instance.adapter->set_placement(instance.placement);
      instance.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
      instance.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
    }
  }
}

bool QarStreamingPanel::arControlWaitsForHiddenDisplays(SteadyTime now)
{
  constexpr std::chrono::seconds kLongestWait(4);
  const bool queued = panel_manager_ && panel_manager_->has_panel(kHiddenDisplaysKey);
  if (queued || !hiddenDisplaysStartWanted()) {
    control_waits_for_copy_since_ = SteadyTime{};
    return false;
  }
  if (control_waits_for_copy_since_.time_since_epoch().count() == 0) {
    control_waits_for_copy_since_ = now;
  }
  if (now - control_waits_for_copy_since_ >= kLongestWait) {
    if (!control_waits_for_copy_logged_) {
      control_waits_for_copy_logged_ = true;
      appendLog(
        "AR CONTROL PANEL: the hidden Displays copy was not queued within 4 s; the AR control "
        "panel is made without waiting for it.");
    }
    return false;
  }
  if (!control_waits_for_copy_logged_) {
    control_waits_for_copy_logged_ = true;
    appendLog(
      "AR CONTROL PANEL: waits for the hidden Displays copy to be queued first (at most 4 s); "
      "the owner makes the QarOS panels in the order they are queued.");
  }
  return true;
}

bool QarStreamingPanel::createArControlInstance(ArControlInstance & instance, SteadyTime now)
{
  if (!sessionReadyForPanels() || !ar_control_session_ || !web_panel_server_) {
    instance.next_attempt = now + std::chrono::seconds(1);
    return false;  // no QarOS session yet: not a failure to report
  }
  if (arControlWaitsForHiddenDisplays(now)) {
    instance.next_attempt = now + std::chrono::milliseconds(200);
    return false;  // the copy of the Displays panel is queued first
  }
  // The page of the instance is served before its QarOS panel is described: the panel shows that
  // URL, and nobody else's view or state is behind it.
  if (!ensureControlInstanceSession(instance)) {
    instance.next_attempt = now + std::chrono::seconds(5);
    if (instance.last_error != instance.logged_error) {
      instance.logged_error = instance.last_error;
      appendLog(
        QString("AR CONTROL PANEL: could not serve the page of instance '%1' - %2; trying again "
          "every 5 s")
        .arg(QString::fromStdString(instance.key), QString::fromStdString(instance.last_error)));
    }
    return false;
  }
  ensureUrlPanelFactory();

  qar_ar_core::UrlPanelDesc desc;
  desc.url = instance.page_url;
  desc.display_name = ar_control::kPageTitle;
  // One name for each instance: "everybody", or the peer's id, which stays the same for the same
  // receiver.
  desc.common_name = panelCommonName("ar-control:" + instance.key);
  desc.placement.size = arControlPanelSize().size;
  // The pose in front of the viewer (or the fixed spot) is lifted above the RViz ground; the yaw
  // rule is not touched, only the height. The request keeps the pose it was given, so that a
  // resize of the panel can lift it again for the new height.
  // A panel that replaces another one takes the place that one was read at (B2.2).
  const QarPose base = instance.replace_pose.value_or(instance.request.pose);
  const GroundedPose grounded = liftAboveGround(base, desc.placement.size.height_meters);
  desc.placement.pose = grounded.pose;
  instance.raised_m = grounded.raised_m;
  instance.ground_room_y = grounded.ground_room_y;
  if (!instance.request.everybody) {
    desc.visible_to_peers.push_back(instance.request.peer);
  }
  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter =
    url_panel_factory_->create_url_panel(desc);
  if (!adapter) {
    instance.last_error = url_panel_factory_->last_error();
    instance.next_attempt = now + std::chrono::seconds(5);
    if (instance.last_error != instance.logged_error) {
      instance.logged_error = instance.last_error;
      appendLog(
        QString("AR CONTROL PANEL: could not create instance '%1' - %2; trying again every 5 s")
        .arg(QString::fromStdString(instance.key), QString::fromStdString(instance.last_error)));
    }
    ar_control_status_dirty_ = true;
    return false;
  }
  instance.adapter = std::move(adapter);
  instance.placement = desc.placement;
  if (instance.replace_pose.has_value()) {
    instance.request.pose = base;  // a later resize lifts it again from the place it stands at
    instance.replace_pose.reset();
  }
  instance.last_error.clear();
  instance.logged_error.clear();
  logArControlInstance(instance);
  ar_control_status_dirty_ = true;
  ar_control_dirty_ = true;
  // A peer that left before its panel could be made gets it hidden at once.
  if (!instance.wanted_visible && arVisibilityHides()) {
    applyInstanceVisibility(instance, false);
  }
  return true;
}

void QarStreamingPanel::logArControlInstance(const ArControlInstance & instance)
{
  const ControlPanelInstanceRequest & request = instance.request;
  const QString who =
    request.everybody ? QStringLiteral("everybody") : shortPeerWords(request.peer);
  QString basis;
  if (instance.has_head) {
    basis = QString("head (%1), gaze (%2), flip %3")
      .arg(
        vector3Words(instance.head), vector3Words(instance.gaze),
        control_flip_facing_ ? QStringLiteral("on") : QStringLiteral("off"));
    if (request.everybody) {
      basis += ", in front of " + shortPeerWords(request.peer);
    }
  } else {
    basis = QStringLiteral("no head pose: fixed spot");
  }
  if (instance.raised_m > 0.0f) {
    // The ground rule lifted the panel; the position above is where it hangs now.
    basis += QString(", raised %1 m above the ground at room y %2")
      .arg(static_cast<double>(instance.raised_m), 0, 'f', 2)
      .arg(static_cast<double>(instance.ground_room_y), 0, 'f', 2);
  }
  appendLog(
    QString("AR CONTROL PANEL: instance '%1' for %2 at (%3) yaw %4 (%5)")
    .arg(QString::fromStdString(instance.key), who, vector3Words(instance.placement.pose.position))
    .arg(yawDegrees(instance.placement.pose.orientation), 0, 'f', 1)
    .arg(basis));
}

void QarStreamingPanel::drainArControlResults(ArControlInstance & instance, SteadyTime now)
{
  if (!instance.adapter) {
    return;
  }
  std::vector<qar_ar_core::PanelOpResult> results;
  instance.adapter->drain_results(results);
  for (const qar_ar_core::PanelOpResult & result : results) {
    if (!instance.adapter) {
      break;  // an earlier result let the panel go; the rest was about it
    }
    if (result.op == qar_ar_core::PanelOpResult::Op::PoseRead) {
      // Where the runtime holds the panel now (the person may have moved it): the place the Topics
      // panel stands beside, and the place a replacement of the panel takes.
      instance.read_open = false;
      if (result.ok) {
        instance.read_pose = result.pose;
        instance.read_at = now;
      } else {
        instance.read_pose.reset();
        appendLog(
          QString("AR CONTROL PANEL: the place of instance '%1' could not be read - %2; the place "
            "it was given stands")
          .arg(
            QString::fromStdString(instance.key),
            QString::fromStdString(printableText(result.error, 120))));
      }
      continue;
    }
    const bool show_outcome = result.op == qar_ar_core::PanelOpResult::Op::State &&
      result.state == QAR_GUI_PANEL_STATE_VISIBLE && instance.show_asked;
    if (show_outcome) {
      instance.show_asked = false;
    }
    if (result.ok) {
      if (result.op == qar_ar_core::PanelOpResult::Op::Create) {
        ++web_panels_made_.main;
        web_panels_made_.reattached += result.reattached ? 1 : 0;
        logWebPanelsMade();
        // A panel found again: its record in the runtime is what the next session of the
        // Visualizer starts from. A new panel is not read: it has no earlier record, and the read
        // is a QarOS query that delays the panels queued after it.
        if (result.reattached) {
          requestArControlRecords(
            QStringLiteral("the AR control panel is found again"), false, now);
        }
      }
      continue;  // the success branch ran when the call was accepted
    }
    const std::string reason = result.error.empty() ? std::string("QarOS refused the request")
                                                    : result.error;
    const QString key = QString::fromStdString(instance.key);
    switch (result.op) {
      case qar_ar_core::PanelOpResult::Op::Create:
        instance.adapter.reset();
        instance.last_error = reason;
        instance.next_attempt = now + std::chrono::seconds(5);
        if (instance.last_error != instance.logged_error) {
          instance.logged_error = instance.last_error;
          appendLog(
            QString("AR CONTROL PANEL: could not create instance '%1' - %2; trying again every "
              "5 s").arg(key, QString::fromStdString(instance.last_error)));
        }
        ar_control_status_dirty_ = true;
        break;
      case qar_ar_core::PanelOpResult::Op::Placement:
        // Asked again with the next report of the page.
        instance.placement.size.width_meters = 0.0f;
        instance.placement.size.height_meters = 0.0f;
        appendLog(
          QString("AR CONTROL PANEL: could not resize instance '%1' - %2")
          .arg(key, QString::fromStdString(reason)));
        break;
      case qar_ar_core::PanelOpResult::Op::State:
        if (show_outcome) {
          instance.show_failed = true;
          control_show_failed_ = true;
          control_show_failed_at_ = now;
          control_show_failure_ = reason;
          appendLog(
            QString("AR CONTROL PANEL: could not show instance '%1' - %2")
            .arg(key, QString::fromStdString(reason)));
          ar_control_status_dirty_ = true;
        } else {
          appendLog(
            QString("AR VISIBILITY: set_state(%1) failed for control panel instance '%2': %3")
            .arg(
              result.state == QAR_GUI_PANEL_STATE_VISIBLE ? QStringLiteral("VISIBLE") :
              QStringLiteral("HIDDEN"), key, QString::fromStdString(reason)));
        }
        break;
      case qar_ar_core::PanelOpResult::Op::Navigate:
      case qar_ar_core::PanelOpResult::Op::VisibleTo:
      case qar_ar_core::PanelOpResult::Op::Close:
      case qar_ar_core::PanelOpResult::Op::Detach:
      case qar_ar_core::PanelOpResult::Op::PoseRead:  // taken above
        break;
    }
  }
}

void QarStreamingPanel::applyInstanceVisibility(ArControlInstance & instance, bool visible)
{
  if (!instance.adapter) {
    return;
  }
  const QString key = QString::fromStdString(instance.key);
  const QarGuiPanelState state = visible ? QAR_GUI_PANEL_STATE_VISIBLE : QAR_GUI_PANEL_STATE_HIDDEN;
  if (instance.adapter->set_state(state)) {
    appendLog(
      visible
      ? QString("AR VISIBILITY: control panel instance '%1' shown again (its peer is back)")
        .arg(key)
      : QString("AR VISIBILITY: control panel instance '%1' hidden (its peer's stream closed)")
        .arg(key));
    return;
  }
  appendLog(
    QString("AR VISIBILITY: set_state(%1) failed for control panel instance '%2': %3")
    .arg(
      visible ? QStringLiteral("VISIBLE") : QStringLiteral("HIDDEN"), key,
      QString::fromStdString(instance.adapter->last_error())));
}

// ---------------------------------------------------------------------------
// "Show AR control panel" and the size of the instances
// ---------------------------------------------------------------------------
void QarStreamingPanel::onShowArControlPanel()
{
  const SteadyTime now = std::chrono::steady_clock::now();
  const bool second = control_show_failed_ &&
    std::chrono::duration<double>(now - control_show_failed_at_).count() <= 10.0;
  if (second && arVisibilityHides()) {
    // Hiding is the way of the switch: no panel is closed or made again, so the second press
    // asks QarOS to show the panels once more, like the first.
    control_show_requested_ = true;
    appendLog(
      "AR CONTROL PANEL: Show AR control panel pressed again within 10 s - hiding is the way of "
      "the switch, so no panel is made again; QarOS is asked to show the panels once more on "
      "the next tick");
  } else if (second) {
    control_recreate_requested_ = true;
    appendLog(
      "AR CONTROL PANEL: Show AR control panel pressed again within 10 s - the panels QarOS "
      "would not show are made again on the next tick");
  } else {
    control_show_requested_ = true;
    appendLog(
      "AR CONTROL PANEL: Show AR control panel pressed - QarOS is asked to show the panels "
      "again on the next tick");
  }
  ar_control_status_dirty_ = true;
}

void QarStreamingPanel::onCopyArControlUrl()
{
  if (ar_control_page_url_.empty()) {
    return;
  }
  if (QClipboard * clipboard = QApplication::clipboard()) {
    clipboard->setText(QString::fromStdString(ar_control_page_url_));
  }
  appendLog(
    QString("AR CONTROL PANEL: copied %1").arg(QString::fromStdString(ar_control_page_url_)));
}

void QarStreamingPanel::recreateArControlInstance(ArControlInstance & instance, SteadyTime now)
{
  // The new panel takes the place where the old one stands now, when it could be read; else the
  // place the instance was first given.
  instance.recreate_waits = false;
  instance.replace_pose = instance.read_pose;
  appendLog(
    QString("AR CONTROL PANEL: re-creating instance '%1' (%2)")
    .arg(
      QString::fromStdString(instance.key),
      instance.replace_pose.has_value()
      ? QString("at the place it was read at, (%1)")
        .arg(vector3Words(instance.replace_pose->position))
      : QStringLiteral("at the place it was first given")));
  instance.adapter.reset();  // closes its QarOS panel
  instance.show_failed = false;
  instance.wanted_visible = true;
  instance.next_attempt = SteadyTime{};
  createArControlInstance(instance, now);
  ar_control_status_dirty_ = true;
}

void QarStreamingPanel::applyArControlShow(SteadyTime now)
{
  // A panel that is replaced first has its place read back: the replacement is made when the
  // answer is in, or after 500 ms with the place the instance was given.
  for (ArControlInstance & instance : control_instances_) {
    if (instance.recreate_waits && (!instance.read_open || now >= instance.recreate_due)) {
      recreateArControlInstance(instance, now);
    }
  }
  if (control_recreate_requested_ && arVisibilityHides()) {
    // The setting changed to hiding between the press and this tick: nothing is made again, the
    // press asks QarOS to show the panels once more.
    control_recreate_requested_ = false;
    control_show_requested_ = true;
  }
  if (control_recreate_requested_) {
    // The second press: the panels that QarOS would not show are closed and made again.
    control_recreate_requested_ = false;
    control_show_failed_ = false;
    for (ArControlInstance & instance : control_instances_) {
      if (!instance.show_failed || instance.recreate_waits) {
        continue;
      }
      if (instance.adapter && instance.adapter->request_pose_read()) {
        instance.read_pose.reset();
        instance.read_open = true;
        instance.recreate_waits = true;
        instance.recreate_due = now + kPoseReadWait;
        appendLog(
          QString("AR CONTROL PANEL: instance '%1' reads back its place before it is re-created "
            "(at most 500 ms)").arg(QString::fromStdString(instance.key)));
        continue;
      }
      recreateArControlInstance(instance, now);
    }
    ar_control_status_dirty_ = true;
    return;
  }
  if (!control_show_requested_) {
    return;
  }
  control_show_requested_ = false;
  control_show_failed_ = false;
  std::size_t shown = 0;
  for (ArControlInstance & instance : control_instances_) {
    if (!instance.adapter) {
      continue;
    }
    instance.wanted_visible = true;
    if (instance.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE)) {
      instance.show_failed = false;
      instance.show_asked = true;  // a refusal may still follow, through drainArControlResults()
      ++shown;
      continue;
    }
    instance.show_failed = true;
    control_show_failed_ = true;
    control_show_failed_at_ = now;
    control_show_failure_ = instance.adapter->last_error();
    if (control_show_failure_.empty()) {
      control_show_failure_ = "QarOS refused the request";
    }
    appendLog(
      QString("AR CONTROL PANEL: could not show instance '%1' - %2")
      .arg(
        QString::fromStdString(instance.key), QString::fromStdString(control_show_failure_)));
  }
  if (shown > 0) {
    appendLog(
      QString("AR CONTROL PANEL: QarOS accepted set_state(VISIBLE) for %1 instance(s)")
      .arg(static_cast<qulonglong>(shown)));
    if (!control_show_failed_) {
      control_show_accepted_at_ = now;
    }
  }
  ar_control_status_dirty_ = true;
}

bool QarStreamingPanel::urlPanelResizeAllowed(
  qar_web_panels::UrlPanelResizeGuard & guard, const QString & what,
  const QarGuiPanelSize & held, const QarGuiPanelSize & wanted)
{
  // A size that depends only on the design viewport, the page and the size box settles after the
  // first placement. This is the bound for any other cause of a resize loop.
  const double floor_m = urlPanelSizing().min_width_m;
  const QString held_text = QString("%1 x %2 m")
    .arg(static_cast<double>(held.width_meters), 0, 'f', 2)
    .arg(static_cast<double>(held.height_meters), 0, 'f', 2);
  switch (guard.check(
      std::chrono::steady_clock::now(), static_cast<double>(wanted.width_meters), floor_m))
  {
    case qar_web_panels::UrlPanelResizeGuard::Verdict::Allowed:
      return true;
    case qar_web_panels::UrlPanelResizeGuard::Verdict::BelowFloor:
      appendLog(
        QString("%1: a width of %2 m is below the %3 m floor - size held at %4")
        .arg(what)
        .arg(static_cast<double>(wanted.width_meters), 0, 'f', 2)
        .arg(floor_m, 0, 'f', 2)
        .arg(held_text));
      return false;
    case qar_web_panels::UrlPanelResizeGuard::Verdict::TooOften:
      appendLog(
        QString("%1 resized %2 times in %3 s - size held at %4")
        .arg(what)
        .arg(static_cast<qulonglong>(qar_web_panels::UrlPanelResizeGuard::kMaxResizes))
        .arg(static_cast<qlonglong>(qar_web_panels::UrlPanelResizeGuard::kWindow.count()))
        .arg(held_text));
      return false;
    case qar_web_panels::UrlPanelResizeGuard::Verdict::TooOftenQuiet:
      return false;
  }
  return false;
}

void QarStreamingPanel::applyArControlResize()
{
  if (!ar_control_resize_pending_) {
    return;
  }
  ar_control_resize_pending_ = false;
  bool any = false;
  for (const ArControlInstance & instance : control_instances_) {
    any = any || static_cast<bool>(instance.adapter);
  }
  if (!any) {
    return;  // the first instance is made at its final size: nothing to resize yet
  }
  const qar_web_panels::UrlPanelSizeResult sized = arControlPanelSize();
  bool moved_any = false;
  for (ArControlInstance & instance : control_instances_) {
    if (!instance.adapter) {
      continue;
    }
    // Only when it actually moves: a page re-reports on every change of its layout, and a
    // millimetre of rounding is not a change.
    const bool moved =
      std::abs(sized.size.width_meters - instance.placement.size.width_meters) > 0.005f ||
      std::abs(sized.size.height_meters - instance.placement.size.height_meters) > 0.005f;
    if (!moved) {
      continue;
    }
    if (!urlPanelResizeAllowed(
        instance.resize_guard,
        QString("AR CONTROL PANEL: instance '%1'").arg(QString::fromStdString(instance.key)),
        instance.placement.size, sized.size))
    {
      continue;
    }
    qar_ar_core::UrlPanelPlacement placement = instance.placement;
    placement.size = sized.size;
    // The ground rule again, for the new height, from the pose the panel was placed at: a taller
    // panel reaches further down and may have to go up; a shorter one comes back to its place.
    const GroundedPose grounded =
      liftAboveGround(instance.request.pose, sized.size.height_meters);
    placement.pose = grounded.pose;
    if (instance.adapter->set_placement(placement)) {
      instance.placement = placement;
      instance.raised_m = grounded.raised_m;
      instance.ground_room_y = grounded.ground_room_y;
      logGroundRaise(QString("control:%1").arg(QString::fromStdString(instance.key)), grounded);
      moved_any = true;
    } else {
      appendLog(
        QString("AR CONTROL PANEL: could not resize instance '%1' - %2")
        .arg(
          QString::fromStdString(instance.key),
          QString::fromStdString(instance.adapter->last_error())));
    }
  }
  if (moved_any) {
    appendLog(
      QString("AR CONTROL PANEL: panel size %1 x %2 m - %3.")
      .arg(static_cast<double>(sized.size.width_meters), 0, 'f', 2)
      .arg(static_cast<double>(sized.size.height_meters), 0, 'f', 2)
      .arg(QString::fromStdString(sized.note)));
  }
}

// ---------------------------------------------------------------------------
// What the page shows
// ---------------------------------------------------------------------------
ControlPanelSnapshot QarStreamingPanel::controlPanelSnapshot()
{
  ControlPanelSnapshot snapshot;
  snapshot.connection = controlConnectionState();
  snapshot.peers = manager_ ? static_cast<std::uint32_t>(manager_->stream_count()) : 0;
  snapshot.last_error = last_error_text_.toStdString();

  // The pick: the page offers Off, Point, Nav goal and Pose estimate; the area mode that only the
  // desktop arms is named.
  const SpatialInteractionStatus pick = spatial_.status();
  switch (pick.mode) {
    case SpatialMode::Off:
      snapshot.pick_mode = ArPickMode::Off;
      break;
    case SpatialMode::Point:
      snapshot.pick_mode = ArPickMode::Point;
      break;
    case SpatialMode::NavGoal:
      snapshot.pick_mode = ArPickMode::NavGoal;
      break;
    case SpatialMode::InitialPose:
      snapshot.pick_mode = ArPickMode::InitialPose;
      break;
    case SpatialMode::Area:
      snapshot.pick_mode_other = true;
      snapshot.pick_mode_other_name =
        std::string("area (") + qar_ar_core::to_string(spatial_.area_shape()) + ")";
      break;
  }
  snapshot.pick_pending = pick.has_pending;
  snapshot.pick_auto_confirm = pick.auto_confirm;
  snapshot.pick_summary = pick.summary;
  snapshot.pick_error = pick.error;
  // The topic blocks: for each mode that has a tool with controls, the topic in force and the
  // options its switches stand for (armed or not: a tool's page shows its own topics).
  const auto fill_topics = [this](
    SpatialMode mode, std::vector<PickTopicOption> & options, ControlPanelPickTopics & out) {
      const SpatialPublishConfig config = spatial_.publish_config(mode);
      options = pickTopicOptionsFor(mode);
      out = ControlPanelPickTopics();
      out.topic = config.topic;
      out.type = short_type(config.type_name);
      out.index = options.size();
      for (std::size_t i = 0; i < options.size(); ++i) {
        out.options.push_back(options[i].topic);
        if (options[i].topic == config.topic) {
          out.index = i;
        }
      }
    };
  for (const ArPickMode page_mode : kPageModes) {
    const std::size_t slot = pick_mode_slot(page_mode);
    fill_topics(spatialModeOf(page_mode), pick_page_options_[slot], snapshot.pick_modes[slot]);
  }
  // The flat fields keep naming the armed mode's topics (a page with no pick tool open shows
  // them), the area mode included.
  if (pick.mode != SpatialMode::Off) {
    ControlPanelPickTopics armed;
    if (arPickModeOf(pick.mode) != ArPickMode::Off) {
      armed = snapshot.pick_modes[pick_mode_slot(arPickModeOf(pick.mode))];
    } else {
      std::vector<PickTopicOption> area_options;
      fill_topics(pick.mode, area_options, armed);
    }
    snapshot.pick_topic = armed.topic;
    snapshot.pick_type = armed.type;
    snapshot.pick_topic_options = armed.options;
    snapshot.pick_topic_index = armed.index;
    snapshot.pick_topic_dropped = pick_topic_dropped_;
  }

  // The panels: the desktop's list, in its order, each with where it stands as an AR panel.
  seam::PanelDiagnosticsSnapshot diagnostics;
  if (panel_manager_) {
    diagnostics = panel_manager_->diagnostics();
  }
  for (const StreamableEntry & entry : collectStreamableEntries()) {
    ControlPanelPanelEntry panel;
    panel.key = entry.key.toStdString();
    panel.name = entry.title.toStdString();
    panel.state = arStateOf(findPanelDiagnostics(diagnostics, panel.key));
    panel.size_text = arCopyCaptionSize(panel.key);
    snapshot.panels.push_back(std::move(panel));
  }
  snapshot.ar_copy_size = to_string(globalArCopySize());
  fillRvizTools(snapshot);

  // The Topics panel: how many topics are in its strip and how many are popped out. The TF tree
  // is a tab of its own and counts in neither.
  snapshot.topics_panel_shown = topics_.shown;
  snapshot.tf_on = topics_.state.find(ar_topics::kTfContentId) != nullptr;
  for (const std::string & content_id : topics_.state.composition()) {
    const TopicsTab * tab = topics_.state.find(content_id);
    if (tab == nullptr || tab->is_tf || tab->hidden) {
      continue;
    }
    if (tab->ring_slot >= 0) {
      ++snapshot.topics_popped;
    } else {
      ++snapshot.topics_tab_count;
    }
  }
  return snapshot;
}

void QarStreamingPanel::publishArControlState(SteadyTime now)
{
  // At most every 250 ms while nothing happens, and at most every 50 ms after a command, a pick
  // sample or a change of a panel's state. Building the snapshot walks the RViz object tree, so it
  // must not run at the rate of the pick samples. The dirty flag stays set until a snapshot is
  // built, so what happened inside the 50 ms reaches the page with the next one.
  constexpr double kIdleSeconds = 0.25;
  constexpr double kDirtySeconds = 0.05;
  if (ar_control_snapshot_last_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - ar_control_snapshot_last_).count() <
    (ar_control_dirty_ ? kDirtySeconds : kIdleSeconds))
  {
    return;
  }
  ar_control_snapshot_last_ = now;
  // The list of panels the snapshot is about to hold is the one of this very look.
  pollDockCensus(now, /*force=*/true);
  ar_control_dirty_ = false;

  // One snapshot for every page: what is the same for everybody. A view command is judged against
  // it as well.
  refreshTopicCensus(now);
  ControlPanelSnapshot snapshot = controlPanelSnapshot();
  ar_control_base_ = snapshot;
  ar_control_base_valid_ = true;

  // A switch the page has drawn ahead of the panel: when the panel does not end up that way,
  // every page is sent the whole truth. A hide or a show waits for the manager's tick, and a
  // close for the manager to let go of the stream, so a mismatch counts only after a moment.
  for (auto it = control_toggles_.begin(); it != control_toggles_.end();) {
    bool listed = false;
    bool reads_on = false;
    for (const ControlPanelPanelEntry & panel : snapshot.panels) {
      if (panel.key == it->key) {
        listed = true;
        reads_on = panel_state_is_on(panel.state);
        break;
      }
    }
    bool settled = !listed || reads_on == it->on;
    if (!settled) {
      const double age = std::chrono::duration<double>(now - it->at).count();
      const bool waiting = age < 10.0 && panelSwitchWaits(it->key);
      if (it->failed || (!waiting && age > 1.5) || age >= 10.0) {
        ar_control_resync_ = true;
        settled = true;
      }
    }
    it = settled ? control_toggles_.erase(it) : it + 1;
  }

  // Each page gets its own view, answer and refusal on top of the shared snapshot, and its own
  // patch: the paths of that page's document that changed.
  const auto publish_page = [&](qar_web_panels::PanelSession & session, ArControlPage & page) {
      snapshot.answer = now < page.answer_until ? page.answer : std::string();
      snapshot.refusal = now < page.refusal_until ? page.refusal : std::string();
      fillViewEntries(snapshot, page.view);
      std::vector<qar_ui_model::PatchEntry> patch = page.state.update(snapshot, page.view, now);
      if (page.resync || ar_control_resync_) {
        page.resync = false;
        patch = page.state.resync_patch();
      }
      if (patch.empty()) {
        return;
      }
      std::string error;
      if (!session.publish(std::move(patch), &error)) {
        if (!ar_control_publish_failed_logged_) {
          ar_control_publish_failed_logged_ = true;
          appendLog(
            QString("AR CONTROL PANEL: the page's state could not be published - %1")
            .arg(QString::fromStdString(error)));
        }
        page.resync = true;  // try the whole document next time
      }
    };
  for (ArControlInstance & instance : control_instances_) {
    if (instance.session) {
      publish_page(*instance.session, instance.page);
    }
  }
  if (ar_control_session_) {
    publish_page(*ar_control_session_, ar_control_preview_);
  }
  ar_control_resync_ = false;
}

QString QarStreamingPanel::arControlStatusText(SteadyTime now) const
{
  const QString head = QStringLiteral("AR control panel: ");
  if (!ar_control_session_) {
    if (!ar_control_page_error_.isEmpty()) {
      return head + "not created - " + ar_control_page_error_;
    }
    if (!setting_bool(effective_settings_, settings_key::kArControlPanel)) {
      return head + "off (the setting \"Show the AR control panel when connecting\" is off)";
    }
    return head + (live_stream_mode_ ? "not created (connect to QarOS)"
      : "not created (press Start Qar)");
  }

  QString text = head;
  bool exists = false;
  for (const ArControlInstance & instance : control_instances_) {
    exists = exists || static_cast<bool>(instance.adapter);
  }
  if (!live_stream_mode_) {
    text += "page served; the offline preview has no QarOS panel (Copy page URL opens it in a "
      "desktop browser).";
  } else if (control_instances_.empty()) {
    text += control_policy_.mode() == ControlPanelMode::Shared
      ? "waiting for a head pose (the shared panel goes to a fixed spot after 20 s)."
      : "waiting for the first peer's head pose.";
  } else {
    QStringList parts;
    int in_ar = 0;
    for (const ArControlInstance & instance : control_instances_) {
      QString part = instance.request.everybody
        ? QStringLiteral("everybody") : "peer " + shortPeerWords(instance.request.peer);
      if (instance.adapter) {
        ++in_ar;
      } else {
        part += instance.last_error.empty()
          ? QStringLiteral(" (not created yet)")
          : " (not created: " + QString::fromStdString(instance.last_error) + ")";
      }
      parts.append(part);
    }
    text += QString("%1 panel(s) in AR, for %2.").arg(in_ar).arg(parts.join(", "));
  }

  text += QString(" Page viewers: %1").arg(static_cast<qulonglong>(ar_control_viewers_));
  const bool gone = exists && ar_control_viewers_ == 0 &&
    ar_control_no_viewer_since_.time_since_epoch().count() != 0;
  const double silent_s = gone
    ? std::chrono::duration<double>(now - ar_control_no_viewer_since_).count() : 0.0;
  if (gone && silent_s >= 10.0) {
    text += QString("; no viewer connected for %1 s - closed in AR?")
      .arg(static_cast<int>(silent_s));
  } else {
    text += ".";
  }

  // The outcome of "Show AR control panel", for ten seconds.
  if (control_show_failed_) {
    text += "\ncould not show it (" + QString::fromStdString(control_show_failure_) + ").";
    if (arVisibilityHides()) {
      // Nothing is made again while hiding is the way of the switch.
      text += " Hiding is the way of the switch, so no panel is made again; press again to ask "
        "QarOS once more.";
    } else if (std::chrono::duration<double>(now - control_show_failed_at_).count() <= 10.0) {
      text += " Press again within 10 s to re-create it - re-creating a closed AR panel has "
        "crashed the desktop Visualizer";
    }
  } else if (control_show_accepted_at_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - control_show_accepted_at_).count() <= 10.0)
  {
    text += "\nshown again (QarOS accepted the request).";
  }
  return text;
}

void QarStreamingPanel::refreshArControlStatus(bool force)
{
  if (ar_control_status_label_ == nullptr) {
    return;
  }
  const SteadyTime now = std::chrono::steady_clock::now();
  if (!force && !ar_control_status_dirty_ &&
    ar_control_status_last_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - ar_control_status_last_).count() < 0.5)
  {
    return;
  }
  ar_control_status_last_ = now;
  ar_control_status_dirty_ = false;

  bool exists = false;
  for (const ArControlInstance & instance : control_instances_) {
    exists = exists || static_cast<bool>(instance.adapter);
  }
  // Since when panels exist and nobody has the page open: the "closed in AR?" hint counts from it.
  if (exists && ar_control_viewers_ == 0) {
    if (ar_control_no_viewer_since_.time_since_epoch().count() == 0) {
      ar_control_no_viewer_since_ = now;
    }
  } else {
    ar_control_no_viewer_since_ = SteadyTime{};
  }

  const QString text = arControlStatusText(now);
  if (text != ar_control_status_text_) {
    ar_control_status_text_ = text;
    ar_control_status_label_->setText(text);
  }
  if (ar_control_show_button_ != nullptr) {
    ar_control_show_button_->setEnabled(exists);
  }
  if (ar_control_copy_button_ != nullptr) {
    ar_control_copy_button_->setEnabled(ar_control_session_ != nullptr);
  }
}

}  // namespace qar_rviz_streaming

PLUGINLIB_EXPORT_CLASS(qar_rviz_streaming::QarStreamingPanel, rviz_common::Panel)
