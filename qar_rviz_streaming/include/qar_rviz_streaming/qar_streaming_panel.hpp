// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__QAR_STREAMING_PANEL_HPP_
#define QAR_RVIZ_STREAMING__QAR_STREAMING_PANEL_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <QByteArray>
#include <QString>

#include "rviz_common/display.hpp"
#include "rviz_common/display_group.hpp"
#include "rviz_common/panel.hpp"

#include "qar_ogre_streaming/diagnostics.hpp"
#include "qar_ogre_streaming/mock_qar_frame_info_source.hpp"
#include "qar_ogre_streaming/ogre_qar_streaming_manager.hpp"
#include "qar_ogre_streaming/ogre_stereo_render_target.hpp"
#include "qar_ogre_streaming/qar_render_sender_adapter.hpp"
#include "qar_ogre_streaming/qar_scene_lighting.hpp"
#include "qar_ogre_streaming/types.hpp"

#include "qar_ar_core/common_name.hpp"
#include "qar_ar_core/timing_log.hpp"
#include "qar_qar_adapter/qar_capi_render_sender_adapter.hpp"
#include "qar_qar_adapter/qar_session_owner.hpp"

#include <QPointer>

#include <utility>

#include "qar_qt_streaming/enlarged_controls_style.hpp"
#include "qar_qt_streaming/qt_panel_stream_manager.hpp"
#include "qar_qt_streaming/video_panel_widget.hpp"

// The Windows SDK defines `interface` as a macro for `struct` (combaseapi.h,
// reached here through rclcpp -> rcutils -> windows.h). Both qar_ui_model's
// TypeNameParts and qar_ros_ui's TypeSupportRegistry have a field named
// `interface` — the ROS word for msg/srv/action — so the macro has to go before
// their headers are read. Nothing in this plugin uses the COM alias, and
// the SDK headers included later are free to define it again.
#ifdef interface
#undef interface
#endif

// The ROS graph -> generated AR panel path. The three reusable libraries
// join HERE and nowhere else: qar_ros_ui produces/consumes UiValues, qar_ui_model
// is the model both speak, and qar_web_panels serves the page QarOS's browser
// loads. All three are Qt/ROS-boundary-checked libraries this package consumes
// through their public APIs only.
#include "qar_ros_ui/action_bridge.hpp"
#include "qar_ros_ui/graph_discovery.hpp"
#include "qar_ros_ui/service_bridge.hpp"
#include "qar_ros_ui/topic_bridge.hpp"

#include "qar_web_panels/panel_session.hpp"
#include "qar_ar_core/qar_url_panel.hpp"
#include "qar_web_panels/url_panel_sizing.hpp"
#include "qar_web_panels/web_panel_server.hpp"

#include "qar_rviz_streaming/add_topic_dialog.hpp"
#include "qar_rviz_streaming/ar_control_panel_model.hpp"
#include "qar_rviz_streaming/ar_control_panel_placement.hpp"
#include "qar_rviz_streaming/ar_control_panel_router.hpp"
#include "qar_rviz_streaming/ar_control_panel_state.hpp"
#include "qar_rviz_streaming/ar_control_router.hpp"
#include "qar_rviz_streaming/ar_copy_panels.hpp"
#include "qar_rviz_streaming/ar_copy_scale.hpp"
#include "qar_rviz_streaming/ar_exposure_registry.hpp"
#include "qar_rviz_streaming/ar_restore_state.hpp"
#include "qar_rviz_streaming/ar_outgoing.hpp"
#include "qar_rviz_streaming/ar_panel_generator.hpp"
#include "qar_rviz_streaming/ar_tf_page.hpp"
#include "qar_rviz_streaming/ar_velocity_guard.hpp"
#include "qar_rviz_streaming/ar_popout_ring.hpp"
#include "qar_rviz_streaming/ar_topics_buffer.hpp"
#include "qar_rviz_streaming/ar_topics_panel_state.hpp"
#include "qar_rviz_streaming/connection_health.hpp"
#include "qar_rviz_streaming/connection_view.hpp"
#include "qar_rviz_streaming/display_class_catalog.hpp"
#include "qar_rviz_streaming/dock_census.hpp"
#include "qar_rviz_streaming/gpu_frame_gate.hpp"
#include "qar_rviz_streaming/grid_floor_plane.hpp"
#include "qar_rviz_streaming/hub_connection_widget.hpp"
#include "qar_rviz_streaming/panel_ground_rule.hpp"
#include "qar_rviz_streaming/panel_settings.hpp"
#include "qar_rviz_streaming/pick_topic_choice.hpp"
#include "qar_rviz_streaming/qar_panel_ar_copy.hpp"
#include "qar_rviz_streaming/qar_panel_view.hpp"
#include "qar_rviz_streaming/render_tick_pacing.hpp"
#include "qar_rviz_streaming/qt_stall_watchdog.hpp"
#include "qar_rviz_streaming/ros_graph_tree.hpp"
#include "qar_rviz_streaming/ar_panel_list_widget.hpp"
#include "qar_rviz_streaming/ros_image_frame_source.hpp"
#include "qar_rviz_streaming/ros_topic_tree.hpp"
#include "qar_rviz_streaming/rviz_peer_panel_model.hpp"
#include "qar_rviz_streaming/spatial_interaction.hpp"
#include "qar_rviz_streaming/stable_panel_layout.hpp"
#include "qar_rviz_streaming/tf_tree_bridge.hpp"
#include "qar_rviz_streaming/video_source_executor.hpp"
#include "qar_rviz_streaming/windows_scheduling.hpp"

class QComboBox;
class QCheckBox;
class QDockWidget;
class QDoubleSpinBox;
class QFrame;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QResizeEvent;
class QScrollArea;
class QShowEvent;
class QTabWidget;
class QTimer;
class QWindow;

namespace qar_qar_adapter
{
class QarSessionOwner;
class QarCApiSenderFactory;
class QarCApiSpatialGestureSource;
class QarCApiUrlPanelFactory;
}  // namespace qar_qar_adapter

namespace qar_capi_panels
{
class QarCApiPanelSenderFactory;
class QarCApiPanelInputSource;
}  // namespace qar_capi_panels

namespace qar_rviz_streaming
{

class RVizDisplayContextAdapter;
class RVizRenderThreadExecutor;
class RVizRenderLock;
class AnimatedMockSenderFactory;
class ElidedLabel;
class RvizFrameBreadcrumbs;
class ObservedUrlPanel;
class ObservedUrlPanelFactory;

/// @brief The Qar Streaming RViz2 panel.
///
/// It is an rviz_common::Panel (a QWidget) exported through
/// pluginlib. On load it obtains the DisplayContext + Ogre::SceneManager via
/// RVizDisplayContextAdapter and wires the reusable qar_ogre_streaming library
/// (OgreQarStreamingManager) with an RVizRenderThreadExecutor. Without
/// QAR_PANEL_LIVE_STREAM the panel is an offline preview: a simulated Qar
/// sender factory and a simulated runtime/peer state machine driven from the UI.
/// With it, the panel streams to the QarOS runtime (see driveLiveStreaming()).
///
/// There is intentionally NO authorization UI (approve/deny/denylist/audit).
/// The peer id only routes/identifies a stream.
///
/// The panel also implements OgreQarDiagnosticsSink so library diagnostics land
/// in the on-screen log (marshalled onto the GUI thread when emitted off it).
///
/// Non-interactive verification: if the QAR_PANEL_AUTODUMP environment variable
/// names a file, the panel — a few seconds after load — writes a diagnostics
/// snapshot (context validity, scene manager name, camera/node counts, and a
/// simulated peer add/stream/remove round-trip result) to that file and then quits
/// RViz cleanly. This gives scriptable proof without a human clicking.
class QarStreamingPanel : public rviz_common::Panel,
  public qar_ogre_streaming::OgreQarDiagnosticsSink,
  public qar_qt_streaming::seam::PanelDiagnosticsSink,
  public qar_web_panels::IPanelControlSink,
  public qar_ros_ui::RosUiDiagnosticsSink
{
  Q_OBJECT

public:
  explicit QarStreamingPanel(QWidget * parent = nullptr);
  ~QarStreamingPanel() override;

  /// @brief Called by RViz once the DisplayContext is available.
  void onInitialize() override;

  /// @brief The size hints of the panel. Both are constants, measured once at the end of
  /// buildUi() (compute_stable_hints()) and never again (only the cap of the minimum height is
  /// applied again when the screen of the panel changes): this panel streams itself to AR, and a
  /// change of its size rebuilds the AR panel, so no page may be able to move what the dock asks
  /// the panel for. See stable_panel_layout.hpp.
  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

  /// @brief Reads the panel's settings from the RViz configuration (base class first), applies
  /// them to the controls and re-resolves them against the environment. Works whether RViz calls
  /// it before or after onInitialize(). See panel_settings.hpp for the keys and the precedence
  /// rule (environment variable, then the saved value, then the default).
  void load(const rviz_common::Config & config) override;

  /// @brief Writes the panel's settings into the RViz configuration (base class first): the
  /// version key and the operator's own values. A value that only the environment supplied is
  /// never written.
  void save(rviz_common::Config config) const override;

  // --- OgreQarDiagnosticsSink ---------------------------------------------
  void on_message(
    qar_ogre_streaming::DiagnosticSeverity severity,
    const std::string & category,
    const std::string & message,
    const std::string & peer_id_hex) override;

  // --- PanelDiagnosticsSink ----------------------------------------------
  /// @brief The Qt panel manager's diagnostics (a panel added, a dialog promoted,
  /// a panel closed, a stream that never served a frame), attached through
  /// `QtPanelStreamingConfig::diagnostics` and forwarded to @ref appendLog and so
  /// to the run script's `.err.log`.
  void on_message(
    qar_qt_streaming::seam::DiagnosticSeverity severity,
    const std::string & category,
    const std::string & message,
    const std::string & panel_key) override;

  // --- RosUiDiagnosticsSink ------------------------------------------------
  void on_message(
    qar_ros_ui::DiagnosticSeverity severity,
    const std::string & category,
    const std::string & message) override;

  // --- Spatial AR interaction -----------------------------------------------
  /// @brief Hand one AR pointer sample to the spatial picker.
  ///
  /// THE entry point for 3D interaction, and deliberately the same
  /// `PanelPointerSample` the panels' input path uses: whatever produces samples
  /// — the QarOS app-volume gesture callback, a hand-ray source, or a test —
  /// pushes here and the armed mode does the rest. Thread-safe: the sample is
  /// queued and drained on the Qt thread by the render tick.
  void submitSpatialSample(const qar_ar_core::PanelPointerSample & sample);

  /// @brief The armed spatial mode, for a host that wants to drive it directly.
  SpatialInteractionController & spatialInteraction() { return spatial_; }

  // --- IPanelControlSink ---------------------------------------------------
  /// A control event from a browser in the headset. Runs on the session's
  /// thread, which is this panel's Qt GUI thread: the router turns it into a
  /// ROS operation, the bridges execute it, and the viewer is acked either way.
  void on_control(
    qar_web_panels::PanelSession & session,
    const qar_web_panels::PanelControlEvent & event) override;

protected:
  /// The first show after onInitialize() schedules the one-time "PANEL SIZE:" report.
  void showEvent(QShowEvent * event) override;
  /// Logs a change of the panel's size ("PANEL SIZE: panel resized"), at most once a second.
  void resizeEvent(QResizeEvent * event) override;

private Q_SLOTS:
  /// Presses Connect once, shortly after load, when QAR_PANEL_AUTO_CONNECT is on (live mode only).
  void scheduleAutoConnect();
  void onStartQar();
  void onStopQar();
  /// @brief "Invite peer" (Connection tab). Enabled only while connected.
  void onInvitePeer();
  /// @brief "Add simulated peer" (Diagnostics tab, Simulated peers): the offline preview's peer.
  void onAddSimulatedPeer();
  void onRemovePeer();
  void onStartStream();
  void onStopStream();
  void onRefreshDiagnostics();
  void onCaptureOffscreenFrame();
  void onCaptureStereoPair();
  void onRenderTick();
  /// @brief "Prime next frame" checkbox toggled (QAR_ADAPTER_PRIME): forward
  /// to the manager; applies at each stream's next show_frame.
  void onPrimeCheckboxToggled(bool checked);
  void runAutoDump();
  void runAutoCapture();
  void runAutoStereo();
  void runAutoMultiPeer();

  // --- ROS topic browser + AR GUI panels -----------------------------------
  void onAddTopic();
  void onRemoveWatchedTopic();

  // --- Exposed AR tools ----------------------------------------------------
  void onRemoveExposure();
  /// The "Allow publishing" / "Make read-only" button of the AR tools tab: the selected topic tool
  /// is made again with the other flag (see reexposeWithWritable()).
  void onToggleExposureWritable();
  void onReopenExposure();
  void onCopyExposureUrl();
  /// The primary button of the list of AR panels, for the row with @p key: stream, show, hide or
  /// stop the panel, by the action the row offers.
  void onArPanelListPrimary(const QString & key);
  /// The "Re-open in AR" button of the list, for the row with @p key.
  void onArPanelListReopen(const QString & key);
  /// The size button of the list: the AR copy of the panel with @p panel_key goes native or
  /// enlarged.
  void onToggleArCopySize(const QString & panel_key);
  void onRefreshStreamablePanels();

  // --- Spatial AR interaction ----------------------------------------------
  void onSpatialModeChanged(int index);
  void onSpatialTargetChanged(int index);
  void onSpatialConfirm();
  void onSpatialCancel();
  void onSpatialClosePolygon();

  // --- AR control panel (Connection tab) -----------------------------------
  /// "Show AR control panel": the first press asks QarOS to show the panel again, a second press
  /// within ten seconds of a refusal creates it again. Only records the press; the QarOS call is
  /// made by the next render tick.
  void onShowArControlPanel();
  /// "Copy page URL": puts the address of the control panel's page on the clipboard.
  void onCopyArControlUrl();

private:
  void buildUi();

  // --- Persisted settings (panel_settings.hpp) ------------------------------
  /// @brief Reads the environment variables of the settings, once, into env_snapshot_. Called
  /// from the constructor; the environment is not read again.
  void snapshotEnvironment();

  /// @brief Resolves user_settings_ against env_snapshot_ into effective_settings_ (the one rule:
  /// an acceptable environment variable, else the saved value, else the default). What the rule
  /// refused is kept in settings_warnings_; reportSettings() logs it.
  void resolveSettings();

  /// @brief Logs the "SETTINGS:" lines of the last resolve: each sentence the rule refused with,
  /// and each setting that an environment variable decides. A sentence is logged once.
  void reportSettings();

  /// @brief Shows effective_settings_ in the controls, under a QSignalBlocker, then does what the
  /// signals would have done (the pick target and the frame go to the controller). A control
  /// whose environment variable decides shows that value, is disabled, and says so in its tool
  /// tip. Safe to call whether or not onInitialize() has run.
  void applySettingsToUi();

  /// @brief An edit of a persisted control: records the operator's own value for @p key
  /// (@p text, validated), re-resolves, and emits configChanged() so RViz knows the
  /// configuration is no longer saved. A text the setting refuses is logged and not kept.
  void onSettingEdited(const char * key, const QString & text);

  /// @brief What the variable of the setting @p key said when the rule refused it: its text,
  /// trimmed and lower-cased. Empty when the variable is unset, empty or was accepted.
  QString refusedEnvironmentText(const char * key) const;

  /// @brief Logs "SETTINGS: <text>" unless that exact text was logged before.
  void logSettingsLine(const QString & text);

  // --- Tabs, status strip and the size log ----------------------------------
  /// @brief Shows the Advanced group when "Show advanced options" is ticked, and the simulated
  /// peers (Diagnostics) when the panel is the offline preview or that box is ticked.
  void refreshAdvancedVisibility();

  /// @brief Keeps "Closed AR panels:" in step with the settings in force. The choice acts only
  /// while "Hide panels in AR instead of closing them" is off (hiding parks every closed window),
  /// so the control is disabled while hiding is on and says why in its tool tip. A control whose
  /// environment variable decides stays disabled, and its tool tip then names the variable first.
  /// Only the enabled state and the tool tip change, never the size of the panel.
  void refreshCloseModeControl();

  /// @brief Once, from a queued call after the first show that follows onInitialize(): logs the
  /// "PANEL SIZE:" report. Idempotent.
  void scheduleSizeReport();
  void reportPanelSizes();

  /// @brief "PANEL SIZE: tab '...' selected; panel WxH unchanged" or "... CHANGED from WxH".
  void logTabSelected(const QString & tab_name);

  /// @brief Logs a pending change of the panel's size that resizeEvent() held back to keep to
  /// one line a second.
  void flushResizeLog();

  /// @brief The cap of the minimum height now: from the available height of the panel's screen
  /// and the height of the main window that holds it (a floating dock is not counted).
  int currentMinimumHeightCap() const;
  /// @brief Computes the minimum height of the panel again from the cap of the moment; the hint
  /// is never measured again. Tells the layout when the minimum changed.
  void refreshMinimumHeightCap();
  /// @brief Connects, once for each window handle, the screen change of the top-level window to
  /// refreshMinimumHeightCap(). Needs the handle, so it runs from showEvent().
  void hookScreenChanges();

  // --- Default dock size ----------------------------------------------------------------------
  /// @brief Gives the dock that hosts this panel the default size, once. load() starts
  /// default_dock_timer_ when the saved configuration asks for it (wants_default_dock_size()); the
  /// delay lets RViz restore its window state first. A docked panel is resized through its main
  /// window, a floating one directly; no dock or no main window leaves the size alone, and so does
  /// an AR panel that is already streaming (a resize would rebuild it). The hint that sizes the
  /// dock is the panel's plus what the dock adds around it (dockChrome()), so that every page fits
  /// the panel. A dock whose column is shared with other docks is held at its height by a temporary
  /// minimum height, the docks streamed to AR keep their height, and a main window whose other
  /// docks cannot give way grows (giveDockHeight()); default_dock_release_timer_ takes the limits
  /// away again about 300 ms later (releaseDefaultDockHold()). Says what it did, with the size the
  /// dock really got.
  void applyDefaultDockSize();

  /// @brief Takes the temporary limits off the docks that applyDefaultDockSize() held, and says
  /// what size the dock has.
  void releaseDefaultDockHold();

  /// @brief Gives @p dock the height @p height (set_dock_height()), keeping the height of every
  /// other dock whose content is streamed to AR (streamedDocksExcept()), and logs what the main
  /// window did: "PANEL SIZE: RViz window grown from <h1> to <h2> px so that '<label>' gets <h>
  /// px." or "PANEL SIZE: RViz window cannot grow (<why>); '<label>' stays <h> px.". The limits
  /// that were set are recorded in @p hold, which the caller releases when the layout has settled.
  DockHeightResult giveDockHeight(
    QDockWidget & dock, const QString & label, int height, DockHold & hold);

  /// @brief The docks other than @p dock whose content is streamed to AR: those whose manager key
  /// has a panel there, and the dock of this panel when it is streamed. Their size must not
  /// change: a size change rebuilds the AR panel.
  std::vector<QDockWidget *> streamedDocksExcept(const QDockWidget * dock) const;

  /// @brief What @p dock adds around this panel (its title bar and frame), as far as it can be
  /// measured now: the size of the dock less the size of the panel, each side kept between 0 and
  /// 120 pixels so that a dock that has not been laid out cannot give a wild number.
  QSize dockChrome(const QDockWidget & dock) const;

  /// @brief The line "PANEL SIZE: default dock size applied: ..." for @p dock and the size it was
  /// asked for.
  void logDefaultDockApplied(const QDockWidget & dock, const QSize & asked);

  // --- A dock is fitted to its content before it is streamed -----------------------------------
  /// One start of a dock stream that waits for the layout to settle: its dock is fitted by a
  /// SettledHeightFit, one look per period of dock_start_timer_.
  struct PendingDockStart
  {
    explicit PendingDockStart(const FitPolicy & policy)
    : fit(policy) {}

    std::string key;                ///< the manager key
    QPointer<QDockWidget> dock;     ///< null once the dock is gone
    DockHold hold;                  ///< the limits that keep the dock and its neighbours
    SettledHeightFit fit;           ///< the looks at the content of the dock, and what they found
    /// What the window said to the latest growth of the dock: why it cannot be made higher.
    WindowGrowth window = WindowGrowth::kNotNeeded;
    /// The hold on the docks was released at a look that found nothing to remove: a dock that is
    /// low again at a later look lost its height to the layout.
    bool hold_released = false;
    /// The fit does not log its looks one by one; its caller says the result once (the fit of
    /// This QAR panel at start, startFit()).
    bool quiet = false;
    /// The height of the dock at the first look.
    int first_height = 0;
    /// Set when the fit ends: its last words (describe_fit_result()) and whether two looks agreed
    /// that no bar is left.
    std::string result;
    bool confirmed = false;
  };

  /// What one look at a pending dock start came to.
  enum class DockStartStep
  {
    Waiting,   ///< look again at the next period
    Finished,  ///< the fit is over and said so; the stream is due
  };

  /// @brief The most height a dock may be asked for: the room of its screen less the clearance.
  int dockRoomHeight(const QDockWidget & dock) const;

  /// @brief When @p widget lives in a dock (an RViz dock or this panel) that is on show: fits the
  /// dock to its content with a SettledHeightFit, so that the AR copy shows no scroll bar and its
  /// QarOS panel is made once, at the final size. The first look is taken at once; the dock is
  /// grown under a hold (giveDockHeight()) when it shows a bar, and the start waits for
  /// dock_start_timer_ (startPendingDockStreams()) for the next looks. The stream is added when
  /// two looks in a row agree after the hold was released.
  /// @return true when the start is queued, false when the stream can be added now.
  bool growDockBeforeStreaming(const QString & key, QWidget * widget);

  /// @brief Takes one look at the content of the dock of @p start and does what the fit asks for:
  /// grows the dock under a hold, releases the hold at the first look that finds no bar, or ends
  /// the fit. One line per look (`fit round`) and one at the end (`fitted to`), in the shapes of
  /// describe_fit_round() and describe_fit_result(); no line may claim that there is no scroll bar
  /// unless two looks agreed. A fit that gives up because the dock did not grow says why with
  /// dock_growth_reason(): what the window said, or that the layout took the height back after
  /// the hold was released.
  DockStartStep advanceDockStart(PendingDockStart & start);

  /// @brief The start of a dock stream is due: takes the next look at each pending start
  /// (advanceDockStart()), and starts the stream of those that are finished
  /// (streamPanelByKey() again, without fitting). A start whose dock is not on show, or whose QarOS
  /// session is not live (arSessionLive()), is dropped with a line instead.
  void startPendingDockStreams();

  /// @brief Does the start of the stream @p manager_key wait for its fit? A dock fit and the fit
  /// of the hidden Displays copy both count.
  bool dockStartWaits(const std::string & manager_key) const;

  /// @brief Is the switch of the panel @p manager_key still on its way? A show or hide waits for
  /// the manager's tick, and a start waits for its fit (a few periods of 100 ms).
  /// Neither is a reason to tell the page that the switch it has drawn is wrong.
  bool panelSwitchWaits(const std::string & manager_key) const;

  /// @brief Drops the start that waits for @p manager_key, if there is one: the limits it put on
  /// the docks come off, its dock-close hook goes, and one line says why: "AR PANEL: '<key>'
  /// start cancelled (<reason>) while its dock was being fitted.", or "... while the copy was
  /// being fitted." for the hidden Displays copy. Whatever the operator or the session does while a
  /// fit is running (Stop, the X of the dock, the switch on the AR control page, a disconnect)
  /// ends the start this way, so that no stream is added after it.
  /// @return true when a start was waiting.
  bool cancelPendingDockStart(const std::string & manager_key, const QString & reason);

  /// @brief cancelPendingDockStart() for every start that waits.
  void cancelPendingDockStarts(const QString & reason);

  // --- This QAR panel is fitted to its pages when it starts -----------------------------------
  /// @brief Arms start_fit_timer_ once, from the first show of the panel: the window state of RViz
  /// is restored by then, and the timer gives the layout the same moment the default dock size
  /// waits for (kDefaultDockDelayMs).
  void armStartFit();

  /// @brief The dock of this panel is made as high as its tallest page needs, once, so that the
  /// panel shows no scroll bar in RViz before it is streamed to AR (growDockBeforeStreaming() does
  /// the same for the stream). Runs from start_fit_timer_: the first call decides, with
  /// start_fit_skip_reason(), whether the dock is fitted at all (no dock, a dock that is not on
  /// show, an AR panel that streams and a fit for the stream of this panel all end it), then takes
  /// one look per period like advanceDockStart(), with the same SettledHeightFit: it only grows
  /// the dock, as far as its screen goes, under a hold that is released at the first quiet look,
  /// and ends when two looks agree. It waits for the default dock size to be applied and settled
  /// first. It starts no stream. Says what it did in one line: "PANEL SIZE: This QAR panel fitted
  /// at start: ..." or "... not fitted at start: <why>".
  void startFit();

  /// @brief The stream of this panel is due while startFit() still looks at its dock: the fit that
  /// runs goes on as the fit of the stream (one fit per dock at a time, so no second resize), with
  /// its looks logged from now on, and the stream is added when it ends
  /// (startPendingDockStreams()). @p widget is the panel, whose dock the X hook watches meanwhile.
  /// @return true when a fit at start took over, and the stream waits for it.
  bool adoptStartFit(QWidget * widget);

  /// @brief Can an AR panel be started now? The AR panel manager exists and, in live mode, the
  /// QarOS session is connected.
  bool arSessionLive() const;

  // --- Test markers (Diagnostics tab) ---------------------------------------------------------
  /// What the two environment variables of the test markers allow: the python and the script to
  /// run, or the reason there is nothing to run.
  struct TestMarkersSetup
  {
    QString python;
    QString script;
    QString problem;  ///< empty when both variables name an existing file
  };
  /// @brief Reads QAR_PANEL_TEST_MARKERS_PYTHON and QAR_PANEL_TEST_MARKERS_SCRIPT and checks that
  /// both files exist.
  TestMarkersSetup testMarkersSetup() const;

  /// @brief Brings the button in step with the process: "Stop test markers" while one runs, else
  /// "Start test markers", enabled only when the setup allows it, with a tool tip that says what is
  /// missing when it does not. The button's text changes; the size of the panel does not.
  void refreshTestMarkersUi();

  /// @brief The button: starts the publisher, or stops the one that runs.
  void onTestMarkersClicked();

  /// @brief Starts the python script in a QProcess that has the environment of this process.
  /// Never waits for it: the output arrives as signals, one log line a second at most.
  void startTestMarkers();

  /// @brief Asks the running process to end (kill, no waiting). The finished signal does the rest.
  void stopTestMarkers();

  /// @brief Moves what the process printed into the log, line by line, "TEST MARKERS: <line>".
  /// @param final_read the process has ended: a last line without a line break is logged too.
  void drainTestMarkersOutput(bool final_read);

  /// @brief Logs one line of the output as "TEST MARKERS: <line>", unless a line was logged less
  /// than a second ago: then it is only counted, and the next line shown says how many were.
  void logTestMarkersLine(const QByteArray & line);

  /// @brief The process has ended: logs how (stopped, or its exit code), forgets it and frees it
  /// later. @p crashed is the process's exit status being a crash.
  void finishTestMarkers(int exit_code, bool crashed);

  /// @brief Ends the process object without waiting for the process: none of its signals reaches
  /// this panel, a running process is killed and the object is deleted at once (it is told first
  /// that the process is over, so that ~QProcess has nothing to wait for). For the destructor:
  /// neither the panel nor the unload of the plugin may wait, and the object cannot outlive the
  /// plugin, because its virtual table is in the plugin.
  void releaseTestMarkersProcess();

  // --- ROS topic browser, AR GUI panel and AR tool helpers -----------------
  /// @brief Topics, services AND actions, from qar_ros_ui::GraphDiscovery.
  /// Actions are not a graph entity and have to be recovered from their
  /// protocol, which is exactly what that component does (and cross-checks
  /// against rcl_action).
  std::vector<RosGraphEntry> queryRosGraph();

  /// @brief Create the ROS node handles + the three bridges, once.
  /// @return empty on success, else a human-readable reason.
  QString ensureRosBridges();

  /// @brief Start the HTTP/WebSocket server that serves generated panels, once.
  QString ensureWebPanelServer();

  /// @brief Introspect, generate and serve one AR tool, and make it a tab of the Topics panel.
  /// The tool has no QarOS panel of its own: its page is composed into the page of the Topics
  /// panel (see the Topics panel section below). Nothing here makes a QarOS call, so this never
  /// blocks the Qt thread. A 13th tool is refused with ar_topics::kRefusalFull.
  QString exposeEntity(const AddTopicSelection & selection);

  /// @brief Tear one exposure down: page, session, subscription, registry row and its tab of the
  /// Topics panel (a tool that is made again keeps its tab, see reexposeWithWritable()). Makes no
  /// QarOS call.
  void retireExposure(RosEntityKind kind, const QString & name);

  /// @brief Make the AR tool of the topic in @p row again with @p writable as its publish flag:
  /// the entity is copied, retireExposure() takes the old tool down and exposeEntity() makes the
  /// new one, which takes the tab of the old one over (same content id, same place). The old page
  /// meets a 404, as after "Remove tool". If the new tool cannot be made, the old flag is tried
  /// again. Empty on success, else the reason. Qt thread only; makes no QarOS call.
  QString reexposeWithWritable(const ExposedEntity & row, bool writable);
  /// @brief The index of the tool with @p panel_id in ar_tools_ / of the row in the registry; the
  /// size of the list when there is none.
  std::size_t arToolIndex(const std::string & panel_id) const;
  std::size_t exposureIndex(const std::string & panel_id) const;
  /// @brief After reexposeWithWritable() made a tool again: moves it from the end of ar_tools_
  /// (index @p tool_index) and of the registry (@p row_index) back to its old place, so that the
  /// order of the lists stays.
  void putExposureBack(
    RosEntityKind kind, const std::string & name, std::size_t tool_index, std::size_t row_index);

  /// @brief Set the text and the state of the writable toggle from the selected tool.
  void refreshExposureWritableButton();

  /// @brief Mirror the registry into exposure_list_.
  void refreshExposureList();

  /// @brief Per-tick work for the generated panels: push new ROS values at each panel's own
  /// cadence, and give the service/action bridges their timeout tick.
  void tickArToolPanels();

  /// @brief Currently selected row of exposure_list_, or nullptr.
  ExposedEntity * selectedExposure();

  /// @brief Build the message-type -> Display-class index once, from every
  /// rviz_common::Display plugin manifest pluginlib knows about.
  void ensureDisplayCatalog();

  /// @brief Instantiate the RViz Display for @p selection and point it at the
  /// topic. @return empty on success, else a human-readable reason.
  QString createDisplayForTopic(const AddTopicSelection & selection);

  /// @brief Add @p selection to the watch list, ignoring duplicates.
  void pinWatchedTopic(const AddTopicSelection & selection);

  /// @brief Bring up the Qt->QarOS panel manager once the QAR session is live.
  /// @return empty on success, else a human-readable reason.
  QString ensurePanelManager();

  /// @brief Makes the panel manager from @p config: gives it this panel as its diagnostics sink,
  /// the close mode the settings call for and the ground rule for the dialogs it promotes. The
  /// sender factory and the input source are the caller's (ensurePanelManager() takes them from
  /// the QarOS session).
  /// @return empty on success, else the reason.
  QString startPanelManager(qar_qt_streaming::QtPanelStreamingConfig config);

  /// @brief The close mode the settings call for. "AR Visibility" = hide means park: a window
  /// that closes only hides its AR panel, and nothing is closed while a session runs. Otherwise
  /// it is the "AR Panel Close Mode" choice (destroy or notice). Park is never a value of that
  /// choice: the visibility switch selects it.
  qar_qt_streaming::PanelCloseModeChoice closeModeFromSettings() const;

  /// @brief Tells the panel manager, when there is one, the close mode the settings call for
  /// now. Called after every re-resolve of the settings, so a change of either setting acts on
  /// the closes that follow; a panel that is already parked stays parked.
  void syncPanelCloseMode();

  /// What a window that closes comes to under @p mode, as a clause for a log line.
  static QString closeModeSentence(qar_qt_streaming::PanelCloseMode mode);

  /// A pose after the ground rule: where it ended up and by how much it was raised.
  struct GroundedPose
  {
    QarPose pose{};
    float raised_m = 0.0f;       ///< 0 when the panel was high enough already
    float ground_room_y = 0.0f;  ///< the room height of the RViz ground it was measured against
  };

  /// @brief Applies the ground rule (panel_ground_rule.hpp) to a panel of @p height_m metres
  /// whose top edge is centred at @p top_centre: the lower edge ends up at least 0.10 m above the
  /// RViz ground. The live scene placement is read first; while QarOS has not reported one the
  /// ground is the centre height of the app volume (@ref volume_center_y_m_). Only raises.
  GroundedPose liftAboveGround(const QarPose & top_centre, float height_m);

  /// @name The size of the AR copy of a Qt panel (ar_copy_scale.hpp)
  /// @{

  /// The choice of the "AR Copy Size" setting in force.
  ArCopySize globalArCopySize() const;
  /// The factor of an enlarged copy ("AR Copy Scale" in force).
  double arCopyEnlargedFactor() const;
  /// The size @p key gets: the choice made for that panel, else the setting.
  ArCopySize arCopySizeFor(const std::string & key) const;
  /// The scale of the copy of @p widget under @p key: the factor and the render scale for the size
  /// that applies to the key, lowered where the copy would be taller than kArCopyMaxHeightM. The
  /// heights are the ones the manager gives a panel streamed with the scaled options.
  ArCopyScale arCopyScaleFor(const std::string & key, const QWidget & widget) const;
  /// The scale the panel of @p dialog (opened from the panel under @p owner_key) is made at, by
  /// one of two rules that the dialog window itself decides (the style it is drawn with).
  ///
  /// A dialog drawn with the enlarged-controls style - it was made below an AR copy, whose style
  /// reaches every window made below it - is streamed at the size of that copy: the overall
  /// factor of the copies for the metres and the render scale, lowered where the dialog would be
  /// taller than kArCopyMaxHeightM, so it shows the controls and the text its copy shows (the
  /// text is given by ArDialogCopyText). Any other dialog gets the whole-panel scale of a
  /// panel that has no AR copy of its own: the factor of the setting for the metres and the
  /// render scale together, one at native size, lowered under the same height; the size is the
  /// owner's own choice, else the setting. The answer is kept for the log line that
  /// reportDialogScale() writes once the panel exists. Empty when there is no panel manager.
  /// Qt thread; no QarOS call.
  std::optional<qar_qt_streaming::QtPanelStreamManager::DialogScale> dialogScaleFor(
    const std::string & owner_key, const QWidget & dialog);
  /// Logs what the panel of @p dialog got (the scale the manager reports, which is the stream's
  /// own: the answer of dialogScaleFor(), or the scale a revived slot kept) as the line of
  /// ar_dialog_scale_line(); nothing for a dialog that dialogScaleFor() was not asked about.
  void reportDialogScale(
    const std::string & owner_key, const QWidget & dialog,
    const qar_qt_streaming::QtPanelStreamManager::DialogScale & applied);
  /// The step between two slots of the panels the operator streams: the native step, times the
  /// factor of the setting while the setting says enlarged.
  float panelSlotStepM() const;
  /// The factor of the enlarged copy of @p key that the caption and the AR panels list name: the
  /// running factor while the key streams (the height limit may have lowered it), else the factor
  /// the next stream starts with.
  double arCopyShownFactor(const std::string & key) const;
  /// The size of the AR copy of @p key as the caption of its switch on the AR control page names
  /// it: the factor in force ("2x", "1.5x") or "native"; empty for a key whose copy is not scaled.
  std::string arCopyCaptionSize(const std::string & key) const;
  /// The widget that @p key streams, or nullptr: the AR copy of this panel (this panel itself
  /// while it has none), the hidden Displays copy, the AR copy of a dock or the dock content.
  QWidget * arCopyWidgetFor(const std::string & key) const;
  /// The factor of the "AR Copy Overall Scale" in force (the metres and the render scale of a copy
  /// that draws its controls larger).
  double arCopyOverallFactor() const;
  /// True when @p key streams an AR copy whose controls a style draws larger (and not the panel
  /// itself): the hidden Displays copy, this panel while it has its own copy, a dock that has one.
  bool usesControlsCopy(const std::string & key) const;
  /// True when @p key has such a copy or will get one when it streams (the caption of a key that
  /// does not stream yet).
  bool controlsCopyExpected(const std::string & key) const;
  /// The style of the copies at @p factor, made on first use and kept for the life of the panel.
  qar_qt_streaming::EnlargedControlsStyle * arControlsStyle(double factor);
  /// The style a copy of @p key has now: the style of the enlarged factor, or null at native size.
  QStyle * arCopyStyleFor(const std::string & key);
  /// Gives @p copy the style of @p key (the copy of this panel through set_style()) and records
  /// the factor. @return true when the style changed.
  bool applyArCopyStyle(const std::string & key, QWidget & copy);
  /// applyArCopyStyle() for the copy of @p key when the size in force differs from the style the
  /// copy has, then the copy is fitted again: at once while it streams, else at its next stream.
  /// @return true when the style changed.
  bool restyleArCopy(const std::string & key);
  /// The height a fit of the copy of @p key ended with at the style it has now, or @p fallback
  /// when none ended at that style. A restyle of a copy that streams uses it, so the copy takes
  /// its new width and its height in one size change and its fit only confirms the height.
  int fittedArCopyHeight(const std::string & key, int fallback) const;
  void rememberFittedArCopyHeight(const std::string & key, int height);
  /// The width of the copy of @p key: @p base_width widened for the factor of its style.
  int arCopyWidthFor(const std::string & key, int base_width) const;
  /// @brief The AR copy of the dock (or of this panel) @p key whose content is @p dock_content:
  /// made once per key and kept for the life of the panel. Null with an empty @p error when the
  /// panel has no AR copy (the caller streams the panel as built); null with @p error set when
  /// making it failed (logged; the key is streamed as built from then on).
  QWidget * arCopyForDock(const std::string & key, QWidget * dock_content, QString & error);
  /// The AR copy of this panel (qar_panel_ar_copy.hpp), made once; null as arCopyForDock().
  QWidget * ensureSelfArCopy(QString & error);
  /// The controls of this panel as a QarPanelView (the original side of the binder).
  QarPanelView desktopView() const;
  /// The AR panels list and the Hub group of the AR copy of this panel, or null.
  ArPanelListWidget * copyArPanelList() const;
  HubConnectionWidget * copyHubWidget() const;
  /// One pass of the binder of the AR copy of this panel, when it exists and its key streams.
  void syncSelfArCopy();
  /// The tab of the AR copy of this panel changed in AR.
  void onSelfArCopyTabChanged(int index);
  /// @name The fit of an AR copy (the policy of the hidden Displays copy; the copy of this panel
  /// has no rows to trim and takes the need of its pages)
  /// @{
  /// Starts the fit of the copy of @p key; with @p stream_when_done the stream follows its end
  /// (streamPanelByKey() comes back with ar_copy_fit_resumed_ set). @return true when a fit runs.
  bool beginArCopyFit(const std::string & key, bool stream_when_done);
  /// One look at every copy that is being fitted (ar_copy_fit_timer_).
  void advanceArCopyFits();
  /// Ends the fit that waits to stream @p key without a stream, and says why.
  /// @return true when such a fit ran.
  bool cancelArCopyFit(const std::string & key, const QString & reason);
  /// True while a stream of @p key waits for the fit of its copy.
  bool arCopyFitWaits(const std::string & key) const;
  /// @}
  /// Takes the size in force for @p key to a stream that exists: the metres and the render
  /// scale go to the manager (QtPanelStreamManager::set_panel_scale; nothing waits), the ground
  /// rule is applied again to the changed height, and the switch is logged. Nothing is closed and
  /// no QarOS panel is made here. A key that has no stream, or whose scale does not change, is
  /// left alone.
  void applyArCopySize(const std::string & key);
  /// applyArCopySize() for every key that has a stream and no choice of its own; with
  /// @p with_own_choices also for the keys that have one (a loaded configuration changed them).
  void applyArCopySizeToAll(bool with_own_choices = false);
  /// applyArCopySize() for every enlarged copy of @p snapshot that is taller than
  /// kArCopyMaxHeightM, which a dock made taller in RViz can cause. Reads the snapshot the status
  /// readout takes anyway; no QarOS call.
  void lowerArCopiesOverHeightLimit(
    const qar_qt_streaming::seam::PanelDiagnosticsSnapshot & snapshot);
  /// @}

  /// @brief Where the top edge of a panel with a fixed place hangs, at the room point
  /// (@p room_x, @p room_z): the room height kFixedPanelTopM with QAR_PANEL_FIXED_POSES=room (the
  /// default), that height above the RViz ground with `ground` (fixed_panel_top_y()). The ground
  /// rule (liftAboveGround()) is applied to the result as before.
  QarVector3 fixedPanelPosition(float room_x, float room_z);

  /// @brief Reads QAR_PANEL_AR_FRAME (four insets and optionally the fit margin), else
  /// QAR_PANEL_AR_HEADROOM (parse_ar_frame()) into @ref ar_frame_: the library default when
  /// neither is set or the one that is set is not acceptable (the latter with a `LIVE: WARNING:`
  /// line), and says the result and the variable it came from in one `LIVE: AR panel frame`
  /// line. Called at the first connect, before the panel manager exists; the manager is given
  /// the value in startPanelManager().
  void readArFrame();

  /// Says that @p grounded was raised ("AR PANEL: '<label>' raised by ..."); nothing when it was
  /// not.
  void logGroundRaise(const QString & label, const GroundedPose & grounded);

  /// One window that can be streamed into AR: the entry of the desktop's panel list and of the
  /// AR control panel's list.
  struct StreamableEntry
  {
    QString key;                ///< the manager key
    QString label;              ///< the text of the entry in the desktop's list
    QString title;              ///< the name the AR control panel shows
    QPointer<QWidget> widget;   ///< null while the window does not exist yet
  };

  /// @brief Walks the windows that can be streamed, in the order of the desktop's list: this
  /// panel first, then every other dock widget RViz hosts, the video panels and, last, the
  /// hidden Displays copy. Touches no control, so the AR control panel can read it often.
  std::vector<StreamableEntry> collectStreamableEntries();

  /// @brief What the list of AR panels needs to know about every entry: this panel, the docks,
  /// the streamed dialogs, the video panels, the Displays copy and the AR control panel
  /// instances, from the panel list, the stream manager's diagnostics and the size choices.
  /// Calls no QarOS function.
  std::vector<ArPanelListInput> collectArPanelListInput();

  /// @brief Gives the list of AR panels its rows (a cell is written only when its text
  /// changed) and tells it whether a panel may be streamed now. Cheap enough for the pace of
  /// updateArPanelStatus(); a no-op before the controls exist.
  void updateArPanelList();

  /// @brief The docks of RViz's main window that belong in the list: the open ones, and a closed
  /// one for as long as its AR panel still streams. This panel's own dock is left out. The
  /// window is found through the parent chain, so the list is complete while this panel floats.
  std::vector<DockEntry> streamableDocks();

  /// @brief Looks at the docks and, when the list changed since the last look, refreshes the
  /// desktop's list (the selection stays), marks the AR control page dirty and logs the change.
  /// RViz has no signal for a panel that comes or goes, so this is the detection: a walk over the
  /// direct children of the main window. Unless @p force, a look at most every 500 ms.
  void pollDockCensus(std::chrono::steady_clock::time_point now, bool force);

  /// @brief Repopulate the streamable-panel list: this panel first, then every
  /// other dock widget RViz currently hosts.
  void refreshStreamablePanels();

  /// @brief What "Stream to AR" does for the entry @p key of the panel list. A panel that
  /// is hidden in AR is shown again; one that is streaming is left alone; a parked one is
  /// revived onto its window; any other starts a stream (a new QarOS panel on the next tick) or
  /// revives a retired one. Every refusal is the last error.
  /// @return false when nothing is streaming for @p key afterwards.
  bool streamPanelByKey(const QString & key);

  /// @brief THE close for a panel the OPERATOR chose to stream — the "Stop streaming"
  /// button, the sweep for a destroyed widget and a closed RViz dock all end here, so the
  /// manager's close mode applies to each of them alike.
  ///
  /// Forgets the host's own bookkeeping (@ref streamed_panels_, the dock hook),
  /// then asks the manager to close the panel (QtPanelStreamManager::close_panel):
  /// by default the AR panel is closed and its video sender destroyed, under
  /// `QAR_PANEL_CLOSE_MODE=notice` it becomes the closed-window notice, and while "AR
  /// Visibility" says hide it is parked: hidden in AR, its QarOS panel and sender kept until the
  /// session ends. Logs the outcome in words that say which one happened. Dialog panels are not
  /// closed here, the manager sweeps those itself.
  /// @param short_reason the phrase the manager's close line carries ("closed in
  ///        RViz", "stopped in RViz").
  /// @param notice_text what the notice says in notice mode (a full sentence).
  /// @return false if the manager was not streaming @p manager_key, unless a start of that stream
  ///         was waiting for its dock to be fitted: it is cancelled (cancelPendingDockStart()) and
  ///         the answer is true.
  bool closeStreamedPanel(
    const std::string & manager_key, const QString & short_reason, const QString & notice_text);

  /// @brief When @p widget lives in an RViz dock, close its AR panel (per the close mode:
  /// closed, a notice, or hidden and parked) when that dock is closed (its X button). RViz hosts
  /// every panel in an `rviz_common::PanelDockWidget`, an exported class whose `closed()`
  /// signal is emitted from its `closeEvent`, and without this hook the AR panel of a closed
  /// dock would go on streaming a blank rectangle. Re-showing the dock does NOT
  /// restart the stream: the operator streams it again with "Stream to AR".
  ///
  /// A widget with no such ancestor (an "Open video in AR" panel, which is
  /// parentless) is left alone. Replaces any hook already on @p manager_key.
  /// @param say false: the line that names the dock is not logged. The start of a stream that
  ///        waits for its dock to be fitted puts the hook in without it, so that the operator
  ///        closing the dock meanwhile ends the start; the line follows when the stream is added.
  void watchDockClose(const std::string & manager_key, QWidget * widget, bool say = true);

  /// @brief Drop the dock hook for @p manager_key, if there is one.
  void unwatchDockClose(const std::string & manager_key);

  /// @brief Choose the display name a NEW QarOS panel is created under, and write it to
  /// `options.display_name`. Called right before `panel_manager_->add_panel()`, and not for a
  /// start that only revives a retired slot, which creates no QarOS panel. The first panel of
  /// this process under a name keeps it; every later one gets `<name> (2)`, `<name> (3)`, ...
  /// The reason, and what the numbering does not prevent, is in panel_display_names.hpp. One
  /// "AR PANEL:" log line when the name changes.
  /// @param key the panel's manager key: for that log line only, it never changes.
  /// @param options the options the panel is about to be added with.
  void applyUniqueDisplayName(
    const std::string & key, qar_qt_streaming::PanelStreamOptions & options);

  /// @brief Create the hidden RViz Displays panel (once) and stream it into AR as
  /// kHiddenDisplaysKey. Idempotent: calling it while that stream is live does
  /// nothing, and calling it after the stream is gone - "Stop streaming", or the operator
  /// closing the AR panel - brings it back.
  ///
  /// The widget is a NEW instance of RViz's Displays panel (class `rviz_common/Displays`,
  /// made through the main window's panel factory - see hidden_rviz_panel.hpp), bound to
  /// the same display tree, shown OFF-SCREEN at a fixed size (QAR_PANEL_HIDDEN_DISPLAYS_SIZE,
  /// default 480x720) so it can be captured and clicked but never appears on the desktop.
  /// Checkbox toggles, edits and Add/Remove/Rename made through it act on the real
  /// displays. It is never added to streamed_panels_ and stopping its stream never hides,
  /// closes or deletes the widget.
  ///
  /// Every failure is logged and the plugin carries on without the feature; nothing here
  /// can throw out.
  ///
  /// The copy is made as high as its display tree needs before it streams: a SettledHeightFit
  /// takes a look every 100 ms (hidden_displays_fit_timer_) and the stream is added when the fit
  /// is over, so that its QarOS panel is made once, at the final size, and its first frame shows
  /// no scroll bar. A size from QAR_PANEL_HIDDEN_DISPLAYS_SIZE is the operator's and is not fitted.
  /// @return empty on success (including "already streaming" and "being fitted"), else the reason.
  QString startHiddenDisplaysStream();

  /// @brief The part of startHiddenDisplaysStream() that follows the fit: clears a stale stream,
  /// places the copy and adds the stream, then says so. Called at once when the copy is not
  /// fitted, else by advanceHiddenDisplaysFit() when the fit is over.
  /// @return empty on success, else the reason.
  QString streamHiddenDisplaysPanel();

  /// @brief Starts the fit of the hidden Displays copy, when it has not been fitted yet and its
  /// size is not the operator's: creates the fit and arms hidden_displays_fit_timer_.
  /// @return true when a fit runs now.
  bool beginHiddenDisplaysFit();

  /// @brief One look at the hidden Displays copy (hidden_displays_fit_timer_): resizes it, waits,
  /// or ends the fit and adds the stream. One `fit round` line per look and one `fitted to` line
  /// at the end, with the key 'hidden:Displays'. Ends the fit with a line when the QarOS session
  /// is no longer live.
  void advanceHiddenDisplaysFit();

  /// @brief Ends the fit of the hidden Displays copy without a stream, if one runs, and says why:
  /// "AR PANEL: 'hidden:Displays' start cancelled (<reason>) while the copy was being fitted.".
  /// The copy keeps the size it has and is fitted again at the next start.
  /// @return true when a fit was running.
  bool cancelHiddenDisplaysFit(const QString & reason);

  /// @brief Watches the display tree of the hidden Displays copy, once, when its stream is added:
  /// whenever the model of the tree inserts or removes rows, or the tree expands or collapses an
  /// item, onHiddenDisplaysTreeChanged() runs.
  void watchHiddenDisplaysTree();

  /// @brief The display tree of the copy changed. While the copy streams this starts
  /// hidden_displays_census_timer_ (one second) unless it runs, and when it fires the library is
  /// asked for a census of the copy under the reason `display tree changed`
  /// (requestHiddenDisplaysCensus()): at most one a second, taken after the changes of a burst of
  /// rows have come in. Diagnostic only: the copy is not fitted again, because a size change of a
  /// streamed panel rebuilds its AR panel.
  void onHiddenDisplaysTreeChanged();

  /// @brief The wait after a change of the display tree is over: asks for the census.
  void requestHiddenDisplaysCensus();

  /// @brief What startHiddenDisplaysWhenAPeerStreams() calls once the first peer's 3D stream is
  /// open: startHiddenDisplaysStream() unless QAR_PANEL_HIDDEN_DISPLAYS says off (then it says so,
  /// once, and does nothing). The copy waits for that stream so that it is not created before
  /// anything can receive it. The variable only switches the AUTOMATIC start off; "Stream panel
  /// to AR" on the entry in the panel list still works.
  void startHiddenDisplaysStreamOnConnect();

  /// @brief Whether the Displays copy starts when a peer streams: the environment variable when it
  /// decides, else the entry of the RViz configuration for it, else the setting.
  bool hiddenDisplaysStartWanted() const;

  /// @brief Called by driveLiveStreaming() on every tick: once a connect is pending for the
  /// hidden Displays copy and some peer has a 3D stream, says that the copy waited for it and
  /// starts it (startHiddenDisplaysStreamOnConnect()). Does nothing before that.
  void startHiddenDisplaysWhenAPeerStreams();

  /// @brief Show the hidden panel and every AR copy of a dock again if something hid them, and say
  /// so once. Called from tickArPanels(). A hidden Qt widget is not painted, so a hidden copy
  /// would stream a blank rectangle.
  void keepArCopiesShown();

  /// @brief One capture/submit cycle for every streamed AR panel. Also retires
  /// streams whose source widget has been destroyed.
  void tickArPanels();

  /// Ask for one AR-panel input pump from a POSTED event, coalescing repeats.
  ///
  /// NOT called inline. Delivering an AR click runs arbitrary widget code, and
  /// RViz's own "Add" buttons answer with `QDialog::exec()` — a nested event
  /// loop that does not return until the dialog closes. Entered from inside
  /// onRenderTick() (a QTimerEvent), that loop makes Qt refuse to re-deliver
  /// THAT timer for as long as it runs, and the whole render tick dies with it:
  /// no panel capture, no stereo submit, a frozen headset. Entered from a posted
  /// event instead, the timer is not on the stack, keeps firing inside the
  /// nested loop, and the stream survives the dialog: the heartbeat shows no gap
  /// while a dialog is open. See qar_qt_streaming docs/ARCHITECTURE.md, "Popups
  /// and dialogs".
  void scheduleArPanelInputPump();

  /// @brief Refresh the AR-panel status line from the manager's diagnostics. The text is compact:
  /// the input line, the `panels:` line and one short line per panel (its size, the frames sent
  /// and the flags that apply). The long per-panel counters are in the heartbeat. When the lines
  /// would not fit the box without a scroll bar, the last panel lines are left out and a line says
  /// how many.
  void updateArPanelStatus();

  void appendLog(const QString & line) const;
  /// @brief Emit the periodic tick/FPS heartbeat if the period has elapsed.
  void emitHeartbeat();

  /// @brief Name the step that follows for the stall watchdog (a string literal); a no-op
  /// without a watchdog.
  void stallStep(const char * step) const;
  /// @brief Make the stall watchdog and start its thread (QAR_STALL_DUMP=1 adds the dump).
  void startStallWatchdog();
  /// @brief Put the breadcrumbs of RViz's own frame on Ogre's root, when the root exists.
  void installFrameBreadcrumbs();
  /// @brief Write the stall that has ended since the last tick into the panel log.
  void mirrorStallReport();
  // --- The QAROS session (session owner) ----------------------------------------
  /// @brief Makes the session owner when there is none. Later calls pass the Hub settings (mode,
  /// host, port) to the existing owner when they changed; it applies them at its next connect. The
  /// owner is never destroyed and made again: it, and the QAROS library it holds, live until the
  /// panel is destroyed. GUI thread; makes no QAROS call and never waits.
  void ensureSessionOwner();
  /// @brief Starts the process exit guard once per process (QAR_EXIT_GUARD=off turns it off) and
  /// connects its arming to the quit of the application. Also starts the thread on which the
  /// owner of a closed panel ends and notes the quit for ownerEndsOffTheQtThread(). Called before
  /// the first owner is made.
  void startExitGuardOnce();
  /// @brief True while RViz keeps running after this panel: the application is not quitting and
  /// the thread for a leaving owner runs. Qt thread.
  bool ownerEndsOffTheQtThread() const;
  /// @brief Ends the session owner of this panel (destructor). When RViz keeps running the last
  /// reference goes to the owner thread, so that its bounded wait never holds the GUI; otherwise
  /// the wait is here, as the exit has no window left to freeze. Qt thread.
  void endSessionOwner();
  /// @brief A Connect click that waited for an owner that is still ending: starts the connect
  /// when the previous owner is gone and keeps the wait text on screen meanwhile. Called by every
  /// render tick; waits for nothing.
  void tickConnectWait();
  /// @brief Writes `GRAPH: reading the ROS graph took <ms> ms (<n> topics)` when a read of the
  /// graph of RViz's node on the Qt thread, begun at @p began, took 20 ms or more. At most one
  /// line a second. Qt thread.
  void noteGraphRead(std::chrono::steady_clock::time_point began, std::size_t topics);
  /// When the last graph-read line was written.
  std::chrono::steady_clock::time_point graph_read_logged_{};
  /// @brief The configuration of the owner: the settings in force and the environment. Logs how
  /// the QAROS library logging was decided; call it when the owner is made.
  qar_qar_adapter::SessionOwnerConfig makeSessionOwnerConfig();
  /// @brief The panel is connected to QarOS but streaming is paused: the session, the render
  /// factory and everything built on them stay, and "Connect to QarOS" resumes.
  bool streamingPaused() const;
  /// @brief Drains the owner's events and the lines its log sink queued. Called by every render
  /// tick; makes no blocking call.
  void pollSessionOwner();
  void handleSessionEvent(const qar_qar_adapter::SessionEvent & event);
  /// @brief The owner gave the session up (kLost). The first time of a loss it logs it and
  /// releases everything built on the session; every time it hands the session back so that the
  /// owner can release it and join the Hub again. A failed automatic attempt reports the loss
  /// again, so this runs more than once per loss.
  void onSessionLost(const std::string & cause);
  /// @brief The owner is in kRunning after a loss: says so and which AR panels come back.
  void onSessionRejoined();
  /// @brief The automatic rejoin is over without a session (the person stopped it, or it failed
  /// for a reason another attempt does not fix): nothing is restored any more.
  void onAutomaticRejoinEnded();
  /// @brief Four times a second while a session is joined: samples the 3D streams for the
  /// words of the status strip and watches whether streams come back after the Hub did.
  void sampleStreamHealth();
  /// True while the session owner lists @p id as an online, served target, or while the 3D
  /// senders are held for a restarting Hub (a cached table; no QarOS call).
  bool targetStaysOnline(const QarPeerId & id) const;
  /// @brief The consumer's verdict: the Hub answers again but no stream comes back for a long
  /// time, so the session is given up as lost and joined again.
  void judgeSessionAfterHub(std::uint64_t frames_submitted, bool target_online);
  /// @brief After a rejoin, once a 3D stream runs: streams the AR panels that were open at the
  /// loss again, one per tick.
  void restorePanelsWhenAPeerStreams();
  /// @brief What the RViz configuration says was on in AR: the plan of the "AR State" record that
  /// load() read, kept until the first connect after it. Once a session is ready and a peer
  /// streams, the panels of the plan that are on are queued after the panels of panels_to_restore_
  /// and restored the way the panels of a lost session are, one per tick.
  void queuePanelsOfTheConfig();
  /// @brief The AR panels as the "AR State" record would write them now: the panels that stream
  /// (and the Displays copy, on or off), the queued ones and the size choices; while no session
  /// runs, or the plan of the configuration is not applied yet, the panels the plan or the last
  /// session had, with the size choices of the moment.
  ArRestorePlan currentArState() const;
  /// @brief The panels part of currentArState().
  std::vector<ArPanelState> currentArPanels() const;
  /// @brief One step of the restore of the AR tools and the watched topics of the plan: the
  /// first step pins the watched topics, each later step exposes one tool. Only local work: no
  /// QarOS call, no ROS call that waits. Called on every tick; does nothing when no step is left.
  void restoreArToolsStep();
  /// @brief The TF tree of the plan, as a step of restoreArToolsStep(): the bridge, the tab and
  /// the view (mode, list, rotation and the frames A and B).
  void restoreTfTab();
  /// @brief The last steps of the restore of the Topics panel, once every tab is exposed and the
  /// Qt panels of the plan are started: the tabs of the ring are popped out (the ring serves them
  /// one a second), the active tab and the Topics panel are set, the main page gets its tab and
  /// help view, and when the ring holds what it should, one line `Restored: ...` goes to every
  /// control page. Only local work. Called on every tick; does nothing when no restore is left.
  void restoreTopicsLayoutStep(std::chrono::steady_clock::time_point now);
  /// @brief Sends @p text as the answer of every control page (the pages of the instances and the
  /// preview), once in the log.
  void answerAllArControlPages(const std::string & text);
  /// @brief Remembers the tab, the filter and the help view of @p view as the ones to seed new
  /// pages with and to save; the configuration is marked changed when they differ.
  void noteControlViewSeeds(const ArControlPanelView & view);
  /// @brief The owner is in kRunning: makes the render factory and starts its attach, which the
  /// owner's thread carries out. pollAttach() finishes the connect.
  void onSessionRunning();
  /// @brief While the attach runs: looks at the factory's attach state on every tick, finishes the
  /// connect when the app volume is there and takes the failure path when it is not. Makes no
  /// QarOS call that waits.
  void pollAttach();
  /// @brief The render factory exists, its attach is done and the owner's session is open: the
  /// panels may be made.
  bool sessionReadyForPanels() const;
  /// @brief Qt-thread wiring once qar_factory_ exists (manager, state, logs). Also the resume of a
  /// paused session: everything it starts is idempotent.
  void finishLiveConnect();
  /// @brief Hands the GPU progress watch of qar_factory_ to the 3D render scheduler and to the gate
  /// of RViz's frames (gpu_frame_gate_); without a factory both are cleared, which opens them.
  void wireGpuGate();
  /// @brief The Config of the render factory: clip planes, depth scale, the app volume, the GL
  /// submit mode, read from the environment.
  qar_qar_adapter::QarCApiSenderFactory::Config makeFactoryConfig();
  /// @brief Asks the Hub to start the apps of QAR_PANEL_INVITE_PEERS ("hololens:<host>,
  /// headset:<host>"). This-PC mode only; each invite is asynchronous. Once per session: a resume
  /// logs one line and sends nothing.
  void inviteFromEnvironment();
  /// @brief Releases everything built on the QAROS session in the order of the teardown: the 3D
  /// streams, the gesture subscription, the QarOS panels (hidden, then let go), the panel manager,
  /// the render factory. Leaves the session itself to the owner. GUI thread; safe to call twice.
  /// @param update_ui false in the destructor, where the lists of the panel and of RViz's docks
  /// are not read.
  /// @param session_lost true when the owner gave the session up: the streamed RViz panels are
  /// remembered (panels_to_restore_) and come back after the rejoin.
  void releaseSessionConsumers(
    const QString & reason, bool update_ui = true, bool session_lost = false);
  /// @brief Hides a URL panel and lets go of it (the next session finds it by its name), or
  /// closes it when "AR Visibility" says close.
  void releaseUrlPanel(const std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> & adapter);
  /// @brief Refreshes the Connection tab, the status strip and the buttons from the facts.
  void refreshConnectionView();
  /// @brief The facts of the Connection tab.
  ConnectionInput connectionInput() const;
  /// @brief Rewrites the target list from the owner's table.
  void refreshTargetList();
  /// @brief Appends a line to the diagnostics view only (the line is already on stderr).
  void appendToView(const QString & line) const;
  /// @brief "Cancel" while the join is in progress.
  void onCancelConnect();
  /// @brief The QarOS common name of the panel with @p key: a stable name made of the key, the
  /// program, the instance and this PC (see qar_ar_core/common_name.hpp).
  std::string panelCommonName(const std::string & key) const;
  void setLastError(const QString & error);
  void clearLastError();
  void refreshContextStatus();
  void refreshPeerList();
  /// @brief Refreshes the state line of the status strip AND the buttons that follow the
  /// state ("Connect to QarOS" is off while a connect is pending, "Disconnect (pause)" is on while
  /// running, "Invite peer" is on while connected, "Stream to AR" is on
  /// while a QarOS session exists). Called on every path that changes or ends a connect.
  void updateRuntimeStateLabel();

  // Selected-peer helpers.
  bool selectedPeerId(QarPeerId & out_id) const;

  // --- Live streaming to the QarOS runtime ----------------------------------
  /// When QAR_PANEL_LIVE_STREAM is set, the panel is a PRODUCER for the QarOS
  /// runtime: it uses the QAR C API (QarCApiSenderFactory) as its sender factory
  /// instead of the simulated-peer factory. Each render tick it opens streams for
  /// the peers that requested one (rendering the LIVE RViz scene from each peer's
  /// head pose) and closes the ones the runtime closed. A no-op until connected.
  void driveLiveStreaming();

  // Internal operations (used both by the slots and by runAutoDump so results
  // can be captured for the diagnostics dump).
  QarPeerId addMockPeerInternal(bool * ok);
  bool startStreamInternal(const QarPeerId & id);
  bool stopStreamInternal(const QarPeerId & id);
  bool removePeerInternal(const QarPeerId & id);

  // --- Offscreen capture --------------------------------------------------
  /// Render the live RViz view into the offscreen color+depth targets and write
  /// PNGs (color, depth visualization) + raw F32 depth + a stats file, all with
  /// the given path prefix. MUST end up running on the Qt render thread; this
  /// helper marshals via the executor if called off it. Returns true on success
  /// and fills @p summary with a human-readable one-line result.
  bool captureOffscreenToPrefix(const QString & prefix, QString & summary);

  // --- Single-peer stereo streaming ---------------------------------------
  /// Build/refresh the deterministic animated stereo frame source from the
  /// current render settings + IPD (env QAR_STEREO_IPD_M overrides the default).
  void rebuildFrameSource();

  // --- Scene lighting -----------------------------------------------------
  /// Assemble the QAR lighting rig's config from the QAR_SCENE_LIGHT* env vars.
  /// Defaults differ by mode: LIVE streaming gets the omni rig with RViz's
  /// camera-tracking headlight suppressed (that headlight is what made a remote
  /// peer's shading swing around as the local operator orbited); the offline
  /// preview and the scripted captures default to OFF so they keep RViz's own
  /// lighting.
  qar_ogre_streaming::SceneLightingConfig buildSceneLightingConfig() const;

  /// Asks the Hub to start the app of the device selected in the peer-kind combo (the host
  /// field names the device). The answer arrives from the session owner as an event, so the call
  /// returns at once. Logs the outcome; no-op unless connected.
  void inviteSelectedPeer();

  /// Render one tick of every active streaming stream (initialize targets on
  /// first use), on the render thread under the RViz render lock. @return true if
  /// at least one stream rendered+submitted this tick.
  bool renderActiveStreamsOnce();

  /// Read back the peer's left+right eye color+depth, write the pair of PNGs
  /// (+ raw depth) under @p prefix, and a metadata/parallax stats file. Must be
  /// invoked on the render thread. @return true if both eyes wrote content and
  /// the near depth band shows more horizontal parallax than the far band.
  bool captureStereoPair(
    const QarPeerId & peer_id, const QString & prefix, QString & summary);

  /// Read back one peer's LEFT-eye color and write it as a PNG under @p prefix.
  /// Proof-of-independent-views helper for the multi-peer scripted run. Must be
  /// invoked on the render thread (targets already rendered this batch).
  bool capturePeerColorPng(
    const QarPeerId & peer_id, const QString & path, QString & summary);

  /// @brief Apply the configured render-tick period (ms; fractional): the period of the
  /// streaming tier. Forwards the value to the manager (informational, for the frame-trace
  /// CSV), logs it and restarts render_timer_ in the tier that is current (applyTickTier).
  /// onInitialize() calls it once, with the period of QAR_PANEL_TICK_MS (0.1 ms when the
  /// variable is unset or not a period); the panel has no control for it.
  /// @param from_environment whether QAR_PANEL_TICK_MS gave @p ms, for the log line.
  void applyTickPeriodMs(double ms, bool from_environment = false);

  /// @brief What the render tick has to serve: the facts of tick_tier_for. Reads the managers, so
  /// it belongs on the Qt thread and is asked at most every kIdleTickMs.
  TickTier desiredTickTier() const;

  /// @brief Put render_timer_ on the speed of @p tier. Does nothing when the tier is the current
  /// one and @p force is false. A switch changes the interval of a timer that runs and leaves
  /// a timer that is stopped (the scripted runs) stopped; it restarts the throttle, tells the
  /// stall watchdog the period and logs one line.
  void applyTickTier(TickTier tier, bool force);

  /// @brief The look at the tier that ends every tick: in the idle tier at every tick, in the
  /// streaming tier at most every kIdleTickMs.
  void checkTickTier(std::chrono::steady_clock::time_point tick_now);

  struct RenderSettings
  {
    std::uint32_t width = 1280;
    std::uint32_t height = 720;
    std::uint32_t fps = 60;
  };
  RenderSettings currentSettings() const;

  // --- UI widgets (owned by the Qt parent/child tree) ----------------------
  // The panel is a status strip over a QTabWidget of six scroll pages (Connection, AR panels,
  // AR tools, Picking, Settings, Diagnostics); buildUi() says what sits on which page.
  /// The two fixed lines above the tabs. Their texts are set with setFullText().
  QFrame * status_strip_ = nullptr;
  ElidedLabel * runtime_state_label_ = nullptr;
  QTabWidget * tabs_ = nullptr;
  /// The content widget of every page, in tab order (the scroll page owns it).
  std::vector<QWidget *> page_contents_;
  /// What build_qar_panel_view() needed from this panel, kept for the build of the AR copy.
  QarPanelViewInputs view_inputs_;
  QPushButton * start_qar_button_ = nullptr;
  QPushButton * stop_qar_button_ = nullptr;
  /// "Invite peer": enabled only while connected; otherwise it is disabled and
  /// its tool tip says what it needs. The simulated peer of the preview has its own button
  /// (add_sim_peer_button_).
  QPushButton * add_peer_button_ = nullptr;
  QPushButton * add_sim_peer_button_ = nullptr;
  QPushButton * remove_peer_button_ = nullptr;
  QPushButton * start_stream_button_ = nullptr;
  QPushButton * stop_stream_button_ = nullptr;
  QPushButton * refresh_button_ = nullptr;
  QPushButton * capture_button_ = nullptr;
  QPushButton * stereo_capture_button_ = nullptr;
  /// "Start test markers" / "Stop test markers" (Diagnostics tab). Follows test_markers_process_
  /// and the two QAR_PANEL_TEST_MARKERS_* variables; it is not saved in the configuration.
  QPushButton * test_markers_button_ = nullptr;
  /// The "QAROS Hub" group of the Connection tab: the state of the join and the targets.
  HubConnectionWidget * hub_widget_ = nullptr;
  /// The groups that one mode shows: "Invite a device" (every mode; only its button follows the
  /// session), "Advanced" (Settings, shown by "Show advanced options") and "Simulated peers"
  /// (Diagnostics; always shown in the preview, advanced when streaming to QarOS). "Advanced"
  /// keeps its room in its page while hidden; "Simulated peers" takes none, which cannot move the
  /// panel because every page scrolls.
  QGroupBox * invite_group_ = nullptr;
  QGroupBox * advanced_group_ = nullptr;
  QGroupBox * sim_peers_group_ = nullptr;
  // --- Settings tab: the persisted controls and the switches around them ---------------------
  QComboBox * resolution_combo_ = nullptr;
  QComboBox * fps_combo_ = nullptr;
  QCheckBox * hidden_displays_checkbox_ = nullptr;
  QCheckBox * ar_control_checkbox_ = nullptr;
  /// "AR Motion", "AR Window Shuffle" and "AR Web Panel Update" (QAR_PANEL_MOTION,
  /// QAR_PANEL_SHUFFLE, QAR_PANEL_WEB_UPDATE): read when the session connects.
  QComboBox * ar_motion_combo_ = nullptr;
  QCheckBox * ar_shuffle_checkbox_ = nullptr;
  QComboBox * ar_web_update_combo_ = nullptr;
  /// "AR Auto Send": whether a new page starts with the switch of its automatic message on.
  QCheckBox * ar_auto_send_checkbox_ = nullptr;
  QCheckBox * show_advanced_checkbox_ = nullptr;
  /// "Closed AR panels:" - destroy or notice (QAR_PANEL_CLOSE_MODE). Disabled while hiding is on
  /// (refreshCloseModeControl()).
  QComboBox * close_mode_combo_ = nullptr;
  QCheckBox * ar_visibility_checkbox_ = nullptr;
  /// "Prime next frame" (QAR_ADAPTER_PRIME); default ON (checked). Not saved.
  QCheckBox * prime_checkbox_ = nullptr;
  // --- Connection tab: the AR control panel group (inert until the control panel exists) ----
  QLabel * ar_control_status_label_ = nullptr;
  QPushButton * ar_control_show_button_ = nullptr;
  QPushButton * ar_control_copy_button_ = nullptr;
  /// Which device type "Invite peer" invites (HoloLens 2 or a headset), and the host name or
  /// address of the device, which both kinds need. Both are shown in every mode; the button needs
  /// a QarOS session (updateRuntimeStateLabel()).
  QComboBox * peer_kind_combo_ = nullptr;
  QLineEdit * peer_hostname_edit_ = nullptr;
  QListWidget * peer_list_ = nullptr;

  // --- ROS topic browser widgets -------------------------------------------
  QListWidget * topic_watch_list_ = nullptr;
  QPushButton * add_topic_button_ = nullptr;
  QPushButton * remove_topic_button_ = nullptr;

  // --- Exposed AR tool widgets ---------------------------------------------
  QListWidget * exposure_list_ = nullptr;
  QPushButton * remove_exposure_button_ = nullptr;
  /// "Allow publishing" / "Make read-only": names what a press does to the selected topic tool.
  QPushButton * toggle_writable_button_ = nullptr;
  QPushButton * reopen_exposure_button_ = nullptr;
  QPushButton * copy_url_button_ = nullptr;
  /// Live size trim for AR web panels: a multiplier on the size derived from
  /// the page's own measurement (url_panel_sizing.hpp). Shows the "Web Panel Scale"
  /// setting (QAR_PANEL_WEB_SCALE, else the saved value, else 1.00) and is applied by
  /// "Re-open in AR", so the operator can tune a panel in a running session without a
  /// rebuild or a restart.
  QDoubleSpinBox * ar_panel_scale_spin_ = nullptr;
  QLabel * exposure_status_label_ = nullptr;
  /// The list of AR panels (tab "AR panels"): its selected row is the entry every button acts
  /// on.
  ArPanelListWidget * ar_panel_list_ = nullptr;
  /// "Qt panels in AR:" on the Settings tab: the "AR Copy Size" setting.
  QComboBox * ar_copy_size_combo_ = nullptr;
  /// The live "AR panels:" readout (make_readout_box()), and the box it is confined to.
  ///
  /// It sits in a scroll area for a reason that is not cosmetic. This label is
  /// inside the very widget that is streamed to AR, and it is rewritten several
  /// times a second with counters whose width and line count change. A plain
  /// QLabel would push its new size hint into the dock's layout, the dock would
  /// change width, QtPanelStream would see a new buffer size and rebuild the
  /// whole AR panel, and the rebuild would rewrite the label again -- an endless
  /// feedback loop. The box pins the height and the horizontal size policy is
  /// Ignored, so no text this label ever holds can move the layout by a pixel.
  /// A scroll bar in AR cannot be used, so the box has none: updateArPanelStatus()
  /// shortens the text until it fits and says how many panel lines it left out.
  QScrollArea * ar_panel_status_scroll_ = nullptr;
  QLabel * ar_panel_status_label_ = nullptr;

  // --- Spatial interaction widgets -----------------------------------------
  QComboBox * spatial_mode_combo_ = nullptr;
  QComboBox * spatial_target_combo_ = nullptr;
  QLineEdit * spatial_frame_edit_ = nullptr;
  /// The topic the armed mode publishes to: the options of the mode, or a name typed in.
  QComboBox * spatial_topic_combo_ = nullptr;
  QCheckBox * spatial_auto_confirm_ = nullptr;
  QPushButton * spatial_confirm_button_ = nullptr;
  QPushButton * spatial_cancel_button_ = nullptr;
  QPushButton * spatial_close_polygon_button_ = nullptr;
  QLabel * spatial_status_label_ = nullptr;

  QLabel * context_status_label_ = nullptr;
  QPlainTextEdit * diagnostics_view_ = nullptr;
  ElidedLabel * last_error_label_ = nullptr;
  QString last_error_text_;

  // --- Persisted settings (panel_settings.hpp) ------------------------------
  /// The environment variables of the settings that were set, read once by the constructor.
  std::map<std::string, std::string> env_snapshot_;
  /// The operator's own values (canonical text): what load() read from the RViz configuration
  /// and what the operator has edited since. save() writes these.
  SettingsText user_settings_;
  /// The value in force for every setting and where it came from: the precedence rule applied to
  /// the two above. The connect and the readers of a setting use these.
  ResolvedSettings effective_settings_;
  /// What resolveSettings() refused, as sentences without the log prefix.
  std::vector<std::string> settings_warnings_;
  /// The sentences of SETTINGS: lines already logged, so each is logged once.
  std::set<std::string> settings_lines_logged_;

  // --- Size log ("PANEL SIZE:") ---------------------------------------------
  /// The constant size hints (compute_stable_hints(), measured at the end of buildUi()).
  QSize stable_size_hint_;
  QSize stable_minimum_size_hint_;
  /// The minimum height without a cap (the 120 pixel rule); the base of every new cap.
  int stable_plain_minimum_height_ = 0;
  /// The window handle whose screenChanged() refreshMinimumHeightCap() is connected to.
  QPointer<QWindow> screen_hook_window_;
  /// onInitialize() has run: from then on the first show schedules the size report.
  bool panel_initialized_ = false;
  bool size_report_scheduled_ = false;
  bool size_reported_ = false;
  /// The last panel size that a log line named, and when a resize line was last logged.
  QSize last_logged_panel_size_;
  std::chrono::steady_clock::time_point resize_logged_at_{};
  /// Fires flushResizeLog() when resizeEvent() held a line back. A child of the panel.
  QTimer * resize_flush_timer_ = nullptr;
  /// Fires applyDefaultDockSize() once, a moment after load() found that the saved configuration
  /// asks for the default dock size. A child of the panel, never a QTimer::singleShot: a pending
  /// one would outlive the panel and still point into this plugin when RViz unloads it.
  QTimer * default_dock_timer_ = nullptr;
  /// load() has started default_dock_timer_ (or it has fired): the size is applied once.
  bool default_dock_size_armed_ = false;
  /// The saved settings version for the log line: its number, or "none".
  QString default_dock_saved_version_;
  /// Fires releaseDefaultDockHold() about 300 ms after applyDefaultDockSize() limited the heights
  /// of docks for the layout to settle. A child of the panel, never a QTimer::singleShot.
  QTimer * default_dock_release_timer_ = nullptr;
  /// The dock that was given the size, the limits that were set, and the size it was asked for.
  QPointer<QDockWidget> default_dock_held_;
  DockHold default_dock_hold_;
  QSize default_dock_asked_;
  /// Fires startPendingDockStreams() every 100 ms while a dock is fitted for its stream. A child of
  /// the panel, never a QTimer::singleShot.
  QTimer * dock_start_timer_ = nullptr;
  /// The dock streams that wait for dock_start_timer_, one per key.
  std::vector<PendingDockStart> pending_dock_starts_;
  /// startPendingDockStreams() is starting a stream: its dock has been grown and is not grown
  /// again.
  bool dock_start_resumed_ = false;
  /// Fires startFit() once the panel was first shown, then once per look. A child of the panel,
  /// never a QTimer::singleShot.
  QTimer * start_fit_timer_ = nullptr;
  /// armStartFit() has started start_fit_timer_: the fit at start is made once.
  bool start_fit_armed_ = false;
  /// The fit of the dock of this panel while startFit() looks at it; null before the first look
  /// and after the last. It is not in pending_dock_starts_: no stream waits for it.
  std::unique_ptr<PendingDockStart> start_fit_;

  // --- Test markers ------------------------------------------------------------------------
  /// The publisher process; null while none runs. Created by startTestMarkers(), a child of the
  /// panel, deleted later by its own finished signal or by releaseTestMarkersProcess().
  QProcess * test_markers_process_ = nullptr;
  /// stopTestMarkers() has killed it and the finished signal has not come yet.
  bool test_markers_stop_requested_ = false;
  /// What the process printed that does not yet end in a line break.
  QByteArray test_markers_pending_;
  /// When a line of its output was last logged (epoch = none yet), and how many lines the rate
  /// limit has held back since then and over the whole run.
  std::chrono::steady_clock::time_point test_markers_logged_at_{};
  std::uint64_t test_markers_held_back_ = 0;
  std::uint64_t test_markers_held_back_total_ = 0;

  // --- Spatial AR interaction ----------------------------------------------
  /// The armed mode + the pick sessions. Every rule lives in this pure unit;
  /// the widgets above only set it and render its status.
  SpatialInteractionController spatial_;
  /// The one lock on the spatial input path, at the seam rather than in the
  /// core — the same shape the panels' input path has. A producer on the QarOS
  /// callback thread pushes; the render tick drains on the Qt thread.
  qar_ar_core::QueuedPanelInputSource spatial_input_;
  std::vector<qar_ar_core::PanelPointerSample> spatial_drain_buffer_;
  /// Publisher for the topic the current mode targets, created on first use and
  /// re-created when the destination changes.
  std::shared_ptr<qar_ros_ui::TopicPublisher> spatial_publisher_;
  std::string spatial_publisher_topic_;
  std::string spatial_publisher_type_;

  // --- The topic of a pick ---------------------------------------------------------------------
  /// The topic in force of a mode whose topic is not the conventional one (an override of the
  /// controller); a mode without an entry publishes to its conventional topic.
  std::map<SpatialMode, std::string> pick_topic_chosen_;
  /// The topics of the "Pick Topics" setting, per mode.
  std::map<SpatialMode, std::vector<std::string>> pick_topics_configured_;
  /// The topics of the ROS graph as of the last query: at once when a mode is armed, then every
  /// five seconds while one is.
  std::vector<GraphTopic> pick_graph_topics_;
  std::chrono::steady_clock::time_point pick_graph_last_{};
  /// The ROS graph queries made for the pick topics; the heartbeat prints it.
  std::uint64_t pick_graph_queries_ = 0;
  /// A change of the topic dropped the waiting pick; the page says so until the next pick action.
  bool pick_topic_dropped_ = false;
  /// What the topic switches of a pick tool's page stood for when the snapshot was last built: the
  /// options of each mode that has a tool with controls, indexed by pick_mode_slot() (Point,
  /// NavGoal, InitialPose). A press on a switch of a page names the slot, the mode is the one of
  /// the tool open on that page.
  std::array<std::vector<PickTopicOption>, 3> pick_page_options_;
  /// What the drop-down of the Picking tab holds.
  SpatialMode pick_combo_mode_ = SpatialMode::Off;
  std::vector<PickTopicOption> pick_combo_options_;

  /// @brief Subscribe the session's app volume to AR pointer gestures.
  /// Idempotent: re-running it replaces any existing subscription.
  void startSpatialGestureSource();

  /// @brief Re-read where QarOS is displaying our scene, into @ref scene_placement_.
  ///
  /// The app volume's `app_pose` and `app_scale` stop being ours the moment the
  /// volume is created: our gesture configuration keeps the runtime's
  /// grab-to-move and pinch-to-zoom rules, which write exactly those two
  /// fields. So they are re-read live rather than assumed from what we passed
  /// at create.
  ///
  /// **This does NOT feed the picker's transform, and must not start to.**
  /// Gesture action points, the view pose and the hand joints are reported in
  /// APP space (the arm-length invariant shows it), so a pick needs the
  /// room->ROS basis change and no placement term. Applying the placement's
  /// inverse puts picks metres away from the target. The reasoning is written
  /// out at the call site and in qar_ar_core's `spatial_frames.hpp`.
  ///
  /// A failed read leaves the previous value in force — "we could not ask" is
  /// not "the scene is life size".
  void refreshScenePlacement();

  /// Per-tick: drain the queue into the controller, publish anything the
  /// operator has already authorized, and refresh the status line.
  void tickSpatialInteraction();
  void refreshSpatialUi();
  /// @brief "rx=.. queued=.. drop=..": the one line that says whether AR pointer
  /// gestures are reaching us at all, and where they stop if they are not.
  ///
  /// Shown in the Spatial status label AND in the heartbeat, because the two
  /// answer different questions: the label is what an operator reads while
  /// trying a gesture, the heartbeat is what a log shows afterwards.
  QString spatialCountersLine() const;
  /// Advertise if needed and publish. @return empty on success, else the reason.
  QString publishSpatialPick(const SpatialPublishRequest & request);

  /// Asks the ROS graph for the topics (the graph cache of the node: no QarOS call, but the Qt
  /// thread) when a mode is armed or a pick tool's page is open, and @p force is set or five
  /// seconds have passed since the last query. A topic whose type the graph now reports
  /// differently is taken back to its mode's conventional topic.
  void refreshPickGraphTopics(std::chrono::steady_clock::time_point now, bool force);
  /// The options of @p mode: the conventional topic, the setting's, the graph's.
  std::vector<PickTopicOption> pickTopicOptionsFor(SpatialMode mode) const;
  /// True while a page of the AR control panel has a tool with a pick mode open: its topic
  /// switches then need the topics of the ROS graph although no mode is armed.
  bool pickToolPageOpen() const;
  /// Makes @p topic the topic of @p mode when it is acceptable (pick_topic_acceptable), drops a
  /// pick that waits for Confirm, logs, and writes the "Pick Topics" setting when @p save is set.
  /// @return false, with the words for the operator in @p out_reason, when it is refused.
  bool setPickTopic(
    SpatialMode mode, const std::string & topic, PickTopicSource source, bool save,
    std::string * out_reason = nullptr);
  /// Reads the "Pick Topics" setting: the options per mode and the first topic of each mode as its
  /// topic in force.
  void applyPickTopicsSetting();
  /// Writes the topics in force and the options of the setting into the "Pick Topics" setting.
  void savePickTopics();
  /// Fills the drop-down of the Picking tab; the text being typed stays.
  void refreshPickTopicCombo(bool force);
  /// A topic was chosen or typed in the drop-down of the Picking tab.
  void onPickTopicEntered(const QString & text);

  // --- Library wiring (declaration order matters for destruction) ----------
  std::unique_ptr<RVizDisplayContextAdapter> adapter_;
  std::shared_ptr<RVizRenderThreadExecutor> executor_;
  // Render lock (IRenderLock) forwarding to the DisplayContext; the scheduler
  // holds a copy, so it must be constructed after adapter_ and outlive manager_.
  std::shared_ptr<RVizRenderLock> render_lock_;
  // The concrete simulated-peer factory (typed handle so the panel can set the base
  // config and query per-peer sources); also passed to the manager as the base factory.
  std::shared_ptr<AnimatedMockSenderFactory> mock_factory_;
  // The owner of the QAROS session (Hub join, target list). Declared BEFORE qar_factory_ and the
  // panel factories, so it is destroyed after the factory, the panel managers and the senders:
  // all of them borrow its session, and none may outlive the hand-back. Null until the first
  // connect (or forget) in QAR_PANEL_LIVE_STREAM mode.
  std::shared_ptr<qar_qar_adapter::QarSessionOwner> session_owner_;
  // A Connect click arrived while the owner of an earlier panel was still ending on its thread:
  // the connect starts when that owner is gone (tickConnectWait()). The whole seconds of the
  // wait on screen, -1 when none is shown.
  bool connect_waits_for_owner_ = false;
  int connect_wait_shown_s_ = -1;
  // Sender factory backed by the real QAR C API. Non-null only in
  // QAR_PANEL_LIVE_STREAM mode, between the owner's kRunning and the release of the session;
  // then it (not mock_factory_) is the manager's sender factory.
  std::shared_ptr<qar_qar_adapter::QarCApiSenderFactory> qar_factory_;
  // live_stream_mode_: this is a live-capable panel (QAR_PANEL_LIVE_STREAM set in a
  // real-SDK build). It does NOT mean connected: the panel joins the QAROS Hub
  // only when the operator clicks "Connect to QarOS" (onStartQar), never at load.
  // qar_factory_ stays null until connected, so driveLiveStreaming() is a no-op meanwhile.
  bool live_stream_mode_ = false;
  bool live_connected_ = false;
  /// The person paused streaming on the open session. Set by the pause; cleared by the resume and
  /// when the session ends without a join to come. A session that is lost and joined again by
  /// itself stays paused until the person resumes.
  bool paused_by_person_ = false;
  /// The factory's attach was started and has not ended; pollAttach() watches it.
  bool attach_pending_ = false;

  // --- The join to the QAROS Hub --------------------------------------------
  // The session owner does the joining on a thread of its own (library load, runtime and
  // approval); the render tick drains its events (pollSessionOwner()), so no call that waits
  // for QAROS runs on the GUI thread. These are the GUI thread's copies of what it reported.
  ConnectionPhase connection_phase_ = ConnectionPhase::Idle;
  /// The plain-words cause of the last failure or refusal.
  std::string owner_failure_message_;
  /// When the wait for approval began, and how long it lasts at most (seconds), for the countdown.
  std::chrono::steady_clock::time_point approval_started_{};
  /// When the countdown on screen was last refreshed.
  std::chrono::steady_clock::time_point approval_shown_{};
  int approval_timeout_s_ = 120;
  /// How many device invites are in flight (each answer is an event of the owner).
  int invites_in_flight_ = 0;
  /// True once the invites of QAR_PANEL_INVITE_PEERS were handled for the session that is open: a
  /// resume after a pause connects again and must not invite the devices a second time. Reset when
  /// the session is released.
  bool environment_invites_done_ = false;
  /// The lines that the owner's log sink queued from the owner thread (it must not touch Qt).
  struct OwnerLogQueue
  {
    std::mutex mutex;
    std::vector<std::string> lines;
  };
  std::shared_ptr<OwnerLogQueue> owner_log_ = std::make_shared<OwnerLogQueue>();
  /// The common-name scope of this program, instance and PC.
  qar_ar_core::NameScope name_scope_;

  // --- Geolocation -> app volume world anchor -------------------------------
  // QarOS georeferences an app volume with a QarGeoAnchorFrame: an ECEF WGS84
  // origin plus the local frame's axes. ROS carries that as sensor_msgs/NavSatFix
  // (lat/lon/alt), which the adapter converts.
  //
  // The subscription callback runs on RViz's executor, so it only STORES the fix;
  // the render tick applies it. That keeps every QAR call on the Qt thread, which
  // is what the SDK's API conventions ask for ("single-threaded use per runtime").
  //
  // Deliberately NOT read from RViz's FrameManager, even though a REP-105
  // earth->map transform would be ECEF already: FrameManager hands back Ogre
  // float poses relative to the CURRENT fixed frame, and float32 across a ~6.4e6 m
  // ECEF radius quantises to roughly half a metre.
  rclcpp::Node::SharedPtr ros_node_;
  /// @brief The callback group on RViz's node (ros_node_) that every ROS entity this panel makes
  /// there joins: gps_sub_ and everything of the qar_ros_ui bridges (NodeHandles::callback_group).
  ///
  /// A callback group holds a weak reference to each of its entities, and that reference is
  /// released through code of this library (the rclcpp templates that made the entity are
  /// instantiated here). RViz's node outlives this library: RViz frees the library first and
  /// destroys its node later, so a reference left in a group of that node, the default group
  /// included, is released through unloaded code. This group is the panel's own:
  /// releaseRosEntities() lets it go, and its references with it, while the library is loaded.
  /// RViz's executor spins it with the node (it is added to the executor with the node) and holds
  /// it only weakly. Made by rosCallbackGroup(); null while there is no node.
  rclcpp::CallbackGroup::SharedPtr ros_callback_group_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  std::mutex gps_mutex_;
  double gps_lat_ = 0.0;
  double gps_lon_ = 0.0;
  double gps_alt_ = 0.0;
  bool gps_have_fix_ = false;      ///< guarded by gps_mutex_
  bool gps_fix_pending_ = false;   ///< a new fix awaits the render tick
  bool geo_enabled_ = true;        ///< QAR_PANEL_GEO=off disables the whole path
  bool geo_applied_ = false;       ///< an anchor has been set at least once
  /// An anchor change is queued on the session's thread; its outcome is still to be taken.
  bool geo_in_flight_ = false;
  double geo_queued_lat_ = 0.0;    ///< the fix of the change in flight
  double geo_queued_lon_ = 0.0;
  double geo_queued_alt_ = 0.0;
  double geo_last_lat_ = 0.0;      ///< fix the current anchor was built from
  double geo_last_lon_ = 0.0;
  double geo_last_alt_ = 0.0;
  std::string gps_topic_;          ///< QAR_PANEL_GPS_TOPIC, default /gps/fix
  /// Re-anchor only when the fix moves more than this, so a 10 Hz receiver does
  /// not drive an SDK call per message for sub-metre jitter.
  static constexpr double kGeoReanchorMetres = 2.0;
  void setupGeoSubscription();
  /// ros_callback_group_, made on ros_node_ the first time; null while there is no node.
  /// Throws what rclcpp throws when the node cannot make a group.
  rclcpp::CallbackGroup::SharedPtr rosCallbackGroup();
  /// @brief For the destructor: the ROS entities of the AR tools, the spatial publisher, the
  /// bridges and the geolocation subscription go, then ros_callback_group_. GUI thread; returns at
  /// once.
  void releaseRosEntities();
  void applyPendingGeoFix();
  /// Sender creation is asynchronous, so "no sender yet" happens on most early ticks.
  /// Log that once per session instead of once per tick.
  bool live_sender_pending_logged_ = false;
  std::shared_ptr<qar_ogre_streaming::IQarRenderSenderFactory> sender_factory_;
  // QAR lighting rig for the shared RViz scene. Declared BEFORE manager_ so it is
  // destroyed AFTER it (members die in reverse declaration order) — the manager's
  // dtor already calls shutdown() on it, and this ordering keeps that valid.
  std::shared_ptr<qar_ogre_streaming::QarSceneLighting> scene_lighting_;
  std::unique_ptr<qar_ogre_streaming::OgreQarStreamingManager> manager_;

  // Offscreen render target for the offscreen capture path. Declared AFTER adapter_/
  // manager_ so it is destroyed first (its dtor releases Ogre resources while the
  // RViz scene manager is still valid).
  std::unique_ptr<qar_ogre_streaming::OgreStereoRenderTarget> offscreen_rt_;

  // Floor-plane feature: mirrors every rviz_default_plugins Grid
  // display with an opaque companion box, so the AR depth map sees a solid
  // floor instead of the gaps between grid lines. Same ordering reasoning as
  // offscreen_rt_ above: declared AFTER adapter_ so it is destroyed BEFORE it,
  // while the Ogre SceneManager/DisplayContext it holds raw pointers to is
  // still valid. Null when QAR_PANEL_FLOOR_PLANE=off or construction failed.
  std::unique_ptr<GridFloorPlaneManager> floor_plane_;

  // --- Stereo streaming state ---------------------------------------------
  // The deterministic animated per-eye pose/FOV source shared with the
  // simulated-peer sender factory. Drives every simulated peer's stereo stream.
  std::shared_ptr<qar_ogre_streaming::MockQarFrameInfoSource> frame_source_;
  // --- ROS topic browser + AR GUI panels -----------------------------------
  /// Message type -> RViz Display class, rebuilt from pluginlib manifests once.
  DisplayClassCatalog display_catalog_;
  bool display_catalog_ready_ = false;
  /// Topics pinned by the Add dialog; mirrored into topic_watch_list_.
  std::vector<AddTopicSelection> watched_topics_;

  /// The Qt->QarOS GUI-panel path. All created lazily, only once a live QAR
  /// session exists, because the panel sender must borrow that session.
  ///
  /// DECLARATION ORDER IS LOAD-BEARING, and all three sit AFTER qar_factory_ so
  /// they are destroyed before the session they borrow. Within the group,
  /// panel_input_source_ is declared FIRST and therefore destroyed LAST:
  /// closing panel_manager_'s streams is what unsubscribes it, and a source
  /// torn down before the panels it serves would be the one way a QarOS
  /// callback could find a dead object (the adapters also hold a reference of
  /// their own, so this is belt and braces).
  ///
  /// panel_input_source_ is the click/hover half — the panels' input.
  std::shared_ptr<qar_capi_panels::QarCApiPanelInputSource> panel_input_source_;
  std::shared_ptr<qar_capi_panels::QarCApiPanelSenderFactory> panel_sender_factory_;

  /// The dedicated node + executor `acquireFrameSource()` hands every
  /// `RosImageFrameSource` instead of RViz's own node — see
  /// video_source_executor.hpp for why (RViz only spins its own node with
  /// `spin_some` when the Qt GUI thread is idle, which is what starved the
  /// video subscriptions under load; and a second, slow reader of the same
  /// topic inside RViz's DDS participant — its Image display — starved them
  /// too, which is why this node lives in a private rclcpp context of its
  /// own). Lazily created on first use.
  ///
  /// Declared BEFORE video_panels_ and video_regions_ (and therefore
  /// destroyed AFTER both — members die in reverse declaration order, same
  /// rule video_panels_'s own comment below relies on): every
  /// RosImageFrameSource's subscription must already be gone before the
  /// executor spinning its node is stopped, and the executor must stop
  /// spinning before its node is released. Reverse-order destruction gives
  /// exactly that: sources -> executor -> node.
  std::unique_ptr<VideoSourceExecutor> video_executor_;

  /// One "Open video in AR" panel per ROS Image/CompressedImage topic. Keyed
  /// `"video:" + topic`, independent of ar_tools_ (the web tool whose button
  /// opened it keeps running unaffected by this panel's lifecycle).
  struct VideoPanel
  {
    std::shared_ptr<RosImageFrameSource> source;
    std::unique_ptr<qar_qt_streaming::VideoPanelWidget> widget;
    /// The AR panel is made once the first frame has given the widget its size: a later size
    /// change makes the library close the QarOS panel and create it again, and a close in the
    /// middle of a session can crash the desktop Visualizer. Until then the entry waits with its
    /// source and its widget, and startPendingVideoPanel() makes the AR panel.
    bool pending = false;
    /// The key is a retired notice slot, which the AR panel made later revives.
    bool reviving = false;
    ImageTransport transport = ImageTransport::Raw;
    std::chrono::steady_clock::time_point since{};  ///< when the button was pressed
    bool waiting_logged = false;
  };
  /// Declared BEFORE panel_manager_ (and therefore destroyed AFTER it — members
  /// die in reverse declaration order, the same rule panel_input_source_'s own
  /// comment above relies on) so every VideoPanelWidget here is torn down only
  /// once panel_manager_ has already retired its streams — the "a streamed
  /// widget must outlive its stream" rule from qt_panel_stream_manager.hpp,
  /// satisfied automatically at session/plugin teardown with no extra code in
  /// the destructor.
  std::map<std::string, VideoPanel> video_panels_;

  /// @brief Return the shared `RosImageFrameSource` for @p topic, reusing the
  /// live one from variant (a) (`video_panels_`) or variant (b)
  /// (`video_regions_`) if either is already subscribed to it, rather than
  /// minting a second subscription + decode worker for the same topic.
  ///
  /// Without the sharing, opening a topic's "Open video in AR" panel AND
  /// streaming an Image/Camera dock for the SAME topic would construct two
  /// independent `RosImageFrameSource`s, each with its own `SensorDataQoS`
  /// subscription and worker thread decoding the same multi-megabyte frames —
  /// doubled network/CPU load fighting over the same best-effort delivery,
  /// worsening the frame loss that starves both. `video_frame_sources_` is a
  /// cache of weak_ptr, not an owner: it neither keeps a source alive on its
  /// own (an entry both variants drop is simply gone next time `.lock()` is
  /// tried) nor needs any special destruction-order treatment, because ownership
  /// stays in `video_panels_` / `video_regions_`.
  std::shared_ptr<RosImageFrameSource> acquireFrameSource(
    const std::string & topic, ImageTransport transport);
  std::map<std::string, std::weak_ptr<RosImageFrameSource>> video_frame_sources_;

  /// One RViz Image/Camera display's render-panel region, substituted with
  /// its ROS topic because `QWidget::render()` cannot capture a native Ogre
  /// child window (variant (b) — see attachVideoRegions()).
  ///
  /// `display` and `region` (== `display->getAssociatedWidget()`) are
  /// QPointer because RViz owns both, and either can go away out from under
  /// this panel: the display removed in the Displays tree, or (less likely)
  /// just its render window. `source` is reset — the entry itself kept, not
  /// erased — while the panel is tombstoned, so the ROS subscription is freed
  /// without losing track of the attachment; see maintainVideoRegions().
  struct VideoRegionAttachment
  {
    QPointer<rviz_common::Display> display;
    QPointer<QWidget> region;
    std::string topic;
    std::shared_ptr<RosImageFrameSource> source;
  };
  /// Every video-display region currently substituted (the entries of a
  /// tombstoned panel are kept), keyed by the same manager key as streamed_panels_ /
  /// video_panels_. A vector per key because one dock can host more than one
  /// matching display (e.g. an Image and a Camera in a split layout).
  ///
  /// Declared BEFORE panel_manager_ (and therefore destroyed AFTER it —
  /// members die in reverse declaration order), for the same reason
  /// video_panels_ above is: each RosImageFrameSource here feeds a region
  /// panel_manager_ may still paint into on its own teardown, so it must
  /// outlive that teardown rather than being torn down first out from under
  /// it.
  std::map<std::string, std::vector<VideoRegionAttachment>> video_regions_;
  /// Throttle for maintainVideoRegions(). Epoch (time_since_epoch() == 0)
  /// means "run unconditionally" — the same sentinel convention
  /// heartbeat_last_ below uses.
  std::chrono::steady_clock::time_point video_regions_last_maintained_{};

  /// @brief Rate-limited (~2 s) "AR VIDEO:" line per video panel (video_panels_)
  /// and per region source (each video_regions_ attachment with a live
  /// source), covering the whole path from ROS message to submitted frame:
  /// RosImageFrameSource's received/decoded/avg_decode_ms, the mailbox's
  /// publish sequence, and the owning QtPanelStream's frames_captured /
  /// frames_skipped_unchanged / frames_skipped_not_ready / frames_submitted /
  /// avg_capture_ms (qt_panel_stream_manager.hpp's PanelDiagnosticsSnapshot —
  /// already-maintained counters, read only, nothing new computed on the GUI
  /// thread). It shows exactly which stage a slow panel is losing frames at.
  /// Called from tickArPanels(), after panel_manager_->tick() so this tick's
  /// counters are already current.
  void logVideoDiagnostics();
  std::chrono::steady_clock::time_point video_diagnostics_last_logged_{};

  /// Each of these says something once; see startHiddenDisplaysStreamOnConnect() and
  /// keepArCopiesShown(). Declared ahead of the copies, which stay declared immediately before
  /// panel_manager_.
  bool hidden_displays_disabled_logged_ = false;
  bool hidden_displays_reshown_logged_ = false;
  /// A connect has been adopted and the hidden Displays copy has not been started for it yet: the
  /// first tick on which a peer has a 3D stream starts it (see driveLiveStreaming()).
  bool hidden_displays_start_pending_ = false;
  /// The fit of the hidden Displays copy while it runs (null otherwise), the timer that takes one
  /// look per 100 ms, the width the copy keeps while its height is fitted, and whether the copy
  /// still has to be fitted: true from its creation until a fit ends. The timer is a child of the
  /// panel, never a QTimer::singleShot.
  std::unique_ptr<SettledHeightFit> hidden_displays_fit_;
  QTimer * hidden_displays_fit_timer_ = nullptr;
  int hidden_displays_fit_width_ = 0;
  bool hidden_displays_needs_fit_ = false;
  /// The width the copy is made at before the width of its style is added, and whether the operator
  /// chose its size (QAR_PANEL_HIDDEN_DISPLAYS_SIZE): that size is not widened.
  int hidden_displays_base_width_ = 0;
  bool hidden_displays_width_explicit_ = false;
  /// Whether the stream is added when the fit ends: true for the fit of a start, false for the fit
  /// that follows a change of the style of a copy that streams already.
  bool hidden_displays_stream_after_fit_ = true;
  /// The wait of one second between a change of the display tree of the copy and the census it
  /// earns (a child of the panel, never a QTimer::singleShot), and whether the tree is watched.
  QTimer * hidden_displays_census_timer_ = nullptr;
  bool hidden_displays_tree_watched_ = false;

  /// The fit of the AR copy of a dock or of this panel (see beginArCopyFit()): the fit while it
  /// runs, the width the copy keeps while its height is fitted, the width before the width of its
  /// style is added, whether the stream is added when the fit ends, and whether the copy still has
  /// to be fitted (true from its creation, and after a change of its style, until a fit ends).
  struct ArCopyFit
  {
    std::unique_ptr<SettledHeightFit> fit;
    int width = 0;
    int base_width = 0;
    bool stream_when_done = false;
    bool needs_fit = true;
  };
  std::map<std::string, ArCopyFit> ar_copy_fits_;
  /// One look per 100 ms at the copies that are being fitted (a child of the panel, never a
  /// QTimer::singleShot).
  QTimer * ar_copy_fit_timer_ = nullptr;
  /// Set while streamPanelByKey() runs for a stream that waited for the fit of its copy.
  bool ar_copy_fit_resumed_ = false;
  /// The factor of the style each copy has now (0: none, the application's style), by key.
  std::map<std::string, double> ar_copy_styled_;
  /// The text of the dialog windows made below an AR copy: given before a dialog is fitted, and
  /// followed when the style of a copy changes.
  ArDialogCopyText dialog_copy_text_;
  /// What dialogScaleFor() answered for a dialog, until reportDialogScale() logs what the panel
  /// got: the scale of the rule that applied and the text of the dialog (0: none).
  struct PendingDialogScale
  {
    ArCopyScale scale;
    double text_scale = 0.0;
  };
  std::map<const QWidget *, PendingDialogScale> pending_dialog_scale_;
  /// The dialogs of pending_dialog_scale_ whose destruction is watched (an entry of a dialog that
  /// is deleted while it waits is dropped).
  std::set<const QWidget *> watched_dialogs_;
  /// The poses (x, y, z of the top centre after the ground rule, and the raise) of the last
  /// dialogs whose raise was logged; a pose that is asked for again is not logged again.
  std::vector<std::array<float, 4>> dialog_raise_logged_;
  static constexpr std::size_t kDialogRaiseMemory = 16;
  /// The height the fit of each copy ended with, by key and by the factor of the style (0: none).
  std::map<std::pair<std::string, double>, int> ar_copy_fitted_height_;
  /// The keys whose copy could not be made: the panel is streamed as built from then on, so the
  /// widget behind a key never changes within a process.
  std::set<std::string> ar_copy_failed_;
  /// The keys that said once that their panel has no AR copy of its own.
  std::set<std::string> ar_copy_none_logged_;
  /// The dock keys whose panel class has an AR copy (filled when the panels are listed).
  std::set<std::string> ar_copy_dock_keys_;
  bool ar_copies_reshown_logged_ = false;
  /// QAR_PANEL_SELF_AR_COPY, read once: off, false and 0 stream this panel itself. The word is
  /// kept for the log. Whether the copy of this panel could not be made, and the one log line of
  /// the off state.
  bool self_ar_copy_enabled_ = true;
  QString self_ar_copy_env_;
  bool self_ar_copy_failed_ = false;
  bool self_ar_copy_off_logged_ = false;

  /// The styles of the AR copies, one per control factor, made on first use. **Declared before
  /// every copy, so destroyed after it**: a widget uses its style until its destructor has run.
  std::map<double, std::unique_ptr<qar_qt_streaming::EnlargedControlsStyle>> ar_controls_styles_;

  /// The hidden RViz Displays panel: a SECOND instance of RViz's own Displays panel,
  /// bound to the same live display tree but never shown on the desktop, streamed into
  /// AR under kHiddenDisplaysKey. See startHiddenDisplaysStream(). Null until it has
  /// been created (the first QarOS connect, or the first "Stream to AR"), and
  /// again if creating it failed.
  ///
  /// **Declared before panel_manager_ with the copies below, and so destroyed after
  /// it.** That order is the contract: the manager (destroyed first) closes this panel's
  /// stream - input subscriptions, QarOS panel, video sender - while the widget it
  /// captured is still alive, exactly as video_panels_ above is ordered for the same
  /// reason. The widget is parentless (nothing in Qt owns it), so this pointer is its
  /// only owner, and it is NOT registered in streamed_panels_: that list's
  /// destroyed-widget sweep and dock hooks are for panels the operator picked from RViz's
  /// own docks, and this one has neither a dock nor an RViz close to follow.
  ///
  /// It views the VisualizationManager's display tree model, which RViz destroys BEFORE
  /// it destroys the panels (VisualizationFrame::~VisualizationFrame deletes manager_
  /// first). That is safe: the Qt view is told when its model dies, and nothing here
  /// touches getDisplayContext() once teardown has begun.
  std::unique_ptr<rviz_common::Panel> hidden_displays_;

  /// The AR copies of the docks Displays, Views, Tool Properties, Selection and Help
  /// (ar_copy_panels.hpp): further instances of RViz's own panels, bound to the same models, never
  /// shown on the desktop, streamed under the key of the dock (`dock:<title>`). Made once per key
  /// by arCopyForDock() and kept for the life of the panel; the dock stays the entry of
  /// streamed_panels_. Declared before panel_manager_ for the reason of hidden_displays_.
  std::map<std::string, std::unique_ptr<rviz_common::Panel>> ar_copy_panels_;
  /// The class id each copy of ar_copy_panels_ was made for, and the keys whose dock has another
  /// class than its copy (a title used again for a panel of another class): such a dock is
  /// streamed as built, and arCopyWidgetFor() and usesControlsCopy() do not see the old copy.
  std::map<std::string, std::string> ar_copy_class_ids_;
  std::set<std::string> ar_copy_class_mismatch_;

  /// The AR copy of this panel (qar_panel_ar_copy.hpp): a second view of the same controls, built
  /// under the enlarged-controls style, streamed under kSelfPanelKey instead of this panel. Made
  /// once by ensureSelfArCopy() and kept for the life of the panel; declared before panel_manager_
  /// for the reason of hidden_displays_.
  std::unique_ptr<QarPanelArCopy> self_ar_copy_;

  std::unique_ptr<qar_qt_streaming::QtPanelStreamManager> panel_manager_;
  /// The room-space half — app-volume gestures feeding the spatial picker.
  /// Subscribed once the session has an app volume to subscribe to.
  std::unique_ptr<qar_qar_adapter::QarCApiSpatialGestureSource> spatial_gesture_source_;
  /// Whether startSpatialGestureSource() has ever run, and what it concluded.
  /// A status line that only ever says "off" cannot distinguish "not armed"
  /// from "never subscribed".
  bool spatial_subscription_attempted_ = false;
  QString spatial_subscription_note_;
  /// Samples drained from the gesture source, and the rate-limited per-sample
  /// trace counter that turns them into log lines (first 20, then one in 50).
  std::uint64_t spatial_samples_drained_ = 0;
  /// Where QarOS last said it is displaying our scene (@ref refreshScenePlacement).
  ///
  /// A DIAGNOSTIC. It is logged with every traced gesture sample and whenever it
  /// moves, and it is deliberately NOT a field of the picker's transform: it
  /// lives here, on the panel, so that "read it back and log it" and "apply it
  /// to a pick" cannot be confused for one operation.
  qar_ar_core::ScenePlacement scene_placement_;
  /// The room height (m) of the centre of the app volume as it was configured at connect
  /// (QAR_PANEL_VOLUME_Y, else the adapter's default). While the scene is where it was made, the
  /// RViz ground is at this height, so it is the ground the placement rule falls back to until
  /// QarOS has reported the live placement.
  float volume_center_y_m_ = 1.0f;
  /// How the panels with a fixed top edge are hung (QAR_PANEL_FIXED_POSES, read at the first
  /// connect). The default is the room: the top edge at kFixedPanelTopM.
  FixedPoseMode fixed_pose_mode_ = FixedPoseMode::Room;
  /// The frame QarOS draws around the video of an AR panel, four insets in metres: a panel is
  /// made as tall as its video needs inside it, a dialog is given the width it needs
  /// (QAR_PANEL_AR_FRAME or QAR_PANEL_AR_HEADROOM, read at the first connect; see
  /// parse_ar_frame). The panel manager is given this value, and the panel asks the manager for
  /// the height of a panel (ar_panel_height_m), so that the ground rule works on the height that
  /// is sent.
  qar_qt_streaming::PanelFrame ar_frame_{};
  /// Key under which THIS panel streams itself; also the AR panel's title.
  static constexpr const char * kSelfPanelKey = "qar_streaming_panel";
  /// Key of the hidden Displays panel's stream (see hidden_displays_). Its dialogs - the
  /// Add-display box - become panels of their own beside it, keyed "dialog:<title>".
  static constexpr const char * kHiddenDisplaysKey = kArStateDisplaysKey;

  // --- The ROS graph as AR tools --------------------------------------------
  /// One per exposed entity: the served session, the router that decides what a
  /// control event means, and whichever ROS entities the panel needs. Held by
  /// unique_ptr in a vector so the address stays stable while callbacks are in
  /// flight (a service response arrives later and looks its tool up again).
  struct ArToolPanel
  {
    std::string panel_id;
    RosEntityRef entity;
    bool writable = false;
    std::shared_ptr<qar_web_panels::PanelSession> session;
    std::unique_ptr<ArControlRouter> router;
    std::shared_ptr<qar_ros_ui::TopicSubscription> subscription;
    std::shared_ptr<qar_ros_ui::TopicPublisher> publisher;
    std::shared_ptr<qar_ros_ui::ActionGoalHandle> goal;
    /// The tab of the Topics panel that shows this tool ("c<n>"); it stays the same when the tool
    /// is made again with another publish flag.
    std::string content_id;
    /// The model of the router: what the composed page of the Topics panel is made from.
    qar_ui_model::UiModel page_model;
    /// The CSS viewport the page reported measuring itself into, once it has. A diagnostic: it
    /// is logged and never decides the size of a panel.
    std::optional<qar_ui_model::ViewportBody> viewport;
    /// Coalescing clock: a 500 Hz topic still costs one conversion per refresh.
    std::chrono::steady_clock::time_point last_push{};
    /// When the exposure was made, and when the newest message was taken (zero: none yet); a
    /// topic with no message for 5 s is stale.
    std::chrono::steady_clock::time_point exposed_at{};
    std::chrono::steady_clock::time_point last_data_at{};
    double refresh_hz = 5.0;
    std::uint64_t last_status_published = 0;
    bool result_published = false;
    /// The message the page sends (the draft, the request or the goal): what the plugin fills
    /// (stamp, frame) before it leaves.
    qar_ui_model::MessageDescriptionPtr outgoing_description;
    /// The bindings of the frame pickers of the page (empty: the page has none), and whether the
    /// person picked a frame (the default frame then stays as it is).
    std::vector<std::string> frame_bindings;
    bool frame_chosen = false;
    /// A Twist or TwistStamped topic. `velocity_guard` keeps whether the last message that AR
    /// sent on it was not zero (whichever control sent it), where its page was shown at the last
    /// tick, and the viewer of the last not-zero message; it decides the one zero that a page
    /// leave owes. `drive_frame` is the frame of the last not-zero message, `velocity_prefix` the
    /// path of the twist inside the message ("" or "twist").
    bool velocity_command = false;
    VelocityGuard velocity_guard;
    /// What the runtime last reported for the panel that shows the page - the pop-out panel of
    /// the tab, or the Topics panel while the tab is the one on show in its strip (the person
    /// minimising, hiding or closing it in AR); read each tick through the adapter's reported
    /// state, which asks QarOS nothing.
    PanelWatch panel_watch;
    std::string drive_frame;
    std::string velocity_prefix;
    /// The timed motion of the pad: the running jog, the message it re-sends (the stamp is made
    /// again for each send) and the speed table of the page (empty: no pad).
    VelocityJog jog;
    qar_ui_model::UiValue jog_payload;
    JogTable jog_table;
    /// The worker thread that publishes the zero of a jog when this thread has not (made by the
    /// first jog of the tool; it goes before the publisher does).
    std::unique_ptr<JogDeadline> jog_deadline;
    /// The label of the switch at the top of the page (empty: the page sends nothing by itself)
    /// and its value: off = nothing is sent when the page goes away. A new page starts with the
    /// setting "AR Auto Send"; the value stays with the tool when it is made again.
    std::string auto_send_label;
    bool auto_send = true;
    /// Whether the tool may publish, call or send a goal: a topic's publish flag, a service's or
    /// an action's rule verdict. Checked again before every outgoing call, behind the router.
    bool may_act = false;
  };
  ArToolPanel * findArTool(const std::string & panel_id);
  /// The tool that the tab @p content_id of the Topics panel shows, or null.
  ArToolPanel * findArToolByContent(const std::string & content_id);
  /// A page told us the CSS viewport it was actually laid out into. Logs it and shows it in the
  /// status line. See qar_web_panels/url_panel_sizing.hpp for why the size is not taken from it.
  void onArToolViewport(
    const std::string & panel_id, const qar_web_panels::PanelViewportReport & report);
  /// "Re-open in AR", from the desktop or from the AR control panel: the tool's tab is shown (if
  /// it was hidden), becomes the active tab, and the Topics panel is shown.
  void reopenArTool(ArToolPanel & tool);
  /// Push whatever ROS has produced since the last push, at the tool's cadence.
  void pushArToolData(ArToolPanel & tool, std::chrono::steady_clock::time_point now);
  /// Writes @p value at @p path into the document of the tool's own page and, when the tool is the
  /// active tab of the Topics panel, into the document of the composed page at the prefixed path.
  /// Inactive contents are not written: a tab that is switched to gets the whole document.
  void setToolValue(
    ArToolPanel & tool, const std::string & path, const qar_ui_model::UiValue & value);
  /// Run one routed control intent against the bridges and ack the viewer on @p origin, the page
  /// the event came from (the tool's own page, or the composed page of the Topics panel).
  void executeControlIntent(
    ArToolPanel & tool, const ControlIntent & intent,
    const qar_web_panels::PanelControlEvent & event, qar_web_panels::PanelSession & origin);
  /// The second guard behind the router: true (and the page told, the refusal logged) when the
  /// tool may not publish, call or send a goal, so nothing outgoing starts.
  bool refuseUnwritable(
    const ArToolPanel & tool, const qar_web_panels::PanelControlEvent & event,
    qar_web_panels::PanelSession & origin);

  /// @brief `RosActionKind::OpenVideoPanel`: open (or revive) the streamed AR
  /// video panel for @p tool's Image/CompressedImage topic, and ack the viewer
  /// either way. Key is `"video:" + tool.entity.name`.
  ///
  /// A key already live (has_panel && !is_tombstoned) is a no-op ack, and so is a press while
  /// the panel waits for its first frame. A parked key is shown again through
  /// streamPanelByKey(). Anything else (never opened, or tombstoned) gets a
  /// `RosImageFrameSource` (shared with variant (b) for the same topic via
  /// @ref acquireFrameSource, or a new subscription if none exists yet) + a BRAND NEW
  /// `VideoPanelWidget` (a tombstoned slot cannot be revived onto its old widget: reviving
  /// means a fresh `VideoPanelWidget`, since its `LatestVideoFrame` is fixed at construction;
  /// the frame SOURCE may still be reused). The viewer is answered at once; the AR panel is made
  /// by tickVideoPanels() once the first frame has arrived (startPendingVideoPanel()).
  void openVideoPanel(
    ArToolPanel & tool, const qar_web_panels::PanelControlEvent & event,
    qar_web_panels::PanelSession & origin);

  /// What startPendingVideoPanel() did.
  enum class VideoPanelStart { Waiting, Made, Failed };
  /// @brief Make the AR panel of a video entry that waits for its first frame. Until a frame
  /// has arrived it only says once, after 5 s, that it is waiting. Then the widget takes the
  /// aspect ratio of the camera, the ground rule is applied for the final height, and
  /// `panel_manager_->add_panel` adds the widget, which revives a tombstoned key onto it rather
  /// than minting a second sender. The panel is then the size of the video from its creation,
  /// so QarOS never has to close and create it again for the aspect ratio.
  /// @return Waiting (no frame yet), Made, or Failed (the manager refused; the entry is dropped).
  VideoPanelStart startPendingVideoPanel(const std::string & key, VideoPanel & panel);

  /// @brief Stop @p key's ROS subscription (freeing CPU) the first time its
  /// panel is observed tombstoned, make the AR panels of the entries that waited for their first
  /// frame, and sync_to_frame() every panel still live.
  /// Called from tickArPanels(), just before panel_manager_->tick().
  void tickVideoPanels();

  /// @brief Variant (b): substitute ROS video for every RViz Image/Camera
  /// display whose render window lives inside @p widget, the dock just
  /// (re)streamed as @p manager_key.
  ///
  /// Walks `getDisplayContext()->getRootDisplayGroup()` for every Display
  /// with `is_video_display_class(getClassId())` and an associated widget
  /// equal to (or a descendant of) @p widget, acquires a `RosImageFrameSource`
  /// per match (@ref acquireFrameSource — shared with variant (a) or another
  /// region already on that topic), and registers it with
  /// `panel_manager_->set_panel_region_source`. A @p widget with no such
  /// display (the common case) is a cheap no-op. Overwrites any previous
  /// entry for @p manager_key — the natural full-rebuild path both a first
  /// stream and a revive take, since either way the caller just succeeded at
  /// `add_panel(manager_key, widget, ...)`.
  ///
  /// Called after EVERY successful `add_panel()` (streamPanelByKey's
  /// list-driven path and openVideoPanel's own video widget); harmless on a
  /// widget that hosts no RViz render window.
  void attachVideoRegions(const std::string & manager_key, QWidget * widget);

  /// @brief Recursive collect (DisplayGroup nesting) of every Display under
  /// @p group that passes is_video_display_class() and whose associated
  /// widget is @p widget itself or a descendant of it. Mirrors
  /// GridFloorPlaneManager::collectGridDisplays's walk.
  void collectVideoDisplays(
    rviz_common::DisplayGroup * group, QWidget * widget,
    std::vector<rviz_common::Display *> & out) const;

  /// @brief Heartbeat field for every RViz Image/Camera display, wherever it
  /// lives (diagnostic only; empty when there is none): per display, how many
  /// publishers RViz's OWN node sees on its topic and what the display's Status
  /// "Topic" row says, worded by format_video_display_health(). It exists because
  /// "No Image" in such a display left no trace in any log, so a live failure
  /// could not be told apart as "RViz never saw the publisher" / "saw it but
  /// received nothing" / "received frames but did not paint". GUI thread only.
  QString videoDisplayHealthField() const;

  /// @brief Throttled (~0.5 s) upkeep for every attachVideoRegions() entry:
  /// a display/its render window destroyed drops that region (re-registering
  /// the survivors — clear_panel_region_sources has no single-region form); a
  /// changed Topic property (or a fresh revive) rebuilds the source and
  /// re-registers it; a tombstoned panel drops its sources to free the ROS
  /// subscriptions but keeps the entries so the next "Stream to AR"
  /// (attachVideoRegions) finds and repopulates them; a panel gone from panel_manager_
  /// entirely drops everything under its key. Called from the same per-tick hook as
  /// tickVideoPanels() (tickArPanels()).
  void maintainVideoRegions();

  std::unique_ptr<qar_ros_ui::GraphDiscovery> graph_discovery_;
  std::unique_ptr<qar_ros_ui::TopicBridge> topic_bridge_;
  std::unique_ptr<qar_ros_ui::ServiceBridge> service_bridge_;
  std::unique_ptr<qar_ros_ui::ActionBridge> action_bridge_;
  /// Serves every generated panel on one port; QarOS's browser fetches from it.
  std::unique_ptr<qar_web_panels::WebPanelServer> web_panel_server_;
  /// Mints QarOS URL panels against the render path's session.
  std::shared_ptr<qar_qar_adapter::QarCApiUrlPanelFactory> url_panel_factory_;
  /// Bounds and overrides for web-panel physical size. Read from the
  /// QAR_PANEL_WEB_* environment once, then trimmed by ar_panel_scale_spin_.
  qar_web_panels::UrlPanelSizing url_panel_sizing_;
  bool url_panel_sizing_loaded_ = false;
  /// What the environment override said, held until there is a log to say it in.
  std::string url_panel_sizing_note_;
  /// The most recent viewport any page reported, for the AR-tools status line.
  std::string ar_viewport_note_;
  /// Resolve the sizing config, reading the environment on first use.
  const qar_web_panels::UrlPanelSizing & urlPanelSizing();
  /// The panel templates: the semantic layouts first, the generic form as the
  /// fallback.
  PanelTemplateRegistry panel_templates_;
  ExposureRegistry exposures_;
  /// Adaptive QoS has to be re-derived as publishers come and go; once a second
  /// is plenty and costs nothing when nothing changed.
  std::chrono::steady_clock::time_point last_qos_reconcile_{};

  // --- The AR control panel -------------------------------------------------------------------
  // One page with the panel's main controls, served by web_panel_server_ and shown in AR as a
  // QarOS URL panel in front of each user. Everything below borrows the server's session and the
  // QarOS session of the render path, so it is declared AFTER web_panel_server_ and
  // url_panel_factory_ (and before ar_tools_): the QarOS panels of the instances are closed
  // first, then the server, and the session they belong to (qar_factory_) lives longest.

  using SteadyTime = std::chrono::steady_clock::time_point;

  /// What one page of the control panel shows and remembers: the state behind its document, the
  /// view of the person who looks at it, and the words of its last answer and refusal. Each
  /// instance has one, and so has the page the desktop copies the URL of.
  struct ArControlPage
  {
    ArControlPanelState state;
    ArControlPanelView view;
    bool resync = false;  ///< send the whole document with the next publish
    std::string answer;   ///< the answer to the last command of this page
    SteadyTime answer_until{};
    std::string refusal;  ///< why the last command of this page was refused
    SteadyTime refusal_until{};
    std::vector<std::uint64_t> probed_clients;  ///< the viewers whose browser probe was logged
  };

  /// One QarOS URL panel that shows the page.
  struct ArControlInstance
  {
    std::string key;                       ///< "everybody", or "peer:" and the 32 hex digits
    ControlPanelInstanceRequest request;   ///< who it is for and where it was placed
    /// The page of this instance (null until the instance's first creation attempt); its URL, and
    /// what it shows.
    std::shared_ptr<qar_web_panels::PanelSession> session;
    std::string page_url;
    ArControlPage page;
    /// Null until the QarOS panel exists (or after it could not be made).
    std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter;
    qar_ar_core::UrlPanelPlacement placement;  ///< what the QarOS panel was last given
    float raised_m = 0.0f;                 ///< how far the ground rule raised the panel (0 = not)
    float ground_room_y = 0.0f;            ///< room height of the RViz ground it was checked with
    bool wanted_visible = true;            ///< what the placement policy last asked for
    bool show_failed = false;              ///< the last "Show AR control panel" was refused
    bool show_asked = false;               ///< a "Show AR control panel" was accepted, outcome open
    bool has_head = false;                 ///< head and gaze below belong to the pose
    QarVector3 head{};
    QarVector3 gaze{};
    std::string last_error;
    std::string logged_error;              ///< the failure already written to the log
    std::chrono::steady_clock::time_point next_attempt{};
    std::chrono::steady_clock::time_point record_asked_at{};  ///< the last read of its record
    qar_web_panels::UrlPanelResizeGuard resize_guard;  ///< at most 3 resizes in 10 s
    /// The pose the runtime reported for the panel at its last pose read (the panel as the person
    /// moved it), and when; none before the first answer.
    std::optional<QarPose> read_pose;
    SteadyTime read_at{};
    bool read_open = false;  ///< a pose read was queued and its outcome is not in
    /// The second press of `Show AR control panel` replaces the panel where it stands: the pose is
    /// read first, and the panel is made again when the outcome is in or at @ref recreate_due.
    bool recreate_waits = false;
    SteadyTime recreate_due{};
    std::optional<QarPose> replace_pose;  ///< the place the replacement takes
  };

  /// A command of the page that the next render tick carries out.
  struct QueuedControlCommand
  {
    ControlPanelCommandKind kind = ControlPanelCommandKind::None;
    std::string key;    ///< the panel's manager key, the tool's panel id, or the topic's name
    std::string title;  ///< what the operator knows it as
    std::string type;   ///< SetTopicOn, SetTopicWritable: the type the chooser listed it with
    std::string page_key;  ///< the page that sent it, for its answer or its refusal
    bool on = false;
  };

  /// A panel switch the page has already drawn: checked against the panel's real state, and the
  /// page is told the truth when they disagree.
  struct PendingToggle
  {
    std::string key;     ///< the panel's manager key
    bool on = false;
    bool failed = false;
    std::chrono::steady_clock::time_point at{};
  };

  /// A hide or show of a streamed panel that the next manager tick carries out: the direction
  /// that was asked for, and the manager's counters at the time, to tell what happened.
  struct VisibilityRequest
  {
    bool visible = true;
    std::uint64_t changes_seen = 0;
    std::uint64_t failures_seen = 0;
    std::chrono::steady_clock::time_point since{};
  };

  /// The page whose URL the desktop's "Copy page URL" copies (no QarOS panel shows it), and what
  /// it shows. The pages of the instances are held by the instances.
  std::shared_ptr<qar_web_panels::PanelSession> ar_control_session_;
  ArControlPage ar_control_preview_;
  std::string ar_control_page_url_;
  /// The snapshot of the last publish, shared by every page; a view command is judged against it.
  ControlPanelSnapshot ar_control_base_;
  bool ar_control_base_valid_ = false;
  /// The topics of the ROS graph the chooser lists, and when they were read (zero: never).
  struct ChooserTopicRow
  {
    std::string name;
    std::string type;
  };
  std::vector<ChooserTopicRow> topic_census_;
  std::chrono::steady_clock::time_point topic_census_at_{};
  bool topic_census_failed_logged_ = false;
  /// The RViz tool list is not the class that fillRvizTools() was written for: said once.
  bool rviz_tool_census_refused_ = false;
  /// A page opened the Topics tab: the graph is read at the next publish, whatever its age.
  bool topic_census_due_ = false;
  /// Why the page is not served (empty = nothing went wrong).
  QString ar_control_page_error_;
  ControlPanelPlacementPolicy control_policy_;
  bool control_flip_facing_ = false;
  std::vector<ArControlInstance> control_instances_;
  std::vector<QueuedControlCommand> control_commands_;

  // --- The Topics panel -------------------------------------------------------------------------
  // The topics that were chosen are the tabs of ONE web panel, the Topics panel. Its page is
  // composed of the pages of the tools (ar_topics_page.hpp), served by web_panel_server_ and
  // shown by a QarOS URL panel or two (ar_topics_buffer.hpp). Declared after the server, the URL
  // panel factory and the AR control instances, like them: its QarOS panels are let go first.

  /// How many web panels this session made, by kind, for the line `AR PANELS: web panels made this
  /// session ...`. The AR tools have no panel of their own, so `tools` stays 0.
  struct WebPanelsMade
  {
    std::size_t main = 0;        ///< the AR control panel instances
    std::size_t topics = 0;      ///< the panel or panels of the Topics panel
    std::size_t ring = 0;        ///< the pop-out ring
    std::size_t tools = 0;
    std::size_t reattached = 0;  ///< of all of them, panels of an earlier session found again
  };

  struct TopicsHost
  {
    /// Makes the panels of the buffer and of the ring and lets the host reach each one for a pose
    /// read and for its gestures. Declared first so that it outlives them.
    std::unique_ptr<ObservedUrlPanelFactory> observed_factory;
    ArTopicsPanelState state;
    /// Made with the first page and let go with the QarOS session.
    std::unique_ptr<ArTopicsBuffer> buffer;
    /// How a page change reaches the panel, and whether the page is the tall variant: read when
    /// the session connects (the setting "AR Web Panel Update", QAR_PANEL_WEB_UPDATE and
    /// QAR_PANEL_TOPICS_TALL), so that a change takes effect at the next connect.
    WebPanelUpdate update = WebPanelUpdate::Buffer;
    bool tall = false;
    bool policy_read = false;
    /// The Topics panel is wanted on show (the switch of the Topics tab, and a tab that was added).
    bool shown = false;
    /// The page served last, and the one before it: a hidden panel may still show the older one.
    std::shared_ptr<qar_web_panels::PanelSession> session;
    std::shared_ptr<qar_web_panels::PanelSession> previous;
    /// The content ids that each of the two pages holds ("tf" for the TF tree): a page does not
    /// get the active tab of a content that it lacks.
    std::set<std::string> session_contents;
    std::set<std::string> previous_contents;
    TopicsPageInfo page;                 ///< what the buffer was told about @ref session
    std::uint64_t composed_version = 0;  ///< the composition version of the page of @ref session
    std::uint64_t noted_version = 0;     ///< the version the buffer was told is out of date
    std::string active_published;        ///< the tab whose whole document the pages were given
    bool composed = false;               ///< a page was composed at least once
    SteadyTime compose_retry_at{};       ///< a page that could not be served is tried again then
    std::vector<std::uint64_t> probed_clients;
    /// Where the panel hangs: the anchor, and the nominal poses of the five places of the circle
    /// (Topics panel, pop-outs 1 to 4) before the ground rule.
    bool placed = false;
    qar_ar_core::UrlPanelPlacement placement;
    std::string anchor;
    std::array<QarPose, 5> layout{};
    SteadyTime anchor_wait_since{};
    bool anchor_wait_logged = false;
    /// The buffer's counters at the last look, to log every creation.
    std::size_t made_seen = 0;
    std::size_t reattached_seen = 0;
    /// The pop-out ring: made with the buffer and let go with the QarOS session. A tab of the state
    /// that is popped out and not held by the ring (a restore, a re-join) is given to it again.
    std::unique_ptr<ArPopoutRing> ring;
    RingMotion ring_motion = RingMotion::Animated;
    bool ring_nav_visible = false;       ///< inplace: navigate a ring panel while it is visible
    bool ring_spare_wanted = false;
    bool ring_spare_url_given = false;   ///< the ring knows the page of its spares
    SteadyTime spare_retry_at{};         ///< that page is served again then, when it could not be
    std::size_t ring_made_seen = 0;
    std::size_t ring_reattached_seen = 0;
    /// The page a ring panel shows until it gets a topic's, and the page of the popped-out TF tree
    /// (the TF tree has no tool of its own).
    std::shared_ptr<qar_web_panels::PanelSession> spare_page;
    std::shared_ptr<qar_web_panels::PanelSession> tf_page;
    /// A press on `Pop out` whose pop-out has not started: it waits for the pose reads, or its
    /// panel is not made yet and is asked again at every tick; it is answered to the page that
    /// pressed when the panel takes the topic or the 3 s are over.
    struct PendingPopOut
    {
      std::string content_id;
      int slot = -1;
      std::string origin_token;
      std::uint64_t client_id = 0;
      std::uint64_t seq = 0;
      /// The poses of the panels the pop-out is placed by are being read; the pop-out starts when
      /// they are in or at @ref reads_until (then with the poses the host set).
      bool reading = false;
      SteadyTime reads_until{};
    };
    /// The presses in the order they came: a burst of presses is a list, each with its own topic,
    /// slot and reserved place.
    std::vector<PendingPopOut> pending_popouts;
    /// When the pose reads of the last press were asked (zero: never) and until when they are
    /// waited for; a press that comes while they are open or fresh uses them.
    SteadyTime reads_asked_at{};
    SteadyTime reads_until{};
    /// When each ring panel took its topic: the newest pop-out is the left-most one, so its pose is
    /// the one a press reads back.
    std::array<SteadyTime, kRingPanels> ring_started_at{};
    /// The frames page: the page of @ref session is the one page made for the Frames policy.
    bool page_is_frames = false;
    /// The content ids whose frame was given its address, and whose frame was logged ready.
    std::set<std::string> frame_given;
    std::set<std::string> frame_ready_logged;
    /// The browser of the Topics page reported that frames do not load: the page is composed.
    bool frames_fallback = false;
    /// The Topics panel is placed beside the AR control panel: the pose read of that panel was
    /// asked at @ref reference_asked_at (and not before) and is waited for 500 ms.
    bool reference_asked = false;
    SteadyTime reference_asked_at{};
    /// The pose the runtime reported for the panel of the Topics panel and for each ring panel at
    /// the pose reads of a pop-out press, and when; they are the references of the pop-out.
    std::optional<QarPose> topics_read_pose;
    SteadyTime topics_read_at{};
    std::array<std::optional<QarPose>, kRingPanels> ring_read_pose{};
    /// The gestures of the Topics panel (non-hover) of the last seconds, newest last; the panel's
    /// subscription is made once the panel exists.
    std::vector<qar_ar_core::UrlPanelGesture> gestures;
    bool gestures_subscribed = false;
    /// The person a pop-out is placed for: set at the press and kept until the pop-out started.
    struct Presser
    {
      QarVector3 head{};
      std::string who;
    };
    std::optional<Presser> presser;
    /// The pose reads of the Topics panel and of the ring panels that a press on `Pop out` asked
    /// for and whose outcome is not in.
    std::size_t pose_reads_open = 0;
    /// The panel is switched on again while it is hidden and nothing is popped out: it is placed
    /// again beside the AR control panel as the person stands now, and shown when that is done (at
    /// the latest 2 s after the switch).
    bool replace_pending = false;
    SteadyTime replace_since{};
    /// The page (instance key) whose command is being carried out: the person it is for.
    std::string command_page;
    /// The TF tree: its view, the bridge (made when the tree is first switched on, let go with
    /// the ROS entities) and the clocks of its 200 ms loop and its 10 s line.
    ArTfViewState tf_view;
    std::unique_ptr<TfTreeBridge> tf_bridge;
    SteadyTime tf_last{};
    SteadyTime tf_stats_at{};
    /// A ROS graph read is wanted for the tabs (they say when a topic left the graph).
    SteadyTime graph_read_at{};
  };
  TopicsHost topics_;
  WebPanelsMade web_panels_made_;
  /// While reexposeWithWritable() makes a tool again: the tab it keeps.
  std::string reexpose_content_id_;
  bool reexposing_ = false;
  std::vector<PendingToggle> control_toggles_;
  /// Hides and shows of streamed panels waiting for the manager's answer, by manager key.
  std::map<std::string, VisibilityRequest> visibility_requests_;
  /// When checkVisibilityOutcomes() last looked (it looks at most every 20 ms).
  std::chrono::steady_clock::time_point visibility_checked_{};
  /// The state of the page changed, or the operator did something: build the snapshot at the first
  /// tick that is 50 ms or more after the last one, instead of waiting for the 250 ms idle pace.
  /// It stays set until a snapshot is built, so a burst of changes costs one snapshot per 50 ms.
  bool ar_control_dirty_ = true;
  /// Send the whole document with the next publish (a command was refused or did not happen).
  bool ar_control_resync_ = false;
  bool ar_control_publish_failed_logged_ = false;
  std::chrono::steady_clock::time_point ar_control_snapshot_last_{};
  /// When pollDockCensus() last looked at the docks, the signature of that look, and the
  /// (key, title) of the docks it listed. False until the first look.
  std::chrono::steady_clock::time_point dock_census_last_{};
  bool dock_census_seen_ = false;
  QString dock_census_signature_;
  std::vector<std::pair<QString, QString>> dock_census_listed_;
  std::chrono::steady_clock::time_point control_placement_last_{};
  std::chrono::steady_clock::time_point ar_control_status_last_{};
  bool ar_control_status_dirty_ = true;
  QString ar_control_status_text_;
  std::size_t ar_control_viewers_ = 0;
  /// When the page viewer count fell to 0 from a connected viewer (zero time: it did not).
  std::chrono::steady_clock::time_point ar_control_viewers_zero_at_{};
  /// A stream came back from a stall while no viewer was connected to the page.
  bool ar_control_stall_at_zero_ = false;
  /// Since when instances exist and no viewer is connected to the page.
  std::chrono::steady_clock::time_point ar_control_no_viewer_since_{};
  /// The newest viewport a viewer of the page reported. A diagnostic: it is logged, and the
  /// panels are sized from the design viewport.
  std::optional<qar_ui_model::ViewportBody> ar_control_viewport_;
  bool ar_control_resize_pending_ = false;
  /// "Show AR control panel" was pressed: show the instances (first press) or make the ones that
  /// could not be shown again (second press within ten seconds).
  bool control_show_requested_ = false;
  bool control_recreate_requested_ = false;
  bool control_show_failed_ = false;
  std::chrono::steady_clock::time_point control_show_failed_at_{};
  std::string control_show_failure_;
  /// When QarOS last accepted a "Show AR control panel" (empty = never); the line says so for
  /// ten seconds.
  std::chrono::steady_clock::time_point control_show_accepted_at_{};
  bool control_scene_unknown_logged_ = false;
  /// When the first AR control instance began to wait for the hidden Displays copy to be queued
  /// (zero: not waiting), and whether the wait was logged.
  std::chrono::steady_clock::time_point control_waits_for_copy_since_{};
  bool control_waits_for_copy_logged_ = false;
  /// A pick command of the AR control panel is setting the Mode combo: onSpatialModeChanged()
  /// says so in its log line.
  bool spatial_mode_from_control_ = false;
  /// The peers that have a render stream (live mode), in the order the streams were opened.
  std::vector<QarPeerId> live_peers_;
  /// The peers whose stream closed while their target stays online: the 3D sender is made again
  /// and their AR panels stay shown meanwhile.
  RemadeStreamPeers remade_stream_peers_;

  // --- The Hub is gone and comes back ----------------------------------------------------------
  // The owner gives a session up when the Hub does not answer for long (kLost), releases it after
  // the panel handed it back, and joins the Hub again by itself. These are the GUI thread's
  // facts about that.
  /// A loss is under way: from the first kLost event to the rejoin or the end of the automatic
  /// rejoin.
  bool session_lost_ = false;
  std::chrono::steady_clock::time_point lost_at_{};
  /// The keys (the manager keys of streamed_panels_) of the AR panels that were open when the
  /// session was lost; they are streamed again once a 3D stream runs after the rejoin.
  std::vector<std::string> panels_to_restore_;
  /// What load() read from the "AR State" record of the RViz configuration.
  ArRestorePlan restore_plan_;
  /// The plan's panels wait for the first connect after the load (queuePanelsOfTheConfig()).
  bool restore_pending_ = false;
  /// The plan's watched topics and tabs are exposed by restoreArToolsStep(), one tab per tick.
  bool restore_tools_pending_ = false;
  bool restore_watched_done_ = false;
  /// One tab of the plan, in the order it is exposed: the tabs of the strip left to right, then
  /// the tabs of the ring slots.
  struct RestoreTab
  {
    bool tf = false;          ///< the TF tree
    std::size_t tool = 0;     ///< the index in restore_plan_.tools (not for the TF tree)
    int slot = -1;            ///< the ring slot 0 .. 3 it is popped out into, -1 = the strip
    bool hidden = false;      ///< kept by the desktop's Hide
  };
  std::vector<RestoreTab> restore_tabs_;
  std::size_t restore_tab_next_ = 0;
  /// The layout of the plan, resolved (the defaults when the record had no layout): what the
  /// Topics panel is set to once the tabs are exposed and the Qt panels are started.
  ArTopicsLayoutResult restore_result_;
  /// The last steps of the restore (restoreTopicsLayoutStep()) are still to run.
  bool restore_layout_pending_ = false;
  /// A tab of the plan is being exposed: its tab does not make the Topics panel wanted.
  bool restoring_tab_ = false;
  /// The counts of the line `Restored: ...`: the topics that came back, those that could not.
  std::size_t restore_topics_ = 0;
  std::size_t restore_unavailable_ = 0;
  /// The restore of the ring: the tabs were popped out; the ring serves them one a second and the
  /// line is sent when it holds them all (or after 90 s, whatever it holds).
  bool restore_popouts_open_ = false;
  std::size_t restore_popped_ = 0;     ///< the tabs that were popped out to be served
  bool restore_report_pending_ = false;
  SteadyTime restore_report_since_{};
  SteadyTime restore_popout_at_{};
  /// The words that seed the page of each person and that the configuration keeps: the tab of
  /// the control panel, the filter of its chooser and its help view; the last choice on any page.
  ControlTab seed_tab_ = ControlTab::Panels;
  TopicsFilter seed_filter_ = TopicsFilter::All;
  ToolView seed_help_view_ = ToolView::Animation;
  /// The places of the Topics panel (0) and of the first four ring panels (1 .. 4) that the
  /// configuration holds; none = the circle slot. Kept as they were read: no panel reports that it
  /// was moved.
  std::array<std::optional<ArPlace>, kArRingPlaces + 1> saved_places_;
  /// The panels of the plan or of the last session, for a save while no session streams.
  std::vector<ArPanelState> ar_panels_kept_;
  /// What is wrong with the streams of a joined session, for the status strip.
  StreamOutageTracker stream_tracker_;
  std::chrono::steady_clock::time_point stream_sampled_{};
  /// The degraded text the strip shows; the strip is refreshed when it changes.
  std::string degraded_shown_;
  /// The owner was kReconnecting and is kRunning again: the verdict below counts from there.
  bool hub_was_silent_ = false;
  bool verdict_armed_ = false;
  std::chrono::steady_clock::time_point verdict_since_{};
  std::chrono::steady_clock::time_point last_declared_lost_{};
  std::uint64_t verdict_frames_ = 0;
  int verdict_limit_s_ = 45;

  /// @brief Serves the control page when the "AR Control Panel" setting is on (the preview and
  /// every live connect call this) and, @p live, starts the placement policy's wait. Says why
  /// when it does nothing. Idempotent.
  void startArControlPage(bool live);
  /// @brief Serves the control page (once), with its control sink and its signals.
  /// @return empty on success, else the reason.
  QString ensureArControlPage();
  /// @brief Mints the QarOS URL panel factory against the render path's session, once.
  void ensureUrlPanelFactory();
  /// @brief Per-tick work of the control panel, called before the early-outs of the render tick:
  /// carries out the queued commands, creates and hides the instances, applies a resize and a
  /// "Show AR control panel" press, publishes the state of the page and refreshes the status
  /// line. Every QarOS call of the feature is made from here, never from a click or a control
  /// event.
  void tickArControlPanel();
  void runArControlCommands(SteadyTime now);
  void runPanelSwitch(const QueuedControlCommand & command, SteadyTime now);
  /// Switches an AR tool on or off from the desktop's list: its tab leaves the strip of the Topics
  /// panel (hidden, and kept) or comes back as the active tab.
  void runToolSwitch(const QueuedControlCommand & command);
  void tickArControlPlacement(SteadyTime now);
  bool createArControlInstance(ArControlInstance & instance, SteadyTime now);
  /// Serves a page of the control panel under its own token: the model of the page, this panel as
  /// its control sink, and the signals of the viewers' reports. @p key names the page in logs.
  /// @return null with @p error set when the panel server refuses the page.
  std::shared_ptr<qar_web_panels::PanelSession> addControlSession(
    const std::string & key, std::string & url, std::string & error);
  /// Gives @p instance its own page, once.
  /// @return false when the page could not be served.
  bool ensureControlInstanceSession(ArControlInstance & instance);
  /// The page that @p session belongs to (an instance's, or the preview), or null; @p key gets
  /// the name of the page in logs.
  ArControlPage * controlPageOf(const qar_web_panels::PanelSession & session, std::string * key);
  /// How the desktop stands towards QarOS, in the words of the page.
  ConnectionState controlConnectionState() const;
  /// Fills the tool census of the snapshot from RViz's tool bar.
  void fillRvizTools(ControlPanelSnapshot & snapshot);
  /// Reads the topics of the ROS graph for the chooser when a page shows the Topics tab (at most
  /// every 5 s, at once when a page opens it).
  void refreshTopicCensus(SteadyTime now);
  /// The groups or the topics of the Topics tab for @p view, from the topics the last census read.
  void fillViewEntries(ControlPanelSnapshot & snapshot, const ArControlPanelView & view);
  /// The page with the key @p key ("preview", or an instance key), or null.
  ArControlPage * controlPageByKey(const std::string & key);
  /// Gives a page the tab, the filter and the help view that a person last chose on any page (or
  /// that the configuration saved), and says so to the topics census when the tab is Topics.
  void seedControlView(ArControlPage & page);
  /// The sum of the viewers of every page of the control panel.
  std::size_t controlViewerTotal() const;

  // The Topics panel. Nothing here makes a QarOS call except the buffer's queued ones, and no call
  // waits.
  /// Reads the setting "AR Web Panel Update" (and QAR_PANEL_WEB_UPDATE, which decides it) and
  /// QAR_PANEL_TOPICS_TALL; called when the QarOS session connects.
  void readTopicsPolicy();
  /// Makes the tab of @p tool in the Topics panel (a topic, a service or an action), or hands the
  /// tab of a tool that is made again over to it. @return the reason when the panel is full.
  QString addTopicsTab(ArToolPanel & tool);
  /// Takes the tab of @p content_id out of the Topics panel; the page keeps its content until the
  /// next page is composed.
  void removeTopicsTab(const std::string & content_id);
  /// The tab of @p tool, or null.
  const TopicsTab * topicsTabOf(const ArToolPanel & tool) const;
  /// Shows the Topics panel (a tab was added or chosen, or its switch was pressed).
  void wantTopicsPanel(bool shown);
  /// Per-tick work of the Topics panel: marks of the tabs, composing and showing the page, the
  /// chrome document, the data of the active tab and the TF tree.
  void tickTopicsPanel(SteadyTime now);
  /// Where the Topics panel hangs: the circle round the head of the anchor. False while there is
  /// nothing to place it by yet.
  bool placeTopicsPanel(SteadyTime now);
  /// Sets the place of the Topics panel (topics_.layout[0]) left of the AR control panel
  /// @p reference as the head of the person it is for sees it, facing that person, and logs where.
  /// The place on the circle stays when there is no head or no panel.
  void placeTopicsBesideControlPanel(
    const ArControlInstance * reference, const QarGuiPanelSize & size);
  /// True while the Topics panel shows ONE page that holds a frame for every topic (the Frames
  /// policy): adding or removing a topic never makes, swaps or navigates a panel.
  bool topicsFramesMode() const {return topics_.update == WebPanelUpdate::Frames;}
  /// The panels of the Topics buffer and of the ring are made through this factory, which lets the
  /// host reach them. Made with the first panel of a session.
  qar_ar_core::IQarUrlPanelFactory & topicsPanelFactory();
  /// The Topics panel as the host can reach it (its panel `a`), or null.
  std::shared_ptr<ObservedUrlPanel> observedTopicsPanel();
  /// Gives every tab of the Frames page the address of its tool's page and feeds the ready rule of
  /// every frame; logs the frame of a tab once when it is given and once when it is ready.
  void feedTopicsFrames(SteadyTime now);
  /// The browser of the Topics page cannot load frames: the page is composed, with the buffer.
  void fallBackFromFrames();
  /// The head and the gaze of @p peer from the eye poses its stream reported last, in room
  /// space; false while the stream has none.
  bool currentHeadOf(const QarPeerId & peer, QarVector3 & head, QarVector3 & gaze);
  /// Moves the gestures that reached the Topics panel's adapter into the host's list, subscribing
  /// first when that has not happened; a mutex and a copy, no QarOS call.
  void drainTopicsGestures();
  /// Reads the outcomes of the pose reads of the Topics panel and of the ring panels and subscribes
  /// to the gestures of the Topics panel.
  void collectTopicsPoseReads(SteadyTime now);
  /// Asks the Topics panel and the newest pop-outs on show (at most two) for their poses; the
  /// number asked.
  std::size_t requestPopOutPoseReads();
  /// The person who pressed `Pop out` just now: the newest gesture on the Topics panel within
  /// 600 ms, else the gaze that points at it, else the nearest head; false without a head. Gives
  /// the ring the head and the words of the log.
  bool choosePopOutPresser();
  /// Composes the page of the tabs into a new session and gives it to the buffer.
  void composeTopicsPage(SteadyTime now);
  /// The paths of the composed page's document that hold what the host knows: the chrome, the
  /// document of every tool that has a tab and the TF section.
  std::vector<qar_ui_model::PatchEntry> topicsFullPatch();
  /// Sends @p patch to the composed pages that are served (the newest and the one before it).
  void publishTopics(const std::vector<qar_ui_model::PatchEntry> & patch);
  /// The whole document of the active tab, at the paths of the composed page; remembers which tab
  /// the pages were given. A tab that is switched to missed the data while it was hidden.
  std::vector<qar_ui_model::PatchEntry> topicsActiveContent();
  /// Publishes what changed in the chrome of the Topics panel and, with @p with_content, the whole
  /// document of the active tab (a tab that was switched to missed the data while it was hidden).
  void publishTopicsChrome(bool with_content);
  /// Logs the pages' viewport and probe, and tells the buffer that a page has a viewer.
  void onTopicsViewers(const std::shared_ptr<qar_web_panels::PanelSession> & session);
  void onTopicsProbe(const qar_web_panels::PanelProbeReport & report);
  /// A control event of the composed page: a press in the chrome, in the TF tree or in the page of
  /// a topic.
  void onTopicsEvent(
    qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event);
  /// Makes sure that the tool of the TF tree exists; the reason when it cannot be made.
  QString ensureTfBridge();
  /// Fills the TF section of the composed page at 5 Hz while its tab is on show, and logs the
  /// counters every 10 s.
  void tickTfTree(SteadyTime now);
  /// Pushes the frames that the pickers of the AR tools list (the fixed frame of RViz first, then
  /// the TF tree) when the tree changed, at most once a second, and moves a default frame that the
  /// person did not change. @p force pushes at once to @p only (a tool that was just made).
  void tickFrameOptions(SteadyTime now);
  void updateFrameOptions(
    ArToolPanel & tool, const TfTreeModel & model, const std::string & fixed);
  /// The fixed frame of RViz without the leading slash; empty without a display context.
  std::string fixedFrameName();
  /// What the plugin knows when a message leaves: the clock of RViz's node and the frame of an
  /// empty header.
  OutgoingFacts outgoingFacts(const ArToolPanel & tool) const;
  /// Stamps and completes the payload of a publish, a call or a goal; one log line when it
  /// changed something.
  void prepareOutgoing(ArToolPanel & tool, qar_ui_model::UiValue & payload);
  /// Every Twist or TwistStamped tool, each tick: where its page is shown (an edge is a page
  /// leave, see @ref pageLeft), whether the browser of its last not-zero message is still there,
  /// and the timing of its jog.
  void tickVelocityGuard(SteadyTime now);
  /// Follows the state that the runtime reports for the panel that shows the page of @p tool: its
  /// pop-out panel while the tab is popped out and the panel is on show, or the panel of the Topics
  /// panel that is on show while the tab is the active one of the strip. Logs a change once. Reads
  /// one atomic of the adapter: no QarOS call, nothing waits.
  void watchVelocityPanel(ArToolPanel & tool, SteadyTime now);
  /// Where the page of @p tool is shown at @p now, and why not when it is not.
  VelocityPlace velocityPlace(const ArToolPanel & tool, SteadyTime now) const;
  /// The switch of the page, the publisher and the jog of @p tool as the guard takes them.
  VelocityContext velocityContext(const ArToolPanel & tool) const;
  /// The page of @p tool stopped being shown (@p why): ends a running jog, sends ONE zero velocity
  /// when the last message from AR was not zero and the page switch is on, and logs the decision.
  void pageLeft(ArToolPanel & tool, const std::string & why);
  /// The same for every velocity tool at once (the session ended, RViz closes).
  void pageLeftAll(const std::string & why);
  /// Carries out a decision of the guard (the jog is cancelled, the zero published) and logs it.
  void settleVelocityLeave(ArToolPanel & tool, const VelocityLeave & leave);
  /// Publishes one zero velocity on @p tool. Empty result: it went out; else the reason it did not.
  std::string sendVelocityZero(ArToolPanel & tool);
  /// A message of AR went out on a velocity tool: the guard learns whether it was zero, and the
  /// frame of a not-zero one is kept for the zero.
  void noteVelocitySent(
    ArToolPanel & tool, const qar_ui_model::UiValue & payload, const std::string & page,
    std::uint64_t client);
  /// The jog of @p tool: re-sends at 10 Hz, ends with one zero (tried again when it did not go
  /// out) and takes what the worker thread of the jog did.
  void tickVelocityJog(ArToolPanel & tool, SteadyTime now);
  /// Arms the worker thread of @p tool for the end of its jog plus 0.5 s; @p rebuild makes the
  /// action anew (a jog that starts), else the one kept runs. Never waits for the worker.
  void armJogDeadline(ArToolPanel & tool, bool rebuild);
  /// The worker has nothing to do: the zero went out or the jog was replaced.
  void disarmJogDeadline(ArToolPanel & tool);
  /// What the worker publishes: ONE zero velocity with a fresh stamp, made of copies only (it runs
  /// on another thread). Empty when the tool cannot publish.
  JogDeadline::Action jogZeroAction(const ArToolPanel & tool) const;
  /// The advertised publisher of @p tool, made when it is the first message. Empty: ready.
  std::string ensureToolPublisher(ArToolPanel & tool);
  /// The page of @p tool switched its automatic message on or off: the tool keeps the value, the
  /// log says so, and the other copies of the page show it.
  void setToolAutoSend(ArToolPanel & tool, bool on);
  /// The fixed frame of RViz as last read, and what the frame pickers were last given.
  std::string fixed_frame_seen_;
  SteadyTime frame_options_at_{};
  bool frame_options_valid_ = false;
  std::uint64_t frame_options_version_ = 0;
  std::string frame_options_fixed_;
  /// Switch ON of a topic of the chooser, the TF tree and the Topics panel, run by the render
  /// tick; the answer or the refusal goes to the page that asked.
  void runTopicSwitch(const QueuedControlCommand & command);
  /// SetTopicWritable: adds the topic with its publish form, or makes its tool again with the
  /// view that was asked for (the tab keeps its place).
  void runTopicWritableSwitch(const QueuedControlCommand & command);
  void runTfSwitch(const QueuedControlCommand & command);
  void runTopicsPanelSwitch(const QueuedControlCommand & command, SteadyTime now);
  /// Words for the answer / the refusal of the page with @p page_key.
  void answerArControlPage(const std::string & page_key, const std::string & text);
  void refuseArControlPage(const std::string & page_key, const std::string & text);
  /// The line `AR PANELS: web panels made this session ...`.
  void logWebPanelsMade();

  // The pop-out ring. Every call on its panels is queued by the ring for the thread that owns the
  // session; nothing here waits.
  /// Makes the ring once the Topics panel has its panel (the policy of the Topics panel decides
  /// whether spares are made ahead), keeps its placement and clock, and gives it the tabs that are
  /// popped out and not held. Called by every tick of the Topics panel.
  void tickPopOutRing(SteadyTime now);
  /// The press on `Pop out` of the active tab: the lowest free slot takes the topic at once or when
  /// its panel is made (up to 3 s), or the press is refused with the reason.
  void handlePopOutPress(
    qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event);
  /// The back bar of a popped-out page, or the press that was asked again: the tab returns.
  void handlePopOutBack(
    const std::string & content_id, qar_web_panels::PanelSession & session,
    const qar_web_panels::PanelControlEvent & event);
  /// Gives the tab @p content_id to ring panel @p slot. @p restore: the tab is popped out in the
  /// state already and the panel is placed at the slot at once (no motion).
  PopOutResult startPopOut(
    const std::string & content_id, int slot, SteadyTime now, bool restore, std::string & why);
  /// The tab @p content_id returns to the strip: the panel goes back to the Topics panel.
  void returnPopOut(const std::string & content_id, SteadyTime now);
  /// The panel of a popped-out tab is hidden at once and the tab leaves the ring (a tab that is
  /// hidden on the desktop or removed).
  void dropPopOut(const std::string & content_id, SteadyTime now);
  /// Pending press, restores, and the tabs whose panel could not be made.
  void servePopOuts(SteadyTime now);
  /// `popout.show` and `popout.name` of the page of the tab: the back bar.
  void setPopOutBar(const std::string & content_id, bool shown);
  /// The pose of ring panel @p slot (0 .. kArRingPlaces - 1) after the ground rule; the raise is
  /// logged only when @p log_raise (the pose is used for a start, once).
  QarPose ringSlotPose(int slot, bool log_raise);
  /// The place the configuration holds for ring slot @p slot (0-based), kept as a pose; none for a
  /// slot without a saved place (every slot after the fourth has none). @p log_raise as for
  /// ringSlotPose().
  std::optional<QarPose> keptPlaceOfSlot(int slot, bool log_raise);
  /// The pose and size of the Topics panel as the ring is given them: the place it was last read
  /// at while that is fresh, else the one it was given.
  qar_ar_core::UrlPanelPlacement ringTopicsPlacement(SteadyTime now) const;
  /// The press of @p content_id, when one is pending.
  bool popOutIsPending(const std::string & content_id) const;
  /// Whether a pending press holds ring slot @p slot.
  bool popOutSlotIsPending(int slot) const;
  /// The page of the popped-out TF tree; false (with the reason) when it cannot be served.
  bool ensureTfPopOutPage(std::string & url, std::string & why);
  /// Adds the panels the ring made to the counters of the session and logs the line.
  void foldRingCounters();
  /// The same for the panel or panels of the Topics panel.
  void foldBufferCounters();
  /// The ring is let go (the end of the session or an outage): panels hidden and detached.
  void releasePopOutRing();
  /// A page that a ring panel shows got a viewer.
  void onPopOutPageConnected(const std::string & content_id);
  /// Answers a press that was kept waiting.
  void answerPressLater(
    const std::string & origin_token, std::uint64_t client_id, std::uint64_t seq, bool ok,
    const std::string & text);
  /// Logs the browser probe of a page once for each viewer.
  void onArControlProbe(const std::string & key, const qar_web_panels::PanelProbeReport & report);
  /// The distance from @p point to the nearest head of the peers that have a render stream, in
  /// metres; false when no head pose is known.
  bool nearestHeadDistance(const qar_qt_streaming::seam::Vector3 & point, double & metres);
  /// The same, and the position of that head in @p nearest.
  bool nearestHead(
    const qar_qt_streaming::seam::Vector3 & point, qar_qt_streaming::seam::Vector3 & nearest,
    double & metres);
  /// Where the panels of dialogs stand and how a stack of windows moves: the placement, the
  /// distances, the sign of "back" and the motion, from the environment variables
  /// QAR_PANEL_SHUFFLE, QAR_PANEL_SHUFFLE_BACK_M, QAR_PANEL_SHUFFLE_DROP_M, QAR_PANEL_SHUFFLE_FLIP
  /// and QAR_PANEL_SHUFFLE_MOTION. The variables are read, never written.
  void configureWindowShuffle(qar_qt_streaming::QtPanelStreamingConfig & config);
  /// The log lines of one window of a stack that was placed, and of one move that ended.
  void logShuffleEvent(const qar_qt_streaming::QtPanelStreamManager::ShuffleEvent & event);
  void logMotionEvent(const qar_qt_streaming::QtPanelStreamManager::MotionEvent & event);
  /// True while the hidden Displays copy is wanted and its QarOS panel is not queued yet, for at
  /// most a few seconds: the copy is what the person needs first, and the owner makes the panels
  /// in the order they were queued (each QarOS query takes about two seconds).
  bool arControlWaitsForHiddenDisplays(SteadyTime now);
  /// Asks the QarOS panel of every AR control instance for one read of its record in the runtime
  /// (a task of the session's thread; nothing waits here) and, with @p visualizer_restart set, says
  /// in the log that a restart of the Visualizer is suspected for @p reason. An instance is read at
  /// most once in ten seconds. Behind QAR_AR_CONTROL_REASSERT=on the pose is set again and the
  /// panel hidden and shown again; the switch is off by default.
  void requestArControlRecords(const QString & reason, bool visualizer_restart, SteadyTime now);
  void logArControlInstance(const ArControlInstance & instance);
  ArControlInstance * findControlInstance(const std::string & key);
  void applyInstanceVisibility(ArControlInstance & instance, bool visible);
  /// Takes the outcomes of the calls the QarOS panel of @p instance only queued and carries out
  /// the failure branch of each: a panel that could not be made is tried again in 5 s, a refused
  /// show is reported like one refused at once, a refused resize is asked again with the next
  /// report of the page.
  void drainArControlResults(ArControlInstance & instance, SteadyTime now);
  void applyArControlShow(SteadyTime now);
  /// Makes the panel of @p instance again, at the place its pose read gave (else the place the
  /// instance was given).
  void recreateArControlInstance(ArControlInstance & instance, SteadyTime now);
  void applyArControlResize();
  /// Asks the resize budget of one URL panel for a resize from @p held to @p wanted. A refusal
  /// is written to the log (the first one of a burst) under @p what and the panel keeps its size.
  bool urlPanelResizeAllowed(
    qar_web_panels::UrlPanelResizeGuard & guard, const QString & what,
    const QarGuiPanelSize & held, const QarGuiPanelSize & wanted);
  void publishArControlState(SteadyTime now);
  void refreshArControlStatus(bool force);
  QString arControlStatusText(SteadyTime now) const;
  qar_web_panels::UrlPanelSizeResult arControlPanelSize();
  /// Everything the page shows, gathered from the desktop's state.
  ControlPanelSnapshot controlPanelSnapshot();
  /// A control event of the page. Refusals are acked and logged; pick commands run at once;
  /// panel and tool commands are queued for the next tick.
  void onArControlEvent(
    qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event);
  void refuseArControl(
    qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event,
    const std::string & error);
  /// Acks the event and logs @p text; the text is also the answer of the page that sent it unless
  /// @p as_answer is false (a command that only moves the view says nothing in the answer).
  void acceptArControl(
    qar_web_panels::PanelSession & session, const qar_web_panels::PanelControlEvent & event,
    const std::string & text, bool as_answer = true);
  void onArControlViewers(std::size_t count);
  void onArControlViewport(const qar_web_panels::PanelViewportReport & report);
  /// Arms the desktop's Mode combo for a command of the page. False when the combo has no such
  /// mode.
  bool setPickModeFromControl(ArPickMode mode);
  /// The body of the Confirm button; returns the error text (empty on success).
  QString confirmSpatialPick(std::string * published_topic);

  // --- Hiding panels in AR instead of closing them ---------------------------------------------
  /// The "AR Visibility" setting as it is now: true = hide and show, false = close and make again.
  bool arVisibilityHides() const;
  /// Asks the manager to hide (@p visible false) or show the streamed panel @p key on its next
  /// tick and remembers the request, so the outcome can be judged after that tick.
  /// @return false when the manager refused the request at once (the reason is logged).
  bool requestPanelVisibility(const std::string & key, bool visible);
  /// After the manager's tick: logs the hides and shows it carried out and, for one it could not
  /// carry out, reports it. While hiding is the way of the switch nothing is closed and nothing is
  /// made again: a hide that QarOS refused leaves the panel visible, a show that QarOS refused
  /// leaves it as it is, and both are the last error. With closing as the way of the switch a
  /// refused hide closes the panel and a refused show makes it again (except in close mode
  /// notice, where a close keeps the QarOS panel and the panel is left as it is). A failure
  /// marks the page's switch as failed.
  void checkVisibilityOutcomes();
  /// The name the operator knows the streamed panel @p key by.
  QString streamableTitle(const std::string & key);

  /// Declared LAST of the AR tool members so it is destroyed FIRST: a tool borrows
  /// the bridges' entities, the server's session and the render path's QarOS
  /// session, and every one of those must outlive it.
  std::vector<std::unique_ptr<ArToolPanel>> ar_tools_;

  /// The entries of the panel list, in its order. QPointer because a
  /// dock panel can be closed and destroyed while its entry is still listed.
  std::vector<std::pair<QString, QPointer<QWidget>>> streamable_panels_;
  /// Live AR panel streams: manager key -> the widget being captured. Also
  /// QPointer: QtPanelStream holds a RAW widget pointer, so a destroyed panel
  /// must retire its stream before the next capture touches it.
  std::vector<std::pair<std::string, QPointer<QWidget>>> streamed_panels_;
  /// The size choices made for single panels (manager key -> size). An entry that equals the
  /// setting is not kept, so the panel follows the setting again.
  std::map<std::string, ArCopySize> ar_copy_choice_;
  /// The scale each scaled stream runs at (manager key -> factor and the render scale it keeps:
  /// the render scale only rises, see sticky_render_scale()).
  std::map<std::string, ArCopyScale> stream_scale_;
  /// The top-centre pose each scaled stream was given, after the ground rule, for applying the
  /// rule again when its height changes.
  std::map<std::string, QarPose> stream_pose_;
  /// The `closed()` connection on the RViz dock that hosts each streamed dock
  /// panel, keyed like @ref streamed_panels_; see @ref watchDockClose. The
  /// receiver context is this panel, so every connection dies with it.
  std::map<std::string, QMetaObject::Connection> dock_close_connections_;
  /// When the AR-panel status line was last rebuilt. The line is a LIVE readout
  /// (frames, input counters), so it is refreshed from tickArPanels() rather
  /// than only from the one-shot places that change it; this paces that to a
  /// few Hz so a 60 Hz tick does not relayout a QLabel every frame.
  std::chrono::steady_clock::time_point ar_status_last_{};
  /// One posted AR input pump is already in flight; see scheduleArPanelInputPump.
  bool ar_input_pump_pending_ = false;

  /// Opts RViz out of Windows' occlusion/power throttling (applied once in
  /// onInitialize, released with the panel) — see windows_scheduling.hpp. Declared
  /// before render_timer_ only for grouping; its release is explicit in the
  /// destructor, after the tick has been stopped.
  WindowsSchedulingGuard scheduling_guard_;

  /// Periodic render tick on the Qt/render thread, at configured_tick_ms_ while a stream exists
  /// and every kIdleTickMs otherwise (tick_tier_). It renders
  /// the active streaming streams (no-op unless streaming is active with an
  /// active stream).
  QTimer * render_timer_ = nullptr;
  std::uint64_t stereo_render_ticks_ = 0;

  // --- Render-tick period (QAR_PANEL_TICK_MS) ------------------------------
  /// Configured period of the STREAMING tier in ms (fractional); the source of truth for display/
  /// logging/the manager, since render_timer_->interval() alone cannot represent the 0.1 ms
  /// zero-interval case (its underlying QTimer interval is 0 there). The heartbeat prints it.
  double configured_tick_ms_ = 0.1;
  /// The speed render_timer_ runs at: idle until a stream exists (applyTickTier).
  TickTier tick_tier_ = TickTier::kIdle;
  /// Nominal period of the current tier in ms: the stall watchdog's and the gap threshold's input.
  double tick_timer_period_ms_ = kIdleTickMs;
  /// The zero-interval throttle of the streaming tier (an idle plan admits every tick).
  TickThrottle tick_throttle_;
  /// When the tier was last looked at; the streaming tier looks at most every kIdleTickMs.
  std::chrono::steady_clock::time_point tier_checked_{};
  /// A scripted run (QAR_PANEL_AUTODUMP, AUTOCAPTURE, AUTOSTEREO, AUTOMULTI) keeps the
  /// streaming tier.
  bool scripted_driver_ = false;

  // --- Live tick heartbeat --------------------------------------------------
  // Periodic one-line health record. `tick_max_gap_ms_` is the freeze detector:
  // any stall of the Qt thread shows up as an inter-tick gap far above the 16 ms
  // interval, recorded whether or not anyone was watching the window at the time.
  // That is the objective evidence a "did it freeze?" test needs — a snapshot
  // taken before and after an event cannot prove nothing stalled in between.
  double heartbeat_period_s_ = 2.0;  ///< 0 disables; QAR_PANEL_HEARTBEAT_S.
  std::chrono::steady_clock::time_point heartbeat_last_{};
  std::chrono::steady_clock::time_point tick_last_{};
  std::uint64_t heartbeat_last_fires_ = 0;
  /// The submitted-frame count of each stream (by peer id) at the previous heartbeat: a stream
  /// whose count did not grow prints 0 fps, not the rate of its last frames.
  std::map<std::string, std::uint64_t> heartbeat_submitted_;
  /// Tick bodies that passed the throttle. In the zero-interval streaming tier the raw timer
  /// callbacks are about 14 times more, and are not counted.
  std::uint64_t render_timer_fires_ = 0;
  double tick_max_gap_ms_ = 0.0;
  /// Wall-clock time at which the longest gap since the last heartbeat began (valid while
  /// tick_max_gap_ms_ > 0); the heartbeat prints it behind the gap.
  std::chrono::system_clock::time_point tick_max_gap_began_{};
  bool tick_gap_valid_ = false;
  /// Names the step the Qt thread is in when it stops serving the tick (qt_stall_watchdog.hpp).
  /// Made in onInitialize(); the watchdog thread is joined when the panel ends.
  std::unique_ptr<QtStallWatchdog> stall_watchdog_;
  /// The gate that lets or stops a frame of RViz (gpu_frame_gate.hpp). The breadcrumbs ask it, so
  /// it is declared before them and ends after them.
  GpuFrameGate gpu_frame_gate_;
  /// The breadcrumbs of RViz's own frame (an Ogre FrameListener); null until Ogre's root exists.
  std::unique_ptr<RvizFrameBreadcrumbs> frame_breadcrumbs_;
  std::chrono::steady_clock::time_point stall_watchdog_started_{};
  bool stall_frames_noted_ = false;
  /// Per-frame stage timing (QAR_VIDEO_TIMING_DIR; qar_ar_core/timing_log.hpp): every
  /// gap between two render ticks longer than gui_gap_record_ms(), as gui_gaps.csv. A gap here
  /// means the Qt thread itself did not run - which separates "RViz's GUI thread was blocked"
  /// from "only the QarOS streams stalled". Null when timing is off.
  std::shared_ptr<qar_ar_core::TimingSink> gui_gap_timing_;

  RvizPeerPanelModel peer_model_;
  bool qar_running_ = false;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__QAR_STREAMING_PANEL_HPP_
