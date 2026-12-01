// Standalone Qt Widgets tests: no SDK objects or network connections.
// Run with QT_QPA_PLATFORM=offscreen. An optional first argument saves a PNG.
#include "../src/remote_window.hpp"

#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QEvent>
#include <QKeyEvent>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTest>
#include <QToolButton>
#include <chrono>
#include <cstdlib>
#include <iostream>

int main(int argc, char **argv) {
  QApplication app(argc, argv);
  RemoteWindow window;
  int requests = 0, releases = 0, beats = 0, estops = 0, recoveries = 0;
  int closes = 0, connections = 0, postures = 0, releaseRequests = 0;
  int requestedMode = 0, requestedPosture = 0;
  QObject::connect(&window, &RemoteWindow::jogRequested, [&](QChar) { ++requests; });
  QObject::connect(&window, &RemoteWindow::jogReleased, [&] { ++releases; });
  QObject::connect(&window, &RemoteWindow::jogHeartbeat, [&](QChar) { ++beats; });
  QObject::connect(&window, &RemoteWindow::emergencyRequested, [&] { ++estops; });
  QObject::connect(&window, &RemoteWindow::recoverRequested, [&] { ++recoveries; });
  QObject::connect(&window, &RemoteWindow::closeRequested, [&] { ++closes; });
  QObject::connect(&window, &RemoteWindow::connectRequested, [&](QString, int) { ++connections; });
  QObject::connect(&window, &RemoteWindow::postureRequested, [&](int mode, int posture) {
    ++postures; requestedMode = mode; requestedPosture = posture;
  });
  QObject::connect(&window, &RemoteWindow::releaseRequested, [&] { ++releaseRequests; });
  const auto check = [](bool pass, const char *name) {
    if (!pass) { std::cerr << "FAIL " << name << '\n'; std::exit(1); }
    std::cout << "PASS " << name << '\n';
  };
  const auto now = [] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  };
  const auto reportFresh = [&now](RemoteWindow &target, d1manual::State &report) {
    report.received = now();
    target.updateRobotState(report);
  };

  // Failure/early-return teardown can destroy a still-focused window without
  // first using closeEvent. qApp focus callbacks must already be disconnected.
  {
    auto *focused=new RemoteWindow;
    focused->show();focused->activateWindow();
    focused->findChild<QWidget *>("controlPanel")->setFocus();app.processEvents();
    delete focused;app.processEvents();
    check(true,"focused window destruction does not access destroyed controls");
  }

  // Old completion/release signals must never erase the user's latest hold.
  {
    RemoteWindow intent;
    intent.show();intent.activateWindow();app.processEvents();
    auto *panel=intent.findChild<QWidget *>("controlPanel");
    auto *forward=intent.findChild<QPushButton *>("jogForwardButton");
    auto *backward=intent.findChild<QPushButton *>("jogBackwardButton");
    auto *status=intent.findChild<QLabel *>("operationStatus");
    d1manual::State report;
    report.present=report.connected=report.owned=true;
    report.mode=1;report.motion=5;report.source=2;report.soft=report.hardware=1;
    report.head_direction=1;report.actual_speed_present=true;
    report.actual_forward=-.025;report.actual_lateral=.012;report.actual_yaw=.13;
    intent.setConnectionPhase(QStringLiteral("已连接"),true,false);
    reportFresh(intent,report);panel->setFocus();app.processEvents();
    quint64 latest=0,released=0,beat=0;int ends=0;
    QObject::connect(&intent,&RemoteWindow::jogRequested,[&](QChar,quint64 generation){latest=generation;});
    QObject::connect(&intent,&RemoteWindow::jogReleased,[&](quint64 generation){released=generation;++ends;});
    QObject::connect(&intent,&RemoteWindow::jogHeartbeat,[&](QChar,quint64 generation){beat=generation;});
    QTest::keyPress(panel,Qt::Key_S);const auto old=latest;
    QTest::keyPress(panel,Qt::Key_W);const auto replacement=latest;
    check(replacement>old&&ends==0&&!backward->isDown()&&forward->isDown(),
          "new physical direction replaces hold without an intervening Stop task");
    intent.finishJog(old);QTest::keyRelease(panel,Qt::Key_S);QTest::qWait(100);
    check(forward->isDown()&&ends==0&&beat==replacement,
          "old completion and old key release cannot cancel replacement heartbeat");
    QTest::keyRelease(panel,Qt::Key_W);
    check(ends==1&&released==replacement&&!forward->isDown(),
          "release carries the exact replacement generation");
    QTest::mousePress(forward,Qt::LeftButton);const auto mouse=latest;
    intent.finishJog(replacement);
    check(mouse>replacement&&forward->isDown(),"late zero completion cannot clear a new mouse press");
    intent.finishJog(mouse);
    check(!forward->isDown()&&ends==2&&released==mouse,
          "matching failed or expired hold retires only that press");
    QTest::mouseRelease(forward,Qt::LeftButton);
    check(status->text().contains(QStringLiteral("头为前"))&&status->text().contains(QStringLiteral("-0.03"))&&
          status->text().contains(QStringLiteral("0.13 rad/s")),"actual head direction and velocity feedback are visible");
    intent.appendLog(QStringLiteral("Move 发送失败：Broken pipe"));
    check(status->text().contains(QStringLiteral("Move 发送失败：Broken pipe")),
          "transport errors are visible rather than tooltip-only");
    report.received=now()-4.;intent.updateRobotState(report);
    check(!status->text().contains(QStringLiteral("反馈："))&&status->text().contains(QStringLiteral("最近状态")),
          "expired feedback is not displayed as current speed");
    intent.cancelJog();intent.finishClose();
  }

  // Exercise eligibility independently of the pending-operation and keyboard scenarios.
  {
    RemoteWindow gates;
    auto *take = gates.findChild<QPushButton *>("takeControlButton");
    auto *stop = gates.findChild<QPushButton *>("stopButton");
    auto *emergency = gates.findChild<QPushButton *>("emergencyButton");
    auto *general = gates.findChild<QPushButton *>("generalModeButton");
    auto *inPlace = gates.findChild<QPushButton *>("inPlaceModeButton");
    auto *stair = gates.findChild<QPushButton *>("stairModeButton");
    auto *lie = gates.findChild<QPushButton *>("lieButton");
    auto *lock = gates.findChild<QPushButton *>("lockButton");
    auto *move = gates.findChild<QPushButton *>("jogForwardButton");
    auto *speed = gates.findChild<QComboBox *>("speedCombo");
    auto *power = gates.findChild<QSlider *>("powerSlider");
    auto *apply = gates.findChild<QPushButton *>("applySpeedButton");
    int takes = 0, jogs = 0, poses = 0, speeds = 0, stops = 0, emergencies = 0, recoveries = 0;
    QObject::connect(&gates, &RemoteWindow::takeRequested, [&] { ++takes; });
    QObject::connect(&gates, &RemoteWindow::jogRequested, [&](QChar) { ++jogs; });
    QObject::connect(&gates, &RemoteWindow::postureRequested, [&](int, int) { ++poses; });
    QObject::connect(&gates, &RemoteWindow::speedRequested, [&](int) { ++speeds; });
    QObject::connect(&gates, &RemoteWindow::jogReleased, [&] { ++stops; });
    QObject::connect(&gates, &RemoteWindow::emergencyRequested, [&] { ++emergencies; });
    QObject::connect(&gates, &RemoteWindow::recoverRequested, [&] { ++recoveries; });
    check(!stop->isEnabled() && !emergency->isEnabled() && !take->isEnabled() &&
          general->isEnabled() && inPlace->isEnabled() && stair->isEnabled() &&
          speed->isEnabled() && power->isEnabled() && !apply->isEnabled(),
          "offline disables robot commands while allowing local configuration");
    stop->click(); take->click(); apply->click(); inPlace->click();
    check(stops == 0 && takes == 0 && speeds == 0 && poses == 0 && inPlace->isChecked(),
          "offline disabled buttons cannot emit commands and mode remains a local draft");
    general->click();

    d1manual::State report;
    report.present = report.connected = true;
    report.mode = 1; report.motion = 5; report.source = 1;
    report.soft = report.hardware = 1;
    gates.setConnectionPhase(QStringLiteral("已连接"), true, false);
    reportFresh(gates, report);
    check(!take->isEnabled() && stop->isEnabled() && emergency->isEnabled(),
          "APP ownership disables Take while keeping Stop and Emergency available");
    take->click();
    check(takes == 0, "disabled APP Take cannot emit a request");
    report.source = 3; reportFresh(gates, report);
    check(take->isEnabled(), "fresh unowned state permits Take");
    report.received = now() - 4.; gates.updateRobotState(report);
    take->click();
    check(!take->isEnabled() && takes == 0, "stale state disables Take without emitting a request");
    reportFresh(gates, report);
    take->click();
    check(take->isEnabled() && takes == 1, "fresh report restores Take");

    report.owned = true; report.source = 2; reportFresh(gates, report);
    check(move->isEnabled() && lie->isEnabled() && lock->isEnabled() && apply->isEnabled(),
          "fresh owned standing state enables eligible robot commands");
    gates.setOperationBusy(true);
    check(!general->isEnabled() && !inPlace->isEnabled() && !stair->isEnabled() &&
          !speed->isEnabled() && !power->isEnabled() && !apply->isEnabled() &&
          !move->isEnabled() && !lie->isEnabled() && stop->isEnabled() && emergency->isEnabled(),
          "busy disables modes configuration and motion while preserving Stop and Emergency");
    inPlace->click(); lie->click(); apply->click(); move->click(); stop->click();
    check(general->isChecked() && poses == 0 && speeds == 0 && jogs == 0 && stops == 1,
          "busy disabled buttons do not act and connected Stop emits");
    gates.setOperationBusy(false);
    report.motion = 1; reportFresh(gates, report);
    check(!general->isEnabled() && !inPlace->isEnabled() && !stair->isEnabled() &&
          !speed->isEnabled() && !power->isEnabled() && !apply->isEnabled() && !move->isEnabled(),
          "physical conversion disables modes local configuration and motion");
    inPlace->click();
    check(general->isChecked(), "physical conversion cannot change the mode draft");
    report.motion = 5; reportFresh(gates, report);
    check(general->isEnabled() && inPlace->isEnabled() && stair->isEnabled() &&
          speed->isEnabled() && power->isEnabled() && apply->isEnabled() && move->isEnabled(),
          "stable report restores mode configuration and motion controls");

    // Still fresh at injection; no further telemetry arrives before the periodic refresh.
    report.received = now() - 2.75; gates.updateRobotState(report);
    check(move->isEnabled() && lie->isEnabled() && apply->isEnabled(),
          "state younger than the existing three-second limit remains usable");
    QTest::qWait(650);
    check(!move->isEnabled() && !lie->isEnabled() && !lock->isEnabled() && !apply->isEnabled() &&
          stop->isEnabled() && emergency->isEnabled(),
          "idle periodic refresh disables expired commands while preserving Stop and Emergency");
    lie->click(); lock->click(); apply->click(); move->click(); stop->click(); emergency->click();
    check(poses == 0 && speeds == 0 && jogs == 0 && stops == 3 && emergencies == 1,
          "stale disabled commands cannot emit while Stop and Emergency still work");
    gates.finishEmergencyOperation(true);
    report.soft = 2; report.received = now() - 4.; gates.updateRobotState(report);
    emergency->click();
    check(!emergency->isEnabled() && recoveries == 0,
          "stale software emergency disables Recovery without emitting a request");
    reportFresh(gates, report);
    check(emergency->isEnabled(), "fresh owned report restores Recovery");
    emergency->click();
    check(recoveries == 1, "fresh Recovery emits one request");
    gates.finishEmergencyOperation(false);
    report.soft = 1; reportFresh(gates, report);
    check(move->isEnabled() && lie->isEnabled() && lock->isEnabled() && apply->isEnabled(),
          "fresh normal report restores controls after expiry");
  }

  // Reported mode and posture must be visible before ownership is acquired.
  // Keep this state-driven scenario separate from the keyboard checks below.
  {
    RemoteWindow statusWindow;
    auto *status = statusWindow.findChild<QLabel *>("operationStatus");
    auto *general = statusWindow.findChild<QPushButton *>("generalModeButton");
    auto *inPlace = statusWindow.findChild<QPushButton *>("inPlaceModeButton");
    auto *stair = statusWindow.findChild<QPushButton *>("stairModeButton");
    auto *standPose = statusWindow.findChild<QPushButton *>("standButton");
    auto *lie = statusWindow.findChild<QPushButton *>("lieButton");
    auto *crawl = statusWindow.findChild<QPushButton *>("crawlButton");
    auto *lock = statusWindow.findChild<QPushButton *>("lockButton");
    auto *move = statusWindow.findChild<QPushButton *>("jogForwardButton");
    int postureRequests = 0, mode = 0, posture = 0;
    QObject::connect(&statusWindow, &RemoteWindow::postureRequested,
                     [&](int selected, int action) { ++postureRequests; mode = selected; posture = action; });
    d1manual::State report;
    report.present = report.connected = true;
    report.mode = 3; report.motion = 2; report.source = 3;
    report.soft = report.hardware = 1;
    statusWindow.setConnectionPhase(QStringLiteral("已连接"), true, false);
    reportFresh(statusWindow, report);
    check(stair->isChecked() && !general->isChecked() && !inPlace->isChecked(),
          "untouched mode selection follows boot report");
    check(status->text().contains(QStringLiteral("当前：")) &&
          status->text().contains(QStringLiteral("待接管")) &&
          status->text().contains(QStringLiteral("登阶")) &&
          status->text().contains(QStringLiteral("卧倒")),
          "connected unowned boot posture is visible before take");
    check(lie->property("reported").toBool() && !standPose->property("reported").toBool() &&
          !crawl->property("reported").toBool() && !lie->isEnabled() && !standPose->isEnabled(),
          "boot lying is highlighted without enabling unowned posture commands");
    report.owned = true; report.source = 2;
    reportFresh(statusWindow, report);
    check(standPose->isEnabled() && crawl->isEnabled() && !lie->isEnabled() &&
          standPose->text() == QStringLiteral("起身 · 登阶"),
          "lying offers rise in actual mode and disables duplicate Lie");

    report.mode = 2; report.motion = 6; reportFresh(statusWindow, report);
    check(inPlace->isChecked() && !standPose->isEnabled() && standPose->property("reported").toBool(),
          "untouched mode follows standing report and disables duplicate Stand");
    report.mode = 3; report.motion = 7; reportFresh(statusWindow, report);
    check(stair->isChecked(), "untouched selection follows later actual mode");
    inPlace->click();
    check(inPlace->isChecked() && standPose->isEnabled() &&
          standPose->text() == QStringLiteral("切换 · 原地") && postureRequests == 0,
          "standing draft enables explicit mode switch without sending a command");
    report.mode = 1; report.motion = 5; reportFresh(statusWindow, report);
    check(inPlace->isChecked() && status->text().contains(QStringLiteral("通用")) &&
          status->text().contains(QStringLiteral("站立")),
          "explicit draft survives unrelated actual mode updates");
    report.mode = 2; report.motion = 6; reportFresh(statusWindow, report);
    report.mode = 3; report.motion = 7; reportFresh(statusWindow, report);
    check(stair->isChecked(), "draft clears when actual mode matches and resumes synchronization");
    stair->click();
    report.mode = 1; report.motion = 5; reportFresh(statusWindow, report);
    check(general->isChecked(), "clicking current actual mode does not create a stale draft");

    report.mode = 0; report.motion = 0; reportFresh(statusWindow, report);
    check(status->text().contains(QStringLiteral("当前：未知 · 未知")) &&
          !status->text().contains(QStringLiteral("通用站立")) &&
          !standPose->property("reported").toBool() && !lie->property("reported").toBool() &&
          !crawl->property("reported").toBool() && !lock->property("reported").toBool(),
          "unknown telemetry does not fabricate actual mode or posture");
    check(standPose->isEnabled() && standPose->text() == QStringLiteral("起身 · 通用") &&
          !move->isEnabled(), "unknown posture offers explicit rise without allowing movement");
    report.mode = 2; report.motion = 4; reportFresh(statusWindow, report);
    check(lock->property("reported").toBool() && standPose->isEnabled() &&
          lie->isEnabled() && crawl->isEnabled() && standPose->text() == QStringLiteral("起身 · 原地"),
          "locked report keeps Stand Lie and Crawl available");
    report.motion = 3; reportFresh(statusWindow, report);
    check(crawl->property("reported").toBool() && !crawl->isEnabled() && lie->isEnabled() &&
          standPose->text() == QStringLiteral("起身 · 原地"),
          "current Crawl is highlighted and cannot be requested again");
    report.motion = 1; reportFresh(statusWindow, report);
    check(!standPose->isEnabled() && !lie->isEnabled() && !crawl->isEnabled() &&
          !standPose->property("reported").toBool() &&
          status->text().contains(QStringLiteral("起身中")),
          "conversion report waits without inventing a stable posture");

    report.mode = 1; report.motion = 2; reportFresh(statusWindow, report);
    inPlace->click(); standPose->click(); standPose->click();
    check(postureRequests == 1 && mode == 2 && posture == int(d1manual::Action::Stand) &&
          !general->isEnabled() && !inPlace->isEnabled() && !stair->isEnabled() &&
          !standPose->isEnabled() && !lie->isEnabled() && !crawl->isEnabled(),
          "posture click synchronously blocks duplicate commands and mode changes");
    check(status->text().contains(QStringLiteral("当前：卧倒 · 通用")) &&
          status->text().contains(QStringLiteral("正在起身")),
          "pending posture keeps actual state visible beside operation status");
    statusWindow.setOperationBusy(false);
    statusWindow.finishPostureOperation(1, int(d1manual::Action::Stand), true);
    statusWindow.finishPostureOperation(2, int(d1manual::Action::Lie), true);
    check(!inPlace->isEnabled() && !standPose->isEnabled(),
          "generic idle and mismatched completion cannot unlock pending posture");
    report.mode = 2; report.motion = 1; reportFresh(statusWindow, report);
    report.motion = 6; reportFresh(statusWindow, report);
    check(!inPlace->isEnabled() && !lie->isEnabled() && standPose->property("reported").toBool(),
          "final state snapshot remains gated until matching posture completion");
    statusWindow.finishPostureOperation(2, int(d1manual::Action::Stand), true);
    check(inPlace->isEnabled() && lie->isEnabled() && !standPose->isEnabled(),
          "matching completion restores controls using actual posture");
    lie->click(); statusWindow.setOperationBusy(false);
    check(!lie->isEnabled(), "unrelated idle cannot finish a new posture operation");
    statusWindow.finishPostureOperation(2, int(d1manual::Action::Lie), false);
    check(lie->isEnabled() && inPlace->isEnabled() && !standPose->isEnabled(),
          "cancelled posture clears pending and permits an explicit retry");
  }

  window.show();
  window.activateWindow();
  app.processEvents();
  auto *panel = window.findChild<QWidget *>("controlPanel");
  auto *forward = window.findChild<QPushButton *>("jogForwardButton");
  auto *stop = window.findChild<QPushButton *>("stopButton");
  auto *estop = window.findChild<QPushButton *>("emergencyButton");
  auto *releaseControl = window.findChild<QPushButton *>("releaseControlButton");
  auto *generalMode = window.findChild<QPushButton *>("generalModeButton");
  auto *inPlaceMode = window.findChild<QPushButton *>("inPlaceModeButton");
  auto *stairMode = window.findChild<QPushButton *>("stairModeButton");
  auto *stand = window.findChild<QPushButton *>("standButton");
  auto *speed = window.findChild<QComboBox *>("speedCombo");
  auto *power = window.findChild<QSlider *>("powerSlider");
  auto *apply = window.findChild<QPushButton *>("applySpeedButton");
  auto *settings = window.findChild<QDialog *>("settingsDialog");
  auto *settingsButton = window.findChild<QToolButton *>("settingsButton");
  check(generalMode && inPlaceMode && stairMode, "three mode buttons exist");
  check(generalMode->isChecked() && !inPlaceMode->isChecked() && !stairMode->isChecked(), "general mode is selected by default");
  QTest::mouseClick(generalMode, Qt::LeftButton);
  check(generalMode->isChecked(), "selected mode cannot be unchecked");
  check(connections == 0 && requests == 0 && postures == 0, "startup does not act");
  check(!forward->isEnabled() && !estop->isEnabled() && !stop->isEnabled(), "offline control gates");
  QTest::mouseClick(stop, Qt::LeftButton);
  check(releases == 0, "offline Stop cannot emit a release request");
  check(power->value() == 10, "default 10 percent");

  d1manual::State state;
  state.present = state.connected = state.owned = true;
  state.mode = 1; state.motion = 5; state.source = 2;
  state.soft = state.hardware = 1; state.speed = 1;
  window.setConnectionPhase(QStringLiteral("已连接"), true, false);
  reportFresh(window, state);
  check(!stand->isEnabled(), "already standing in selected mode cannot request duplicate Stand");
  panel->setFocus();
  app.processEvents();
  QTest::keyPress(panel, Qt::Key_W);
  QTest::qWait(180);
  check(requests == 1 && beats >= 1, "fresh key and heartbeat");
  QTest::keyRelease(panel, Qt::Key_W);
  check(releases == 1 && !forward->isDown(), "key release clears jog");
  QTest::mousePress(forward, Qt::LeftButton);
  check(requests == 2, "mouse press starts");
  QTest::mouseRelease(forward, Qt::LeftButton);
  check(releases == 2, "mouse release stops");

  panel->setFocus();
  QTest::keyPress(panel, Qt::Key_W);
  window.cancelJog();
  const int beforeCancelRepeat = requests;
  QKeyEvent repeated(QEvent::KeyPress, Qt::Key_W, Qt::NoModifier, "w", true);
  QApplication::sendEvent(panel, &repeated);
  check(requests == beforeCancelRepeat, "autorepeat cannot restart cancelled jog");
  QTest::keyRelease(panel, Qt::Key_W);
  QTest::mouseClick(settingsButton, Qt::LeftButton);
  window.activateWindow();
  panel->setFocus();
  app.processEvents();
  QTest::keyPress(panel, Qt::Key_W);
  const int stoppedBeforeFocus = releases;
  settings->activateWindow();
  speed->setFocus();
  app.processEvents();
  check(releases == stoppedBeforeFocus + 1, "focus loss stops held key");
  const int inputBefore = requests;
  QTest::keyClick(speed, Qt::Key_W);
  check(requests == inputBefore, "input focus suppresses driving");
  settings->close();
  app.processEvents();
  const int postureBefore = postures;
  QTest::mouseClick(inPlaceMode, Qt::LeftButton);
  check(!generalMode->isChecked() && inPlaceMode->isChecked() && !stairMode->isChecked(), "in-place mode selects exclusively");
  check(postures == postureBefore, "in-place mode choice is local draft");
  QTest::mouseClick(stairMode, Qt::LeftButton);
  QTest::mouseClick(stairMode, Qt::LeftButton);
  check(!generalMode->isChecked() && !inPlaceMode->isChecked() && stairMode->isChecked(), "stair mode stays selected exclusively on repeated click");
  check(postures == postureBefore, "stair mode choice is local draft");
  QTest::mouseClick(stand, Qt::LeftButton);
  check(postures == postureBefore + 1 && requestedMode == 3 && requestedPosture == int(d1manual::Action::Stand), "Stand applies selected draft mode");
  window.finishPostureOperation(3, int(d1manual::Action::Stand), false);

  window.setOperationBusy(true);
  check(estop->isEnabled() && stop->isEnabled() && !forward->isEnabled() && !generalMode->isEnabled() &&
        !inPlaceMode->isEnabled() && !stairMode->isEnabled() && !speed->isEnabled() &&
        !power->isEnabled() && !apply->isEnabled(), "busy preserves Stop and Emergency and gates mode configuration");
  QTest::mouseClick(estop, Qt::LeftButton);
  check(estops == 1, "busy emergency is emitted");
  check(releaseControl->isEnabled(), "busy preserves release control");
  QTest::mouseClick(releaseControl, Qt::LeftButton);
  check(releaseRequests == 1, "busy release request is emitted");
  window.setOperationBusy(false);
  check(!estop->isEnabled(), "unrelated idle cannot unlock pending emergency");
  estop->click();
  check(estops == 1 && recoveries == 0, "double click before confirmation cannot toggle");
  state.soft = 2; reportFresh(window, state);
  check(estop->text() == QStringLiteral("解除急停") && !estop->isEnabled(), "actual emergency state changes label while command is pending");
  window.finishEmergencyOperation(true);
  check(estop->isEnabled() && !forward->isEnabled(), "confirmed stop offers release on same button");
  estop->click(); estop->click();
  check(recoveries == 1 && !estop->isEnabled(), "same button requests one recovery");
  window.setOperationBusy(false); window.finishEmergencyOperation(true);
  check(!estop->isEnabled(), "old stop completion cannot unlock pending recovery");
  state.soft = 1; reportFresh(window, state);
  window.finishEmergencyOperation(false);
  check(estop->text() == QStringLiteral("急停") && estop->isEnabled() && !forward->isDown(), "recovery restores stop button without replaying movement");
  state.soft = 2; reportFresh(window, state);
  panel->setFocus(); app.processEvents();
  QTest::keyClick(panel, Qt::Key_E);
  check(estops == 2 && recoveries == 1, "E remains trigger-only when emergency is active");
  window.finishEmergencyOperation(true);
  state.hardware = 2; reportFresh(window, state);
  check(!estop->isEnabled(), "software toggle cannot release hardware emergency");
  state.soft = state.hardware = 1; reportFresh(window, state);

  panel->setFocus();
  app.processEvents();
  QTest::keyPress(panel, Qt::Key_W);
  QEvent deactivated(QEvent::WindowDeactivate);
  QApplication::sendEvent(&window, &deactivated);
  check(!forward->isDown(), "window deactivation clears jog");
  const int forceBefore = releases;
  QTest::mouseClick(stop, Qt::LeftButton);
  check(releases == forceBefore + 1, "stop emits when already idle");

  window.appendLog(QStringLiteral("离线界面检查：连接 / 控制 / 急停与按键释放"));
  if (argc > 1) check(window.grab().save(QString::fromLocal8Bit(argv[1])), "save optional screenshot");
  window.close();
  check(closes == 1 && window.isVisible(), "close waits backend");
  check(!generalMode->isEnabled() && !inPlaceMode->isEnabled() && !stairMode->isEnabled() &&
        !speed->isEnabled() && !power->isEnabled() && !apply->isEnabled() &&
        !forward->isEnabled() && !stop->isEnabled() && !estop->isEnabled(),
        "closing disables mode configuration movement Stop and Emergency");
  window.close();
  check(closes == 1, "close request emitted once");
  window.finishClose();
  check(!window.isVisible(), "finishClose completes close");
}
