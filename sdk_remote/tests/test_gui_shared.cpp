// Offline IPC acceptance checks. The SDK implementation is the test fake;
// the only socket endpoint is inside this test's temporary directory.
#include "../src/remote_gui_controller.hpp"
#include "../src/remote_gui_binding.hpp"
#include <QApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonArray>
#include <QLocalServer>
#include <QProcessEnvironment>
#include <QPointer>
#include <QPushButton>
#include <QToolButton>
#include <QLabel>
#include <QLineEdit>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <chrono>
#include <fcntl.h>
#include <functional>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <cstring>
#include <unistd.h>

namespace {
double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
bool until(const std::function<bool()> &condition, int timeout = 2500) {
  QElapsedTimer elapsed; elapsed.start();
  do { QApplication::processEvents(); if (condition()) return true; QTest::qWait(5); } while (elapsed.elapsed() < timeout);
  return condition();
}
QJsonObject state(bool owned = false, double received = now()) {
  return {{"present", true}, {"connected", true}, {"owned", owned}, {"fatal", false},
          {"mode", 1}, {"motion", 5}, {"source", 2}, {"speed", 1}, {"soft", 1}, {"hardware", 1},
          {"head_direction", 1}, {"robot_mode", 1}, {"actual_speed_present", true},
          {"actual_forward", .04}, {"actual_lateral", -.02}, {"actual_yaw", .01},
          {"estop_pending", false}, {"estop_target_on", true},
          {"sequence", "9007199254740993"}, {"loss_sequence", "9007199254740995"}, {"received", received}};
}
class FakeMonitor final : public QObject {
public:
  explicit FakeMonitor(QString path) : endpoint(std::move(path)) {
    connect(&server, &QLocalServer::newConnection, this, [this] {
      while (auto *accepted = server.nextPendingConnection()) {
        socket = accepted;
        connect(accepted, &QLocalSocket::disconnected, accepted, &QObject::deleteLater);
        connect(accepted, &QLocalSocket::readyRead, accepted, [this, accepted] {
          while (accepted->canReadLine()) {
            const auto message = QJsonDocument::fromJson(accepted->readLine()).object();
            if (message.value("type") == "hello") {
              ++hellos; lastHello = message;
              QJsonObject hello{{"type", "hello"}, {"version", 1}, {"sdk_session", session}, {"state", current}};
              for(auto it=helloFields.begin();it!=helloFields.end();++it)hello.insert(it.key(),it.value());
              if(!manual.isEmpty())hello.insert("manual",manual);
              send(hello);
            } else {
              commands.push_back(message);
              const auto op = message.value("op").toString();
              if (op == "emergency"&&confirmEmergency&&resultOk) reportSoft(message.value("on").toBool(true)?2:1);
              if (autoResult) send({{"type", "result"}, {"request", message.value("request")}, {"op", op}, {"ok", resultOk}, {"reason", resultReason}});
            }
          }
        });
      }
    });
  }
  bool listen() { return server.listen(endpoint); }
  void send(QJsonObject message) {
    if (socket && socket->state() == QLocalSocket::ConnectedState)
      socket->write(QJsonDocument(message).toJson(QJsonDocument::Compact) + '\n');
  }
  void update() {
    QJsonObject message{{"type", "state"}, {"sdk_session", session}, {"state", current}};
    if(!manual.isEmpty())message.insert("manual",manual);
    send(message);
  }
  void enableManual(){
    helloFields={{"capabilities",QJsonArray{"emergency","emergency_release","manual_control_v1"}},{"mode","shared_manual"}};
    manual={{"owner_client",""},{"lease",""},{"phase","idle"},{"pending",false}};
  }
  void grantManual(QString lease=QStringLiteral("manual-1")){
    current["owned"]=true;current["source"]=2;current["received"]=now();
    manual={{"owner_client",lastHello.value("client")},{"lease",lease},{"phase","manual"},{"pending",false}};
    update();
  }
  void reportSoft(int soft) {
    current["soft"]=soft;current["received"]=now();
    current["estop_target_on"]=soft==2;
    current["sequence"]=QString::number(current.value("sequence").toString().toULongLong()+1);
    update();
  }
  int count(const char *op) const { int result = 0; for (const auto &c : commands) if (c.value("op") == QLatin1String(op)) ++result; return result; }
  QLocalServer server;
  QPointer<QLocalSocket> socket;
  QString endpoint, session = QStringLiteral("fake-sdk-A");
  QJsonObject helloFields{{"capabilities", QJsonArray{QStringLiteral("emergency"),QStringLiteral("emergency_release")}}, {"mode", "emergency_only"}};
  QJsonObject current = state(), lastHello, manual;
  QVector<QJsonObject> commands;
  int hellos = 0;
  bool autoResult = true;
  bool confirmEmergency = true, resultOk = true;
  QString resultReason;
};
class Scenario {
public:
  Scenario() : monitor(directory.filePath("manual.sock")),
               backend(monitor.endpoint, directory.filePath("owner.lock")) {
    if (!directory.isValid()) qFatal("temporary test directory unavailable");
    qputenv("D1MANUAL_FAKE_LOG", directory.filePath("sdk.jsonl").toUtf8());
    qputenv("D1MANUAL_FAKE_LOCK", directory.filePath("fake-sdk.lock").toUtf8());
    QObject::connect(&backend, &RemoteBackend::robotState, &backend, [this](d1manual::State value) { observed = value; });
    QObject::connect(&backend, &RemoteBackend::connectionPhase, &backend, [this](QString, bool value, bool) { connected = value; });
  }
  bool attach() { return monitor.listen() && (backend.start(true), until([this] { return connected; })); }
  int sdkCount(const char *event) const {
    QFile log(directory.filePath("sdk.jsonl")); if (!log.open(QIODevice::ReadOnly)) return 0;
    int result = 0; for (const auto &line : log.readAll().split('\n'))
      if (QJsonDocument::fromJson(line).object().value("event") == QLatin1String(event)) ++result;
    return result;
  }
  QTemporaryDir directory;
  FakeMonitor monitor;
  d1manual::State observed;
  bool connected = false;
  RemoteBackend backend;
};
void bindShared(RemoteWindow &window,RemoteBackend &backend) {
  bindRemote(window,backend);
  QObject::connect(&backend,&RemoteBackend::sharedRecoverySupported,&window,&RemoteWindow::setSharedRecoverySupported);
  QObject::connect(&backend,&RemoteBackend::sharedManualState,&window,&RemoteWindow::setSharedManualState);
}
class VisibilityEvents final : public QObject {
public:
  int changes=0;
protected:
  bool eventFilter(QObject *,QEvent *event) override {
    if(event->type()==QEvent::Show||event->type()==QEvent::Hide)++changes;
    return false;
  }
};
}

class SharedChecks final : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    qRegisterMetaType<d1manual::State>();
    for (const auto &name : QProcessEnvironment::systemEnvironment().keys())
      if (name.startsWith("D1MANUAL_FAKE_")) qunsetenv(name.toUtf8());
  }
  void attachIsReadOnlyAndPreservesOriginalState() {
    Scenario s; const double original = now() - 5.; s.monitor.current = state(false, original);
    QVERIFY(s.attach()); QCOMPARE(s.monitor.hellos, 1); QCOMPARE(s.monitor.commands.size(), 0);
    QCOMPARE(s.monitor.lastHello.value("version").toInt(), 1);
    QVERIFY(!s.monitor.lastHello.value("client").toString().isEmpty());
    QCOMPARE(s.observed.received, original);
    QCOMPARE(s.observed.sequence, std::uint64_t(9007199254740993ULL));
    QCOMPARE(s.observed.loss_sequence, std::uint64_t(9007199254740995ULL));
    QVERIFY(!d1manual::fresh(s.observed, now())); QCOMPARE(s.sdkCount("Construct"), 0);
  }
  void sharedBackendNeverSendsMovementOwnershipPostureOrUnconfirmedRecovery() {
    Scenario s; s.monitor.current=state(true); QVERIFY(s.attach());
    s.backend.setPower(23);s.backend.jog('w',101);s.backend.heartbeat('w',101);s.backend.releaseJog(101);
    s.backend.stopMotion();s.backend.take();s.backend.release();s.backend.posture(3,int(d1manual::Action::Stand));
    s.backend.speed(3);s.backend.recover();QTest::qWait(120);
    QCOMPARE(s.monitor.commands.size(),0);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void sharedDisconnectReconnectDoesNotReplayEmergencyOrCreateSdk() {
    Scenario s;s.monitor.autoResult=false; QVERIFY(s.attach());
    s.backend.emergency(); QVERIFY(until([&] { return s.monitor.count("emergency") == 1; }));
    s.monitor.session = QStringLiteral("fake-sdk-B"); s.monitor.socket->abort();
    QVERIFY(until([&] { return !s.connected; }));
    QVERIFY(!s.observed.present);
    QVERIFY(until([&] { return s.connected && s.monitor.hellos == 2; }));
    QCOMPARE(s.monitor.commands.size(), 1); QCOMPARE(s.sdkCount("Construct"), 0);
    s.backend.emergency(); QVERIFY(until([&] { return s.monitor.count("emergency") == 2; }));
    QCOMPARE(s.monitor.commands.last().value("sdk_session").toString(), s.monitor.session);
  }
  void occupiedSdkLockWaitsForSharedEndpointWithoutConstructingSdk() {
    Scenario s;
    const int fd = ::open(QFile::encodeName(s.directory.filePath("owner.lock")).constData(), O_CREAT | O_RDWR, 0600);
    QVERIFY(fd >= 0); QVERIFY(::flock(fd, LOCK_EX | LOCK_NB) == 0);
    s.backend.start(); s.backend.connectTo(QStringLiteral("offline.invalid"), 8081); QTest::qWait(650);
    QCOMPARE(s.sdkCount("Construct"), 0); QVERIFY(!s.connected);
    QVERIFY(s.monitor.listen()); QVERIFY(until([&] { return s.connected; }));
    QCOMPARE(s.monitor.commands.size(), 0); QCOMPARE(s.sdkCount("Construct"), 0); ::close(fd);
  }
  void explicitSharedNeverFallsBackWhenEndpointIsAbsent() {
    Scenario s; s.backend.start(true); s.backend.connectTo(QStringLiteral("offline.invalid"), 8081); QTest::qWait(650);
    QVERIFY(!s.connected); QCOMPARE(s.sdkCount("Construct"), 0);
    s.backend.disconnectRobot(); QTest::qWait(550); QCOMPARE(s.sdkCount("Construct"), 0);
  }
  void standaloneStillCreatesSdkOnlyOnExplicitConnect() {
    Scenario s; s.backend.start(); QTest::qWait(100); QCOMPARE(s.sdkCount("Construct"), 0);
    s.backend.connectTo(QStringLiteral("offline.invalid"), 8081); QVERIFY(until([&] { return s.connected; }));
    QCOMPARE(s.sdkCount("ConnectFakeOnly"), 1); s.backend.take(); QVERIFY(until([&] { return s.observed.owned; }));
    QCOMPARE(s.sdkCount("TakeControl"), 1); s.backend.shutdown(); QVERIFY(s.backend.wait(12000));
  }
  void closeOnlyDetachesWithoutStopReleaseOrDisconnectSdk() {
    Scenario s; QVERIFY(s.attach());
    QSignalSpy finished(&s.backend, &RemoteBackend::finished); s.backend.shutdown();
    QVERIFY(until([&] { return !finished.isEmpty(); }));
    QCOMPARE(s.monitor.count("stop"), 0); QCOMPARE(s.monitor.count("detach"), 1);
    QCOMPARE(s.monitor.count("release"),0);QCOMPARE(s.monitor.count("recover"),0);
    QCOMPARE(s.sdkCount("Construct"), 0); QCOMPARE(s.sdkCount("ReleaseControl"), 0);
  }
  void sessionChangeRejectsState() {
    Scenario s; QVERIFY(s.attach());
    s.monitor.send({{"type", "state"}, {"sdk_session", "other-sdk"}, {"state", state(true)}});
    QVERIFY(until([&] { return !s.connected; })); QVERIFY(!s.observed.owned);
    QCOMPARE(s.monitor.commands.size(), 0); QCOMPARE(s.sdkCount("Construct"), 0);
  }
  void sharedPanelOnlyShowsEmergencyAndTogglesOnRealFeedback() {
    Scenario s;s.monitor.current=state(true); RemoteWindow window; bindShared(window, s.backend);
    QObject::connect(&s.backend, &RemoteBackend::sharedModeChanged, &window, &RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    QVERIFY(until([&] { return emergency->isEnabled(); }));
    QCOMPARE(window.findChild<QPushButton*>("connectButton")->text(), QStringLiteral("连接导航"));
    QVERIFY(window.findChild<QPushButton*>("takeControlButton")->isHidden());
    QVERIFY(window.findChild<QPushButton*>("releaseControlButton")->isHidden());
    QVERIFY(window.findChild<QPushButton*>("generalModeButton")->isHidden());
    QVERIFY(window.findChild<QPushButton*>("standButton")->isHidden());
    QVERIFY(window.findChild<QWidget*>("movementPanel")->isHidden());
    QVERIFY(window.findChild<QToolButton*>("settingsButton")->isHidden());
    QVERIFY(!window.findChild<QLineEdit*>("hostInput")->isEnabled());
    QVERIFY(!window.findChild<QPushButton*>("jogForwardButton")->isEnabled());
    window.show();window.activateWindow();window.centralWidget()->setFocus();QTest::qWait(30);
    QStringList visibleButtons;
    for(auto *button:window.findChildren<QPushButton*>())
      if(button->isVisible())visibleButtons.append(button->objectName());
    QCOMPARE(visibleButtons,QStringList({QStringLiteral("emergencyButton"),QStringLiteral("exitButton")}));
    QTest::keyClick(&window,Qt::Key_W);QTest::keyClick(&window,Qt::Key_Space);QTest::qWait(30);
    QCOMPARE(s.monitor.count("jog"), 0); QCOMPARE(s.sdkCount("Construct"), 0);
    emergency->click();QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停")&&emergency->isEnabled();}));
    QCOMPARE(s.monitor.count("emergency"),1);QVERIFY(s.monitor.commands.first().value("on").toBool());
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==2&&emergency->text()==QStringLiteral("急停")&&emergency->isEnabled();}));
    QVERIFY(!s.monitor.commands.last().value("on").toBool());
    QCOMPARE(s.monitor.count("recover"),0);QCOMPARE(s.monitor.count("stop"),0);
    QObject::disconnect(&s.backend, nullptr, &window, nullptr); QObject::disconnect(&window, nullptr, &s.backend, nullptr);
  }
  void missingCapabilitiesStillNeverEnablesSharedManualControl() {
    Scenario s;s.monitor.helloFields={};s.monitor.current=state(true);QVERIFY(s.attach());
    s.backend.take();s.backend.jog('w',101);s.backend.recover();QTest::qWait(80);QCOMPARE(s.monitor.commands.size(),0);
    s.backend.emergency();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void releaseWaitsForNewRobotFeedbackAndOwnerCompletionWithoutResumingMotion() {
    Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");
    QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停")&&emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return status->text().contains(QStringLiteral("解除急停已发送，等待机器人确认"));}));
    QCOMPARE(s.monitor.count("emergency"),1);QVERIFY(!s.monitor.commands.last().value("on").toBool());
    QVERIFY(!emergency->isEnabled());QCOMPARE(s.observed.soft,2);
    emergency->click();s.backend.recover();QTest::qWait(40);QCOMPARE(s.monitor.count("emergency"),1);
    // Same-sequence soft changes are not RobotState confirmation.
    s.monitor.current["soft"]=1;s.monitor.current["estop_target_on"]=false;s.monitor.update();
    QTest::qWait(40);QCOMPARE(s.observed.soft,2);QVERIFY(!emergency->isEnabled());
    s.monitor.current["estop_pending"]=true;s.monitor.reportSoft(1);
    QVERIFY(until([&]{return s.observed.soft==1;}));QVERIFY(!emergency->isEnabled());
    s.monitor.current["estop_pending"]=false;s.monitor.update();
    QVERIFY(until([&]{return emergency->isEnabled()&&emergency->text()==QStringLiteral("急停");}));
    QVERIFY(!status->text().contains(QStringLiteral("等待机器人确认")));
    QCOMPARE(s.monitor.commands.size(),1);QCOMPARE(s.sdkCount("Construct"),0);
    // Replayed earlier stop feedback cannot reverse the released UI.
    auto old=state(true);old["soft"]=2;s.monitor.current=old;s.monitor.update();QTest::qWait(40);
    QCOMPARE(s.observed.soft,1);QCOMPARE(emergency->text(),QStringLiteral("急停"));
    QCOMPARE(s.monitor.commands.size(),1);
  }
  void explicitStopSupersedesReleaseAndOldAckCannotCompleteNewStop() {
    Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;
    s.monitor.autoResult=false;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    QVERIFY(until([&]{return emergency->isEnabled();}));
    window.show();window.activateWindow();window.centralWidget()->setFocus();QTest::qWait(30);
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    const auto releaseId=s.monitor.commands.last().value("request");
    QTest::keyClick(&window,Qt::Key_E);QVERIFY(until([&]{return s.monitor.count("emergency")==2;}));
    const auto stopId=s.monitor.commands.last().value("request");QVERIFY(releaseId!=stopId);
    QVERIFY(s.monitor.commands.last().value("on").toBool());QVERIFY(!emergency->isEnabled());
    QTest::keyClick(&window,Qt::Key_E);QTest::qWait(40);QCOMPARE(s.monitor.count("emergency"),2);
    s.monitor.send({{"type","result"},{"request",releaseId},{"op","emergency"},{"ok",true}});
    s.monitor.reportSoft(1);QTest::qWait(40);QVERIFY(!emergency->isEnabled());
    s.monitor.send({{"type","result"},{"request",stopId},{"op","emergency"},{"ok",true}});
    QTest::qWait(40);QVERIFY(!emergency->isEnabled());
    s.monitor.reportSoft(2);QVERIFY(until([&]{return emergency->isEnabled()&&emergency->text()==QStringLiteral("解除急停");}));
    QCOMPARE(s.monitor.commands.size(),2);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void releaseFailsClosedWithoutCapabilityOrCurrentSafeState() {
    for(int scenario=0;scenario<7;++scenario){
      Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;
      if(scenario==0)s.monitor.helloFields={};
      if(scenario==1)s.monitor.current["received"]=now()-4.;
      if(scenario==2)s.monitor.current["hardware"]=2;
      if(scenario==3)s.monitor.current["received"]=now()-2.6;
      if(scenario==4)s.monitor.current["connected"]=false;
      if(scenario==5)s.monitor.current["hardware"]=0;
      if(scenario==6)s.monitor.current.remove("estop_pending");
      RemoteWindow window;bindShared(window,s.backend);
      QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
      QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
      QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停");}));
      QVERIFY(!emergency->isEnabled());emergency->click();s.backend.recover();QTest::qWait(30);
      QCOMPARE(s.monitor.count("emergency"),0);QCOMPARE(s.sdkCount("Construct"),0);
    }
  }
  void sharedReleaseDoesNotRequireOrAcquireMotionOwnership() {
    Scenario s;s.monitor.current=state(false);s.monitor.current["soft"]=2;s.monitor.current["source"]=3;
    s.monitor.autoResult=false;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停")&&emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    const auto id=s.monitor.commands.last().value("request");QVERIFY(!s.monitor.commands.last().value("on").toBool());
    // Releasing software stop is not a movement/ownership transaction. A
    // retired task or APP ownership change must not strand its completion.
    s.monitor.current["source"]=1;
    s.monitor.current["loss_sequence"]=QString::number(s.observed.loss_sequence+1);
    s.monitor.reportSoft(1);
    s.monitor.send({{"type","result"},{"request",id},{"op","emergency"},{"ok",true}});
    QVERIFY(until([&]{return emergency->isEnabled()&&emergency->text()==QStringLiteral("急停");}));
    QVERIFY(!s.observed.owned);QCOMPARE(s.observed.source,1);
    QCOMPARE(s.monitor.commands.size(),1);QCOMPARE(s.monitor.count("take"),0);QCOMPARE(s.monitor.count("jog"),0);
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void stableSharedFeedbackNeverShowsAndHidesHiddenConnectionControls() {
    Scenario s;s.monitor.current=state(false);s.monitor.current["soft"]=2;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());window.show();
    auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *disconnect=window.findChild<QPushButton*>("disconnectButton");
    QVERIFY(until([&]{return emergency->isVisible()&&emergency->isEnabled();}));
    VisibilityEvents visibility;disconnect->installEventFilter(&visibility);
    const auto geometry=emergency->geometry();
    for(int i=0;i<8;++i){s.monitor.update();QTest::qWait(40);QVERIFY(emergency->isEnabled());}
    QCOMPARE(visibility.changes,0);QVERIFY(disconnect->isHidden());QCOMPARE(emergency->geometry(),geometry);
    QCOMPARE(s.monitor.commands.size(),0);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void releaseRejectionShowsReasonAndDoesNotInventRecoveredState() {
    Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;
    s.monitor.confirmEmergency=false;s.monitor.resultOk=false;s.monitor.resultReason=QStringLiteral("后台确认仍在处理");
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return emergency->isEnabled()&&status->text().contains(QStringLiteral("解除急停未确认：后台确认仍在处理"));}));
    QCOMPARE(s.observed.soft,2);QCOMPARE(emergency->text(),QStringLiteral("解除急停"));
    QCOMPARE(s.monitor.commands.size(),1);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void releaseDisconnectNeverReplaysOrClearsNewRequestWithOldResult() {
    Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;
    s.monitor.confirmEmergency=false;s.monitor.autoResult=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    const auto oldId=s.monitor.commands.last().value("request");s.monitor.socket->abort();
    QVERIFY(until([&]{return status->text().contains(QStringLiteral("解除急停结果未确认，导航通道已断开"));}));
    QVERIFY(until([&]{return s.connected&&s.monitor.hellos==2&&emergency->isEnabled();}));
    QCOMPARE(s.monitor.count("emergency"),1);
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==2;}));
    s.monitor.send({{"type","result"},{"request",oldId},{"op","emergency"},{"ok",true}});
    QTest::qWait(40);QVERIFY(!emergency->isEnabled());QCOMPARE(s.observed.soft,2);
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void releaseTimeoutRetiresOnlyThatClickWithoutAutomaticReverse() {
    Scenario s;s.monitor.current=state(true);s.monitor.current["soft"]=2;
    s.monitor.confirmEmergency=false;s.monitor.autoResult=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    const auto first=s.monitor.commands.last().value("request");
    QVERIFY(until([&]{return status->text().contains(QStringLiteral("解除急停结果未确认，导航后台响应超时"));},7000));
    QVERIFY(!emergency->isEnabled()); // stale stop report is still not a release permit
    QCOMPARE(emergency->text(),QStringLiteral("解除急停"));QCOMPARE(s.monitor.commands.size(),1);
    s.monitor.send({{"type","result"},{"request",first},{"op","emergency"},{"ok",true}});
    s.monitor.reportSoft(2);QVERIFY(until([&]{return emergency->isEnabled();}));
    QVERIFY(status->text().contains(QStringLiteral("响应超时")));QCOMPARE(s.monitor.commands.size(),1);
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==2;}));
    const auto second=s.monitor.commands.last().value("request");
    s.monitor.send({{"type","result"},{"request",first},{"op","emergency"},{"ok",false}});
    QTest::qWait(30);QVERIFY(!emergency->isEnabled());
    s.monitor.send({{"type","result"},{"request",second},{"op","emergency"},{"ok",true}});
    s.monitor.reportSoft(1);QVERIFY(until([&]{return emergency->isEnabled()&&emergency->text()==QStringLiteral("急停");}));
    QCOMPARE(s.monitor.commands.size(),2);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void writeSuccessWaitsForRealStateAndPreservesOtherErrors() {
    Scenario s;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");
    QVERIFY(until([&]{return emergency->isEnabled();}));
    window.appendLog(QStringLiteral("机器人故障：保留这条错误"));
    emergency->click();QVERIFY(until([&]{return status->text().contains(QStringLiteral("急停已发送，等待机器人确认"))&&!emergency->isEnabled();}));
    QCOMPARE(s.observed.soft,1);QCOMPARE(emergency->text(),QStringLiteral("急停"));
    QVERIFY(status->text().contains(QStringLiteral("机器人故障：保留这条错误")));
    s.monitor.reportSoft(2);
    QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停")&&!status->text().contains(QStringLiteral("等待机器人确认"));}));
    QVERIFY(status->text().contains(QStringLiteral("机器人故障：保留这条错误")));
  }
  void falseResultShowsUnavailableReasonWithoutInventingStoppedState() {
    Scenario s;s.monitor.confirmEmergency=false;s.monitor.resultOk=false;s.monitor.resultReason=QStringLiteral("SDK不可用");
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return status->text().contains(QStringLiteral("急停未确认：SDK不可用"))&&emergency->isEnabled();}));
    QCOMPARE(s.observed.soft,1);QVERIFY(!status->text().contains(QStringLiteral("急停已触发")));
    s.monitor.reportSoft(2);
    QVERIFY(until([&]{return emergency->text()==QStringLiteral("解除急停");}));
    QVERIFY(status->text().contains(QStringLiteral("急停未确认：SDK不可用")));
  }
  void pendingEmergencyDisconnectIsVisibleAndNeverReplays() {
    Scenario s;s.monitor.confirmEmergency=false;s.monitor.autoResult=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    s.monitor.socket->abort();
    QVERIFY(until([&]{return status->text().contains(QStringLiteral("急停结果未确认，导航通道已断开"));}));
    QVERIFY(until([&]{return s.connected&&s.monitor.hellos==2;}));
    QCOMPARE(s.monitor.count("emergency"),1);QCOMPARE(s.sdkCount("Construct"),0);
    QVERIFY(status->text().contains(QStringLiteral("急停结果未确认，导航通道已断开")));
  }
  void failedSubmissionIsVisibleOnPanel() {
    Scenario s;RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    s.backend.start(true);s.backend.emergency();
    auto *status=window.findChild<QLabel*>("operationStatus");
    QVERIFY(until([&]{return status->text().contains(QStringLiteral("急停发送失败："));}));
    QCOMPARE(s.monitor.commands.size(),0);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void staleStoppedStateNeverTurnsIntoReleaseOrReversesToOnClick() {
    Scenario s;s.monitor.current=state(false,now()-8.);s.monitor.current["soft"]=2;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return status->text().contains(QStringLiteral("急停状态未确认"));}));
    QCOMPARE(emergency->text(),QStringLiteral("解除急停"));QVERIFY(!emergency->isEnabled());
    emergency->click();s.backend.recover();QTest::qWait(40);QCOMPARE(s.monitor.count("emergency"),0);
    // The explicit E/ON path remains available even with stale telemetry.
    s.backend.emergency();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    for(int i=0;i<4;++i)s.monitor.update();
    QTest::qWait(100);
    QVERIFY(status->text().contains(QStringLiteral("等待机器人确认")));QVERIFY(!emergency->isEnabled());
    QCOMPARE(emergency->text(),QStringLiteral("解除急停"));
    s.monitor.reportSoft(2);QTest::qWait(40);
    QVERIFY(emergency->isEnabled()); // fresh software-stop release needs no motion ownership
  }
  void emergencyTimesOutLocallyAndLateRepliesCannotOverrideExplicitRetry() {
    Scenario s;s.monitor.autoResult=false;s.monitor.confirmEmergency=false;
    RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    auto *status=window.findChild<QLabel*>("operationStatus");QVERIFY(until([&]{return emergency->isEnabled();}));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==1;}));
    const auto first=s.monitor.commands.last().value("request");
    QVERIFY(!emergency->isEnabled());
    QVERIFY(until([&]{return emergency->isEnabled()&&status->text().contains(QStringLiteral("急停结果未确认，导航后台响应超时"));},7000));
    QCOMPARE(s.monitor.count("emergency"),1);
    s.monitor.send({{"type","result"},{"request",first},{"op","emergency"},{"ok",true},{"reason","late write"}});
    QTest::qWait(100);QVERIFY(status->text().contains(QStringLiteral("响应超时")));
    QVERIFY(!status->text().contains(QStringLiteral("急停已发送")));
    emergency->click();QVERIFY(until([&]{return s.monitor.count("emergency")==2;}));
    const auto second=s.monitor.commands.last().value("request");QVERIFY(first!=second);
    s.monitor.send({{"type","result"},{"request",first},{"op","emergency"},{"ok",false},{"reason",QStringLiteral("旧请求错误")}});
    QTest::qWait(100);QVERIFY(!emergency->isEnabled());QVERIFY(!status->text().contains(QStringLiteral("旧请求错误")));
    s.monitor.send({{"type","result"},{"request",second},{"op","emergency"},{"ok",false},{"reason",QStringLiteral("本次请求未确认")}});
    QVERIFY(until([&]{return emergency->isEnabled()&&status->text().contains(QStringLiteral("急停未确认：本次请求未确认"));}));
    QCOMPARE(s.monitor.count("emergency"),2);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void ordinaryLaunchIgnoresOwnedStaleSocketWhenSdkLockIsReleased() {
    Scenario s;
    const int owner=::open(QFile::encodeName(s.directory.filePath("owner.lock")).constData(),O_CREAT|O_RDWR,0600);
    QVERIFY(owner>=0);QVERIFY(::flock(owner,LOCK_EX|LOCK_NB)==0);::close(owner);
    const int stale=::socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);QVERIFY(stale>=0);
    sockaddr_un address{};address.sun_family=AF_UNIX;
    const auto path=QFile::encodeName(s.monitor.endpoint);QVERIFY(path.size()<int(sizeof(address.sun_path)));
    std::memcpy(address.sun_path,path.constData(),std::size_t(path.size()+1));
    const int bound=::bind(stale,reinterpret_cast<sockaddr*>(&address),sizeof(address));::close(stale);
    QVERIFY(bound==0);QVERIFY(QFileInfo::exists(s.monitor.endpoint));
    QSignalSpy shared(&s.backend,&RemoteBackend::sharedModeChanged);
    s.backend.start();QTest::qWait(100);QCOMPARE(s.sdkCount("Construct"),0);
    s.backend.connectTo(QStringLiteral("offline.invalid"),8081);QVERIFY(until([&]{return s.connected;}));
    QCOMPARE(s.sdkCount("ConnectFakeOnly"),1);QCOMPARE(s.monitor.hellos,0);
    QCOMPARE(shared.size(),1);QVERIFY(!shared.first().first().toBool());
    s.backend.shutdown();QVERIFY(s.backend.wait(12000));
  }
  void fullSharedPanelRequiresExplicitManualOwnershipAndSharesSdk(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());
    auto *take=window.findChild<QPushButton*>("takeControlButton");
    auto *navigation=window.findChild<QPushButton*>("navigationButton");
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    QVERIFY(until([&]{return take->isEnabled()&&take->text()==QStringLiteral("手动接管");}));
    QVERIFY(!window.findChild<QWidget*>("movementPanel")->isHidden());
    QVERIFY(!window.findChild<QPushButton*>("stairModeButton")->isHidden());
    QVERIFY(!forward->isEnabled());QCOMPARE(s.monitor.commands.size(),0);
    s.backend.jog('w',1);QTest::qWait(20);QCOMPARE(s.monitor.count("jog"),0);
    take->click();QVERIFY(until([&]{return s.monitor.count("manual_take")==1;}));
    // A successful request response alone does not grant manual authority.
    QTest::qWait(30);QVERIFY(!forward->isEnabled());
    s.monitor.grantManual();QVERIFY(until([&]{return forward->isEnabled()&&navigation->isEnabled();}));
    QVERIFY(window.findChild<QPushButton*>("releaseControlButton")->isHidden());
    s.backend.setPower(30);s.backend.jog('w',101);s.backend.heartbeat('w',101);
    QVERIFY(until([&]{return s.monitor.count("jog")==1&&s.monitor.count("heartbeat")==1;}));
    const auto jog=s.monitor.commands[s.monitor.commands.size()-2];
    QCOMPARE(jog.value("lease").toString(),QStringLiteral("manual-1"));
    QCOMPARE(jog.value("percent").toInt(),30);QCOMPARE(jog.value("generation").toString(),QStringLiteral("101"));
    s.backend.releaseJog(101);QVERIFY(until([&]{return s.monitor.count("release_jog")==1;}));
    s.backend.release();QVERIFY(until([&]{return s.monitor.count("manual_release")==1;}));
    QVERIFY(!forward->isEnabled());
    s.monitor.update();QTest::qWait(30);QVERIFY(!forward->isEnabled()); // delayed old ownership cannot re-arm
    s.monitor.manual={{"owner_client",""},{"lease",""},{"phase","navigation"},{"pending",false}};
    s.monitor.update();QVERIFY(until([&]{return take->isEnabled();}));
    s.backend.heartbeat('w',101);QTest::qWait(30);QCOMPARE(s.monitor.count("heartbeat"),1);
    QCOMPARE(s.sdkCount("Construct"),0);QCOMPARE(s.monitor.hellos,1);
  }
  void sharedPostureAndSpeedUseLeaseAndBackendFinalResult(){
    Scenario s;s.monitor.enableManual();QVERIFY(s.attach());s.monitor.grantManual();QTest::qWait(30);
    QSignalSpy posture(&s.backend,&RemoteBackend::postureOperationFinished);
    s.monitor.autoResult=false;s.backend.posture(3,int(d1manual::Action::Stand));
    QVERIFY(until([&]{return s.monitor.count("posture")==1;}));QCOMPARE(posture.size(),0);
    const auto request=s.monitor.commands.last();QCOMPARE(request.value("mode").toInt(),3);
    QCOMPARE(request.value("action").toInt(),3);QCOMPARE(request.value("lease").toString(),QStringLiteral("manual-1"));
    s.monitor.send({{"type","result"},{"request",request.value("request")},{"op","posture"},{"ok",true}});
    QVERIFY(until([&]{return posture.size()==1;}));QVERIFY(posture.first()[2].toBool());
    s.backend.speed(2);QVERIFY(until([&]{return s.monitor.count("speed")==1;}));
    QCOMPARE(s.monitor.commands.last().value("level").toInt(),2);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void manualLeaseLossClearsHeldIntentAndDoesNotReplayAcrossReconnect(){
    Scenario s;s.monitor.enableManual();QVERIFY(s.attach());s.monitor.grantManual();QTest::qWait(30);
    QSignalSpy finished(&s.backend,&RemoteBackend::jogFinished);
    s.backend.jog('w',55);QVERIFY(until([&]{return s.monitor.count("jog")==1;}));
    s.monitor.manual={{"owner_client",""},{"lease",""},{"phase","navigation"},{"pending",false}};
    s.monitor.update();QVERIFY(until([&]{return finished.size()==1;}));QCOMPARE(finished.first()[0].toULongLong(),quint64(55));
    s.backend.heartbeat('w',55);QTest::qWait(20);QCOMPARE(s.monitor.count("heartbeat"),0);
    s.monitor.socket->abort();QVERIFY(until([&]{return !s.connected;}));
    QVERIFY(until([&]{return s.connected&&s.monitor.hellos==2;}));
    s.backend.heartbeat('w',55);QTest::qWait(20);QCOMPARE(s.monitor.count("heartbeat"),0);
    QCOMPARE(s.monitor.count("manual_take"),0);QCOMPARE(s.sdkCount("Construct"),0);
  }
  void newerJogCannotBeStoppedByOlderReleaseOrResult(){
    Scenario s;s.monitor.enableManual();QVERIFY(s.attach());s.monitor.grantManual();QTest::qWait(30);
    s.monitor.autoResult=false;s.backend.jog('w',101);QVERIFY(until([&]{return s.monitor.count("jog")==1;}));
    const auto old=s.monitor.commands.last();s.backend.jog('s',102);
    QVERIFY(until([&]{return s.monitor.count("jog")==2;}));s.backend.releaseJog(101);
    s.monitor.send({{"type","result"},{"request",old.value("request")},{"op","jog"},{"ok",false},{"reason","old rejected"}});
    QTest::qWait(20);s.backend.heartbeat('s',102);
    QVERIFY(until([&]{return s.monitor.count("heartbeat")==1;}));QCOMPARE(s.monitor.count("release_jog"),0);
    s.backend.releaseJog(102);QVERIFY(until([&]{return s.monitor.count("release_jog")==1;}));
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void fullSharedWidgetsSustainHoldAndStopWhenNavigationTakesOver(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());s.monitor.grantManual();
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    QVERIFY(until([&]{return forward->isEnabled();}));
    window.show();window.activateWindow();window.centralWidget()->setFocus();QTest::qWait(40);
    QTest::mousePress(forward,Qt::LeftButton);
    QVERIFY(until([&]{return s.monitor.count("jog")==1&&s.monitor.count("heartbeat")>=2;}));
    for(int i=0;i<4;++i){s.monitor.update();QTest::qWait(40);}
    const int beats=s.monitor.count("heartbeat");QVERIFY(beats>=3);
    QCOMPARE(s.monitor.count("release_jog"),0); // ordinary snapshots don't cancel held intent
    s.monitor.manual={{"owner_client",""},{"lease",""},{"phase","navigation"},{"pending",false}};
    s.monitor.update();QVERIFY(until([&]{return !forward->isEnabled();}));
    const int after=s.monitor.count("heartbeat");QTest::qWait(250);QCOMPARE(s.monitor.count("heartbeat"),after);
    QTest::mouseRelease(forward,Qt::LeftButton);
    s.monitor.grantManual(QStringLiteral("manual-2"));QVERIFY(until([&]{return forward->isEnabled();}));
    QTest::qWait(200);QCOMPARE(s.monitor.count("jog"),1); // ownership alone doesn't replay old hold
    QTest::mousePress(forward,Qt::LeftButton);QVERIFY(until([&]{return s.monitor.count("jog")==2;}));
    QTest::mouseRelease(forward,Qt::LeftButton);QVERIFY(until([&]{return s.monitor.count("release_jog")==1;}));
    QCOMPARE(s.monitor.commands.last().value("lease").toString(),QStringLiteral("manual-2"));
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void rejectedManualHandbackCanBeRetriedWithoutRevivingHold(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());s.monitor.grantManual();
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    QVERIFY(until([&]{return forward->isEnabled();}));
    s.monitor.resultOk=false;s.monitor.resultReason="handoff failed";s.backend.release();
    QVERIFY(until([&]{return s.monitor.count("manual_release")==1&&forward->isEnabled();}));
    s.backend.heartbeat('w',12);QTest::qWait(100);QCOMPARE(s.monitor.count("heartbeat"),0);
    s.backend.release();QVERIFY(until([&]{return s.monitor.count("manual_release")==2;}));
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void navigationEntryStopsHeldKeyAndCoalescesUntilCallerCompletes(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());s.monitor.grantManual();
    auto *navigation=window.findChild<QPushButton*>("navigationButton");
    auto *exit=window.findChild<QPushButton*>("exitButton");
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    auto *emergency=window.findChild<QPushButton*>("emergencyButton");
    QVERIFY(until([&]{return forward->isEnabled()&&navigation->isEnabled();}));
    QVERIFY(!navigation->isHidden());QCOMPARE(navigation->text(),QStringLiteral("进入导航"));
    window.show();window.activateWindow();window.centralWidget()->setFocus();QTest::qWait(40);
    QTest::mousePress(forward,Qt::LeftButton);
    QVERIFY(until([&]{return s.monitor.count("heartbeat")>=2;}));
    QStringList order;
    QObject::connect(&window,&RemoteWindow::jogReleased,&window,[&]{order.append("release");});
    QObject::connect(&window,&RemoteWindow::navigationRequested,&window,[&]{order.append("navigation");});
    QSignalSpy requested(&window,&RemoteWindow::navigationRequested);
    navigation->click();navigation->click();
    QCOMPARE(requested.size(),1);QCOMPARE(order,QStringList({"release","navigation"}));
    QVERIFY(!forward->isDown());QVERIFY(!forward->isEnabled());QVERIFY(!navigation->isEnabled());
    QVERIFY(exit->isEnabled());QVERIFY(emergency->isEnabled());
    QVERIFY(until([&]{return s.monitor.count("release_jog")==1;}));
    const int beats=s.monitor.count("heartbeat");QTest::qWait(200);QCOMPARE(s.monitor.count("heartbeat"),beats);
    // Telemetry or completion of an unrelated operation cannot finish the UI
    // startup transaction. Only its coordinator supplies the final result.
    s.monitor.update();window.setOperationBusy(false);QTest::qWait(40);
    QVERIFY(!navigation->isEnabled());QCOMPARE(requested.size(),1);
    QCOMPARE(s.monitor.count("manual_release"),0); // the UI owns no handoff or launch implementation
    window.setNavigationEntryState(false,QStringLiteral("启动失败，请重试"));
    QVERIFY(navigation->isEnabled());
    QVERIFY(window.findChild<QLabel*>("operationStatus")->text().contains(QStringLiteral("启动失败")));
    navigation->click();QCOMPARE(requested.size(),2);
    QTest::mouseRelease(forward,Qt::LeftButton);
    QCOMPARE(s.sdkCount("Construct"),0);
  }
  void navigationEntryAvailableAfterHandbackButNotDuringManualTransactions(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());
    auto *navigation=window.findChild<QPushButton*>("navigationButton");
    auto *exit=window.findChild<QPushButton*>("exitButton");
    QSignalSpy requested(&window,&RemoteWindow::navigationRequested);
    QVERIFY(until([&]{return navigation->isEnabled();})); // no manual lease needed for opening navigation
    for(const auto &phase:{QStringLiteral("acquiring"),QStringLiteral("retiring")}){
      window.setSharedManualState(true,false,true,phase);
      QVERIFY(!navigation->isEnabled());QVERIFY(exit->isEnabled());navigation->click();
    }
    QCOMPARE(requested.size(),0);
    window.setSharedManualState(true,false,false,QStringLiteral("idle"));
    window.setOperationBusy(true);QVERIFY(!navigation->isEnabled());
    window.setOperationBusy(false);QVERIFY(navigation->isEnabled());
    s.monitor.grantManual();QVERIFY(until([&]{return window.findChild<QPushButton*>("lieButton")->isEnabled();}));
    s.monitor.autoResult=false;window.findChild<QPushButton*>("lieButton")->click();
    QVERIFY(!navigation->isEnabled());QVERIFY(exit->isEnabled());
    window.setOperationBusy(false);QVERIFY(!navigation->isEnabled()); // posture ACK/state still outstanding
    window.finishPostureOperation(1,int(d1manual::Action::Lie),false);
    QVERIFY(navigation->isEnabled());
    window.setSharedManualState(true,false,false,QStringLiteral("navigation"));
    QVERIFY(navigation->isEnabled());navigation->click();QCOMPARE(requested.size(),1);
    QVERIFY(!exit->isHidden());QCOMPARE(s.sdkCount("Construct"),0);
  }
  void explicitExitWhileHoldingDetachesWithoutDisconnectingSharedSdk(){
    Scenario s;s.monitor.enableManual();RemoteWindow window;bindShared(window,s.backend);
    QObject::connect(&s.backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    QVERIFY(s.attach());s.monitor.grantManual();
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    auto *exit=window.findChild<QPushButton*>("exitButton");
    QVERIFY(until([&]{return forward->isEnabled();}));
    window.show();window.activateWindow();window.centralWidget()->setFocus();QTest::qWait(40);
    QTest::mousePress(forward,Qt::LeftButton);QVERIFY(until([&]{return s.monitor.count("heartbeat")>=2;}));
    QSignalSpy closes(&window,&RemoteWindow::closeRequested);
    QSignalSpy navigation(&window,&RemoteWindow::navigationRequested);
    exit->click();exit->click();
    QVERIFY(until([&]{return s.monitor.count("detach")==1&&!window.isVisible();}));
    QCOMPARE(closes.size(),1);QCOMPARE(navigation.size(),0);
    QCOMPARE(s.monitor.count("release_jog"),1);QCOMPARE(s.monitor.count("manual_release"),0);
    int released=-1,detached=-1;
    for(int i=0;i<s.monitor.commands.size();++i){
      if(s.monitor.commands[i].value("op")=="release_jog")released=i;
      if(s.monitor.commands[i].value("op")=="detach")detached=i;
    }
    QVERIFY(released>=0&&released<detached);
    const int beats=s.monitor.count("heartbeat");QTest::qWait(200);QCOMPARE(s.monitor.count("heartbeat"),beats);
    QCOMPARE(s.sdkCount("Construct"),0);QCOMPARE(s.sdkCount("ReleaseControl"),0);
  }
  void standaloneKeepsReleaseControlAndCannotEnterNavigationImplicitly(){
    RemoteWindow window;
    auto *navigation=window.findChild<QPushButton*>("navigationButton");
    auto *exit=window.findChild<QPushButton*>("exitButton");
    QVERIFY(navigation->isHidden());QVERIFY(!navigation->isEnabled());
    QVERIFY(!exit->isHidden());QVERIFY(exit->isEnabled());
    d1manual::State report;report.present=report.connected=report.owned=true;
    report.mode=1;report.motion=5;report.source=2;report.soft=report.hardware=1;report.received=now();
    window.setConnectionPhase(QStringLiteral("已连接"),true,false);window.updateRobotState(report);
    auto *release=window.findChild<QPushButton*>("releaseControlButton");
    QVERIFY(!release->isHidden());QVERIFY(release->isEnabled());
    QCOMPARE(release->text(),QStringLiteral("释放控制"));
    QSignalSpy requested(&window,&RemoteWindow::navigationRequested);
    navigation->click();QCOMPARE(requested.size(),0);
    QSignalSpy closes(&window,&RemoteWindow::closeRequested);
    window.setOperationBusy(true);QVERIFY(exit->isEnabled());exit->click();QCOMPARE(closes.size(),1);
  }
};
QTEST_MAIN(SharedChecks)
#include "test_gui_shared.moc"
