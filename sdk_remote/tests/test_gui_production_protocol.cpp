// Qt commands cross a real local socket and the production Monitor protocol /
// manual-owner core. Only the hardware receipt is simulated; no ROS or vendor
// SDK library is loaded, and RemoteBackend must never construct its SDK worker.
#include "../src/remote_gui_controller.hpp"
#include "../src/remote_gui_binding.hpp"
#include "shared_manual_core.hpp"
#include <QApplication>
#include <QFile>
#include <QJsonDocument>
#include <QLocalServer>
#include <QPointer>
#include <QPushButton>
#include <QTemporaryDir>
#include <QtTest>
#include <chrono>

namespace {
namespace manual=d1monitor::shared_manual;
namespace wire=d1monitor::shared_estop;
double now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class MonitorHarness final : public QObject {
public:
  explicit MonitorHarness(const QString&path):protocol("offline-production-wire",true){
    state.present=true;state.connected=true;state.mode=1;state.motion=2;
    state.source=3;state.speed=1;state.soft=1;state.hardware=1;state.received=now();state.sequence=1;
    connect(&server,&QLocalServer::newConnection,this,[this]{
      socket=server.nextPendingConnection();
      connect(socket,&QLocalSocket::disconnected,this,[this]{core.detach(1);protocol.disconnect(1);});
      connect(socket,&QLocalSocket::readyRead,this,[this]{
        while(socket&&socket->canReadLine()){
          const auto request=protocol.receive(1,wire::Json::parse(socket->readLine().toStdString()));
          if(request.kind==wire::Protocol::Kind::Hello){++hellos;send(protocol.hello(snapshot()));protocol.helloQueued(1);continue;}
          ++commands;
          if(request.kind==wire::Protocol::Kind::Manual){
            const auto decision=core.receive(1,protocol.clientName(1),request,state,now(),retiredTask);
            if(!decision.pending)send(protocol.result(request,decision.accepted,decision.reason));
            if(!decision.accepted)++rejections;
          }else if(request.kind==wire::Protocol::Kind::Emergency){
            core.veto("software_estop");state.soft=request.on?2:1;state.estop_target_on=request.on;
            ++state.sequence;state.received=now();send(protocol.result(request,true,"confirmed"));
          }else send(protocol.result(request,false,"unsupported"));
          publish();
        }
      });
    });
    if(!server.listen(path))qFatal("cannot open isolated protocol socket");
    // This simulates only vendor ACK/state receipts and the one writer's zero
    // receipt. Production operation selection and intent/lease rules are real.
    timer.setInterval(20);
    connect(&timer,&QTimer::timeout,this,[this]{
      core.expire(now());
      if(core.zero_due){++zeros;core.zero_due=false;core.zero_confirmed=true;}
      if(core.pending){
        const auto pending=*core.pending;
        if(pending.request.op=="manual_take"){
          state.owned=true;state.source=2;core.phase=manual::Core::Phase::Manual;
        }else{
          actions.push_back(pending.action);
          switch(pending.action){
            case manual::Action::Mode:state.mode=pending.value;state.motion=manual::standing(pending.value);break;
            case manual::Action::Stand:state.motion=manual::standing(state.mode);break;
            case manual::Action::Lie:state.motion=2;break;
            case manual::Action::Crawl:state.motion=3;break;
            case manual::Action::Lock:state.motion=4;break;
            case manual::Action::Speed:state.speed=pending.value;break;
            default:break;
          }
        }
        core.pending.reset();++state.sequence;state.received=now();
        send(protocol.result(pending.request,true,"confirmed"));
      }
      if(core.phase==manual::Core::Phase::Releasing&&!core.zero_due&&core.zero_confirmed)core.releaseComplete();
      publish();
    });
    timer.start();
  }
  wire::State snapshot(){state.manual=core.json();return state;}
  // Like the production IPC contract, background state cannot precede the
  // hello response. Construction/event-loop timing must not create a fake
  // disconnect before this fixture has even authenticated the Qt client.
  void publish(){for(const auto client:protocol.clients())if(client==1)send(protocol.state(snapshot()));}
  void send(const wire::Json&message){if(socket&&socket->state()==QLocalSocket::ConnectedState)socket->write(QByteArray::fromStdString(message.dump()+"\n"));}
  wire::Protocol protocol;
  manual::Core core;
  wire::State state;
  QLocalServer server;
  QPointer<QLocalSocket>socket;
  QTimer timer;
  std::vector<manual::Action>actions;
  std::string retiredTask="navigation-session:old-task";
  int hellos=0,commands=0,rejections=0,zeros=0;
};
int sdkConstructions(const QString&path){
  QFile file(path);if(!file.open(QIODevice::ReadOnly))return 0;int count=0;
  for(const auto&line:file.readAll().split('\n'))if(QJsonDocument::fromJson(line).object().value("event")=="Construct")++count;
  return count;
}
}

class ProductionProtocolChecks final:public QObject{
  Q_OBJECT
private slots:
  void initTestCase(){qRegisterMetaType<d1manual::State>();}
  void fullManualFlowMatchesProductionOwnerAndActionSemantics(){
    QTemporaryDir dir;QVERIFY(dir.isValid());const auto log=dir.filePath("sdk.jsonl");
    qputenv("D1MANUAL_FAKE_LOG",log.toUtf8());qputenv("D1MANUAL_FAKE_LOCK",dir.filePath("fake.lock").toUtf8());
    MonitorHarness monitor(dir.filePath("manual.sock"));
    RemoteBackend backend(dir.filePath("manual.sock"),dir.filePath("owner.lock"));
    RemoteWindow window;bindRemote(window,backend);
    connect(&backend,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
    connect(&backend,&RemoteBackend::sharedRecoverySupported,&window,&RemoteWindow::setSharedRecoverySupported);
    connect(&backend,&RemoteBackend::sharedManualState,&window,&RemoteWindow::setSharedManualState);
    backend.start(true);
    auto *take=window.findChild<QPushButton*>("takeControlButton");
    auto *forward=window.findChild<QPushButton*>("jogForwardButton");
    auto *stand=window.findChild<QPushButton*>("standButton");
    QTRY_VERIFY(take->isEnabled());QCOMPARE(monitor.commands,0);QVERIFY(!forward->isEnabled());
    take->click();QTRY_VERIFY(monitor.core.owns());QTRY_VERIFY(stand->isEnabled());
    QVERIFY(!monitor.core.allowsTask("navigation-session","old-task"));
    window.findChild<QPushButton*>("stairModeButton")->click();
    QCOMPARE(monitor.actions.size(),std::size_t(0)); // selecting mode remains local
    stand->click();QTRY_VERIFY(forward->isEnabled());
    QCOMPARE(monitor.state.mode,3);QCOMPARE(monitor.state.motion,7);
    QCOMPARE(monitor.actions.size(),std::size_t(1));QCOMPARE(int(monitor.actions[0]),int(manual::Action::Mode));
    backend.setPower(30);backend.jog('w',101);
    QTRY_VERIFY(monitor.core.held(now()));QVERIFY(std::abs(monitor.core.velocity(now()).forward-.30f)<1e-6);
    backend.heartbeat('w',101);QTest::qWait(40);QCOMPARE(monitor.rejections,0);
    backend.releaseJog(101);QTRY_VERIFY(!monitor.core.held(now()));QTRY_VERIFY(monitor.core.zero_confirmed);
    backend.jog('j',102);QTRY_VERIFY(monitor.core.held(now()));QVERIFY(std::abs(monitor.core.velocity(now()).yaw-.30f)<1e-6);
    backend.releaseJog(102);QTRY_VERIFY(monitor.core.zero_confirmed);
    backend.speed(2);QTRY_COMPARE(monitor.state.speed,2);
    backend.posture(1,int(d1manual::Action::Crawl));QTRY_COMPARE(monitor.state.motion,3);
    QCOMPARE(monitor.state.mode,3);QCOMPARE(int(monitor.actions.back()),int(manual::Action::Crawl));
    backend.posture(3,int(d1manual::Action::Stand));QTRY_COMPARE(monitor.state.motion,7);
    QCOMPARE(int(monitor.actions.back()),int(manual::Action::Stand));
    backend.release();QTRY_VERIFY(!monitor.core.active());QTRY_VERIFY(!forward->isEnabled());
    QVERIFY(monitor.core.navigationReady(now()));QVERIFY(monitor.core.allowsTask("navigation-session","new-task"));
    const int commands=monitor.commands;backend.heartbeat('w',101);QTest::qWait(100);QCOMPARE(monitor.commands,commands);
    backend.emergency();QTRY_COMPARE(monitor.state.soft,2);
    QTRY_VERIFY(window.findChild<QPushButton*>("emergencyButton")->isEnabled());
    backend.recover();QTRY_COMPARE(monitor.state.soft,1);
    QCOMPARE(monitor.hellos,1);QCOMPARE(monitor.rejections,0);QCOMPARE(sdkConstructions(log),0);
    const int zeros=monitor.zeros;backend.shutdown();QTest::qWait(100);QCOMPARE(monitor.zeros,zeros);
  }
};
QTEST_MAIN(ProductionProtocolChecks)
#include "test_gui_production_protocol.moc"
