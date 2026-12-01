// Offline integration tests of the real Qt mailbox and shared Console.
// Link only tests/test_fake_sdk.cpp, never the vendor SDK library.
#include "../src/remote_gui_backend.hpp"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMap>
#include <QProcessEnvironment>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QTimer>
#include <QtTest>
#include <functional>
#include <unistd.h>

namespace {
using Event=QJsonObject;
bool nonzero(const Event&e){
  return e.value("event")=="Move"&&
    (e.value("lateral").toDouble()!=0||e.value("forward").toDouble()!=0||e.value("yaw").toDouble()!=0);
}
bool eventIs(const Event&e,const char*name){return e.value("event")==QString::fromLatin1(name);}
bool waitUntil(const std::function<bool()>&predicate,int timeout=2000){
  QElapsedTimer elapsed;elapsed.start();
  do{
    QCoreApplication::processEvents(QEventLoop::AllEvents,10);
    if(predicate())return true;
    QTest::qWait(5);
  }while(elapsed.elapsed()<timeout);
  return predicate();
}

class FakeSession final:public QObject {
public:
  explicit FakeSession(const QMap<QByteArray,QByteArray>&settings={}){
    if(!directory.isValid()||pipe(injectPipe)!=0)qFatal("Cannot prepare isolated fake SDK session");
    const auto environment=QProcessEnvironment::systemEnvironment();
    for(const auto&key:environment.keys())if(key.startsWith("D1MANUAL_FAKE_")){
      saved.insert(key.toUtf8(),qgetenv(key.toUtf8()));qunsetenv(key.toUtf8());
    }
    set("LOG",directory.filePath("sdk.jsonl").toUtf8());
    set("LOCK",directory.filePath("session.lock").toUtf8());
    set("CONTROL_FD",QByteArray::number(injectPipe[0]));
    for(auto i=settings.begin();i!=settings.end();++i)set(i.key(),i.value());
    worker=std::make_unique<RemoteWorker>();
    connect(worker.get(),&RemoteWorker::robotState,this,[this](d1manual::State value){state=value;});
    connect(worker.get(),&RemoteWorker::operationBusy,this,[this](bool value){busy=value;});
    connect(worker.get(),&RemoteWorker::connectionPhase,this,[this](QString,bool value,bool working){
      connected=value;connectionBusy=working;
    });
    connect(worker.get(),&RemoteWorker::logLine,this,[this](QString value){messages+=value+'\n';});
    worker->start();
  }
  ~FakeSession()override{
    worker->shutdown();
    if(!worker->wait(12000))qFatal("Qt worker failed to join after shutdown");
    worker.reset();
    ::close(injectPipe[0]);::close(injectPipe[1]);
    for(const auto&key:changed)qunsetenv(key);
    for(auto i=saved.begin();i!=saved.end();++i)qputenv(i.key(),i.value());
  }
  void set(const QByteArray&name,const QByteArray&value){
    const auto key=QByteArray("D1MANUAL_FAKE_")+name;
    qputenv(key,value);changed.insert(key);
    if(name=="LOG")logPath=QString::fromUtf8(value);
  }
  void inject(const QByteArray&command){
    const auto line=command+'\n';
    if(::write(injectPipe[1],line.constData(),std::size_t(line.size()))!=line.size())
      qFatal("Failed to send fake SDK injection");
  }
  QVector<Event> events()const{
    QFile file(logPath);QVector<Event> result;
    if(!file.open(QIODevice::ReadOnly))return result;
    for(const auto&line:file.readAll().split('\n')){
      QJsonParseError error;
      const auto document=QJsonDocument::fromJson(line,&error);
      if(error.error==QJsonParseError::NoError&&document.isObject())result.push_back(document.object());
    }
    return result;
  }
  int count(const char*name)const{
    int total=0;for(const auto&e:events())if(eventIs(e,name))++total;return total;
  }
  int nonzeroCount()const{
    int total=0;for(const auto&e:events())if(nonzero(e))++total;return total;
  }
  int index(const char*name,int from=0)const{
    const auto entries=events();
    for(int i=from;i<entries.size();++i)if(eventIs(entries[i],name))return i;
    return -1;
  }
  bool connectOnly(){
    worker->connectTo(QStringLiteral("offline.invalid"),8081);
    return waitUntil([this]{return connected&&!busy&&!connectionBusy&&state.connected;});
  }
  bool take(){
    worker->take();return waitUntil([this]{return state.owned&&!busy;});
  }
  bool ready(){return connectOnly()&&take();}
  bool idle(){return waitUntil([this]{return !busy;});}

  QTemporaryDir directory;
  std::unique_ptr<RemoteWorker>worker;
  d1manual::State state;
  bool connected=false,busy=false,connectionBusy=false;
  QString messages,logPath;
private:
  int injectPipe[2]{-1,-1};
  QMap<QByteArray,QByteArray>saved;
  QSet<QByteArray>changed;
};
}

class GuiBackendChecks final:public QObject {
  Q_OBJECT
private slots:
  void initTestCase(){qRegisterMetaType<d1manual::State>();}

  void explicitConnectionOwnershipAndPosture(){
    FakeSession session;
    QTest::qWait(120);
    QCOMPARE(session.count("Construct"),0);
    QCOMPARE(session.count("ConnectFakeOnly"),0);
    QVERIFY2(session.connectOnly(),qPrintable(session.messages));
    QCOMPARE(session.count("TakeControl"),0);
    QVERIFY(!session.state.owned);
    session.worker->posture(3,int(d1manual::Action::Stand));
    QTest::qWait(120);
    QCOMPARE(session.count("SetMode"),0);
    QCOMPARE(session.count("StandUp"),0);
    QVERIFY2(session.take(),qPrintable(session.messages));
    QCOMPARE(session.count("TakeControl"),1);

    // Selecting a posture other than Stand must not apply its draft mode.
    session.worker->posture(3,int(d1manual::Action::Crawl));
    QVERIFY(waitUntil([&]{return session.state.motion==3&&!session.busy;}));
    QCOMPARE(session.count("Crawl"),1);
    QCOMPARE(session.count("SetMode"),0);
    QCOMPARE(session.count("StandUp"),0);
    session.worker->posture(3,int(d1manual::Action::Stand));
    QVERIFY(waitUntil([&]{return session.state.mode==3&&session.state.motion==7&&!session.busy;}));
    QCOMPARE(session.count("SetMode"),1);
    QCOMPARE(session.count("StandUp"),0);
    QCOMPARE(session.nonzeroCount(),0);
  }

  void heldMotionStopsWithoutReplayingHeartbeat(){
    FakeSession session({{"MOTION","5"}});
    QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    session.worker->jog('w');
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>0;}));
    for(int repeat=0;repeat<8;++repeat){session.worker->heartbeat('w');QTest::qWait(70);}
    QVERIFY(session.nonzeroCount()>=6);
    session.worker->stopMotion();
    QVERIFY(waitUntil([&]{return !finished.isEmpty()&&session.count("StopOK")>0;}));
    const int afterStop=session.nonzeroCount();
    for(int repeat=0;repeat<6;++repeat){session.worker->heartbeat('w');QTest::qWait(70);}
    QCOMPARE(session.nonzeroCount(),afterStop);
    const auto entries=session.events();
    int lastMove=-1;
    for(int i=0;i<entries.size();++i)if(eventIs(entries[i],"Move"))lastMove=i;
    QVERIFY(lastMove>=0&&!nonzero(entries[lastMove]));
  }

  void motionLeaseExpiresWhenGuiHeartbeatStops(){
    FakeSession session({{"MOTION","5"}});
    QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    session.worker->jog('w');
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>0;}));
    QVERIFY(waitUntil([&]{return !finished.isEmpty()&&session.count("StopOK")>0;},700));
    const int afterExpiry=session.nonzeroCount();
    session.worker->heartbeat('w');QTest::qWait(200);
    QCOMPARE(session.nonzeroCount(),afterExpiry);
  }

  void directionReplacementUpdatesRunningJogWithoutAnIntermediateStop(){
    FakeSession session({{"MOTION","5"}});QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    QChar held='s';quint64 generation=101;
    QTimer heartbeat;heartbeat.setInterval(70);
    connect(&heartbeat,&QTimer::timeout,session.worker.get(),[&]{session.worker->heartbeat(held,generation);});
    session.worker->jog(held,generation);heartbeat.start();
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>=2;}));
    const auto initial=session.events().size();
    held='w';generation=102;session.worker->jog(held,generation);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(nonzero(e)&&e.value("forward").toDouble()>0)return true;
      return false;
    }));
    held='j';generation=103;session.worker->jog(held,generation);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(nonzero(e)&&e.value("yaw").toDouble()>0)return true;
      return false;
    }));
    held='l';generation=104;session.worker->jog(held,generation);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(nonzero(e)&&e.value("yaw").toDouble()<0)return true;
      return false;
    }));
    session.worker->releaseJog(102);session.worker->heartbeat('l',103);
    const auto beforeLateRelease=session.nonzeroCount();QTest::qWait(160);
    QVERIFY(session.nonzeroCount()>beforeLateRelease);
    const auto entries=session.events();
    for(int index=initial;index<entries.size();++index)if(eventIs(entries[index],"Move")){
      QVERIFY(nonzero(entries[index]));
      if(entries[index].value("yaw").toDouble()!=0)QCOMPARE(entries[index].value("forward").toDouble(),0.);
    }
    QVERIFY(finished.isEmpty());
    heartbeat.stop();session.worker->releaseJog(104);
    QVERIFY(waitUntil([&]{return !finished.isEmpty()&&session.count("StopOK")>0;}));
    QCOMPARE(finished.last()[0].toULongLong(),quint64(104));
  }

  void latestHeldDirectionWaitsForOldZeroAndCompletionKeepsItsGeneration(){
    FakeSession session({{"MOTION","5"},{"STOP_DELAY_MS","400"}});QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    session.worker->jog('s',201);
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>=2;}));
    session.worker->releaseJog(201);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(eventIs(e,"Move")&&!nonzero(e))return true;
      return false;
    }));
    QCOMPARE(session.count("StopOK"),0);
    const int marker=session.events().size();
    session.worker->jog('w',202);session.worker->jog('j',203);
    QTimer heartbeat;heartbeat.setInterval(70);
    connect(&heartbeat,&QTimer::timeout,session.worker.get(),[&]{session.worker->heartbeat('j',203);});
    heartbeat.start();
    QVERIFY(waitUntil([&]{
      const auto entries=session.events();
      for(int index=marker;index<entries.size();++index)if(nonzero(entries[index]))return true;
      return false;
    }));
    bool oldFinished=false,replacedFinished=false;
    for(const auto&completion:finished){
      oldFinished|=completion[0].toULongLong()==201;
      replacedFinished|=completion[0].toULongLong()==202;
      QVERIFY(completion[0].toULongLong()!=203);
    }
    QVERIFY(oldFinished&&replacedFinished);
    session.worker->releaseJog(201);
    const int beforeLateRelease=session.nonzeroCount();QTest::qWait(150);
    QVERIFY(session.nonzeroCount()>beforeLateRelease);
    const auto entries=session.events();
    for(int index=marker;index<entries.size();++index)if(nonzero(entries[index])){
      QCOMPARE(entries[index].value("forward").toDouble(),0.);
      QVERIFY(entries[index].value("yaw").toDouble()>0);
    }
    heartbeat.stop();session.worker->releaseJog(203);
    QVERIFY(waitUntil([&]{
      for(const auto&completion:finished)if(completion[0].toULongLong()==203)return true;
      return false;
    }));
  }

  void queuedExpiredPressAndStaleHeartbeatCannotReviveMotion(){
    FakeSession session({{"MOTION","5"},{"STOP_DELAY_MS","400"}});QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    session.worker->jog('s',301);
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>=2;}));
    session.worker->releaseJog(301);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(eventIs(e,"Move")&&!nonzero(e))return true;
      return false;
    }));
    const int before=session.nonzeroCount();session.worker->jog('w',302);
    QTest::qWait(330);session.worker->heartbeat('w',302);QTest::qWait(250);
    QCOMPARE(session.nonzeroCount(),before);
    QVERIFY(waitUntil([&]{
      for(const auto&completion:finished)if(completion[0].toULongLong()==302)return true;
      return false;
    }));
    session.worker->jog('w',302);session.worker->heartbeat('w',302);QTest::qWait(150);
    QCOMPARE(session.nonzeroCount(),before);
    session.worker->jog('w',303);
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>before;}));
    session.worker->releaseJog(303);
  }

  void priorityCancellationDiscardsQueuedHeldDirection_data(){
    QTest::addColumn<int>("operation");
    QTest::newRow("matching-release")<<0;
    QTest::newRow("cancel-all-release")<<1;
    QTest::newRow("stop")<<2;
    QTest::newRow("emergency")<<3;
    QTest::newRow("release-control")<<4;
    QTest::newRow("disconnect")<<5;
    QTest::newRow("shutdown")<<6;
  }
  void priorityCancellationDiscardsQueuedHeldDirection(){
    QFETCH(int,operation);
    FakeSession session({{"MOTION","5"},{"STOP_DELAY_MS","400"}});QVERIFY(session.ready());
    QSignalSpy finished(session.worker.get(),&RemoteWorker::jogFinished);
    session.worker->jog('s',401);
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>=2;}));
    session.worker->releaseJog(401);
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(eventIs(e,"Move")&&!nonzero(e))return true;
      return false;
    }));
    const int before=session.nonzeroCount();session.worker->jog('w',402);
    switch(operation){
      case 0:session.worker->releaseJog(402);break;
      case 1:session.worker->releaseJog(0);break;
      case 2:session.worker->stopMotion();break;
      case 3:session.worker->emergency();break;
      case 4:session.worker->release();break;
      case 5:session.worker->disconnectRobot();break;
      case 6:session.worker->shutdown();break;
    }
    for(int repeat=0;repeat<9;++repeat){session.worker->heartbeat('w',402);QTest::qWait(70);}
    QCOMPARE(session.nonzeroCount(),before);
    bool cancelled=false;
    for(const auto&completion:finished)cancelled|=completion[0].toULongLong()==402;
    QVERIFY(cancelled);
  }

  void emergencyInterruptsUnfinishedPosture(){
    FakeSession session({{"FINISH_MS","-1"}});
    QVERIFY(session.ready());
    session.worker->posture(1,int(d1manual::Action::Stand));
    QVERIFY(waitUntil([&]{return session.count("StandUp")==1&&session.busy;}));
    QElapsedTimer response;response.start();session.worker->emergency();
    QVERIFY(waitUntil([&]{return session.count("SoftEmergencyStop")==1;},300));
    QVERIFY(response.elapsed()<300);
    QVERIFY(waitUntil([&]{return session.state.soft==2&&!session.busy;}));
    QCOMPARE(session.count("StandUp"),1);
    QCOMPARE(session.nonzeroCount(),0);
  }

  void emergencyBypassesPendingZeroReceipt(){
    FakeSession session({{"MOTION","5"},{"STOP_DELAY_MS","450"}});
    QVERIFY(session.ready());
    session.worker->jog('w');
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>0;}));
    session.worker->stopMotion();
    QVERIFY(waitUntil([&]{
      for(const auto&e:session.events())if(eventIs(e,"Move")&&!nonzero(e))return true;
      return false;
    }));
    QElapsedTimer response;response.start();session.worker->emergency();
    QVERIFY(waitUntil([&]{return session.count("SoftEmergencyStop")==1;},300));
    QVERIFY(response.elapsed()<300);
    const int emergency=session.index("SoftEmergencyStop");
    const int receipt=session.index("StopOK");
    QVERIFY(emergency>=0&&(receipt<0||emergency<receipt));
    const int stopped=session.nonzeroCount();
    QTest::qWait(550);
    QCOMPARE(session.nonzeroCount(),stopped);
  }

  void releaseAndShutdownInterruptPostureWaits(){
    FakeSession session({{"FINISH_MS","-1"}});
    QVERIFY(session.ready());
    session.worker->posture(1,int(d1manual::Action::Stand));
    QVERIFY(waitUntil([&]{return session.count("StandUp")==1&&session.busy;}));
    session.worker->release();
    QVERIFY(waitUntil([&]{return session.count("ReleaseControl")==1&&!session.state.owned&&!session.busy;},500));
    session.worker->shutdown();
    QVERIFY(session.worker->wait(1000));
    QCOMPARE(session.count("ReleaseControl"),1);
    const int release=session.index("ReleaseControl"),disconnect=session.index("Disconnect");
    QVERIFY(release>=0&&disconnect>release);
    QCOMPARE(session.nonzeroCount(),0);
  }

  void shutdownInterruptsUnfinishedPostureAndJoins(){
    FakeSession session({{"FINISH_MS","-1"}});
    QVERIFY(session.ready());
    session.worker->posture(1,int(d1manual::Action::Stand));
    QVERIFY(waitUntil([&]{return session.count("StandUp")==1&&session.busy;}));
    session.worker->shutdown();
    QVERIFY(session.worker->wait(1000));
    QCOMPARE(session.count("ReleaseControl"),1);
    const int release=session.index("ReleaseControl"),disconnect=session.index("Disconnect");
    QVERIFY(release>=0&&disconnect>release);
    QCOMPARE(session.nonzeroCount(),0);
  }

  void disconnectReconnectNeedsNewOwnershipAndKeyPress(){
    FakeSession session({{"MOTION","5"}});
    QVERIFY(session.ready());
    session.worker->jog('w');
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>0;}));
    session.inject("DISCONNECT");
    QVERIFY(waitUntil([&]{return !session.connected&&!session.connectionBusy&&session.count("Disconnect")==1;}));
    const int beforeReconnect=session.nonzeroCount();
    session.worker->heartbeat('w');QTest::qWait(100);
    QCOMPARE(session.nonzeroCount(),beforeReconnect);

    // A new fake client opens its own log, avoiding truncation of old evidence.
    session.set("LOG",session.directory.filePath("reconnect.jsonl").toUtf8());
    QVERIFY(session.connectOnly());
    QCOMPARE(session.count("TakeControl"),0);
    session.worker->heartbeat('w');session.worker->jog('w');
    QTest::qWait(150);
    QCOMPARE(session.nonzeroCount(),0);
    QVERIFY(session.take());
    session.worker->heartbeat('w');QTest::qWait(150);
    QCOMPARE(session.nonzeroCount(),0);
    session.worker->jog('s');
    QVERIFY(waitUntil([&]{return session.nonzeroCount()>0;}));
    for(const auto&e:session.events())if(nonzero(e))QVERIFY(e.value("forward").toDouble()<0);
    session.worker->shutdown();
    QVERIFY(session.worker->wait(1500));
    QCOMPARE(session.count("ReleaseControl"),1);
    const int release=session.index("ReleaseControl"),disconnect=session.index("Disconnect");
    QVERIFY(release>=0&&disconnect>release);
    const auto entries=session.events();
    int lastMove=-1;for(int i=0;i<release;++i)if(eventIs(entries[i],"Move"))lastMove=i;
    QVERIFY(lastMove>=0&&!nonzero(entries[lastMove]));
  }
};

QTEST_GUILESS_MAIN(GuiBackendChecks)
#include "test_gui_backend.moc"
