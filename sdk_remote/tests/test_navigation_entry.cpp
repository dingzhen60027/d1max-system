#include "../src/navigation_entry.hpp"
#include <QTcpServer>
#include <QTcpSocket>
#include <QtTest>
#include <memory>

// This server binds a random loopback port. Tests never call the real Web/SDK.
struct WebFixture : QObject {
  struct Response { int status=200; QJsonObject data; bool drop=false; int delay=0; };
  QTcpServer server;
  QStringList calls;
  QList<QJsonObject> bodies;
  std::function<Response(QString)> response;
  WebFixture() {
    if(!server.listen(QHostAddress::LocalHost,0))qFatal("loopback fixture unavailable");
    connect(&server,&QTcpServer::newConnection,this,[this]{
      while(auto *socket=server.nextPendingConnection()) {
        auto input=std::make_shared<QByteArray>();
        connect(socket,&QTcpSocket::disconnected,socket,&QObject::deleteLater);
        connect(socket,&QTcpSocket::readyRead,this,[this,socket,input]{
          *input+=socket->readAll();
          const int end=input->indexOf("\r\n\r\n"); if(end<0)return;
          int length=0;
          for(const auto &line:input->left(end).split('\n'))
            if(line.toLower().startsWith("content-length:"))length=line.mid(15).trimmed().toInt();
          if(input->size()<end+4+length)return;
          disconnect(socket,&QTcpSocket::readyRead,this,nullptr);
          const auto parts=input->left(input->indexOf('\n')).split(' ');
          const auto path=QString::fromUtf8(parts.at(1));
          calls<<QString::fromUtf8(parts.at(0))+" "+path;
          bodies<<QJsonDocument::fromJson(input->mid(end+4,length)).object();
          const auto reply=response(path.mid(QString("/api/navigation-session/").size()));
          QTimer::singleShot(reply.delay,socket,[socket,reply]{
            if(reply.drop){socket->abort();return;}
            const auto body=QJsonDocument(reply.data).toJson(QJsonDocument::Compact);
            socket->write("HTTP/1.1 "+QByteArray::number(reply.status)+" Result\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: "+QByteArray::number(body.size())+"\r\n\r\n"+body);
            socket->disconnectFromHost();
          });
        });
      }
    });
  }
  QUrl url() const {return QUrl(QString("http://127.0.0.1:%1").arg(server.serverPort()));}
};
static QJsonObject running(QString purpose="execution",bool canView=true) {
  return {{"phase","running"},{"purpose",purpose},{"can_view",canView},{"owned",true},{"busy",true}};
}
static d1manual::State robot() {
  d1manual::State s;s.present=s.connected=s.owned=true;s.soft=s.hardware=1;return s;
}
static void ready(NavigationEntry &entry,bool owned=false) {
  entry.setShared(true);entry.setConnected(true);entry.setRobotState(robot());
  entry.setManual(true,owned,false,owned?"manual":"idle");
}
class EntryChecks : public QObject {
  Q_OBJECT
private slots:
  void idleStartsOnceAndOpensExistingView() {
    WebFixture web;bool started=false;int reads=0;QString result;
    web.response=[&](QString action)->WebFixture::Response {
      if(action=="start"){started=true;return {202,{{"phase","preparing"}}};}
      if(action=="view/global")return {202,running()};
      if(!started)return {200,{{"phase","stopped"}}};
      if(reads++==0)return {200,{{"phase","starting"}}};
      return {200,running()};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);
    entry.changed=[&](bool busy,QString text){if(!busy)result=text;};
    entry.begin();entry.begin();
    QTRY_VERIFY(!entry.busy());QVERIFY(result.contains("导航已运行"));
    QCOMPARE(web.calls.count("POST /api/navigation-session/start"),1);
    QCOMPARE(web.calls.count("POST /api/navigation-session/view/global"),1);
    QCOMPARE(web.bodies.at(web.calls.indexOf("POST /api/navigation-session/start")),QJsonObject({{"purpose","execution"}}));
  }
  void handoffMustCompleteBeforeAnyHttp() {
    WebFixture web;web.response=[](QString a)->WebFixture::Response{return {a=="overview"?200:202,running()};};
    NavigationEntry entry(nullptr,web.url(),5);ready(entry,true);int releases=0;
    entry.releaseManual=[&]{++releases;entry.setManual(true,false,true,"retiring");};
    entry.begin();QTest::qWait(30);QCOMPARE(releases,1);QVERIFY(web.calls.isEmpty());
    entry.setManual(true,false,false,"idle");entry.setRobotState(robot());
    QTRY_VERIFY(!entry.busy());QVERIFY(!web.calls.isEmpty());
    QCOMPARE(web.calls.count("POST /api/navigation-session/start"),0);
  }
  void samePacketEmergencyIdleCannotStart() {
    WebFixture web;NavigationEntry entry(nullptr,web.url(),5);ready(entry,true);
    entry.releaseManual=[&]{entry.setManual(true,false,true,"retiring");};
    entry.begin();entry.setManual(true,false,false,"idle");
    auto stopped=robot();stopped.soft=2;entry.setRobotState(stopped);
    QTest::qWait(30);QVERIFY(!entry.busy());QVERIFY(web.calls.isEmpty());
  }
  void handoffMayAlreadyBeInNavigation() {
    WebFixture web;web.response=[](QString a)->WebFixture::Response{return {a=="overview"?200:202,running()};};
    NavigationEntry entry(nullptr,web.url(),5);ready(entry,true);
    entry.releaseManual=[&]{entry.setManual(true,false,true,"retiring");};
    entry.begin();entry.setManual(true,false,false,"navigation");entry.setRobotState(robot());
    QTRY_VERIFY(!entry.busy());QCOMPARE(web.calls.count("POST /api/navigation-session/view/global"),1);
    QCOMPARE(web.calls.count("POST /api/navigation-session/start"),0);
  }
  void sharedDisconnectCancelsHandoff() {
    WebFixture web;NavigationEntry entry(nullptr,web.url(),5);ready(entry,true);
    entry.releaseManual=[]{};entry.begin();entry.setConnected(false);
    entry.setManual(true,false,false,"idle");QTest::qWait(30);
    QVERIFY(!entry.busy());QVERIFY(web.calls.isEmpty());
  }
  void closeDuringOverviewDoesNotStart() {
    WebFixture web;web.response=[](QString)->WebFixture::Response{return {200,{{"phase","stopped"}},false,60};};
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);entry.begin();
    QTRY_COMPARE(web.calls.size(),1);entry.cancel();QTest::qWait(90);
    QCOMPARE(web.calls.size(),1);QVERIFY(!entry.busy());
  }
  void emergencyDuringRequestDoesNotStart() {
    WebFixture web;web.response=[](QString)->WebFixture::Response{return {200,{{"phase","stopped"}},false,60};};
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);entry.begin();
    QTRY_COMPARE(web.calls.size(),1);entry.interrupt();QTest::qWait(90);
    QCOMPARE(web.calls.size(),1);QVERIFY(!entry.busy());
  }
  void concurrentStartConflictReusesRunningGraph() {
    WebFixture web;bool started=false;
    web.response=[&](QString a)->WebFixture::Response {
      if(a=="start"){started=true;return {409,{{"detail","已在启动"}}};}
      if(a=="overview")return {200,started?running():QJsonObject{{"phase","stopped"}}};
      return {202,running()};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);entry.begin();
    QTRY_VERIFY(!entry.busy());QCOMPARE(web.calls.count("POST /api/navigation-session/start"),1);
    QCOMPARE(web.calls.count("POST /api/navigation-session/view/global"),1);
  }
  void lostPostAckNeverRepeatsStart() {
    WebFixture web;bool started=false;
    web.response=[&](QString a)->WebFixture::Response {
      if(a=="start"){started=true;return {0,{},true};}
      if(a=="overview")return {200,started?running():QJsonObject{{"phase","stopped"}}};
      return {202,running()};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);entry.begin();
    QTRY_VERIFY(!entry.busy());QCOMPARE(web.calls.count("POST /api/navigation-session/start"),1);
  }
  void existingPreviewIsNotRestartedOrPromoted() {
    WebFixture web;QString result;
    web.response=[](QString a)->WebFixture::Response{return {a=="overview"?200:202,running("planning_only")};};
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);
    entry.changed=[&](bool busy,QString s){if(!busy)result=s;};entry.begin();
    QTRY_VERIFY(!entry.busy());QVERIFY(result.contains("仅预览"));
    QCOMPARE(web.calls.count("POST /api/navigation-session/start"),0);
    QCOMPARE(web.calls.count("POST /api/navigation-session/view/global"),1);
  }
  void acceptedStartupFailureIsNotRetried() {
    WebFixture web;bool sent=false;QString result;
    web.response=[&](QString a)->WebFixture::Response {
      if(a=="start"){sent=true;return {202,{{"phase","preparing"}}};}
      return {200,sent?QJsonObject{{"phase","stopped"},{"worker_error","桌面不可用"}}:QJsonObject{{"phase","stopped"}}};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);
    entry.changed=[&](bool busy,QString s){if(!busy)result=s;};entry.begin();
    QTRY_VERIFY(!entry.busy());QVERIFY(result.contains("桌面不可用"));
    QCOMPARE(web.calls.count("POST /api/navigation-session/start"),1);
  }
  void alreadyStartingIsOnlyObserved() {
    WebFixture web;int reads=0;
    web.response=[&](QString a)->WebFixture::Response {
      if(a=="overview"&&reads++<2)return {200,{{"phase","preparing"}}};
      return {a=="overview"?200:202,running()};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);entry.begin();
    QTRY_VERIFY(!entry.busy());QCOMPARE(web.calls.count("POST /api/navigation-session/start"),0);
  }
  void viewFailureLeavesSdkAndCoreAlone() {
    WebFixture web;bool sent=false;QString result;
    web.response=[&](QString a)->WebFixture::Response {
      if(a=="view/global"){sent=true;return {202,running()};}
      auto s=running();if(sent)s["view_error"]="no_display";return {200,s};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);
    entry.changed=[&](bool busy,QString s){if(!busy)result=s;};entry.begin();
    QTRY_VERIFY(!entry.busy());QVERIFY(result.contains("RViz 未打开"));
    for(const auto &call:web.calls)QVERIFY(!call.contains("/connect")&&!call.contains("/stop")&&!call.contains("/goal"));
  }
  void lostViewAckDoesNotClaimWindowOpened() {
    WebFixture web;QString result;
    web.response=[](QString a)->WebFixture::Response {
      return a=="overview"?WebFixture::Response{200,running()}:WebFixture::Response{0,{},true};
    };
    NavigationEntry entry(nullptr,web.url(),5);ready(entry);
    entry.changed=[&](bool busy,QString s){if(!busy)result=s;};entry.begin();
    QTRY_VERIFY(!entry.busy());QVERIFY(result.contains("请求未确认"));
    QCOMPARE(web.calls.count("POST /api/navigation-session/view/global"),1);
  }
  void boundedWaitAndManualPending() {
    WebFixture web;web.response=[](QString)->WebFixture::Response{return {200,{{"phase","preparing"}}};};
    NavigationEntry entry(nullptr,web.url(),5,100,80);ready(entry);entry.begin();
    QTRY_VERIFY(!entry.busy());
    web.calls.clear();entry.setManual(true,false,true,"retiring");entry.begin();
    QTest::qWait(20);QVERIFY(!entry.busy());QVERIFY(web.calls.isEmpty());
  }
  void standaloneNeverMigratesSdk() {
    WebFixture web;NavigationEntry entry(nullptr,web.url(),5);entry.setConnected(true);entry.begin();
    QTest::qWait(20);QVERIFY(!entry.busy());QVERIFY(web.calls.isEmpty());
  }
};
QTEST_GUILESS_MAIN(EntryChecks)
#include "test_navigation_entry.moc"
