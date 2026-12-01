// Real window + real worker + the test-only SDK implementation. No vendor SDK.
#include "../src/remote_gui_binding.hpp"
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QProcessEnvironment>
#include <QPushButton>
#include <QTemporaryDir>
#include <QTest>
#include <QToolButton>
#include <functional>
#include <iostream>

namespace {
bool waitUntil(const std::function<bool()>&test,int milliseconds=2500){
  QElapsedTimer elapsed;elapsed.start();
  do{QApplication::processEvents();if(test())return true;QTest::qWait(5);}while(elapsed.elapsed()<milliseconds);
  return test();
}
bool nonzero(const QJsonObject&e){
  return e.value("event")=="Move"&&
    (e.value("lateral").toDouble()!=0||e.value("forward").toDouble()!=0||e.value("yaw").toDouble()!=0);
}
}

int main(int argc,char**argv){
  QApplication app(argc,argv);
  app.setQuitOnLastWindowClosed(false);
  qRegisterMetaType<d1manual::State>("d1manual::State");
  QTemporaryDir directory;
  if(!directory.isValid())return 1;
  // Ignore external fake settings so the integration scenario is reproducible.
  for(const auto&key:QProcessEnvironment::systemEnvironment().keys())
    if(key.startsWith("D1MANUAL_FAKE_"))qunsetenv(key.toUtf8());
  const auto logPath=directory.filePath("workflow.jsonl");
  qputenv("D1MANUAL_FAKE_LOG",logPath.toUtf8());
  qputenv("D1MANUAL_FAKE_LOCK",directory.filePath("session.lock").toUtf8());
  qputenv("D1MANUAL_FAKE_STOP_DELAY_MS","120");
  const auto events=[&]{
    QVector<QJsonObject>result;QFile file(logPath);
    if(file.open(QIODevice::ReadOnly))for(const auto&line:file.readAll().split('\n')){
      const auto document=QJsonDocument::fromJson(line);
      if(document.isObject())result.push_back(document.object());
    }
    return result;
  };
  const auto count=[&](const char*name){
    int result=0;for(const auto&e:events())if(e.value("event")==QString::fromLatin1(name))++result;return result;
  };
  const auto moves=[&]{int result=0;for(const auto&e:events())if(nonzero(e))++result;return result;};
  d1manual::State state;QString messages;bool busy=false;
  d1manual::State completionState;
  int postureFinishes=0,completedMode=0,completedPosture=0;bool postureSuccess=false;
  // Queued observations may still run while the widgets are being destroyed.
  // Keep their captured storage alive until after both worker and window.
  RemoteWindow window;RemoteWorker worker;
  bindRemote(window,worker);
  QObject::connect(&worker,&RemoteWorker::robotState,&window,[&](d1manual::State value){state=value;},Qt::QueuedConnection);
  QObject::connect(&worker,&RemoteWorker::operationBusy,&window,[&](bool value){busy=value;},Qt::QueuedConnection);
  QObject::connect(&worker,&RemoteWorker::logLine,&window,[&](QString value){messages+=value+'\n';},Qt::QueuedConnection);
  QObject::connect(&worker,&RemoteWorker::postureOperationFinished,&window,
                   [&](int mode,int action,bool success){
                     ++postureFinishes;completedMode=mode;completedPosture=action;
                     postureSuccess=success;completionState=state;
                   },Qt::QueuedConnection);
  const auto check=[&](bool result,const char*description){
    if(result){std::cout<<"PASS "<<description<<'\n';return true;}
    std::cerr<<"FAIL "<<description<<'\n'<<messages.toStdString()
             <<"GUI status: "<<window.findChild<QLabel*>("operationStatus")->text().toStdString()<<'\n'
             <<"Observed state: mode="<<state.mode<<" motion="<<state.motion
             <<" owned="<<state.owned<<" busy="<<busy<<'\n';
    worker.shutdown();worker.wait(12000);
    QObject::disconnect(&worker,nullptr,&window,nullptr);
    QObject::disconnect(&window,nullptr,&worker,nullptr);
    return false;
  };
#define REQUIRE(test,description) do{if(!check((test),(description)))return 1;}while(false)
  const auto button=[&](const char*name){
    auto*value=window.findChild<QPushButton*>(QString::fromLatin1(name));
    if(!value)qFatal("Missing GUI button: %s",name);
    return value;
  };
  auto*connectButton=button("connectButton");auto*take=button("takeControlButton");
  auto*stand=button("standButton");auto*lie=button("lieButton");auto*crawl=button("crawlButton");
  auto*forward=button("jogForwardButton");auto*emergency=button("emergencyButton");
  auto*applySpeed=button("applySpeedButton");
  auto*generalMode=button("generalModeButton");
  auto*inPlaceMode=button("inPlaceModeButton");
  auto*stairMode=button("stairModeButton");
  auto*speed=window.findChild<QComboBox*>("speedCombo");
  auto*settings=window.findChild<QDialog*>("settingsDialog");
  auto*settingsButton=window.findChild<QToolButton*>("settingsButton");
  auto*status=window.findChild<QLabel*>("operationStatus");
  window.findChild<QLineEdit*>("hostInput")->setText(QStringLiteral("offline.invalid"));
  worker.start();window.show();window.activateWindow();QTest::qWait(120);
  REQUIRE(count("Construct")==0&&count("ConnectFakeOnly")==0,"opening real window creates no SDK session");
  REQUIRE(generalMode->isChecked()&&!inPlaceMode->isChecked()&&!stairMode->isChecked(),"general mode is selected by default");
  QTest::mouseClick(generalMode,Qt::LeftButton);
  REQUIRE(generalMode->isChecked(),"clicking the selected mode keeps it selected");
  QTest::mouseClick(connectButton,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return take->isEnabled()&&state.connected;}),"Connect click survives its preceding idle stop signal");
  REQUIRE(count("TakeControl")==0,"Connect leaves ownership explicit");
  REQUIRE(state.mode==1&&state.motion==2&&!state.owned&&
          status->text().contains(QStringLiteral("当前："))&&
          status->text().contains(QStringLiteral("通用"))&&
          status->text().contains(QStringLiteral("卧倒"))&&
          status->text().contains(QStringLiteral("待接管")),
          "boot lying and actual mode are visible before taking control");
  REQUIRE(lie->property("reported").toBool()&&!lie->isEnabled()&&!stand->isEnabled(),
          "unowned lying report is highlighted while posture commands are gated");
  QTest::mouseClick(take,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return stand->isEnabled()&&state.owned&&!busy&&state.speed==1;}),"Take click acquires control and selects low speed");
  REQUIRE(!lie->isEnabled()&&crawl->isEnabled()&&stand->text()==QStringLiteral("起身 · 通用"),
          "taken lying state offers rise and disables duplicate lying");
  QTest::mouseClick(inPlaceMode,Qt::LeftButton);
  REQUIRE(!generalMode->isChecked()&&inPlaceMode->isChecked()&&!stairMode->isChecked(),"in-place mode selects exclusively");
  QTest::mouseClick(stairMode,Qt::LeftButton);
  QTest::mouseClick(stairMode,Qt::LeftButton);QTest::qWait(80);
  REQUIRE(!generalMode->isChecked()&&!inPlaceMode->isChecked()&&stairMode->isChecked(),"stair mode remains exclusively selected after repeated click");
  REQUIRE(count("SetMode")==0&&count("StandUp")==0,"mode buttons remain a local draft");
  QTest::mouseClick(crawl,Qt::LeftButton);
  REQUIRE(!crawl->isEnabled()&&!stand->isEnabled()&&!stairMode->isEnabled(),
          "Crawl click immediately gates posture and mode buttons before worker acknowledgement");
  REQUIRE(waitUntil([&]{return state.motion==3&&!busy&&stand->isEnabled()&&postureFinishes==1;}),
          "Crawl completes through typed posture binding");
  REQUIRE(count("Crawl")==1&&count("SetMode")==0&&count("StandUp")==0&&
          state.mode==1&&stairMode->isChecked()&&crawl->property("reported").toBool()&&!crawl->isEnabled(),
          "Crawl preserves draft mode without raising robot or changing actual mode");
  REQUIRE(postureSuccess&&completedMode==3&&completedPosture==int(d1manual::Action::Crawl)&&
          completionState.motion==3, "Crawl completion follows its actual state snapshot");
  QTest::mouseClick(lie,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return state.motion==2&&!busy&&stand->isEnabled()&&postureFinishes==2;}),
          "Lie returns to boot posture while selected mode remains a draft");
  REQUIRE(count("LieDown")==1&&count("SetMode")==0&&count("StandUp")==0&&
          state.mode==1&&stairMode->isChecked()&&lie->property("reported").toBool()&&!lie->isEnabled(),
          "Lie preserves draft mode without a mode command");
  QTest::mouseClick(stand,Qt::LeftButton);
  REQUIRE(!stand->isEnabled()&&!stairMode->isEnabled(),"Stand click gates controls synchronously");
  REQUIRE(waitUntil([&]{return forward->isEnabled()&&state.mode==3&&state.motion==7&&!busy&&postureFinishes==3;}),"Stand click applies draft mode through actual bindings");
  REQUIRE(count("SetMode")==1&&count("StandUp")==0,"stand sends one mode change");
  REQUIRE(postureSuccess&&completedMode==3&&completedPosture==int(d1manual::Action::Stand)&&
          completionState.mode==3&&completionState.motion==7&&stand->property("reported").toBool()&&!stand->isEnabled(),
          "confirmed Stand snapshot disables duplicate Stand before completed UI is released");

  QTest::mousePress(forward,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return moves()>0;}),"forward mouse press reaches SDK");
  const int initial=moves();QTest::qWait(350);
  REQUIRE(moves()>=initial+4,"real window timer sustains held movement");
  QTest::mouseRelease(forward,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return count("StopOK")>0&&!forward->isDown()&&!busy;}),"mouse release confirms zero");
  const int firstRelease=moves();QTest::qWait(350);
  REQUIRE(moves()==firstRelease,"release does not replay held motion");

  // The replacement press arrives while the previous zero write is pending.
  // These are actual widget events and production binding/worker logic.
  auto*backward=button("jogBackwardButton");
  const char*replacementButtons[]={"jogForwardButton","jogYawLeftButton","jogYawRightButton"};
  for(const auto*name:replacementButtons){
    auto*replacement=button(name);
    const int from=events().size();
    QTest::mousePress(backward,Qt::LeftButton);
    REQUIRE(waitUntil([&]{const auto all=events();for(int i=from;i<all.size();++i)
      if(nonzero(all[i])&&all[i].value("forward").toDouble()<0)return true;return false;}),
      "fresh backward hold sends the correct negative forward axis");
    const int oldZero=count("StopOK");
    const int switching=events().size();
    QTest::mouseRelease(backward,Qt::LeftButton);
    REQUIRE(waitUntil([&]{const auto all=events();for(int i=switching;i<all.size();++i)
      if(all[i].value("event")=="Move"&&!nonzero(all[i]))return true;return false;}),
      "release dispatches zero before its asynchronous completion");
    REQUIRE(count("StopOK")==oldZero,"replacement test begins before old zero completion");
    QTest::mousePress(replacement,Qt::LeftButton);
    const bool yaw=QString::fromLatin1(name).contains("Yaw");
    const bool left=QString::fromLatin1(name).contains("Left");
    REQUIRE(waitUntil([&]{int correct=0;const auto all=events();for(int i=switching;i<all.size();++i){
      if(!nonzero(all[i]))continue;
      const double f=all[i].value("forward").toDouble(),y=all[i].value("yaw").toDouble();
      if(yaw?(f==0.&&(left?y>0:y<0)):(f>0&&y==0.))++correct;
    }return correct>=4;})&&replacement->isDown(),
      "latest held direction survives old completion and sends only its intended axes");
    const int beforeReplacementRelease=count("StopOK");
    QTest::mouseRelease(replacement,Qt::LeftButton);
    REQUIRE(waitUntil([&]{return count("StopOK")>beforeReplacementRelease&&!replacement->isDown();}),
      "replacement release completes zero");
    const int stopped=moves();QTest::qWait(350);
    REQUIRE(moves()==stopped,"released replacement cannot replay");
  }
  const int released=moves();

  // An ordinary action also emits jogReleased while idle.
  QTest::mouseClick(settingsButton,Qt::LeftButton);app.processEvents();
  speed->setCurrentIndex(1);QTest::mouseClick(applySpeed,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return state.speed==2&&!busy;}),"idle speed click is not dropped behind its stop signal");
  settings->close();app.processEvents();
  QTest::mousePress(forward,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return moves()>released;}),"fresh mouse press starts a second jog");
  const int beforePosture=events().size();
  const int liesBeforeHeldPosture=count("LieDown");
  lie->click();
  REQUIRE(waitUntil([&]{return state.motion==2&&!busy&&count("LieDown")==liesBeforeHeldPosture+1&&stand->isEnabled();}),"posture click during held move survives cancellation signals");
  auto snapshot=events();int postureAt=-1,zeroAt=-1;
  for(int i=beforePosture;i<snapshot.size();++i){
    if(snapshot[i].value("event")=="StopOK")zeroAt=i;
    if(snapshot[i].value("event")=="LieDown"){postureAt=i;break;}
  }
  REQUIRE(zeroAt>=0&&postureAt>zeroAt,"held move is zeroed before posture dispatch");
  const int afterPosture=moves();QTest::qWait(350);
  REQUIRE(moves()==afterPosture&&!forward->isDown(),"posture cancels the GUI hold permanently");
  QTest::mouseRelease(forward,Qt::LeftButton);
  REQUIRE(stand->isEnabled(),"standing can be requested after lying down");
  QTest::mouseClick(stand,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return forward->isEnabled()&&state.motion==7&&!busy;}),"second Stand click reaches worker");

  // Stop cancels the queued posture behind the button's preceding zero request.
  // Its specific completion must release the local gate and permit a new click.
  const int beforeCancelledPosture=postureFinishes;
  crawl->click();button("stopButton")->click();
  REQUIRE(waitUntil([&]{return postureFinishes==beforeCancelledPosture+1&&!busy&&stairMode->isEnabled();}),
          "Stop cancellation returns a queued posture completion and releases local gate");
  REQUIRE(!postureSuccess&&completedMode==3&&completedPosture==int(d1manual::Action::Crawl),
          "cancelled posture completion identifies the exact request");
  const int beforeRetry=postureFinishes;
  lie->click();
  REQUIRE(waitUntil([&]{return state.motion==2&&!busy&&stand->isEnabled()&&postureFinishes==beforeRetry+1;}),
          "cancelled posture permits an explicit retry through real bindings");
  stand->click();
  REQUIRE(waitUntil([&]{return forward->isEnabled()&&state.motion==7&&!busy;}),
          "retry can return robot to confirmed standing posture");

  QTest::mousePress(forward,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return moves()>afterPosture;}),"new hold before emergency starts");
  const int emergencyStart=events().size();QElapsedTimer response;response.start();
  emergency->click();
  REQUIRE(waitUntil([&]{return count("SoftEmergencyStop")==1;},300),"real emergency click dispatches within 300 ms");
  REQUIRE(response.elapsed()<300,"emergency does not wait for ordinary stop receipt");
  snapshot=events();int emergencyAt=-1,stopAt=-1;
  for(int i=emergencyStart;i<snapshot.size();++i){
    if(snapshot[i].value("event")=="SoftEmergencyStop"&&emergencyAt<0)emergencyAt=i;
    if(snapshot[i].value("event")=="StopOK"&&stopAt<0)stopAt=i;
  }
  REQUIRE(emergencyAt>=0&&(stopAt<0||emergencyAt<stopAt),"emergency precedes the delayed zero receipt");
  REQUIRE(waitUntil([&]{return state.soft==2&&!busy&&emergency->isEnabled()&&emergency->text()==QStringLiteral("解除急停");}),"confirmed emergency makes same button offer release");
  const int afterEmergency=moves();QTest::qWait(350);
  REQUIRE(moves()==afterEmergency&&!forward->isDown(),"emergency clears real GUI heartbeat");
  QTest::mouseRelease(forward,Qt::LeftButton);
  QTest::mouseClick(emergency,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return state.soft==1&&!busy&&forward->isEnabled()&&emergency->isEnabled()&&emergency->text()==QStringLiteral("急停");}),"second emergency-button click releases through actual SDK bindings");
  REQUIRE(count("SoftEmergencyStop")==2,"toggle sends one trigger and one release");
  REQUIRE(moves()==afterEmergency,"recovery does not resume prior movement");

  QTest::mouseClick(emergency,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return state.soft==2&&!busy&&emergency->isEnabled();}),"another stop can be requested after recovery");
  QTest::mouseClick(emergency,Qt::LeftButton);
  button("stopButton")->click();
  REQUIRE(waitUntil([&]{return !busy&&emergency->isEnabled();}),"Stop during queued recovery cannot strand emergency toggle");
  REQUIRE(moves()==afterEmergency,"cancelling recovery cannot restart motion");
  if(state.soft==2){
    QTest::mouseClick(emergency,Qt::LeftButton);
    REQUIRE(waitUntil([&]{return state.soft==1&&!busy&&emergency->isEnabled();}),"cancelled recovery permits an explicit retry");
  }

  QTest::mousePress(forward,Qt::LeftButton);
  REQUIRE(waitUntil([&]{return moves()>afterEmergency;}),"fresh hold before close starts");
  window.close();
  REQUIRE(waitUntil([&]{return !worker.isRunning()&&!window.isVisible();},2000),"close waits for worker cleanup then closes window");
  REQUIRE(worker.wait(100),"closed worker joins");
  snapshot=events();int lastMove=-1,releaseAt=-1,disconnectAt=-1;
  for(int i=0;i<snapshot.size();++i){
    if(snapshot[i].value("event")=="Move")lastMove=i;
    if(snapshot[i].value("event")=="ReleaseControl")releaseAt=i;
    if(snapshot[i].value("event")=="Disconnect")disconnectAt=i;
  }
  REQUIRE(lastMove>=0&&!nonzero(snapshot[lastMove])&&releaseAt>lastMove&&disconnectAt>releaseAt,
          "close orders final zero, one release, then disconnect");
  REQUIRE(count("ReleaseControl")==1&&count("Disconnect")==1,"close cleanup is not duplicated");
  return 0;
}
