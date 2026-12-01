#include "remote_gui_controller.hpp"
#include "remote_window.hpp"
#include "remote_gui_binding.hpp"
#include "remote_gui_instance.hpp"
#include "navigation_entry.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFileInfo>
#include <QFont>
#include <QDebug>
#include <QTimer>
#include <QWindow>
#include <csignal>
#include <memory>

namespace {
volatile std::sig_atomic_t interrupted=0;
void handleSignal(int){interrupted=1;}
}

int main(int argc,char**argv){
  QApplication app(argc,argv);
  QCoreApplication::setApplicationName(QStringLiteral("D1 Max Remote"));
  QCoreApplication::setOrganizationName(QStringLiteral("D1MaxTools"));
  app.setFont(QFont(QStringLiteral("Noto Sans CJK SC"),10));
  QCommandLineParser parser;
  parser.setApplicationDescription(QStringLiteral("D1 Max Qt 遥控器。导航运行时共用后台 SDK，否则独立连接。"));
  parser.addHelpOption();
  QCommandLineOption shot(QStringLiteral("screenshot"),QStringLiteral("保存未连接界面截图后退出"),QStringLiteral("path"));
  QCommandLineOption readyFile(QStringLiteral("ready-file"),QStringLiteral("窗口显示或激活后原子写入就绪文件"),QStringLiteral("path"));
  QCommandLineOption shared(QStringLiteral("shared"),QStringLiteral("打开导航共享遥控器；连接只订阅状态，手动接管后可操作"));
  parser.addOption(shot);parser.addOption(readyFile);parser.addOption(shared);parser.process(app);
  const auto readyPath=parser.value(readyFile);
  if(parser.isSet(readyFile)&&readyPath.isEmpty()){
    qCritical().noquote()<<QStringLiteral("--ready-file 需要非空路径。");return 2;
  }
  std::unique_ptr<RemoteGuiInstance> instance;
  if(!parser.isSet(shot)){
    instance=std::make_unique<RemoteGuiInstance>(RemoteGuiInstance::defaultDirectory());
    const auto result=instance->start(25000,parser.isSet(shared));
    if(result==RemoteGuiInstance::Result::Failed){
      qCritical().noquote()<<instance->errorString();return 1;
    }
    if(result==RemoteGuiInstance::Result::Activated){
      QString error;
      if(!RemoteGuiInstance::writeReadyFile(readyPath,&error)){
        qCritical().noquote()<<QStringLiteral("无法写入就绪文件：%1").arg(error);return 1;
      }
      return 0;
    }
    QObject::connect(&app,&QApplication::aboutToQuit,&app,[&]{instance->shutDown();});
  }
  qRegisterMetaType<d1manual::State>("d1manual::State");
  RemoteWindow window;
  RemoteBackend worker;
  NavigationEntry navigation;
  bindRemote(window,worker);
  navigation.releaseManual=[&worker]{worker.release();};
  navigation.changed=[&window](bool busy,QString text){window.setNavigationEntryState(busy,text);};
  QObject::connect(&window,&RemoteWindow::navigationRequested,&navigation,&NavigationEntry::begin);
  QObject::connect(&window,&RemoteWindow::closeRequested,&navigation,&NavigationEntry::cancel);
  QObject::connect(&worker,&RemoteBackend::sharedModeChanged,&navigation,&NavigationEntry::setShared);
  QObject::connect(&worker,&RemoteBackend::connectionPhase,&navigation,
    [&navigation](QString,bool connected,bool){navigation.setConnected(connected);});
  QObject::connect(&worker,&RemoteBackend::sharedManualState,&navigation,&NavigationEntry::setManual);
  QObject::connect(&worker,&RemoteBackend::robotState,&navigation,&NavigationEntry::setRobotState);
  QObject::connect(&window,&RemoteWindow::emergencyRequested,&navigation,&NavigationEntry::interrupt);
  QObject::connect(&worker,&RemoteBackend::sharedModeChanged,&window,&RemoteWindow::setSharedBackend);
  QObject::connect(&worker,&RemoteBackend::sharedRecoverySupported,&window,&RemoteWindow::setSharedRecoverySupported);
  QObject::connect(&worker,&RemoteBackend::sharedManualState,&window,&RemoteWindow::setSharedManualState);
  QObject::connect(&app,&QApplication::aboutToQuit,&worker,&RemoteBackend::shutdown);
  if(!parser.isSet(shot))worker.start(parser.isSet(shared));
  window.show();
  if(instance){instance->setWindow(&window);instance->setSharedActivation([&worker]{worker.attachShared();});}
  QTimer readyTimer;
  QElapsedTimer readyDeadline;
  if(!readyPath.isEmpty()){
    readyDeadline.start();
    QObject::connect(&readyTimer,&QTimer::timeout,&window,[&]{
      if(window.isVisible()&&window.windowHandle()&&window.windowHandle()->isExposed()){
        readyTimer.stop();
        QString error;
        if(!RemoteGuiInstance::writeReadyFile(readyPath,&error)){
          qCritical().noquote()<<QStringLiteral("无法写入就绪文件：%1").arg(error);app.exit(1);
        }
      }else if(readyDeadline.elapsed()>=5000){
        qCritical().noquote()<<QStringLiteral("窗口未显示，未写入就绪文件。");app.exit(1);
      }
    });
    readyTimer.start(20);
  }
  QObject::connect(&window,&RemoteWindow::closeRequested,&app,[&]{
    readyTimer.stop();
    if(instance)instance->shutDown();
  });
  QTimer signalTimer;
  QObject::connect(&signalTimer,&QTimer::timeout,&window,[&window]{if(interrupted)window.close();});
  for(int signal:{SIGINT,SIGTERM,SIGHUP})std::signal(signal,handleSignal);
  signalTimer.start(100);
  bool screenshotFailed=false;
  if(parser.isSet(shot)){
    QTimer::singleShot(300,&window,[&]{
      const auto path=QFileInfo(parser.value(shot)).absoluteFilePath();
      screenshotFailed=!QDir().mkpath(QFileInfo(path).absolutePath())||!window.grab().save(path);
      window.close();
    });
  }
  const int result=app.exec();worker.shutdown();worker.wait();
  return screenshotFailed?1:result;
}
