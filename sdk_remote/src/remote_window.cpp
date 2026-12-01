#include "remote_window.hpp"
#include <QAbstractSpinBox>
#include <QApplication>
#include <QButtonGroup>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStyle>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <algorithm>
#include <chrono>

namespace {
double currentStateTime(){
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
QPushButton *button(const QString &text, const char *name) {
  auto *b = new QPushButton(text);
  b->setObjectName(QString::fromLatin1(name));
  b->setAccessibleName(text);
  b->setMinimumHeight(56);
  return b;
}
}

RemoteWindow::RemoteWindow(QWidget *parent) : QMainWindow(parent) {
  setObjectName(QStringLiteral("remoteWindow"));
  setWindowTitle(QStringLiteral("D1 Max 遥控器"));
  resize(900, 860);
  setMinimumSize(720, 680);
  setStyleSheet(QStringLiteral(R"(
    QWidget { background: #ffffff; color: #242424; font-size: 18px; }
    QPushButton { background: #ffffff; border: 1px solid #d9d9d9; border-radius: 7px; padding: 10px; font-size: 20px; }
    QPushButton:enabled:hover { background: #f7f7f7; border-color: #bdbdbd; }
    QPushButton:pressed { background: #eeeeee; border-color: #9d9d9d; }
    QPushButton:focus { border-color: #8c8c8c; }
    QPushButton:disabled { background: #fafafa; color: #a0a0a0; border-color: #e7e7e7; }
    QPushButton[modeChoice="true"] { background: #fafafa; border-color: #dedede; }
    QPushButton[modeChoice="true"]:enabled:hover { background: #f3f3f3; }
    QPushButton[modeChoice="true"]:checked { background: #eeeeee; color: #202020; border: 2px solid #858585; padding: 9px; font-weight: 600; }
    QPushButton[modeChoice="true"]:disabled { background: #fafafa; color: #a0a0a0; border-color: #e7e7e7; }
    QPushButton[reported="true"]:disabled { background: #f0f0f0; color: #858585; border-color: #d8d8d8; }
    QPushButton#stopButton { font-weight: 600; }
    QPushButton#emergencyButton { color: #bb3030; border-color: #e5c2c2; font-size: 22px; font-weight: 600; }
    QPushButton#emergencyButton:enabled:hover { background: #fffafa; border-color: #d89f9f; }
    QPushButton#emergencyButton:pressed { background: #fff1f1; }
    QPushButton#emergencyButton:disabled { background: #fafafa; border-color: #e7e7e7; color: #a0a0a0; }
    QToolButton { background: transparent; border: 0; color: #666666; font-size: 17px; padding: 7px; }
    QToolButton:hover { background: #f5f5f5; color: #242424; border-radius: 4px; }
    QComboBox, QLineEdit, QSpinBox { background: #ffffff; border: 1px solid #d9d9d9; border-radius: 6px; padding: 8px; }
    QComboBox:disabled, QLineEdit:disabled, QSpinBox:disabled { background: #fafafa; color: #a0a0a0; border-color: #e7e7e7; }
    QComboBox QAbstractItemView { background: #ffffff; color: #242424; selection-background-color: #eeeeee; selection-color: #242424; border: 1px solid #d9d9d9; }
    QSlider::groove:horizontal { background: #e8e8e8; height: 4px; border-radius: 2px; }
    QSlider::sub-page:horizontal { background: #777777; border-radius: 2px; }
    QSlider::handle:horizontal { background: #ffffff; border: 1px solid #a0a0a0; width: 16px; margin: -6px 0; border-radius: 8px; }
    QLabel#operationStatus { color: #777777; font-size: 15px; }
    QToolTip { background: #ffffff; color: #242424; border: 1px solid #d9d9d9; padding: 5px; }
  )"));
  buildSettings();
  buildPanel();
  jogTimer_ = new QTimer(this);
  jogTimer_->setTimerType(Qt::PreciseTimer);
  jogTimer_->setInterval(80);
  connect(jogTimer_, &QTimer::timeout, this, [this] {
    if (!activeJog_.isNull() && movementAllowed()) emit jogHeartbeat(activeJog_, activeJogGeneration_);
    else endJog();
  });
  // Grey out controls when the shared SDK state expires, even while idle.
  // This uses the existing command policy; it does not add a new timeout.
  auto *stateTimer=new QTimer(this);
  stateTimer->setInterval(250);
  connect(stateTimer,&QTimer::timeout,this,[this]{
    if(!movementAllowed())endJog();
    refreshControls();
  });
  stateTimer->start();
  qApp->installEventFilter(this);
  connect(qApp, &QApplication::focusChanged, this, [this](QWidget *old, QWidget *now) {
    if (old != now && belongsToWindow(old)) endJog();
  });
  refreshControls();
}
RemoteWindow::~RemoteWindow() {
  // QWidget destruction changes focus after the derived QMaps/strings die.
  // Disconnect now, not later in QObject's base destructor.
  if(qApp){
    QObject::disconnect(qApp,nullptr,this,nullptr);
    qApp->removeEventFilter(this);
  }
}

void RemoteWindow::buildPanel() {
  auto *panel = new QWidget(this);
  panel->setObjectName(QStringLiteral("controlPanel"));
  panel->setFocusPolicy(Qt::StrongFocus);
  setCentralWidget(panel);
  auto *layout = new QVBoxLayout(panel);
  layout->setContentsMargins(28, 24, 28, 24);
  layout->setSpacing(14);
  auto *heading = new QHBoxLayout;
  auto *title = new QLabel(QStringLiteral("D1 Max"));
  title->setObjectName(QStringLiteral("panelTitle"));
  title->setStyleSheet(QStringLiteral("font-size: 25px; font-weight: 600; color: #242424;"));
  auto *settings = new QToolButton;
  settings->setObjectName(QStringLiteral("settingsButton"));
  settings->setText(QStringLiteral("设置"));
  heading->addWidget(title);heading->addStretch();heading->addWidget(settings);
  layout->addLayout(heading);
  connect(settings, &QToolButton::clicked, this, [this] {
    endJog();settings_->show();settings_->raise();settings_->activateWindow();
  });

  auto *connection = new QGridLayout;
  connection->setObjectName(QStringLiteral("connectionControls"));
  connect_ = button(QStringLiteral("连接机器狗"), "connectButton");
  disconnect_ = button(QStringLiteral("断开连接"), "disconnectButton");
  take_ = button(QStringLiteral("接管控制"), "takeControlButton");
  release_ = button(QStringLiteral("释放控制"), "releaseControlButton");
  connection->addWidget(connect_,0,0);connection->addWidget(disconnect_,0,0);
  connection->addWidget(take_,0,1);connection->addWidget(release_,0,1);
  connection->setColumnStretch(0,1);connection->setColumnStretch(1,1);
  connection->setSpacing(10);layout->addLayout(connection);
  connect(connect_, &QPushButton::clicked, this, [this] {
    const auto host=host_->text().trimmed();
    if(!sharedBackend_&&host.isEmpty()){notice_=QStringLiteral("请在设置中填写 IP");refreshStatus();return;}
    notice_.clear();endJog(true);emit connectRequested(host,port_->value());centralWidget()->setFocus();
  });
  connect(disconnect_, &QPushButton::clicked, this, [this] {notice_.clear();endJog(true);emit disconnectRequested();});
  connect(take_, &QPushButton::clicked, this, [this] {notice_.clear();emit takeRequested();});
  connect(release_, &QPushButton::clicked, this, [this] {notice_.clear();endJog(true);emit releaseRequested();});

  auto *modes=new QHBoxLayout;
  modes->setSpacing(12);
  modeGroup_=new QButtonGroup(this);modeGroup_->setExclusive(true);
  const char *modeNames[]={"generalModeButton","inPlaceModeButton","stairModeButton"};
  const char *modeLabels[]={"通用","原地","登阶"};
  for(int i=0;i<3;++i){
    auto *b=button(QString::fromUtf8(modeLabels[i]),modeNames[i]);
    b->setCheckable(true);b->setProperty("modeChoice",true);
    b->setToolTip(QStringLiteral("选择模式，再点击下方起身或切换"));
    modeGroup_->addButton(b,i+1);modes->addWidget(b,1);
    b->setChecked(i+1==selectedMode_);
  }
  connect(modeGroup_,&QButtonGroup::idClicked,this,[this](int mode){
    endJog();selectedMode_=mode;modeDraft_=!state_.present||mode!=state_.mode;refreshControls();
  });
  layout->addLayout(modes);

  auto *postures=new QHBoxLayout;
  postures->setSpacing(12);
  const d1manual::Action actions[]={d1manual::Action::Stand,d1manual::Action::Lie,d1manual::Action::Crawl};
  const char *names[]={"standButton","lieButton","crawlButton"};
  const char *labels[]={"站立","卧倒","匍匐"};
  for(int i=0;i<3;++i){
    auto *b=button(QString::fromUtf8(labels[i]),names[i]);const auto action=int(actions[i]);
    postureButtons_.insert(action,b);postures->addWidget(b,1);
    connect(b,&QPushButton::clicked,this,[this,action]{
      requestPosture(action);
    });
  }
  layout->addLayout(postures);

  auto *movementPanel=new QWidget(panel);
  movementPanel->setObjectName(QStringLiteral("movementPanel"));
  auto *pad=new QGridLayout(movementPanel);
  pad->setContentsMargins(0,0,0,0);
  pad->setSpacing(10);
  struct Jog {char key;const char *name,*text;int row,column;};
  const Jog moves[]={
    {'j',"jogYawLeftButton","↶ 左转",0,0},{'w',"jogForwardButton","↑ 前进",0,1},{'l',"jogYawRightButton","右转 ↷",0,2},
    {'a',"jogLeftButton","← 左移",1,0},{'d',"jogRightButton","右移 →",1,2},{'s',"jogBackwardButton","↓ 后退",2,1}
  };
  for(const auto &move:moves){
    auto *b=button(QString::fromUtf8(move.text),move.name);
    b->setMinimumHeight(90);b->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    b->setFocusPolicy(Qt::NoFocus);
    b->setToolTip(QStringLiteral("按住移动，松开停止 · %1").arg(QChar(move.key).toUpper()));
    const QChar key=QLatin1Char(move.key);jogButtons_.insert(key,b);pad->addWidget(b,move.row,move.column);
    connect(b,&QPushButton::pressed,this,[this,key]{notice_.clear();beginJog(key,true);});
    connect(b,&QPushButton::released,this,[this,key]{if(activeFromMouse_&&activeJog_==key)endJog();});
  }
  stop_=button(QStringLiteral("停止"),"stopButton");stop_->setMinimumHeight(90);
  stop_->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
  stop_->setToolTip(QStringLiteral("Space"));
  pad->addWidget(stop_,1,1);
  for(int i=0;i<3;++i){pad->setColumnStretch(i,1);pad->setRowStretch(i,1);}
  connect(stop_,&QPushButton::clicked,this,[this]{notice_.clear();endJog(true);});
  layout->addWidget(movementPanel,1);

  emergency_=button(QStringLiteral("急停"),"emergencyButton");
  emergency_->setMinimumHeight(70);
  emergency_->setToolTip(QStringLiteral("软件急停 · E"));
  layout->addWidget(emergency_);
  connect(emergency_,&QPushButton::clicked,this,&RemoteWindow::toggleEmergencyStop);

  auto *finishActions=new QHBoxLayout;
  finishActions->setSpacing(12);
  exit_=button(QStringLiteral("退出遥控器"),"exitButton");
  navigation_=button(QStringLiteral("进入导航"),"navigationButton");
  finishActions->addWidget(exit_,1);finishActions->addWidget(navigation_,1);
  layout->addLayout(finishActions);
  connect(exit_,&QPushButton::clicked,this,[this]{close();});
  connect(navigation_,&QPushButton::clicked,this,[this]{
    if(!sharedBackend_||!navigation_->isEnabled()||navigationEntryBusy_)return;
    notice_.clear();
    // Latch before emitting anything: a queued double-click cannot start two
    // handoffs, and no held-key heartbeat can outlive this user action.
    navigationEntryBusy_=true;
    navigationEntryText_=QStringLiteral("正在进入导航…");
    endJog(true);refreshControls();emit navigationRequested();
  });

  auto *footer=new QHBoxLayout;
  operationLabel_=new QLabel;
  operationLabel_->setObjectName(QStringLiteral("operationStatus"));
  operationLabel_->setWordWrap(true);
  footer->addWidget(operationLabel_,1);
  layout->addLayout(footer);
}

void RemoteWindow::buildSettings() {
  settings_=new QDialog(this,Qt::Tool);
  settings_->setObjectName(QStringLiteral("settingsDialog"));
  settings_->setWindowTitle(QStringLiteral("设置"));settings_->setModal(false);
  auto *layout=new QFormLayout(settings_);
  layout->setContentsMargins(18,18,18,18);layout->setSpacing(14);
  host_=new QLineEdit(QStringLiteral("192.168.168.168"));
  host_->setObjectName(QStringLiteral("hostInput"));
  port_=new QSpinBox;port_->setObjectName(QStringLiteral("portInput"));port_->setRange(1,65535);port_->setValue(8081);
  layout->addRow(QStringLiteral("IP"),host_);layout->addRow(QStringLiteral("端口"),port_);
  speed_=new QComboBox;speed_->setObjectName(QStringLiteral("speedCombo"));
  speed_->addItem(QStringLiteral("低速"),1);speed_->addItem(QStringLiteral("中速"),2);speed_->addItem(QStringLiteral("高速"),3);
  speedApply_=button(QStringLiteral("应用"),"applySpeedButton");
  auto *speedRow=new QHBoxLayout;speedRow->addWidget(speed_,1);speedRow->addWidget(speedApply_);
  layout->addRow(QStringLiteral("速度档"),speedRow);
  connect(speedApply_,&QPushButton::clicked,this,[this]{notice_.clear();endJog(true);emit speedRequested(speed_->currentData().toInt());});
  power_=new QSlider(Qt::Horizontal);power_->setObjectName(QStringLiteral("powerSlider"));
  power_->setRange(1,100);power_->setValue(10);
  power_->setToolTip(QStringLiteral("SDK 指令比例，不是 m/s"));
  powerLabel_=new QLabel(QStringLiteral("幅度 10%"));powerLabel_->setObjectName(QStringLiteral("powerValue"));
  layout->addRow(powerLabel_,power_);
  connect(power_,&QSlider::valueChanged,this,[this](int percent){
    endJog();powerLabel_->setText(QStringLiteral("幅度 %1%").arg(percent));emit powerChanged(percent);
  });
  auto *lock=button(QStringLiteral("锁定姿态"),"lockButton");
  postureButtons_.insert(int(d1manual::Action::Lock),lock);
  connect(lock,&QPushButton::clicked,this,[this]{requestPosture(int(d1manual::Action::Lock));});
  layout->addRow(lock);
  auto *done=button(QStringLiteral("完成"),"settingsDoneButton");
  layout->addRow(done);
  connect(done,&QPushButton::clicked,settings_,&QDialog::close);
  connect(settings_,&QDialog::finished,this,[this]{activateWindow();centralWidget()->setFocus();});
}

void RemoteWindow::setConnectionPhase(QString phase,bool connected,bool busy){
  if(connected!=connected_||busy||closing_)endJog();
  phase_=std::move(phase);connected_=connected;phaseBusy_=busy;
  if(!connected_){state_={};emergencyPending_=false;posturePending_=false;postureUnconfirmed_=false;}
  if(sharedBackend_&&!connected_&&sharedEmergencyNotice_.endsWith(QStringLiteral("已发送，等待机器人确认")))
    sharedEmergencyNotice_=sharedEmergencyNotice_.section(QStringLiteral("已发送"),0,0)+QStringLiteral("结果未确认，导航通道已断开");
  refreshControls();
}
void RemoteWindow::setSharedBackend(bool shared){
  endJog();
  sharedBackend_=shared;
  if(!shared){sharedManualSupported_=false;sharedManualOwned_=false;sharedManualPending_=false;}
  refreshSharedLayout();
  refreshControls();
}
void RemoteWindow::refreshSharedLayout(){
  const bool shared=sharedBackend_;
  const bool compact=shared&&!sharedManualSupported_;
  connect_->setText(shared?QStringLiteral("连接导航"):QStringLiteral("连接机器狗"));
  disconnect_->setText(shared?QStringLiteral("断开导航"):QStringLiteral("断开连接"));
  take_->setText(shared?QStringLiteral("手动接管"):QStringLiteral("接管控制"));
  release_->setText(shared?QStringLiteral("交给导航"):QStringLiteral("释放控制"));
  for(auto *button:{connect_,disconnect_,take_,release_})button->setAccessibleName(button->text());
  host_->setToolTip(shared?QStringLiteral("共用导航后台的 SDK 连接"):QString());
  port_->setToolTip(host_->toolTip());
  findChild<QGridLayout*>(QStringLiteral("connectionControls"))->setColumnStretch(1,compact?0:1);
  findChild<QToolButton*>(QStringLiteral("settingsButton"))->setVisible(!compact);
  findChild<QWidget*>(QStringLiteral("movementPanel"))->setVisible(!compact);
  for(auto *button:modeGroup_->buttons())button->setVisible(!compact);
  for(auto *button:postureButtons_)button->setVisible(!compact);
  if(compact)settings_->hide();
  findChild<QLabel*>(QStringLiteral("panelTitle"))->setText(compact?QStringLiteral("导航急停"):QStringLiteral("D1 Max"));
  setWindowTitle(compact?QStringLiteral("D1 Max 导航急停"):shared?QStringLiteral("D1 Max 遥控器 · 导航共享"):QStringLiteral("D1 Max 遥控器"));
  emergency_->setMinimumHeight(compact?120:70);
  emergency_->setSizePolicy(QSizePolicy::Expanding,compact?QSizePolicy::Expanding:QSizePolicy::Preferred);
  if(auto *layout=qobject_cast<QVBoxLayout*>(centralWidget()->layout()))layout->setStretch(layout->indexOf(emergency_),compact?1:0);
  setMinimumSize(compact?QSize(380,260):QSize(720,680));
  resize(compact?QSize(560,360):QSize(900,860));
}
void RemoteWindow::setSharedRecoverySupported(bool supported){
  sharedRecoverySupported_=supported;refreshControls();
}
void RemoteWindow::setSharedManualState(bool supported,bool owned,bool pending,QString phase){
  const bool layoutChanged=sharedManualSupported_!=supported;
  const bool losingManual=sharedManualOwned_&&!owned;
  sharedManualSupported_=supported;sharedManualOwned_=owned;
  sharedManualPending_=pending;sharedManualPhase_=std::move(phase);
  if(losingManual||!supported||pending)endJog();
  if(layoutChanged)refreshSharedLayout();
  refreshControls();
}
void RemoteWindow::setNavigationEntryState(bool busy,QString text){
  navigationEntryBusy_=busy;
  navigationEntryText_=busy?(text.isEmpty()?QStringLiteral("正在进入导航…"):std::move(text)):QString();
  if(busy)endJog();
  else notice_=std::move(text);
  refreshControls();
}
void RemoteWindow::updateRobotState(d1manual::State state){
  state_=state;
  if(state_.present&&state_.mode>=1&&state_.mode<=3&&(!modeDraft_||selectedMode_==state_.mode)){
    selectedMode_=state_.mode;modeDraft_=false;
    modeGroup_->button(selectedMode_)->setChecked(true);
  }
  if(postureUnconfirmed_&&state_.present&&state_.sequence>postureSequence_){
    const auto action=static_cast<d1manual::Action>(requestedPosture_);
    const d1manual::Request target=action==d1manual::Action::Stand
      ?d1manual::Request{d1manual::Action::Mode,requestedMode_}:d1manual::Request{action};
    if(d1manual::matches(target,state_)){postureUnconfirmed_=false;notice_.clear();}
  }
  if(!movementAllowed())endJog();
  refreshControls();
}
void RemoteWindow::setOperationBusy(bool busy){
  operationBusy_=busy;if(busy)endJog();refreshControls();
}
void RemoteWindow::finishEmergencyOperation(bool stopped){
  if(emergencyPending_&&emergencyTarget_==(stopped?2:1)){
    if(sharedBackend_&&hasCurrentState()&&state_.soft==emergencyTarget_&&
       sharedEmergencyNotice_.endsWith(QStringLiteral("已发送，等待机器人确认")))sharedEmergencyNotice_.clear();
    emergencyPending_=false;refreshControls();
  }
}
void RemoteWindow::requestPosture(int posture){
  if(!hasCurrentState()){refreshControls();return;}
  if(posturePending_||!postureButtons_.contains(posture)||!postureButtons_[posture]->isEnabled())return;
  notice_.clear();posturePending_=true;postureUnconfirmed_=false;
  requestedMode_=selectedMode_;requestedPosture_=posture;postureSequence_=state_.sequence;
  endJog(true);refreshControls();emit postureRequested(requestedMode_,posture);
}
void RemoteWindow::finishPostureOperation(int mode,int posture,bool success){
  if(!posturePending_||mode!=requestedMode_||posture!=requestedPosture_)return;
  posturePending_=false;postureUnconfirmed_=!success;
  if(success)notice_.clear();else if(notice_.isEmpty())notice_=QStringLiteral("动作未确认");
  refreshControls();
}
void RemoteWindow::setPower(int percent){
  endJog();const int value=std::clamp(percent,1,100);const QSignalBlocker blocker(power_);
  power_->setValue(value);powerLabel_->setText(QStringLiteral("幅度 %1%").arg(value));
}
void RemoteWindow::cancelJog(){endJog();}
void RemoteWindow::finishJog(quint64 generation){
  // A queued completion from the previous hold cannot release a newer press.
  if(activeJogGeneration_!=0&&generation==activeJogGeneration_)endJog();
}
void RemoteWindow::appendLog(QString line){
  // Keep only actionable feedback on the panel; no rolling log or SDK chatter.
  const auto trimmed=line.trimmed();
  for(const auto*prefix:{"模式 ","待用模式 ","当前状态 |","最近状态（","等待状态 |","实际速度上报：","最近速度上报（"})
    if(trimmed.startsWith(QString::fromUtf8(prefix)))return;
  operationLabel_->setToolTip(line.trimmed());
  const auto emergencyFeedback=trimmed.startsWith(QStringLiteral("解除急停"))?trimmed.mid(2):trimmed;
  if(sharedBackend_&&(emergencyFeedback==QStringLiteral("急停已发送，等待机器人确认")||
      emergencyFeedback.startsWith(QStringLiteral("急停未确认："))||emergencyFeedback.startsWith(QStringLiteral("急停发送失败："))||
      emergencyFeedback.startsWith(QStringLiteral("急停结果未确认，")))){
    // A write/submit result is separate from the robot's reported soft stop.
    // Only this transaction's confirmed completion retires its waiting text.
    sharedEmergencyNotice_=trimmed;
    refreshStatus();return;
  }
  for(const auto *word:{"失败","未确认","故障","未持有","正在控制","不支持","超时","未重复","未接收"}){
    if(line.contains(QString::fromUtf8(word))){notice_=line.trimmed().section(QChar(0x3002),0,0);refreshStatus();break;}
  }
}
bool RemoteWindow::movementAllowed()const{
  return (!sharedBackend_||(sharedManualSupported_&&sharedManualOwned_&&!sharedManualPending_))&&
    hasCurrentState()&&!phaseBusy_&&!operationBusy_&&!posturePending_&&!closing_&&!navigationEntryBusy_&&
    d1manual::movementDeny(state_,currentStateTime()).empty();
}
bool RemoteWindow::hasCurrentState()const{
  return connected_&&state_.connected&&d1manual::fresh(state_,currentStateTime());
}
bool RemoteWindow::sharedRecoveryReady()const{
  // Shared software-stop release grants no movement/ownership. Use the
  // monitor's original-state freshness contract, not standalone TakeControl.
  return sharedRecoverySupported_&&hasCurrentState()&&
    currentStateTime()-state_.received<=2.5&&state_.hardware==1;
}
void RemoteWindow::refreshControls(){
  const bool busy=phaseBusy_||operationBusy_||posturePending_||closing_||navigationEntryBusy_||(sharedBackend_&&sharedManualPending_);
  const bool ready=connected_&&!busy;
  const bool owned=ready&&hasCurrentState()&&state_.owned&&state_.source==2&&(!sharedBackend_||sharedManualOwned_);
  const bool safe=owned&&!state_.fatal&&state_.soft!=2&&state_.hardware!=2&&state_.motion!=1;
  host_->setEnabled(!sharedBackend_&&!connected_&&!busy);port_->setEnabled(!sharedBackend_&&!connected_&&!busy);
  // Never show then hide shared-only hidden controls during every telemetry
  // refresh: that invalidates/reflows the live emergency panel repeatedly.
  connect_->setVisible(!sharedBackend_&&!connected_&&!phaseBusy_);
  disconnect_->setVisible(!sharedBackend_&&(connected_||phaseBusy_));
  connect_->setEnabled(!connected_&&!busy);disconnect_->setEnabled(!closing_);
  exit_->setEnabled(!closing_);
  navigation_->setVisible(sharedBackend_&&sharedManualSupported_);
  navigation_->setEnabled(sharedBackend_&&sharedManualSupported_&&ready);
  navigation_->setText(navigationEntryBusy_?QStringLiteral("正在进入导航…"):QStringLiteral("进入导航"));
  navigation_->setAccessibleName(navigation_->text());
  if(sharedBackend_&&!sharedManualSupported_){
    connect_->hide();disconnect_->hide();
    take_->hide();release_->hide();take_->setEnabled(false);release_->setEnabled(false);
    stop_->setEnabled(false);speedApply_->setEnabled(false);
    for(auto *button:modeGroup_->buttons())button->setEnabled(false);
    for(auto *button:postureButtons_)button->setEnabled(false);
    for(auto *button:jogButtons_)button->setEnabled(false);
    // A stale stopped report must never silently turn this into an ON toggle.
    const bool recovery=state_.present&&state_.soft==2;
    const auto text=recovery?QStringLiteral("解除急停"):QStringLiteral("急停");
    emergency_->setText(text);emergency_->setAccessibleName(text);
    emergency_->setToolTip(recovery?QStringLiteral("仅解除软件急停，不恢复旧任务或速度；E 仍为急停"):QStringLiteral("触发软件急停 · E"));
    emergency_->setEnabled(connected_&&state_.connected&&!closing_&&!emergencyPending_&&
      (!recovery||(!busy&&sharedRecoveryReady())));
    refreshStatus();return;
  }
  const bool controlOwned=sharedBackend_?sharedManualOwned_:state_.owned;
  take_->setVisible(sharedBackend_||!controlOwned);release_->setVisible(!sharedBackend_&&controlOwned);
  if(sharedBackend_){
    take_->setText(controlOwned?QStringLiteral("手动控制中"):QStringLiteral("手动接管"));
    take_->setAccessibleName(take_->text());
  }
  take_->setEnabled(ready&&hasCurrentState()&&!controlOwned&&state_.source!=1);
  take_->setToolTip(state_.source==1?QStringLiteral("APP 正在控制"):QString());
  release_->setEnabled(!sharedBackend_&&connected_&&!phaseBusy_&&!closing_&&controlOwned);
  const bool recovery=connected_&&state_.present&&state_.soft==2;
  const QString emergencyText=recovery?QStringLiteral("解除急停"):QStringLiteral("急停");
  emergency_->setText(emergencyText);emergency_->setAccessibleName(emergencyText);
  emergency_->setToolTip(recovery?QStringLiteral("解除软件急停"):QStringLiteral("软件急停 · E"));
  emergency_->setEnabled(connected_&&!closing_&&!emergencyPending_&&
    (!recovery||(sharedBackend_?(!busy&&sharedRecoveryReady()):(owned&&state_.hardware!=2))));
  stop_->setEnabled(connected_&&!closing_&&!mayClose_&&(!sharedBackend_||controlOwned));
  const bool reported=connected_&&state_.present;
  const auto standAction=int(d1manual::Action::Stand);
  for(auto it=postureButtons_.begin();it!=postureButtons_.end();++it){
    const auto action=static_cast<d1manual::Action>(it.key());
    const bool current=reported&&d1manual::matches({action},state_);
    const bool unchanged=action==d1manual::Action::Stand?current&&selectedMode_==state_.mode:current;
    it.value()->setEnabled(safe&&!unchanged);
    if(it.value()->property("reported").toBool()!=current){
      it.value()->setProperty("reported",current);
      it.value()->style()->unpolish(it.value());it.value()->style()->polish(it.value());it.value()->update();
    }
  }
  auto *stand=postureButtons_[standAction];
  QString standText;
  if(state_.motion==1)standText=QStringLiteral("起身中…");
  else if(posturePending_&&requestedPosture_==standAction)standText=QStringLiteral("正在起身…");
  else if(reported&&d1manual::matches({d1manual::Action::Stand},state_))
    standText=selectedMode_==state_.mode?QStringLiteral("已站立")
      :QStringLiteral("切换 · %1").arg(QString::fromStdString(d1manual::modeName(selectedMode_)));
  else standText=QStringLiteral("起身 · %1").arg(QString::fromStdString(d1manual::modeName(selectedMode_)));
  stand->setText(standText);stand->setAccessibleName(standText);
  for(const auto action:{d1manual::Action::Lie,d1manual::Action::Crawl}){
    auto *b=postureButtons_[int(action)];
    const auto name=action==d1manual::Action::Lie?QStringLiteral("卧倒"):QStringLiteral("匍匐");
    const QString text=(reported&&d1manual::matches({action},state_)?QStringLiteral("已"):QString())+name;
    b->setText(text);b->setAccessibleName(text);
  }
  speedApply_->setEnabled(safe);
  for(auto *b:jogButtons_)b->setEnabled(movementAllowed());
  const bool editing=!busy&&state_.motion!=1&&(!sharedBackend_||controlOwned);
  for(auto *b:modeGroup_->buttons())b->setEnabled(editing);
  speed_->setEnabled(editing);power_->setEnabled(editing);
  refreshStatus();
}
void RemoteWindow::refreshStatus(){
  if(sharedBackend_&&!sharedManualSupported_){
    QString text=closing_?QStringLiteral("正在关闭"):phaseBusy_?phase_:connected_?QStringLiteral("导航后台已连接"):QStringLiteral("未连接导航");
    if(hasCurrentState()&&state_.soft==2)text+=QStringLiteral(" · 急停已触发");
    else if(connected_&&state_.present&&state_.soft==2)text+=QStringLiteral(" · 急停状态未确认（最近回报已触发）");
    else if(connected_&&!state_.connected)text+=QStringLiteral(" · SDK 未连接");
    if(emergencyPending_)text+=emergencyTarget_==1?QStringLiteral(" · 已提交解除急停，等待机器人状态"):QStringLiteral(" · 已提交急停，等待机器人状态");
    else if(hasCurrentState()&&state_.soft==2&&!sharedRecoverySupported_)text+=QStringLiteral(" · 导航后台不支持解除急停");
    else if(hasCurrentState()&&state_.hardware==2)text+=QStringLiteral(" · 硬件急停仍触发");
    if(!notice_.isEmpty())text+=QStringLiteral("\n")+notice_;
    if(!sharedEmergencyNotice_.isEmpty())text+=QStringLiteral("\n")+sharedEmergencyNotice_;
    operationLabel_->setText(text);return;
  }
  QString actual,operation;
  if(connected_&&state_.present){
    const QString posture=state_.motion>=5&&state_.motion<=7?QStringLiteral("站立")
      :QString::fromStdString(d1manual::motionName(state_.motion));
    actual=(hasCurrentState()?QStringLiteral("当前：%1 · %2"):QStringLiteral("最近状态：%1 · %2"))
      .arg(posture,QString::fromStdString(d1manual::modeName(state_.mode)));
    if(state_.head_direction!=0)
      actual+=QStringLiteral(" · ")+QString::fromStdString(d1manual::headDirectionName(state_.head_direction));
  }
  if(closing_)operation=QStringLiteral("正在关闭");
  else if(connected_&&state_.hardware==2)operation=QStringLiteral("硬件急停");
  else if(connected_&&state_.soft==2)operation=QStringLiteral("软件急停已触发");
  else if(connected_&&state_.fatal)operation=QStringLiteral("机器人故障");
  else if(navigationEntryBusy_)operation=navigationEntryText_;
  else if(phaseBusy_)operation=phase_;
  else if(posturePending_){
    switch(static_cast<d1manual::Action>(requestedPosture_)){
      case d1manual::Action::Stand:operation=QStringLiteral("正在起身 · %1").arg(QString::fromStdString(d1manual::modeName(requestedMode_)));break;
      case d1manual::Action::Lie:operation=QStringLiteral("正在卧倒");break;
      case d1manual::Action::Crawl:operation=QStringLiteral("正在匍匐");break;
      case d1manual::Action::Lock:operation=QStringLiteral("正在锁定");break;
      default:break;
    }
  }
  else if(!notice_.isEmpty())operation=notice_;
  else if(operationBusy_)operation=QStringLiteral("操作中…");
  else if(!connected_)operation=sharedBackend_?QStringLiteral("未连接导航"):QStringLiteral("未连接");
  else if(!hasCurrentState())operation=QStringLiteral("等待状态");
  else if(sharedBackend_&&sharedManualPending_)operation=QStringLiteral("正在切换控制");
  else if(sharedBackend_&&!sharedManualOwned_)operation=sharedManualPhase_==QStringLiteral("navigation")?QStringLiteral("导航控制"):QStringLiteral("导航待命 · 可手动接管");
  else if(!state_.owned)operation=QStringLiteral("待接管");
  else if(!activeJog_.isNull()){
    switch(activeJog_.toLatin1()){
      case 'w':operation=QStringLiteral("前进");break;
      case 's':operation=QStringLiteral("后退");break;
      case 'a':operation=QStringLiteral("左移");break;
      case 'd':operation=QStringLiteral("右移");break;
      case 'j':operation=QStringLiteral("左转");break;
      case 'l':operation=QStringLiteral("右转");break;
    }
  }
  if(sharedBackend_&&operation.isEmpty()&&sharedManualOwned_)operation=QStringLiteral("手动控制");
  QString text=actual.isEmpty()?operation:actual+(operation.isEmpty()?QString():QStringLiteral(" · ")+operation);
  if(hasCurrentState()&&state_.actual_speed_present)
    text+=QStringLiteral("\n反馈：前后 %1 · 横移 %2 m/s · 转向 %3 rad/s")
      .arg(state_.actual_forward,0,'f',2).arg(state_.actual_lateral,0,'f',2).arg(state_.actual_yaw,0,'f',2);
  operationLabel_->setText(text);
}

void RemoteWindow::beginJog(QChar key, bool fromMouse) {
  key = key.toLower();
  if (!movementAllowed() || !jogButtons_.contains(key)) return;
  // Replacement is one latest held intent, not Stop followed by a second task.
  // A genuine release still sends zero; its completion is generation tagged.
  for(auto *b:jogButtons_)b->setDown(false);
  activeJog_ = key;
  activeJogGeneration_ = ++nextJogGeneration_;
  activeFromMouse_ = fromMouse;
  jogButtons_.value(key)->setDown(true);
  jogTimer_->start();
  refreshStatus();
  emit jogRequested(key, activeJogGeneration_);
}

void RemoteWindow::endJog(bool force) {
  const bool wasActive = !activeJog_.isNull();
  const quint64 releasedGeneration = activeJogGeneration_;
  activeJog_ = {};
  activeJogGeneration_ = 0;
  activeFromMouse_ = false;
  if (jogTimer_) jogTimer_->stop();
  for (auto *b : jogButtons_) b->setDown(false);
  if (wasActive || force) emit jogReleased(force?0:releasedGeneration);
  refreshStatus();
}

void RemoteWindow::toggleEmergencyStop() {
  if(!connected_||closing_||emergencyPending_)return;
  if(state_.present&&state_.soft==2){
    if(phaseBusy_||operationBusy_||posturePending_||!hasCurrentState()||state_.hardware==2)return;
    if(sharedBackend_?!sharedRecoveryReady():(!state_.owned||state_.source!=2))return;
    if(sharedBackend_)sharedEmergencyNotice_.clear();
    notice_.clear();emergencyPending_=true;emergencyTarget_=1;
    endJog(true);refreshControls();emit recoverRequested();
  }else emergencyStop();
}

void RemoteWindow::emergencyStop() {
  // E always requests a stop, even while the button is awaiting a recovery.
  endJog(true);
  if (connected_&&!closing_){
    if(sharedBackend_)sharedEmergencyNotice_.clear();else notice_.clear();
    emergencyPending_=true;emergencyTarget_=2;
    refreshControls();emit emergencyRequested();
  }
}

bool RemoteWindow::belongsToWindow(QWidget *widget) const {
  return widget && (widget == this || isAncestorOf(widget));
}

bool RemoteWindow::acceptsKeyboard() const {
  if (!isActiveWindow() || closing_) return false;
  QWidget *focus = QApplication::focusWidget();
  if (focus && focus->window() != this) return false;
  if (focus && !belongsToWindow(focus)) return false;
  for (QWidget *widget = focus; widget && widget != this; widget = widget->parentWidget()) {
    if (qobject_cast<QLineEdit *>(widget) || qobject_cast<QAbstractSpinBox *>(widget) || qobject_cast<QComboBox *>(widget) || qobject_cast<QSlider *>(widget)) return false;
  }
  return true;
}

bool RemoteWindow::eventFilter(QObject *watched, QEvent *event) {
  auto *widget = qobject_cast<QWidget *>(watched);
  if (event->type() == QEvent::ApplicationDeactivate || (event->type() == QEvent::WindowDeactivate && belongsToWindow(widget)) || (event->type() == QEvent::FocusOut && belongsToWindow(widget))) endJog();
  if (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease) {
    auto *keyEvent = static_cast<QKeyEvent *>(event);
    const QChar key = QChar(keyEvent->key()).toLower();
    const bool movement = jogButtons_.contains(key);
    const bool press = event->type() == QEvent::KeyPress;
    if (!press && movement && !activeFromMouse_ && key == activeJog_) {
      if (!keyEvent->isAutoRepeat()) endJog();
      return true;
    }
    if (!acceptsKeyboard() || !belongsToWindow(widget)) return QMainWindow::eventFilter(watched, event);
    const bool stop = keyEvent->key() == Qt::Key_Space;
    const bool emergency = keyEvent->key() == Qt::Key_E;
    if (movement || stop || emergency) {
      if (!keyEvent->isAutoRepeat() && press && keyEvent->modifiers() == Qt::NoModifier) {
        if (stop) endJog(true);
        else if (emergency) emergencyStop();
        else beginJog(key, false);
      }
      return true;
    }
  }
  if (event->type() == QEvent::MouseButtonRelease && activeFromMouse_) endJog();
  return QMainWindow::eventFilter(watched, event);
}

void RemoteWindow::closeEvent(QCloseEvent *event) {
  if (mayClose_) { event->accept(); return; }
  event->ignore();
  if (closing_) return;
  closing_ = true;
  endJog(true);
  refreshControls();
  emit closeRequested();
}

void RemoteWindow::finishClose() {
  endJog();
  mayClose_ = true;
  close();
}
