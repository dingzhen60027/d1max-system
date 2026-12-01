#include "remote_gui_controller.hpp"
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QSignalBlocker>
#include <QUuid>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <chrono>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace {
double stateTime() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
QString emergencyName(bool stopped) {
  return stopped ? QStringLiteral("急停") : QStringLiteral("解除急停");
}
bool unsignedString(const QJsonValue &value, quint64 &number) {
  if (!value.isString()) return false;
  const auto text = value.toString();
  if (text.isEmpty() || text.size() > 20) return false;
  for (const auto c : text) if (c < QLatin1Char('0') || c > QLatin1Char('9')) return false;
  bool ok = false; number = text.toULongLong(&ok); return ok;
}
bool decodeState(const QJsonObject &object, d1manual::State &state) {
  for (const auto *name : {"present", "connected", "owned", "fatal", "actual_speed_present"})
    if (!object.value(QLatin1String(name)).isBool()) return false;
  for (const auto *name : {"mode", "motion", "source", "speed", "soft", "hardware", "head_direction", "robot_mode"}) {
    const auto v = object.value(QLatin1String(name));
    if (!v.isDouble() || !std::isfinite(v.toDouble()) || v.toDouble() != v.toInt(-9999)) return false;
  }
  for (const auto *name : {"received", "actual_forward", "actual_lateral", "actual_yaw"})
    if (!object.value(QLatin1String(name)).isDouble() || !std::isfinite(object.value(QLatin1String(name)).toDouble())) return false;
  quint64 sequence = 0, loss = 0;
  if (!unsignedString(object.value("sequence"), sequence) || !unsignedString(object.value("loss_sequence"), loss)) return false;
  state.present = object.value("present").toBool(); state.connected = object.value("connected").toBool();
  state.owned = object.value("owned").toBool(); state.fatal = object.value("fatal").toBool();
  state.mode = object.value("mode").toInt(); state.motion = object.value("motion").toInt();
  state.source = object.value("source").toInt(); state.speed = object.value("speed").toInt();
  state.soft = object.value("soft").toInt(); state.hardware = object.value("hardware").toInt();
  state.head_direction = object.value("head_direction").toInt(); state.robot_mode = object.value("robot_mode").toInt();
  state.actual_speed_present = object.value("actual_speed_present").toBool();
  state.actual_forward = object.value("actual_forward").toDouble(); state.actual_lateral = object.value("actual_lateral").toDouble();
  state.actual_yaw = object.value("actual_yaw").toDouble(); state.sequence = sequence; state.loss_sequence = loss;
  // Both processes use this machine's steady clock. Socket traffic must never
  // refresh the age of the underlying, approximately 1 Hz RobotState report.
  state.received = object.value("received").toDouble(); return state.received >= 0;
}
}

QString RemoteBackend::defaultEndpoint() { return QStringLiteral("/run/user/%1/d1max-sdk-manual.sock").arg(::getuid()); }
QString RemoteBackend::defaultSessionLock() { return QStringLiteral("/run/user/%1/d1max-sdk-monitor.lock").arg(::getuid()); }

RemoteBackend::RemoteBackend(QString endpoint, QString sessionLock, QObject *parent)
    : QObject(parent), endpoint_(std::move(endpoint)), sessionLock_(std::move(sessionLock)),
      client_(QUuid::createUuid().toString(QUuid::WithoutBraces)) {
  retry_.setInterval(500);
  handshake_.setSingleShot(true); handshake_.setInterval(2000);
  closeDeadline_.setSingleShot(true); closeDeadline_.setInterval(750);
  commandDeadline_.setInterval(100);
  connect(&retry_, &QTimer::timeout, this, &RemoteBackend::connectShared);
  connect(&handshake_, &QTimer::timeout, this, [this] { dropShared(QStringLiteral("导航连接未确认，等待后台")); });
  connect(&closeDeadline_, &QTimer::timeout, this, &RemoteBackend::completeClose);
  connect(&commandDeadline_, &QTimer::timeout, this, [this] {
    bool expired = false;
    for(auto it=pending_.begin();it!=pending_.end();){
      if(!it->deadline.hasExpired()){++it;continue;}
      if(it->op=="emergency") {
        if(!closing_)emit logLine(emergencyName(it->stopped)+QStringLiteral("结果未确认，导航后台响应超时"));
        emit emergencyOperationFinished(it->stopped);
      }else{
        if(!closing_)emit logLine(QStringLiteral("操作结果未确认：导航后台响应超时"));
        finishPending(*it,false);
      }
      it=pending_.erase(it);expired=true;
    }
    if(pending_.isEmpty())commandDeadline_.stop();
    if(expired)emit operationBusy(sharedBusy());
  });
  connect(&socket_, &QLocalSocket::connected, this, [this] {
    input_.clear();
    write({{"type", "hello"}, {"version", 1}, {"client", client_}});
    handshake_.start();
  });
  connect(&socket_, &QLocalSocket::readyRead, this, &RemoteBackend::readShared);
  connect(&socket_, &QLocalSocket::disconnected, this, [this] { dropShared(QStringLiteral("导航连接已断开")); });
  connect(&socket_, &QLocalSocket::errorOccurred, this,
          [this](QLocalSocket::LocalSocketError) { dropShared(QStringLiteral("等待导航后台连接")); });
}
RemoteBackend::~RemoteBackend() {
  retry_.stop(); handshake_.stop(); closeDeadline_.stop(); commandDeadline_.stop();
  disconnect(&socket_, nullptr, this, nullptr); socket_.abort();
  if (worker_) { worker_->shutdown(); worker_->wait(); }
}
void RemoteBackend::selectMode(Mode mode) {
  mode_ = mode; emit sharedModeChanged(mode == Mode::Shared);
}
bool RemoteBackend::sdkUnavailableForStandalone() const {
  const auto path = QFile::encodeName(sessionLock_);
  const int fd = ::open(path.constData(), O_RDWR | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) return errno != ENOENT;
  const bool unavailable = ::flock(fd, LOCK_EX | LOCK_NB) != 0;
  ::close(fd); return unavailable;
}
void RemoteBackend::start(bool preferShared) {
  // A leftover pathname is not an active SDK owner. The common lease is the
  // authority for ordinary auto selection; explicit shared launches stay IPC.
  if (preferShared || sdkUnavailableForStandalone()) attachShared();
}
void RemoteBackend::attachShared() {
  if (closing_) return;
  if (mode_ == Mode::Standalone && (standaloneConnected_ || standaloneBusy_)) {
    emit logLine(QStringLiteral("独立 SDK 连接正在使用，请先断开，再连接导航")); return;
  }
  selectMode(Mode::Shared); wantShared_ = true;
  if (ready_) return;
  emit connectionPhase(QStringLiteral("等待导航后台"), false, true);
  retry_.start(); connectShared();
}
void RemoteBackend::connectShared() {
  if (!wantShared_ || closing_ || ready_ || socket_.state() != QLocalSocket::UnconnectedState) return;
  socket_.connectToServer(endpoint_);
  handshake_.start();
}
void RemoteBackend::createStandalone() {
  if (worker_) return;
  worker_ = std::make_unique<RemoteWorker>();
  connect(worker_.get(), &RemoteWorker::connectionPhase, this, [this](QString phase, bool connected, bool busy) {
    standaloneConnected_ = connected; standaloneBusy_ = busy;
    if (mode_ == Mode::Standalone) emit connectionPhase(phase, connected, busy);
  });
  connect(worker_.get(), &RemoteWorker::robotState, this, [this](d1manual::State state) { if (mode_ == Mode::Standalone) emit robotState(state); });
  connect(worker_.get(), &RemoteWorker::logLine, this, [this](QString line) { if (mode_ == Mode::Standalone) emit logLine(line); });
  connect(worker_.get(), &RemoteWorker::operationBusy, this, [this](bool busy) { if (mode_ == Mode::Standalone) emit operationBusy(busy); });
  connect(worker_.get(), &RemoteWorker::emergencyOperationFinished, this, [this](bool stopped) { if (mode_ == Mode::Standalone) emit emergencyOperationFinished(stopped); });
  connect(worker_.get(), &RemoteWorker::postureOperationFinished, this, [this](int mode, int action, bool ok) { if (mode_ == Mode::Standalone) emit postureOperationFinished(mode, action, ok); });
  connect(worker_.get(), &RemoteWorker::jogFinished, this, [this](quint64 generation) { if (mode_ == Mode::Standalone) emit jogFinished(generation); });
  connect(worker_.get(), &QThread::finished, this, [this] { if (closing_ && mode_ == Mode::Standalone) completeClose(); });
  worker_->setPower(percent_); worker_->start();
}
void RemoteBackend::connectTo(QString host, int port) {
  if (closing_ || standaloneConnected_ || standaloneBusy_) return;
  if (mode_ == Mode::Shared || sdkUnavailableForStandalone()) { attachShared(); return; }
  selectMode(Mode::Standalone); createStandalone(); standaloneBusy_ = true; worker_->connectTo(std::move(host), port);
}
bool RemoteBackend::sharedReady() const { return mode_ == Mode::Shared && ready_ && socket_.state() == QLocalSocket::ConnectedState; }
bool RemoteBackend::manualReady() const {
  return sharedReady()&&manualSupported_&&manualOwned_&&!manualPending_&&!manualYielding_&&!manualLease_.isEmpty();
}
bool RemoteBackend::sharedBusy() const {
  return (recoverySupported_&&sharedEmergencyPending_)||manualPending_||
    std::any_of(pending_.cbegin(),pending_.cend(),[](const Pending&p){return p.blocksControls;});
}
bool RemoteBackend::write(const QJsonObject &message) {
  if (socket_.state() != QLocalSocket::ConnectedState || socket_.bytesToWrite() > 65536) return false;
  const auto line = QJsonDocument(message).toJson(QJsonDocument::Compact) + '\n';
  return socket_.write(line) == line.size();
}
bool RemoteBackend::command(QString op, QJsonObject fields, bool busy) {
  const bool manual=op!="emergency"&&op!="detach";
  if(manual&&!manualSupported_)return false;
  if(manual&&op!="manual_take"&&!manualReady())return false;
  if(manual&&op=="manual_take"&&(manualOwned_||manualPending_))return false;
  if(manual&&op!="manual_take")fields.insert("lease",manualLease_);
  if (op == "emergency" && !emergencySupported_) { emit logLine(QStringLiteral("导航后台急停接口不可用")); return false; }
  if (!sharedReady()) return false;
  const auto id = QString::number(++request_);
  fields.insert("type", "command"); fields.insert("version", 1); fields.insert("request", id);
  fields.insert("sdk_session", sdkSession_); fields.insert("op", op);
  const auto sentAt=stateTime();
  if (!write(fields)) { dropShared(QStringLiteral("导航遥控通道不可用，连接已关闭")); return false; }
  if (busy||manual) {
    // Motion commands carry generations and only the newest result per kind
    // matters. Keep the GUI's mailbox bounded if IPC replies are delayed.
    if(!busy)for(auto it=pending_.begin();it!=pending_.end();){
      if(it->op==op)it=pending_.erase(it);else ++it;
    }
    Pending pending{op,QDeadlineTimer(busy?12000:1500),fields.value("on").toBool(true),false,sharedState_,sentAt};
    if(op=="emergency")pending.deadline=QDeadlineTimer(6000);
    pending.blocksControls=busy;pending.mode=fields.value("mode").toInt();pending.action=fields.value("action").toInt();
    pending.generation=fields.value("generation").toString().toULongLong();
    pending_.insert(id,pending);
    commandDeadline_.start();
    if(busy)emit operationBusy(true);
  }
  return true;
}
void RemoteBackend::readShared() {
  input_ += socket_.readAll();
  if (input_.size() > 65536) { dropShared(QStringLiteral("导航消息过大，连接已关闭")); return; }
  for (int newline; (newline = input_.indexOf('\n')) >= 0;) {
    const auto line = input_.left(newline); input_.remove(0, newline + 1);
    QJsonParseError error; const auto document = QJsonDocument::fromJson(line, &error);
    if (error.error != QJsonParseError::NoError || !document.isObject()) { dropShared(QStringLiteral("导航消息无效，连接已关闭")); return; }
    receive(document.object());
    if (!ready_ && socket_.state() != QLocalSocket::ConnectedState) return;
  }
}
void RemoteBackend::receive(const QJsonObject &message) {
  const auto type = message.value("type").toString();
  if (type == "hello") {
    d1manual::State state;
    if (ready_ || message.value("version").toInt() != 1 || !message.value("sdk_session").isString() ||
        message.value("sdk_session").toString().isEmpty() || !message.value("state").isObject() ||
        !decodeState(message.value("state").toObject(), state)) { dropShared(QStringLiteral("导航握手不兼容，等待后台")); return; }
    sdkSession_ = message.value("sdk_session").toString(); ready_ = true;
    emergencySupported_ = !message.contains("capabilities") || message.value("mode") == "emergency_only" ||
      message.value("capabilities").toArray().contains(QStringLiteral("emergency"));
    recoverySupported_ = message.value("capabilities").toArray().contains(QStringLiteral("emergency_release"));
    manualSupported_=message.value("capabilities").toArray().contains(QStringLiteral("manual_control_v1"));
    sharedState_=state;
    updateManual(message);
    updateEmergencyDiagnostics(message.value("state").toObject());
    handshake_.stop(); retry_.stop();
    emit connectionPhase(QStringLiteral("共用导航 SDK"), true, false); emit robotState(state);
    emit logLine(manualSupported_?QStringLiteral("已共用导航 SDK；点击手动接管即可摆位"):QStringLiteral("已连接导航后台；共享窗口仅控制软件急停")); return;
  }
  if (!ready_) { dropShared(QStringLiteral("导航状态先于握手，连接已关闭")); return; }
  // Results may omit sdk_session in schema 1. Any provided session must match.
  if (message.contains("sdk_session") && message.value("sdk_session").toString() != sdkSession_) {
    dropShared(QStringLiteral("导航 SDK 会话已变化，已清除旧请求")); return;
  }
  if (type == "state") {
    d1manual::State state;
    if (!message.contains("sdk_session") || !message.value("state").isObject() || !decodeState(message.value("state").toObject(), state)) {
      dropShared(QStringLiteral("导航状态无效，连接已关闭")); return;
    }
    // Repeated IPC snapshots do not refresh telemetry or reverse a newer
    // reported soft-stop state. Non-present/disconnected reports still clear UI.
    if(state.present&&state.connected&&sharedState_.present&&
       (state.sequence<sharedState_.sequence||state.received<sharedState_.received||
        (state.sequence==sharedState_.sequence&&state.soft!=sharedState_.soft)))return;
    sharedState_=state;updateManual(message);updateEmergencyDiagnostics(message.value("state").toObject());
    emit robotState(state);confirmEmergency();return;
  }
  if (type == "result") {
    const auto id = message.value("request").toString();
    const auto op = message.value("op").toString(); const bool ok = message.value("ok").toBool();
    if (!message.value("ok").isBool()) { dropShared(QStringLiteral("导航操作结果无效，连接已关闭")); return; }
    const auto found = pending_.find(id);
    if (found != pending_.end() && found->op == op) {
      if (op == "emergency") {
        if(found->acknowledged)return;
        const auto reason=message.value("reason").toString();
        const auto name=emergencyName(found->stopped);
        emit logLine(ok?name+QStringLiteral("已发送，等待机器人确认"):
          name+QStringLiteral("未确认：%1").arg(reason.isEmpty()?QStringLiteral("后台未确认请求"):reason));
        if(ok){found->acknowledged=true;confirmEmergency();}
        else{const bool stopped=found->stopped;pending_.erase(found);emit emergencyOperationFinished(stopped);}
      }else{
        const auto completed=*found;pending_.erase(found);
        if(!ok)emit logLine(QStringLiteral("操作未确认：%1").arg(message.value("reason").toString()));
        finishPending(completed,ok);
      }
      if (pending_.isEmpty())commandDeadline_.stop();
      emit operationBusy(sharedBusy());
    }
    // Expired, duplicate or old request IDs cannot replace the feedback of a
    // later explicit click. In particular, never turn a timeout into success.
    if (closing_ && op == "detach") completeClose();
  }
}
void RemoteBackend::updateEmergencyDiagnostics(const QJsonObject &state) {
  emergencyDiagnosticsValid_=state.value("estop_pending").isBool()&&state.value("estop_target_on").isBool();
  sharedEmergencyPending_=state.value("estop_pending").toBool(true);
  sharedEmergencyTargetOn_=state.value("estop_target_on").toBool();
  emit sharedRecoverySupported(recoverySupported_&&emergencyDiagnosticsValid_);
  emit operationBusy(sharedBusy());
}
void RemoteBackend::updateManual(const QJsonObject &message){
  const auto value=message.value("manual").toObject();
  const bool valid=message.value("manual").isObject()&&value.value("owner_client").isString()&&
    value.value("lease").isString()&&value.value("phase").isString()&&value.value("pending").isBool();
  const bool wasOwned=manualOwned_;const auto previousLease=manualLease_;
  manualPending_=manualSupported_&&valid&&value.value("pending").toBool();
  manualPhase_=valid?value.value("phase").toString():QString();
  manualLease_=valid?value.value("lease").toString():QString();
  manualOwned_=manualSupported_&&valid&&manualPhase_=="manual"&&!manualPending_&&
    value.value("owner_client").toString()==client_&&!manualLease_.isEmpty()&&sharedState_.owned;
  if(manualPhase_!="manual")manualYielding_=false;
  if((wasOwned&&!manualOwned_)||previousLease!=manualLease_||manualPending_)clearManualHold();
  emit sharedManualState(manualSupported_,manualOwned_&&!manualYielding_,manualPending_,manualPhase_);
}
void RemoteBackend::clearManualHold(){
  const auto generation=manualGeneration_;manualGeneration_=0;manualKey_={};
  if(generation)emit jogFinished(generation);
}
void RemoteBackend::finishPending(const Pending &pending,bool success){
  if(pending.op=="posture")emit postureOperationFinished(pending.mode,pending.action,success);
  if(!success&&(pending.op=="jog"||pending.op=="heartbeat")&&pending.generation==manualGeneration_)clearManualHold();
  if(!success&&pending.op=="manual_take"){
    manualOwned_=false;clearManualHold();
    emit sharedManualState(manualSupported_,false,manualPending_,manualPhase_);
  }
  if(!success&&pending.op=="manual_release"){
    // A rejected handoff must allow an explicit retry. It does not restore a
    // held direction: only the backend's still-current ownership is shown.
    manualYielding_=false;
    emit sharedManualState(manualSupported_,manualOwned_,manualPending_,manualPhase_);
  }
}
void RemoteBackend::confirmEmergency() {
  for(auto it=pending_.begin();it!=pending_.end();){
    // The shared owner may still be checking subsequent real feedback. Its
    // pending flag only delays completion; it never substitutes for RobotState.
    if(recoverySupported_&&(!emergencyDiagnosticsValid_||sharedEmergencyPending_||
       sharedEmergencyTargetOn_!=it->stopped)){++it;continue;}
    // Shared emergency control is independent of navigation/Move ownership.
    // An emergency retirement may lose that ownership; release must not need
    // a new TakeControl or an unchanged motion-ownership loss sequence.
    if(it->op!="emergency"||!it->acknowledged||!sharedState_.connected||
       !d1manual::fresh(sharedState_,stateTime())||sharedState_.sequence<=it->before.sequence||
       sharedState_.received<it->sentAt||sharedState_.soft!=(it->stopped?2:1)){++it;continue;}
    const bool stopped=it->stopped;it=pending_.erase(it);
    emit emergencyOperationFinished(stopped);
  }
  if(pending_.isEmpty())commandDeadline_.stop();
  emit operationBusy(sharedBusy());
}
void RemoteBackend::failPending() {
  commandDeadline_.stop();
  const auto pending = pending_; pending_.clear();
  for (const auto &value : pending) {
    if (value.op == "emergency") emit emergencyOperationFinished(value.stopped);
    else finishPending(value,false);
  }
  emit operationBusy(false);
}
void RemoteBackend::dropShared(QString reason) {
  const bool hadConnection = ready_ || !pending_.isEmpty();
  QString pendingName;
  for(const auto &value:pending_)if(value.op=="emergency")pendingName=emergencyName(value.stopped);
  ready_ = false; sdkSession_.clear(); input_.clear(); handshake_.stop();
  sharedState_={};recoverySupported_=false;emergencyDiagnosticsValid_=false;emit sharedRecoverySupported(false);
  manualSupported_=false;manualOwned_=false;manualPending_=false;manualYielding_=false;manualLease_.clear();manualPhase_.clear();
  clearManualHold();emit sharedManualState(false,false,false,{});
  // Abort discards QLocalSocket's queued writes. Reconnection only sends hello.
  { const QSignalBlocker blocker(&socket_); socket_.abort(); }
  failPending(); emit robotState(d1manual::State{});
  if(!pendingName.isEmpty()&&!closing_)emit logLine(pendingName+QStringLiteral("结果未确认，导航通道已断开"));
  if (hadConnection && !reason.isEmpty()) emit logLine(reason);
  if (closing_) { completeClose(); return; }
  if (mode_ == Mode::Shared) emit connectionPhase(wantShared_ ? QStringLiteral("等待导航后台") : QStringLiteral("未连接导航"), false, wantShared_);
  if (wantShared_) retry_.start();
}
void RemoteBackend::disconnectRobot() {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->disconnectRobot(); return; }
  wantShared_ = false; retry_.stop(); command("detach");
  dropShared();
}
void RemoteBackend::take() {
  if(mode_==Mode::Standalone){if(worker_)worker_->take();return;}
  manualYielding_=false;command("manual_take",{},true);
}
void RemoteBackend::release() {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->release(); return; }
  clearManualHold();
  if(command("manual_release",{},true)){
    manualYielding_=true;emit sharedManualState(manualSupported_,false,true,QStringLiteral("retiring"));
  }
}
void RemoteBackend::posture(int mode, int action) {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->posture(mode, action); return; }
  if(!command("posture",{{"mode",mode},{"action",action}},true))emit postureOperationFinished(mode,action,false);
}
void RemoteBackend::speed(int level) {
  if(mode_==Mode::Standalone){if(worker_)worker_->speed(level);return;}
  command("speed",{{"level",level}},true);
}
void RemoteBackend::emergency() {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->emergency(); return; }
  clearManualHold();
  // An explicit E/stop supersedes a pending release; never replay either on
  // reconnect. A duplicate ON remains coalesced until actual feedback/timeout.
  if(std::any_of(pending_.cbegin(),pending_.cend(),[](const Pending&value){return value.op=="emergency"&&value.stopped;}))return;
  if(!pending_.isEmpty())failPending();
  if (!command("emergency", {{"on", true}}, true)) {
    emit logLine(QStringLiteral("急停发送失败：导航通道不可用或请求未提交"));
    emit emergencyOperationFinished(true);
  }
}
void RemoteBackend::recover() {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->recover(); return; }
  if(!pending_.isEmpty())return;
  // Match the shared owner's emergency-only contract (2.5 s original state),
  // not the standalone manual-motion recovery/ownership policy.
  const auto now=stateTime();
  const bool fresh=d1manual::fresh(sharedState_,now)&&now-sharedState_.received<=2.5;
  if(!recoverySupported_||!emergencyDiagnosticsValid_||sharedEmergencyPending_||
     !sharedState_.connected||!fresh||sharedState_.soft!=2||sharedState_.hardware!=1){
    emit logLine(QStringLiteral("解除急停未确认：%1").arg(!recoverySupported_?QStringLiteral("导航后台不支持解除"):
      !sharedState_.connected?QStringLiteral("SDK 未连接"):!fresh?QStringLiteral("等待新鲜机器人状态"):
      sharedState_.hardware!=1?QStringLiteral("硬件急停状态未恢复"):QStringLiteral("当前急停状态未确认或后台仍在处理")));
    emit emergencyOperationFinished(false);return;
  }
  if(!command("emergency",{{"on",false}},true)){
    emit logLine(QStringLiteral("解除急停发送失败：导航通道不可用或请求未提交"));
    emit emergencyOperationFinished(false);
  }
}
void RemoteBackend::jog(QChar key, quint64 generation) {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->jog(key, generation); return; }
  key=key.toLower();
  if(!manualReady()||!generation||!d1manual::movementDeny(sharedState_,stateTime()).empty()||
     !d1manual::keyVelocity(key.toLatin1(),float(percent_)/100.f).nonzero()){
    emit jogFinished(generation);return;
  }
  manualKey_=key;manualGeneration_=generation;
  if(!command("jog",{{"key",QString(key)},{"generation",QString::number(generation)},{"percent",percent_}}))clearManualHold();
}
void RemoteBackend::heartbeat(QChar key, quint64 generation) {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->heartbeat(key, generation); return; }
  if(!manualReady()||!generation||generation!=manualGeneration_||key.toLower()!=manualKey_)return;
  if(!command("heartbeat",{{"key",QString(manualKey_)},{"generation",QString::number(generation)},{"percent",percent_}}))clearManualHold();
}
void RemoteBackend::releaseJog(quint64 generation) {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->releaseJog(generation); return; }
  if(generation&&generation!=manualGeneration_)return;
  clearManualHold();command("release_jog",{{"generation",QString::number(generation)}});
}
void RemoteBackend::stopMotion() {
  if (mode_ == Mode::Standalone) { if (worker_) worker_->stopMotion(); return; }
  clearManualHold();command("stop");
}
void RemoteBackend::setPower(int percent) { percent_ = std::clamp(percent, 1, 100); if (worker_) worker_->setPower(percent_); }
void RemoteBackend::shutdown() {
  if (closing_) return;
  closing_ = true; wantShared_ = false; retry_.stop(); handshake_.stop();
  if (worker_) worker_->shutdown();
  if (mode_ == Mode::Standalone && worker_) return;
  if (sharedReady()) { command("detach"); closeDeadline_.start(); }
  else completeClose();
}
void RemoteBackend::completeClose() {
  if (finished_) return;
  finished_ = true; closeDeadline_.stop();
  { const QSignalBlocker blocker(&socket_); socket_.abort(); }
  failPending(); emit finished();
}
bool RemoteBackend::wait(unsigned long milliseconds) { return !worker_ || worker_->wait(milliseconds); }
