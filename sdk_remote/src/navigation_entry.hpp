#pragma once

#include "manual_control_core.hpp"
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkProxy>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPointer>
#include <QTimer>
#include <QUrl>
#include <functional>
#include <cstring>

// Qt can silently resend a buffered POST after a disconnected socket. These
// lifecycle writes are not idempotent: use a non-rewindable upload instead.
class NavigationOneShotUpload final : public QIODevice {
public:
  explicit NavigationOneShotUpload(QByteArray body) : body_(std::move(body)) {open(ReadOnly);}
  bool isSequential() const override {return true;}
  bool reset() override {return false;}
  qint64 bytesAvailable() const override {return body_.size()-offset_+QIODevice::bytesAvailable();}
protected:
  qint64 readData(char *out,qint64 count) override {
    const auto n=qMin(count,qint64(body_.size())-offset_);
    if(n<=0)return -1;
    std::memcpy(out,body_.constData()+offset_,size_t(n));offset_+=n;return n;
  }
  qint64 writeData(const char*,qint64) override {return -1;}
private:
  QByteArray body_;qint64 offset_=0;
};

// UI-only client of the existing Web lifecycle. It never owns a navigation
// task or an SDK, and never calls connect, stop, goal or execution APIs.
class NavigationEntry final : public QObject {
public:
  explicit NavigationEntry(QObject *parent=nullptr,
      QUrl base=QUrl("http://127.0.0.1:8766"), int pollMs=500,
      int requestMs=6500, int totalMs=180000)
      : QObject(parent), base_(std::move(base)), pollMs_(pollMs),
        requestMs_(requestMs), totalMs_(totalMs) {
    network_.setProxy(QNetworkProxy::NoProxy);
    poll_.setSingleShot(true); deadline_.setSingleShot(true);
    connect(&poll_,&QTimer::timeout,this,[this]{request("overview");});
    connect(&deadline_,&QTimer::timeout,this,[this]{
      finish(waitingRelease_?QStringLiteral("手动交还未完成，请重试"):
        QStringLiteral("导航启动尚未确认，请查看 Web 状态"));
    });
  }
  ~NavigationEntry() override { cancel(); }

  std::function<void()> releaseManual;
  std::function<void(bool,QString)> changed;

  void setShared(bool value) {
    shared_=value;
    if(active_&&!shared_)finish(QStringLiteral("共享连接已关闭"));
  }
  void setConnected(bool value) {
    connected_=value;
    if(active_&&!connected_)finish(QStringLiteral("共享连接已断开，请重新进入导航"));
  }
  void setManual(bool supported,bool owned,bool pending,const QString &phase) {
    supported_=supported; owned_=owned; pending_=pending; phase_=phase;
    // The backend emits manual state before RobotState for the same packet.
    // Evaluate only after both have been delivered, never inside that signal.
    QTimer::singleShot(0,this,[this]{advanceHandoff();});
  }
  void setRobotState(const d1manual::State &state) {
    state_=state;
    if(active_&&waitingRelease_&&(!state.present||!state.connected||state.fatal||
        state.soft==2||state.hardware==2))
      finish(QStringLiteral("手动交还已中止，请确认机器人状态"));
  }
  void begin() {
    if(active_)return;
    if(!shared_||!connected_||!supported_) {
      if(changed)changed(false,QStringLiteral("请先连接共享 SDK 后台"));
      return;
    }
    if(pending_||(!owned_&&phase_!="idle"&&phase_!="navigation")) {
      if(changed)changed(false,QStringLiteral("请等待手动操作结束"));
      return;
    }
    active_=true; waitingRelease_=owned_; startSent_=false; viewSent_=false;
    observedStart_=false; runningPurpose_.clear(); lastWriteError_.clear();
    if(changed)changed(true,owned_?QStringLiteral("正在交还手动控制…"):QStringLiteral("正在打开导航…"));
    deadline_.start(owned_?8000:totalMs_);
    if(owned_) {
      if(releaseManual)releaseManual();
      else finish(QStringLiteral("手动交还未接入"));
    } else request("overview");
  }
  void cancel() {
    active_=false; waitingRelease_=false; poll_.stop(); deadline_.stop();
    if(reply_) {
      auto *r=reply_.data(); reply_=nullptr;
      r->disconnect(this);r->abort();r->deleteLater();
    }
  }
  bool busy() const { return active_; }
  void interrupt() { if(active_)finish(QStringLiteral("已取消进入导航")); }

private:
  void advanceHandoff() {
    if(!active_||!waitingRelease_)return;
    if(!shared_||!connected_||!supported_) {
      finish(QStringLiteral("共享连接已断开，请重新进入导航"));return;
    }
    if(!pending_&&!owned_&&(phase_=="idle"||phase_=="navigation")) {
      if(!state_.present||!state_.connected||state_.fatal||state_.soft==2||state_.hardware==2) {
        finish(QStringLiteral("手动交还未确认，请重试"));return;
      }
      waitingRelease_=false;deadline_.start(totalMs_);request("overview");
    }
  }
  void finish(const QString &text) { cancel(); if(changed)changed(false,text); }
  void later() { if(active_)poll_.start(pollMs_); }
  void request(const QString &action) {
    if(!active_||reply_)return;
    QUrl url=base_;url.setPath("/api/navigation-session/"+action);
    QNetworkRequest req(url);
    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,QNetworkRequest::ManualRedirectPolicy);
    req.setHeader(QNetworkRequest::ContentTypeHeader,"application/json");
    req.setTransferTimeout(requestMs_);
    const bool write=action!="overview";
    const QJsonObject body=action=="start"?QJsonObject{{"purpose","execution"}}:QJsonObject{};
    NavigationOneShotUpload *upload=nullptr;
    if(write) {
      const auto bytes=QJsonDocument(body).toJson(QJsonDocument::Compact);
      req.setHeader(QNetworkRequest::ContentLengthHeader,bytes.size());
      req.setAttribute(QNetworkRequest::DoNotBufferUploadDataAttribute,true);
      upload=new NavigationOneShotUpload(bytes);
    }
    auto *r=write?network_.post(req,upload):network_.get(req);
    if(upload)upload->setParent(r);
    reply_=r;
    connect(r,&QNetworkReply::readyRead,this,[this,r]{
      if(r->bytesAvailable()>256*1024)finish(QStringLiteral("导航状态响应过大"));
    });
    connect(r,&QNetworkReply::finished,this,[this,r,action,write]{
      if(reply_!=r)return;
      reply_=nullptr;
      const auto status=r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
      QJsonParseError parse;
      const auto doc=QJsonDocument::fromJson(r->readAll(),&parse);
      const auto transport=r->error();r->deleteLater();
      if(!active_)return;
      const auto data=doc.object();
      if(status<200||status>=300) {
        if(action=="view/global") {
          finish(QStringLiteral("导航已运行，RViz 打开请求未确认，请重试"));return;
        }
        // A lost POST response is not a rejected start. Read actual lifecycle
        // state instead of posting again (also covers a concurrent Web click).
        if(write&&(status==409||status==0)) {
          lastWriteError_=data.value("detail").toString();later();return;
        }
        finish(write?QStringLiteral("导航请求失败：%1").arg(data.value("detail").toString(QStringLiteral("请查看 Web"))):
          QStringLiteral("无法读取导航状态，请确认 Web 已启动"));return;
      }
      if(transport!=QNetworkReply::NoError||parse.error!=QJsonParseError::NoError||!doc.isObject()) {
        if(action=="view/global") {
          finish(QStringLiteral("导航已运行，RViz 打开请求未确认，请重试"));return;
        }
        if(write){later();return;}
        finish(QStringLiteral("导航状态读取失败，请重试"));return;
      }
      if(write){later();return;} // 202 means accepted, not completed.
      inspect(data);
    });
  }
  void inspect(const QJsonObject &s) {
    const auto phase=s.value("phase").toString();
    const auto error=s.value("worker_error").toString();
    if(phase=="preparing"||phase=="starting") {
      observedStart_=true;later();return;
    }
    if(phase=="running") {
      runningPurpose_=s.value("purpose").toString();
      // can_view becomes true again after the existing lifecycle worker
      // completes. During startup it may also be true; reusing the view API
      // coalesces with that worker's single automatic RViz open.
      if(!viewSent_) {
        if(!s.value("can_view").toBool()){later();return;}
        viewSent_=true;request("view/global");return;
      }
      if(!error.isEmpty()){finish(QStringLiteral("打开导航失败：%1").arg(error));return;}
      if(!s.value("can_view").toBool()){later();return;}
      const auto viewError=s.value("view_error").toString();
      if(!viewError.isEmpty()){finish(QStringLiteral("导航已运行，RViz 未打开，请重试"));return;}
      finish(runningPurpose_=="planning_only"?QStringLiteral("导航仅预览，已请求打开 RViz"):
        QStringLiteral("导航已运行，已请求打开 RViz"));return;
    }
    if(phase=="stopped"&&!startSent_&&!observedStart_) {
      startSent_=true;request("start");return;
    }
    // Never retry a failed accepted start, or restart a session the user
    // stopped during this request. Another explicit click can retry later.
    const auto reason=!error.isEmpty()?error:!lastWriteError_.isEmpty()?lastWriteError_:
      s.value("start_blocker").toString(QStringLiteral("请查看 Web 状态"));
    finish(QStringLiteral("导航未启动：%1").arg(reason));
  }
  QUrl base_;
  int pollMs_,requestMs_,totalMs_;
  QNetworkAccessManager network_;
  QPointer<QNetworkReply> reply_;
  QTimer poll_,deadline_;
  d1manual::State state_;
  bool shared_=false,connected_=false,supported_=false,owned_=false,pending_=false;
  bool active_=false,waitingRelease_=false,startSent_=false,viewSent_=false,observedStart_=false;
  QString phase_,runningPurpose_,lastWriteError_;
};
