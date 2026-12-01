#pragma once

#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QLocalServer>
#include <QLocalSocket>
#include <QLockFile>
#include <QPointer>
#include <QSaveFile>
#include <QThread>
#include <QTimer>
#include <QVariant>
#include <QWidget>
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <functional>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>

// Only coordinates the local window. No robot/worker objects are involved.
class RemoteGuiInstance final {
public:
  enum class Result {Primary, Activated, Failed};

  static QString defaultDirectory() {
    // A stable per-user path also works when launchers use different environments.
    return QStringLiteral("/tmp/d1max-remote-%1").arg(::getuid());
  }

  explicit RemoteGuiInstance(QString directory)
      : directory_(std::move(directory)),
        socketPath_(directory_ + QStringLiteral("/instance.sock")),
        lock_(directory_ + QStringLiteral("/instance.lock")) {
    // Never reclaim an old lock merely because the GUI has been open a long time.
    // QLockFile still detects a dead process and removes its stale lock.
    lock_.setStaleLockTime(0);
    server_.setSocketOptions(QLocalServer::UserAccessOption);
    QObject::connect(&server_, &QLocalServer::newConnection, &server_, [this] {
      while (auto *socket = server_.nextPendingConnection()) {
        QObject::connect(socket, &QLocalSocket::disconnected, socket, &QObject::deleteLater);
        QObject::connect(socket, &QLocalSocket::readyRead, socket, [this, socket] {
          receive(socket);
        });
        QTimer::singleShot(3000, socket, [socket] { socket->disconnectFromServer(); });
        receive(socket);
      }
    });
  }

  ~RemoteGuiInstance() {
    // Remove the listening socket before releasing ownership of its pathname.
    server_.close();
  }

  QString errorString() const { return error_; }
  void setWindow(QWidget *window) { window_ = window; }
  void setSharedActivation(std::function<void()> activation) { sharedActivation_ = std::move(activation); }
  void shutDown() { window_.clear(); sharedActivation_ = {}; server_.close(); }

  Result start(int timeoutMs = 25000, bool shared = false) {
    if (!prepareDirectory()) return Result::Failed;
    QElapsedTimer elapsed;
    elapsed.start();
    do {
      if (lock_.tryLock(0)) {
        // Only the lock owner may unlink a stale socket. Concurrent launchers
        // cannot accidentally disconnect a healthy owner's listening socket.
        QLocalServer::removeServer(socketPath_);
        if (server_.listen(socketPath_)) return Result::Primary;
        error_ = QStringLiteral("无法监听本地窗口服务：%1").arg(server_.errorString());
        lock_.unlock();
        return Result::Failed;
      }
      if (lock_.error() != QLockFile::LockFailedError) {
        error_ = QStringLiteral("无法锁定本地窗口服务。");
        return Result::Failed;
      }

      QLocalSocket socket;
      socket.connectToServer(socketPath_);
      int remaining = std::max(1, timeoutMs - int(elapsed.elapsed()));
      if (socket.waitForConnected(std::min(100, remaining))) {
        socket.write(shared ? "activate_shared\n" : "activate\n");
        remaining = std::max(1, timeoutMs - int(elapsed.elapsed()));
        if (socket.bytesToWrite() && !socket.waitForBytesWritten(remaining)) break;
        while (!socket.canReadLine()) {
          remaining = timeoutMs - int(elapsed.elapsed());
          if (remaining <= 0 || !socket.waitForReadyRead(remaining)) break;
        }
        if (socket.readLine() == QByteArrayLiteral("ready\n")) return Result::Activated;
        // A responsive owner that cannot show its window must not be replaced.
        error_ = QStringLiteral("已有窗口未确认显示，请检查桌面上的遥控器。");
        return Result::Failed;
      }
      // The owner may still be constructing its server, or may just have died.
      // Recheck both lock and socket, bounded by the launcher's ready timeout.
      remaining = timeoutMs - int(elapsed.elapsed());
      if (remaining > 0) QThread::msleep(static_cast<unsigned long>(std::min(25, remaining)));
    } while (elapsed.elapsed() < timeoutMs);
    error_ = QStringLiteral("已有遥控器进程未响应，未打开第二个窗口。");
    return Result::Failed;
  }

  static bool writeReadyFile(const QString &path, QString *error = nullptr) {
    if (path.isEmpty()) return true;
    QSaveFile file(path);
    file.setDirectWriteFallback(false);
    if (!file.open(QIODevice::WriteOnly)) {
      if (error) *error = file.errorString();
      return false;
    }
    file.setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
    if (file.write("ready\n", 6) != 6 || !file.commit()) {
      if (error) *error = file.errorString();
      return false;
    }
    return true;
  }

private:
  bool prepareDirectory() {
    const auto path = QFile::encodeName(directory_);
    if (::mkdir(path.constData(), 0700) != 0 && errno != EEXIST) {
      error_ = QStringLiteral("无法创建本地窗口目录：%1").arg(QString::fromLocal8Bit(std::strerror(errno)));
      return false;
    }
    struct stat info {};
    if (::lstat(path.constData(), &info) != 0 || !S_ISDIR(info.st_mode) ||
        info.st_uid != ::getuid() || (info.st_mode & 0077) != 0) {
      error_ = QStringLiteral("本地窗口目录必须是当前用户独占的真实目录：%1").arg(directory_);
      return false;
    }
    return true;
  }

  void receive(QLocalSocket *socket) {
    if (socket->property("handled").toBool()) return;
    if (socket->bytesAvailable() > 64) { socket->abort(); return; }
    if (!socket->canReadLine()) return;
    socket->setProperty("handled", true);
    const auto command = socket->readLine();
    const bool shared = command == QByteArrayLiteral("activate_shared\n");
    if ((!shared && command != QByteArrayLiteral("activate\n")) || !window_) {
      socket->write("unavailable\n");
      socket->disconnectFromServer();
      return;
    }
    if (shared && sharedActivation_) sharedActivation_();
    if (window_->isMinimized())
      window_->setWindowState(window_->windowState() & ~Qt::WindowMinimized);
    window_->show();
    window_->raise();
    window_->activateWindow();
    // Let Qt process the show/restore request before acknowledging it. The
    // compositor retains final authority over granting keyboard focus.
    QTimer::singleShot(0, socket, [this, socket] {
      socket->write(window_ && window_->isVisible() && !window_->isMinimized()
                        ? "ready\n" : "unavailable\n");
      socket->disconnectFromServer();
    });
  }

  QString directory_;
  QString socketPath_;
  QLockFile lock_;
  QLocalServer server_;
  QPointer<QWidget> window_;
  QString error_;
  std::function<void()> sharedActivation_;
};
