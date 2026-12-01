// Isolated Qt IPC tests. Children use only a QWidget, never a robot SDK.
#include "../src/remote_gui_instance.hpp"

#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QLockFile>
#include <QProcess>
#include <QSocketNotifier>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include <unistd.h>

namespace {

void require(bool condition, const char *description) {
  if (!condition) throw std::runtime_error(description);
}

void pass(const char *description) {
  std::cout << "PASS " << description << std::endl;
}

const char *resultName(RemoteGuiInstance::Result result) {
  switch (result) {
    case RemoteGuiInstance::Result::Primary: return "Primary";
    case RemoteGuiInstance::Result::Activated: return "Activated";
    case RemoteGuiInstance::Result::Failed: return "Failed";
  }
  return "Unknown";
}

int runChild(QApplication &app, const QStringList &arguments) {
  const QString mode = arguments.at(1);
  const QString directory = arguments.at(2);
  // Catch test harness failures without leaving an owner around indefinitely.
  QTimer::singleShot(30000, &app, &QCoreApplication::quit);
  if (mode == QStringLiteral("--child-lock")) {
    QLockFile lock(directory + QStringLiteral("/instance.lock"));
    if (!lock.tryLock(0)) return 3;
    std::cout << "LOCKED" << std::endl;
    return app.exec();
  }

  RemoteGuiInstance instance(directory);
  const auto result = instance.start(arguments.at(3).toInt(), mode == QStringLiteral("--child-client-shared"));
  std::cout << "RESULT " << resultName(result) << std::endl;
  if (result == RemoteGuiInstance::Result::Failed)
    std::cout << "ERROR " << instance.errorString().toStdString() << std::endl;
  if (mode.startsWith(QStringLiteral("--child-client")) ||
      result != RemoteGuiInstance::Result::Primary) return 0;

  QWidget window;
  window.resize(240, 120);
  window.showMinimized();
  app.processEvents();
  const auto provideWindow = [&] {
    instance.setWindow(&window);
    instance.setSharedActivation([] { std::cout << "SHARED_ATTACH" << std::endl; });
    std::cout << "READY" << std::endl;
  };
  const bool deferredWindow = arguments.value(4) == QStringLiteral("deferred");
  if (!deferredWindow) provideWindow();

  QByteArray commands;
  QSocketNotifier input(STDIN_FILENO, QSocketNotifier::Read);
  QObject::connect(&input, &QSocketNotifier::activated, &app, [&](int) {
    char buffer[256];
    const auto size = ::read(STDIN_FILENO, buffer, sizeof(buffer));
    if (size <= 0) {
      input.setEnabled(false);
      return;
    }
    commands.append(buffer, static_cast<int>(size));
    for (int newline; (newline = commands.indexOf('\n')) >= 0;) {
      const QByteArray command = commands.left(newline);
      commands.remove(0, newline + 1);
      if (command == "STATE") {
        std::cout << "STATE " << (window.isVisible() ? "visible" : "hidden")
                  << ' ' << (window.isMinimized() ? "minimized" : "restored")
                  << std::endl;
      } else if (command == "MINIMIZE") {
        window.showMinimized();
        std::cout << "MINIMIZED" << std::endl;
      } else if (command == "WINDOW") {
        provideWindow();
      } else if (command == "QUIT") {
        app.quit();
      }
    }
  });
  return app.exec();
}

class Child {
 public:
  QProcess process;

  ~Child() {
    if (process.state() != QProcess::NotRunning) {
      process.kill();
      process.waitForFinished(2000);
    }
  }

  void start(const QStringList &arguments) {
    process.start(QCoreApplication::applicationFilePath(), arguments);
    require(process.waitForStarted(3000), "child process starts");
  }

  QByteArray line(int timeout = 5000) {
    QElapsedTimer timer;
    timer.start();
    do {
      output_ += process.readAllStandardOutput();
      const int newline = output_.indexOf('\n');
      if (newline >= 0) {
        const QByteArray result = output_.left(newline).trimmed();
        output_.remove(0, newline + 1);
        return result;
      }
      if (process.state() == QProcess::NotRunning) break;
      process.waitForReadyRead(25);
    } while (timer.elapsed() < timeout);
    throw std::runtime_error(
        "missing child output; stdout=" + output_.toStdString() +
        "; stderr=" + process.readAllStandardError().toStdString());
  }

  void expect(const QByteArray &expected) {
    const auto actual = line();
    if (actual != expected)
      throw std::runtime_error("expected '" + expected.toStdString() +
          "', received '" + actual.toStdString() + "'; stderr=" +
          process.readAllStandardError().toStdString());
  }

  void command(const QByteArray &command) {
    require(process.write(command + '\n') == command.size() + 1,
            "command written to owner");
    require(process.waitForBytesWritten(1000), "owner command flushed");
  }

  void finish() {
    if (process.state() != QProcess::NotRunning)
      require(process.waitForFinished(5000), "child exits within deadline");
    require(process.exitStatus() == QProcess::NormalExit && process.exitCode() == 0,
            "child exits successfully");
  }

 private:
  QByteArray output_;
};

QStringList ownerArguments(const QString &directory, bool deferredWindow = false) {
  return {QStringLiteral("--child-owner"), directory, QStringLiteral("3000"),
          deferredWindow ? QStringLiteral("deferred") : QStringLiteral("immediate")};
}

QStringList clientArguments(const QString &directory, int timeout = 3000) {
  return {QStringLiteral("--child-client"), directory, QString::number(timeout)};
}

void testActivation() {
  QTemporaryDir directory;
  require(directory.isValid(), "activation test directory");
  Child owner;
  owner.start(ownerArguments(directory.path()));
  owner.expect("RESULT Primary");
  owner.expect("READY");
  owner.command("STATE");
  owner.expect("STATE visible minimized");
  require(QFileInfo::exists(directory.filePath(QStringLiteral("instance.lock"))) &&
          QFileInfo::exists(directory.filePath(QStringLiteral("instance.sock"))),
          "primary owns both lock and socket");
  pass("primary starts with an isolated lock and local socket");

  Child duplicate;
  duplicate.start(clientArguments(directory.path()));
  duplicate.expect("RESULT Activated");
  duplicate.finish();
  owner.command("STATE");
  owner.expect("STATE visible restored");
  pass("duplicate acknowledges after restoring the minimized owner");

  owner.command("MINIMIZE");
  owner.expect("MINIMIZED");
  std::vector<std::unique_ptr<Child>> duplicates;
  for (int i = 0; i < 8; ++i) {
    auto child = std::make_unique<Child>();
    child->start(clientArguments(directory.path()));
    duplicates.push_back(std::move(child));
  }
  for (auto &child : duplicates) {
    child->expect("RESULT Activated");
    child->finish();
  }
  owner.command("STATE");
  owner.expect("STATE visible restored");
  pass("eight concurrent duplicates activate the same owner");
  owner.command("QUIT");
  owner.finish();
}

void testDelayedWindow() {
  QTemporaryDir directory;
  require(directory.isValid(), "delayed-window test directory");
  Child owner;
  owner.start(ownerArguments(directory.path(), true));
  owner.expect("RESULT Primary");
  Child duplicate;
  duplicate.start(clientArguments(directory.path()));
  duplicate.expect("RESULT Failed");
  const auto error = duplicate.line();
  require(error.startsWith("ERROR ") && error.size() > 6,
          "owner without a window cannot acknowledge an activation");
  duplicate.finish();
  owner.command("WINDOW");
  owner.expect("READY");
  Child retry;
  retry.start(clientArguments(directory.path()));
  retry.expect("RESULT Activated");
  retry.finish();
  owner.command("STATE");
  owner.expect("STATE visible restored");
  owner.command("QUIT");
  owner.finish();
  pass("duplicate cannot acknowledge activation until the owner has a window");
}

void testSharedActivation() {
  QTemporaryDir directory;
  require(directory.isValid(), "shared activation directory");
  Child owner;
  owner.start(ownerArguments(directory.path()));
  owner.expect("RESULT Primary"); owner.expect("READY");
  Child duplicate;
  duplicate.start({QStringLiteral("--child-client-shared"), directory.path(), QStringLiteral("3000")});
  duplicate.expect("RESULT Activated"); duplicate.finish();
  owner.expect("SHARED_ATTACH");
  owner.command("STATE"); owner.expect("STATE visible restored");
  owner.command("QUIT"); owner.finish();
  pass("shared duplicate asks the existing window to attach instead of creating another backend");
}

void testStaleOwner() {
  QTemporaryDir directory;
  require(directory.isValid(), "stale-owner test directory");
  Child first;
  first.start(ownerArguments(directory.path()));
  first.expect("RESULT Primary");
  first.expect("READY");
  first.process.kill();
  require(first.process.waitForFinished(2000), "owner killed for stale test");
  require(QFileInfo::exists(directory.filePath(QStringLiteral("instance.lock"))) &&
          QFileInfo::exists(directory.filePath(QStringLiteral("instance.sock"))),
          "abruptly killed owner leaves a stale lock and socket");

  Child replacement;
  replacement.start(ownerArguments(directory.path()));
  replacement.expect("RESULT Primary");
  replacement.expect("READY");
  Child duplicate;
  duplicate.start(clientArguments(directory.path()));
  duplicate.expect("RESULT Activated");
  duplicate.finish();
  replacement.command("QUIT");
  replacement.finish();
  pass("a new primary recovers a killed owner's stale lock and socket");
}

void testLiveUnavailableOwner() {
  QTemporaryDir directory;
  require(directory.isValid(), "unavailable-owner test directory");
  Child locked;
  locked.start({QStringLiteral("--child-lock"), directory.path()});
  locked.expect("LOCKED");
  Child duplicate;
  duplicate.start(clientArguments(directory.path(), 350));
  duplicate.expect("RESULT Failed");
  const auto error = duplicate.line();
  require(error.startsWith("ERROR ") && error.size() > 6,
          "unavailable live owner reports a useful error");
  duplicate.finish();
  QLockFile lock(directory.filePath(QStringLiteral("instance.lock")));
  qint64 pid = 0;
  QString host, application;
  require(lock.getLockInfo(&pid, &host, &application) &&
          pid == locked.process.processId() &&
          locked.process.state() != QProcess::NotRunning,
          "failed duplicate preserves the live owner's lock");
  require(!QFileInfo::exists(directory.filePath(QStringLiteral("instance.sock"))),
          "failed duplicate does not create a replacement server");
  pass("live lock with no listening server fails without taking ownership");
}

void testReadyFile() {
  QTemporaryDir directory;
  require(directory.isValid(), "ready-file test directory");
  const QString path = directory.filePath(QStringLiteral("ready"));
  QFile previous(path);
  require(previous.open(QIODevice::WriteOnly), "create previous ready content");
  require(previous.write("previous\n") == 9, "write previous ready content");
  previous.close();
  require(previous.open(QIODevice::ReadOnly), "retain previous ready descriptor");
  QString error;
  require(RemoteGuiInstance::writeReadyFile(path, &error), "ready file commits");
  QFile current(path);
  require(current.open(QIODevice::ReadOnly) && current.readAll() == "ready\n",
          "ready file contains the complete exact success marker");
  require(previous.readAll() == "previous\n",
          "ready file replacement leaves the previous inode intact");
  require(QDir(directory.path()).entryList(QDir::Files | QDir::Hidden | QDir::NoDotAndDotDot) ==
              QStringList{QStringLiteral("ready")},
          "ready file commit leaves no temporary file");
  pass("readiness marker replaces the previous file atomically with ready newline");

  error.clear();
  require(!RemoteGuiInstance::writeReadyFile(path + QStringLiteral("/child"), &error)
              && !error.isEmpty(),
          "a regular file cannot be a readiness parent directory");
  error.clear();
  require(!RemoteGuiInstance::writeReadyFile(
              directory.filePath(QStringLiteral("missing/ready")), &error)
              && !error.isEmpty(),
          "missing readiness parent reports failure");
  require(RemoteGuiInstance::writeReadyFile(QString(), &error),
          "an omitted readiness path is a successful no-op");
  pass("invalid readiness parents fail with a diagnostic");
}

}  // namespace

int main(int argc, char **argv) {
  QApplication app(argc, argv);
  const auto arguments = app.arguments();
  if (arguments.size() > 1 && arguments.at(1).startsWith(QStringLiteral("--child-")))
    return runChild(app, arguments);
  try {
    testActivation();
    testSharedActivation();
    testDelayedWindow();
    testStaleOwner();
    testLiveUnavailableOwner();
    testReadyFile();
  } catch (const std::exception &error) {
    std::cerr << "FAIL " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
