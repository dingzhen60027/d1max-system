#pragma once

#include "remote_gui_backend.hpp"
#include <QJsonObject>
#include <QDeadlineTimer>
#include <QLocalSocket>
#include <QMap>
#include <QObject>
#include <QTimer>
#include <climits>
#include <memory>

// One window, with either a local SDK worker or the navigation owner's IPC.
// Creating this object never creates a vendor SDK client.
class RemoteBackend final : public QObject {
  Q_OBJECT
public:
  static QString defaultEndpoint();
  static QString defaultSessionLock();
  explicit RemoteBackend(QString endpoint = defaultEndpoint(),
                         QString sessionLock = defaultSessionLock(), QObject *parent = nullptr);
  ~RemoteBackend() override;
  void start(bool preferShared = false);
  void attachShared();
  void connectTo(QString host, int port);
  void disconnectRobot();
  void take();
  void release();
  void posture(int mode, int action);
  void speed(int level);
  void emergency();
  void recover();
  void jog(QChar key, quint64 generation = 0);
  void heartbeat(QChar key, quint64 generation = 0);
  void releaseJog(quint64 generation);
  void stopMotion();
  void setPower(int percent);
  void shutdown();
  bool wait(unsigned long milliseconds = ULONG_MAX);
signals:
  void connectionPhase(QString phase, bool connected, bool busy);
  void robotState(d1manual::State state);
  void logLine(QString line);
  void operationBusy(bool busy);
  void emergencyOperationFinished(bool stopped);
  void postureOperationFinished(int mode, int posture, bool success);
  void jogFinished(quint64 generation);
  void sharedModeChanged(bool shared);
  void sharedRecoverySupported(bool supported);
  void sharedManualState(bool supported, bool owned, bool pending, QString phase);
  void finished();
private:
  enum class Mode { Idle, Shared, Standalone };
  struct Pending {
    QString op;
    QDeadlineTimer deadline;
    bool stopped = true, acknowledged = false;
    d1manual::State before;
    double sentAt = 0.;
    bool blocksControls = true;
    int mode = 0, action = 0;
    quint64 generation = 0;
  };
  bool sdkUnavailableForStandalone() const;
  void createStandalone();
  void connectShared();
  void readShared();
  void receive(const QJsonObject &message);
  bool write(const QJsonObject &message);
  bool command(QString op, QJsonObject fields = {}, bool busy = false);
  void dropShared(QString reason = {});
  void failPending();
  void confirmEmergency();
  void updateEmergencyDiagnostics(const QJsonObject &state);
  void updateManual(const QJsonObject &message);
  void clearManualHold();
  void finishPending(const Pending &pending, bool success);
  bool sharedBusy() const;
  bool manualReady() const;
  void completeClose();
  void selectMode(Mode mode);
  bool sharedReady() const;

  QString endpoint_, sessionLock_, client_, sdkSession_;
  Mode mode_ = Mode::Idle;
  std::unique_ptr<RemoteWorker> worker_;
  QLocalSocket socket_;
  QTimer retry_, handshake_, closeDeadline_, commandDeadline_;
  QByteArray input_;
  QMap<QString, Pending> pending_;
  d1manual::State sharedState_;
  quint64 request_ = 0;
  int percent_ = 10;
  bool ready_ = false, wantShared_ = false, closing_ = false, finished_ = false;
  bool emergencySupported_ = true;
  bool recoverySupported_ = false;
  bool manualSupported_ = false, manualOwned_ = false, manualPending_ = false, manualYielding_ = false;
  QString manualLease_, manualPhase_;
  QChar manualKey_;
  quint64 manualGeneration_ = 0;
  bool emergencyDiagnosticsValid_ = false, sharedEmergencyPending_ = false, sharedEmergencyTargetOn_ = true;
  bool standaloneConnected_ = false, standaloneBusy_ = false;
};
