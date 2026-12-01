#pragma once
#include "manual_control_core.hpp"
#include <QThread>
#include <QString>
#include <memory>

Q_DECLARE_METATYPE(d1manual::State)

// Mailbox methods are thread-safe. SDK calls only run inside run().
class RemoteWorker final:public QThread {
  Q_OBJECT
public:
  explicit RemoteWorker(QObject*parent=nullptr);
  ~RemoteWorker()override;
  void connectTo(QString host,int port);
  void disconnectRobot();
  void take();
  void release();
  void posture(int mode,int action);
  void speed(int level);
  void emergency();
  void recover();
  void jog(QChar key,quint64 generation=0);
  void heartbeat(QChar key,quint64 generation=0);
  void releaseJog(quint64 generation);
  void stopMotion();
  void setPower(int percent);
  void shutdown();
signals:
  void connectionPhase(QString phase,bool connected,bool busy);
  void robotState(d1manual::State state);
  void logLine(QString line);
  void operationBusy(bool busy);
  void emergencyOperationFinished(bool stopped);
  void postureOperationFinished(int mode, int posture, bool success);
  void jogFinished(quint64 generation);
protected:
  void run()override;
private:
  struct Impl;
  std::unique_ptr<Impl>d_;
};
