#pragma once
#include "remote_gui_backend.hpp"
#include "remote_window.hpp"

// Shared by the application and its offline, fake-SDK UI acceptance check.
template<class Backend>
inline void bindRemote(RemoteWindow&window,Backend&worker){
  QObject::connect(&window,&RemoteWindow::connectRequested,&worker,&Backend::connectTo);
  QObject::connect(&window,&RemoteWindow::disconnectRequested,&worker,&Backend::disconnectRobot);
  QObject::connect(&window,&RemoteWindow::takeRequested,&worker,&Backend::take);
  QObject::connect(&window,&RemoteWindow::releaseRequested,&worker,&Backend::release);
  QObject::connect(&window,&RemoteWindow::postureRequested,&worker,&Backend::posture);
  QObject::connect(&window,&RemoteWindow::speedRequested,&worker,&Backend::speed);
  QObject::connect(&window,&RemoteWindow::emergencyRequested,&worker,&Backend::emergency);
  QObject::connect(&window,&RemoteWindow::recoverRequested,&worker,&Backend::recover);
  QObject::connect(&window,&RemoteWindow::jogRequested,&worker,&Backend::jog);
  QObject::connect(&window,&RemoteWindow::jogHeartbeat,&worker,&Backend::heartbeat);
  QObject::connect(&window,&RemoteWindow::jogReleased,&worker,&Backend::releaseJog);
  QObject::connect(&window,&RemoteWindow::powerChanged,&worker,&Backend::setPower);
  QObject::connect(&window,&RemoteWindow::closeRequested,&worker,&Backend::shutdown);
  // Worker signals are explicitly queued; the SDK never touches Qt widgets.
  QObject::connect(&worker,&Backend::robotState,&window,&RemoteWindow::updateRobotState,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::connectionPhase,&window,&RemoteWindow::setConnectionPhase,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::operationBusy,&window,&RemoteWindow::setOperationBusy,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::emergencyOperationFinished,&window,&RemoteWindow::finishEmergencyOperation,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::postureOperationFinished,&window,&RemoteWindow::finishPostureOperation,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::logLine,&window,&RemoteWindow::appendLog,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::jogFinished,&window,&RemoteWindow::finishJog,Qt::QueuedConnection);
  QObject::connect(&worker,&Backend::finished,&window,&RemoteWindow::finishClose,Qt::QueuedConnection);
}
