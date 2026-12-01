#pragma once

#include "manual_control_core.hpp"

#include <QChar>
#include <QMainWindow>
#include <QMap>
#include <QString>

class QCloseEvent;
class QButtonGroup;
class QComboBox;
class QDialog;
class QLabel;
class QLineEdit;
class QPushButton;
class QSlider;
class QSpinBox;
class QTimer;

class RemoteWindow final : public QMainWindow {
  Q_OBJECT
public:
  explicit RemoteWindow(QWidget *parent = nullptr);
  ~RemoteWindow() override;

signals:
  void connectRequested(QString host, int port);
  void disconnectRequested();
  void takeRequested();
  void releaseRequested();
  void postureRequested(int mode, int posture);
  void speedRequested(int level);
  void emergencyRequested();
  void recoverRequested();
  void jogRequested(QChar key, quint64 generation);
  void jogHeartbeat(QChar key, quint64 generation);
  void jogReleased(quint64 generation);
  void powerChanged(int percent);
  void navigationRequested();
  void closeRequested();

public slots:
  void setConnectionPhase(QString phase, bool connected, bool busy);
  void updateRobotState(d1manual::State state);
  void appendLog(QString line);
  void setOperationBusy(bool busy);
  void finishEmergencyOperation(bool stopped);
  void finishPostureOperation(int mode, int posture, bool success);
  void setPower(int percent);
  void cancelJog();
  void finishJog(quint64 generation);
  void finishClose();
  void setSharedBackend(bool shared);
  void setSharedRecoverySupported(bool supported);
  void setSharedManualState(bool supported, bool owned, bool pending, QString phase);
  void setNavigationEntryState(bool busy, QString text = {});

protected:
  bool eventFilter(QObject *watched, QEvent *event) override;
  void closeEvent(QCloseEvent *event) override;

private:
  void buildPanel();
  void buildSettings();
  void refreshControls();
  void refreshStatus();
  void refreshSharedLayout();
  void requestPosture(int posture);
  void beginJog(QChar key, bool fromMouse);
  void endJog(bool force = false);
  void toggleEmergencyStop();
  void emergencyStop();
  bool acceptsKeyboard() const;
  bool belongsToWindow(QWidget *widget) const;
  bool movementAllowed() const;
  bool hasCurrentState() const;
  bool sharedRecoveryReady() const;

  d1manual::State state_;
  bool connected_ = false;
  bool phaseBusy_ = false;
  bool operationBusy_ = false;
  bool emergencyPending_ = false;
  int emergencyTarget_ = 0;
  bool closing_ = false;
  bool mayClose_ = false;
  bool sharedBackend_ = false;
  bool sharedRecoverySupported_ = false;
  bool sharedManualSupported_ = false;
  bool sharedManualOwned_ = false;
  bool sharedManualPending_ = false;
  bool navigationEntryBusy_ = false;
  QString navigationEntryText_;
  QString sharedManualPhase_;
  bool activeFromMouse_ = false;
  QChar activeJog_;
  quint64 activeJogGeneration_ = 0;
  quint64 nextJogGeneration_ = 0;
  QString phase_ = QStringLiteral("未连接");
  QString notice_;
  QString sharedEmergencyNotice_;

  QLineEdit *host_ = nullptr;
  QSpinBox *port_ = nullptr;
  QPushButton *connect_ = nullptr;
  QPushButton *disconnect_ = nullptr;
  QPushButton *take_ = nullptr;
  QPushButton *release_ = nullptr;
  QPushButton *navigation_ = nullptr;
  QPushButton *exit_ = nullptr;
  QPushButton *stop_ = nullptr;
  QPushButton *emergency_ = nullptr;
  QPushButton *speedApply_ = nullptr;
  QButtonGroup *modeGroup_ = nullptr;
  int selectedMode_ = 1;
  bool modeDraft_ = false;
  bool posturePending_ = false;
  bool postureUnconfirmed_ = false;
  int requestedMode_ = 1;
  int requestedPosture_ = 0;
  std::uint64_t postureSequence_ = 0;
  QComboBox *speed_ = nullptr;
  QSlider *power_ = nullptr;
  QLabel *powerLabel_ = nullptr;
  QLabel *operationLabel_ = nullptr;
  QDialog *settings_ = nullptr;
  QTimer *jogTimer_ = nullptr;
  QMap<int, QPushButton *> postureButtons_;
  QMap<QChar, QPushButton *> jogButtons_;
};
