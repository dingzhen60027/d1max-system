// Test-only SDKClient implementation using the vendor headers. No sockets,
// vendor library, robot connection, or service are created by this fixture.
#include <robot_sdk/sdk_client.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <vector>

// The test link flag --wrap=open redirects only the production SessionLock
// path to a unique test lock. Its flock logic remains real and unchanged.
extern "C" int __real_open(const char*, int, ...);
extern "C" int __wrap_open(const char* path, int flags, ...) {
  mode_t mode = 0;
  if (flags & O_CREAT) {
    va_list args;
    va_start(args, flags);
    mode = static_cast<mode_t>(va_arg(args, int));
    va_end(args);
  }
  const auto production = "/run/user/" + std::to_string(getuid()) +
                          "/d1max-sdk-monitor.lock";
  if (production == path) {
    const char* isolated = std::getenv("D1MANUAL_FAKE_LOCK");
    if (!isolated) throw std::runtime_error("fake SDK requires an isolated lock");
    path = isolated;
  }
  return __real_open(path, flags, mode);
}

namespace robot_sdk {
namespace {
using Clock = std::chrono::steady_clock;
int setting(const char* name, int fallback) {
  const char* value = std::getenv(name);
  return value ? std::stoi(value) : fallback;
}
double real_setting(const char* name, double fallback) {
  const char* value = std::getenv(name);
  return value ? std::stod(value) : fallback;
}
}  // namespace

class SDKClient::Impl {
 public:
  explicit Impl(ErrorHandler handler, const ConnectionConfig& config)
      : error(std::move(handler)), control_fd(setting("D1MANUAL_FAKE_CONTROL_FD", -1)),
        finish_ms(setting("D1MANUAL_FAKE_FINISH_MS", 100)),
        publish_on_state_read(setting("D1MANUAL_FAKE_PUBLISH_ON_STATE_READ", 0)),
        heartbeat_ms(setting("D1MANUAL_FAKE_HEARTBEAT_MS", 100)),
        ack_delay_ms(setting("D1MANUAL_FAKE_ACK_DELAY_MS", 0)),
        state_on_command(setting("D1MANUAL_FAKE_STATE_ON_COMMAND", 1)),
        stop_delay_ms(setting("D1MANUAL_FAKE_STOP_DELAY_MS", 0)),
        stop_errors(setting("D1MANUAL_FAKE_STOP_ERROR_COUNT", 0)),
        immediate_move_errors(setting("D1MANUAL_FAKE_IMMEDIATE_MOVE_ERROR_COUNT", 0)),
        zero_defers(setting("D1MANUAL_FAKE_ZERO_DEFER_CMD", 0)) {
    const char* path = std::getenv("D1MANUAL_FAKE_LOG");
    if (!path) throw std::runtime_error("fake SDK requires D1MANUAL_FAKE_LOG");
    log.open(path);
    if (!log) throw std::runtime_error("cannot open fake SDK log");
    state.sport_mode = static_cast<SportMode>(setting("D1MANUAL_FAKE_MODE", 1));
    state.motion_status = static_cast<MotionStatus>(setting("D1MANUAL_FAKE_MOTION", 2));
    state.control_source = static_cast<CtrlSource>(3);
    state.speed_level = static_cast<SpeedLevel>(2);
    state.software_emergency_status = static_cast<EmergencyStatus>(1);
    state.hardware_emergency_status = static_cast<EmergencyStatus>(1);
    state.head_direction = static_cast<HeadDirection>(setting("D1MANUAL_FAKE_HEAD_DIRECTION", 1));
    state.robot_mode = static_cast<RobotMode>(setting("D1MANUAL_FAKE_ROBOT_MODE", 2));
    state.speed.line = real_setting("D1MANUAL_FAKE_ACTUAL_FORWARD", 0.);
    state.speed.translation = real_setting("D1MANUAL_FAKE_ACTUAL_LATERAL", 0.);
    state.speed.angle = real_setting("D1MANUAL_FAKE_ACTUAL_YAW", 0.);
    record("Construct", "\"auto_reconnect\":" + std::to_string(config.auto_reconnect));
    if (control_fd >= 0) fcntl(control_fd, F_SETFL, O_NONBLOCK);
    worker = std::thread([this] { loop(); });
  }
  ~Impl() {
    running = false;
    if (worker.joinable()) worker.join();
  }

  void record(const char* event, const std::string& fields = "") {
    std::lock_guard<std::mutex> lock(log_mutex);
    log << std::setprecision(12) << "{\"event\":\"" << event << "\",\"time\":"
        << std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    if (!fields.empty()) log << ',' << fields;
    log << "}\n" << std::flush;
  }
  void publish() {
    record("State", "\"mode\":" + std::to_string(int(state.sport_mode)) +
                        ",\"motion\":" + std::to_string(int(state.motion_status)) +
                        ",\"source\":" + std::to_string(int(state.control_source)) +
                        ",\"head_direction\":" + std::to_string(int(state.head_direction)) +
                        ",\"robot_mode\":" + std::to_string(int(state.robot_mode)));
    if (data) data->OnRobotStateData(state);
  }
  void command_state() {
    if (state_on_command) publish();
  }
  void schedule(std::function<void()> callback, int delay_ms) {
    if (delay_ms <= 0) callback();
    else scheduled.emplace_back(Clock::now() + std::chrono::milliseconds(delay_ms),
                                std::move(callback));
  }
  void acknowledge(const char* command, std::function<void()> callback) {
    const char* deferred = std::getenv("D1MANUAL_FAKE_DEFER_ACK_COMMAND");
    if (deferred && std::string(deferred) == command) {
      pending_acks.emplace_back(command, std::move(callback));
      record("AckDeferred", "\"command\":\"" + std::string(command) + "\"");
      return;
    }
    schedule([this, command = std::string(command), callback = std::move(callback)] {
      record("Ack", "\"command\":\"" + command + "\"");
      callback();
    }, ack_delay_ms);
  }
  std::error_code write(const WriteHandler& handler, const char* command, bool allow_defer = true) {
    const char* deferred = std::getenv("D1MANUAL_FAKE_DEFER_COMMAND");
    if (allow_defer && deferred && std::string(deferred) == command) {
      pending_writes.emplace_back(command, handler);
      record("WriteDeferred", "\"command\":\"" + std::string(command) + "\"");
      return {};
    }
    record("WriteOK", "\"command\":\"" + std::string(command) + "\"");
    handler({}, 1);
    return {};
  }
  void transition(int mode, int motion) {
    state.sport_mode = static_cast<SportMode>(mode);
    state.motion_status = static_cast<MotionStatus>(1);
    command_state();
    finish_motion = motion;
    finish_at = Clock::now() + std::chrono::milliseconds(std::max(0, finish_ms));
  }
  void inject(const std::string& line) {
    std::istringstream stream(line);
    std::string command;
    stream >> command;
    if (command == "STATE") {
      int mode, motion, source;
      if (stream >> mode >> motion >> source) {
        state.sport_mode = static_cast<SportMode>(mode);
        state.motion_status = static_cast<MotionStatus>(motion);
        state.control_source = static_cast<CtrlSource>(source);
        finish_motion = 0;
        publish();
      }
    } else if (command == "TELEMETRY") {
      int head, mode;
      double forward, lateral, yaw;
      if (stream >> head >> mode >> forward >> lateral >> yaw) {
        state.head_direction = static_cast<HeadDirection>(head);
        state.robot_mode = static_cast<RobotMode>(mode);
        state.speed.line = forward;
        state.speed.translation = lateral;
        state.speed.angle = yaw;
        publish();
      }
    } else if (command == "LOST") {
      record("ControlLost");
      if (data) data->OnControlLost({});
      state.control_source = static_cast<CtrlSource>(3);
      publish();
    } else if (command == "SOFT") {
      int value;
      if (stream >> value) {
        state.software_emergency_status = static_cast<EmergencyStatus>(value);
        publish();
      }
    } else if (command == "DISCONNECT") {
      connected = false;
      record("InjectedDisconnect");
    } else if (command == "ERROR") {
      record("InjectedError");
      error(std::make_error_code(std::errc::io_error));
    } else if (command == "WRITE_OK" || command == "WRITE_ERROR") {
      std::string target;
      stream >> target;
      const auto pending = std::find_if(pending_writes.begin(), pending_writes.end(),
                                      [&](const auto& entry) { return entry.first == target; });
      if (pending != pending_writes.end()) {
        const auto callback = pending->second;
        pending_writes.erase(pending);
        const bool failed = command == "WRITE_ERROR";
        record(failed ? "WriteError" : "WriteOK", "\"command\":\"" + target + "\"");
        callback(failed ? std::make_error_code(std::errc::io_error) : std::error_code{}, failed ? 0 : 1);
      }
    } else if (command == "ACK") {
      std::string target;
      stream >> target;
      const auto pending = std::find_if(pending_acks.begin(), pending_acks.end(),
                                      [&](const auto& entry) { return entry.first == target; });
      if (pending != pending_acks.end()) {
        const auto callback = pending->second;
        pending_acks.erase(pending);
        record("Ack", "\"command\":\"" + target + "\"");
        callback();
      }
    }
  }
  void loop() {
    auto heartbeat = Clock::now() + std::chrono::milliseconds(heartbeat_ms);
    while (running) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (control_fd >= 0) {
          char buffer[512];
          const auto size = read(control_fd, buffer, sizeof buffer);
          if (size > 0) input.append(buffer, static_cast<std::size_t>(size));
          std::size_t end;
          while ((end = input.find('\n')) != std::string::npos) {
            const auto line = input.substr(0, end);
            input.erase(0, end + 1);
            inject(line);
          }
        }
        const auto now = Clock::now();
        for (std::size_t index = 0; index < scheduled.size();) {
          if (now < scheduled[index].first) {
            ++index;
            continue;
          }
          const auto callback = scheduled[index].second;
          scheduled.erase(scheduled.begin() + index);
          callback();
        }
        if (connected && finish_motion && finish_ms >= 0 && now >= finish_at) {
          state.motion_status = static_cast<MotionStatus>(finish_motion);
          finish_motion = 0;
          command_state();
        }
        if (connected && now >= heartbeat) {
          publish();
          heartbeat = now + std::chrono::milliseconds(heartbeat_ms);
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  std::mutex mutex, log_mutex;
  std::ofstream log;
  ErrorHandler error;
  std::shared_ptr<IDataCallback> data;
  std::shared_ptr<IControlCallback> control;
  RobotState state{};
  bool connected = false;
  const int control_fd, finish_ms, publish_on_state_read, heartbeat_ms,
            ack_delay_ms, state_on_command, stop_delay_ms;
  int stop_errors, immediate_move_errors, zero_defers;
  std::atomic<bool> running{true};
  std::thread worker;
  std::string input;
  std::vector<std::pair<std::string, WriteHandler>> pending_writes;
  std::vector<std::pair<std::string, std::function<void()>>> pending_acks;
  std::vector<std::pair<Clock::time_point, std::function<void()>>> scheduled;
  int finish_motion = 0;
  Clock::time_point finish_at{};
};

SDKClient::SDKClient(ErrorHandler error, ConnectionConfig config, TransportProtocol)
    : pImpl_(std::make_shared<Impl>(std::move(error), config)) {}
SDKClient::~SDKClient() = default;
void SDKClient::SetDataCallback(std::shared_ptr<IDataCallback> callback) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->data = std::move(callback);
}
void SDKClient::SetControlCallback(std::shared_ptr<IControlCallback> callback) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->control = std::move(callback);
}
std::error_code SDKClient::Connect(std::string, std::string, bool, ConnectHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("ConnectFakeOnly");
  pImpl_->connected = true;
  pImpl_->publish();
  handler({});
  return {};
}
std::error_code SDKClient::Disconnect(bool, DisConnectHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("Disconnect");
  pImpl_->connected = false;
  handler({});
  return {};
}
bool SDKClient::IsConnected() const {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  // Deterministically model telemetry arriving during Console::state(), after
  // any prematurely sampled caller timestamp and before the cache is copied.
  if (pImpl_->connected && pImpl_->publish_on_state_read) {
    pImpl_->record("PublishOnStateRead");
    pImpl_->publish();
  }
  return pImpl_->connected;
}
std::error_code SDKClient::TakeControl(int timeout, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("TakeControl", "\"timeout\":" + std::to_string(timeout));
  pImpl_->write(handler, "TakeControl");
  pImpl_->acknowledge("TakeControl", [impl = pImpl_.get()] { impl->control->OnTakeControlAck({0, ""}); });
  pImpl_->schedule([impl = pImpl_.get()] {
    impl->state.control_source = static_cast<CtrlSource>(2);
    impl->command_state();
  }, setting("D1MANUAL_FAKE_TAKE_SOURCE_DELAY_MS", 0));
  return {};
}
std::error_code SDKClient::ReleaseControl(int timeout, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("ReleaseControl", "\"timeout\":" + std::to_string(timeout));
  pImpl_->write(handler, "ReleaseControl");
  pImpl_->acknowledge("ReleaseControl", [impl = pImpl_.get()] { impl->control->OnReleaseControlAck({0, ""}); });
  if (!setting("D1MANUAL_FAKE_RELEASE_KEEP_SOURCE", 0))
    pImpl_->state.control_source = static_cast<CtrlSource>(3);
  pImpl_->command_state();
  return {};
}
std::error_code SDKClient::SetSpeed(int speed, int, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("SetSpeed", "\"value\":" + std::to_string(speed));
  pImpl_->write(handler, "SetSpeed");
  pImpl_->acknowledge("SetSpeed", [impl = pImpl_.get(), speed] { impl->control->OnSpeed(speed); });
  pImpl_->state.speed_level = static_cast<SpeedLevel>(speed);
  pImpl_->command_state();
  return {};
}
std::error_code SDKClient::SetMode(int mode, int, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("SetMode", "\"value\":" + std::to_string(mode));
  pImpl_->write(handler, "SetMode");
  pImpl_->acknowledge("SetMode", [impl = pImpl_.get(), mode] { impl->control->OnMode(mode); });
  pImpl_->transition(mode, mode + 4);
  return {};
}
std::error_code SDKClient::StandUp(int, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("StandUp");
  pImpl_->write(handler, "StandUp");
  pImpl_->acknowledge("StandUp", [impl = pImpl_.get()] { impl->control->OnStandUp(); });
  pImpl_->transition(int(pImpl_->state.sport_mode), int(pImpl_->state.sport_mode) + 4);
  return {};
}
#define FAKE_POSTURE(Method, Ack, Motion)                             \
  std::error_code SDKClient::Method(int, WriteHandler handler) {      \
    std::lock_guard<std::mutex> lock(pImpl_->mutex);                   \
    pImpl_->record(#Method);                                        \
    pImpl_->write(handler, #Method);                                 \
    pImpl_->acknowledge(#Method, [impl = pImpl_.get()] { impl->control->Ack(); }); \
    pImpl_->state.motion_status = static_cast<MotionStatus>(Motion);  \
    pImpl_->command_state();                                        \
    return {};                                                      \
  }
FAKE_POSTURE(LieDown, OnLieDown, 2)
FAKE_POSTURE(Crawl, OnCrawl, 3)
FAKE_POSTURE(Locked, OnLocked, 4)
#undef FAKE_POSTURE
std::error_code SDKClient::SoftEmergencyStop(bool on, int, WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  pImpl_->record("SoftEmergencyStop", "\"on\":" + std::to_string(on));
  pImpl_->write(handler, "SoftEmergencyStop");
  pImpl_->acknowledge("SoftEmergencyStop", [impl = pImpl_.get(), on] { impl->control->OnSoftEmergencyStop(on); });
  pImpl_->state.software_emergency_status = static_cast<EmergencyStatus>(on ? 2 : 1);
  pImpl_->command_state();
  return {};
}
std::error_code SDKClient::Move(float lateral, float forward, float yaw, int timeout,
                              WriteHandler handler) {
  std::lock_guard<std::mutex> lock(pImpl_->mutex);
  std::ostringstream fields;
  fields << std::setprecision(9) << "\"lateral\":" << lateral
         << ",\"forward\":" << forward << ",\"yaw\":" << yaw
         << ",\"timeout\":" << timeout;
  pImpl_->record("Move", fields.str());
  if (!lateral && !forward && !yaw) {
    const bool failed = pImpl_->stop_errors > 0;
    if (failed) --pImpl_->stop_errors;
    const auto error = failed ? std::make_error_code(std::errc::io_error) : std::error_code{};
    auto complete = [impl = pImpl_.get(), handler, error] {
      impl->record(error ? "StopError" : "StopOK");
      impl->record(error ? "WriteError" : "WriteOK", "\"command\":\"Move\"");
      handler(error, error ? 0 : 1);
    };
    if (timeout > 0) {
      if (pImpl_->stop_delay_ms > 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(pImpl_->stop_delay_ms));
      complete();
      return error;
    }
    // Non-blocking SDK calls return dispatch success while their own write
    // callback carries the eventual success/error. Keep terminal polling free.
    if (pImpl_->zero_defers != 0) {
      // Positive values defer that many zeros; -1 keeps all zeros unresolved.
      if (pImpl_->zero_defers > 0) --pImpl_->zero_defers;
      pImpl_->pending_writes.emplace_back("Zero", [impl = pImpl_.get(), handler, error]
          (const std::error_code& injected, std::size_t) {
        const auto resolved = injected ? injected : error;
        impl->record(resolved ? "StopError" : "StopOK");
        handler(resolved, resolved ? 0 : 1);
      });
      pImpl_->record("WriteDeferred", "\"command\":\"Zero\"");
      return {};
    }
    pImpl_->schedule(std::move(complete), pImpl_->stop_delay_ms);
    return {};
  }
  if (pImpl_->immediate_move_errors > 0) {
    --pImpl_->immediate_move_errors;
    pImpl_->record("ImmediateMoveError");
    // An SDK API dispatch failure need not invoke its asynchronous handler.
    return std::make_error_code(std::errc::io_error);
  }
  return pImpl_->write(handler, "Move", timeout == 0 && (lateral || forward || yaw));
}
}  // namespace robot_sdk
