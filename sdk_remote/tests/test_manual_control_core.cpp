#include "../src/manual_control_core.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using namespace d1manual;
int checks = 0;

void expect(bool condition, const char* description) {
  ++checks;
  if (!condition) throw std::runtime_error(description);
}

State ready(int mode = 1, double received = 10.) {
  State s;
  s.present = s.connected = s.owned = true;
  s.mode = mode;
  s.motion = standingStatus(mode);
  s.source = 2;
  s.speed = s.soft = s.hardware = 1;
  s.sequence = 7;
  s.received = received;
  return s;
}

void standing_and_posture() {
  expect(standingStatus(1) == 5, "GENERAL standing status must be 5");
  expect(standingStatus(2) == 6, "IN_PLACE standing status must be 6");
  expect(standingStatus(3) == 7, "STAIR standing status must be 7");
  expect(standingStatus(0) == 0 && standingStatus(4) == 0,
         "unknown modes must not acquire a standing status");
  for (int mode = 1; mode <= 3; ++mode) {
    auto s = ready(mode);
    expect(matches({Action::Mode, mode}, s), "matching stable mode must complete");
    expect(matches({Action::Stand}, s), "matching stable standing must complete");
    s.motion = 1;
    expect(!matches({Action::Stand}, s), "STAND_UP is transitional, not completion");
    expect(!matches({Action::Mode, mode}, s), "mode ACK must not complete a transition");
    expect(!deny({Action::Crawl}, s, 10.1).empty(),
           "a posture command must not interrupt unconfirmed standing");
    s.motion = standingStatus(mode == 3 ? 1 : mode + 1);
    expect(!matches({Action::Stand}, s), "motion and mode must agree");
    expect(!matches({Action::Mode, mode}, s), "wrong final status must not complete");
    s = ready(mode);
    expect(!matches({Action::Mode, mode == 3 ? 1 : mode + 1}, s),
           "another mode must not satisfy the requested mode");
  }
  State unknown;
  expect(!matches({Action::Stand}, unknown), "unknown posture is not standing");
  expect(!matches({Action::Mode, 0}, unknown), "unknown mode cannot complete a request");
  auto s = ready();
  for (const auto& pair : {std::pair<Action, int>{Action::Lie, 2},
                          {Action::Crawl, 3}, {Action::Lock, 4}}) {
    s.motion = pair.second;
    expect(matches({pair.first}, s), "posture request must match its real state");
    s.motion = 5;
    expect(!matches({pair.first}, s), "standing must not complete another posture");
  }
}

void admission_and_freshness() {
  auto s = ready();
  expect(fresh(s, 10.) && fresh(s, 11.) && fresh(s, 12.9),
         "1 Hz telemetry must remain usable between ordinary reports");
  expect(fresh(s, 13.), "three-second freshness boundary is inclusive");
  expect(!fresh(s, 13.001), "expired state must not remain usable");
  expect(!fresh(s, 9.99), "future receive timestamps must not be fresh");
  s.present = false;
  expect(!fresh(s, 10.), "default/unreceived state must not be fresh");
  s = ready();
  expect(deny({Action::Stand}, s, 12.).empty(), "normal 1 Hz standing data must pass");
  expect(!deny({Action::Stand}, s, 13.01).empty(), "stale state must reject posture");
  s.connected = false;
  expect(!deny({Action::Take}, s, 10.).empty(), "disconnected clients cannot take control");
  expect(!deny({Action::Estop}, s, 10.).empty(), "disconnected emergency send must report failure");
  s = ready();
  s.present = false;
  s.owned = false;
  expect(deny({Action::Estop}, s, 20.).empty(), "emergency request does not await posture telemetry");
  s = ready();
  s.owned = false;
  expect(!movementDeny(s, 10.).empty(), "connection alone is not motion ownership");
  s.source = 1;
  expect(!deny({Action::Take}, s, 10.).empty(), "SDK must not take an active APP owner");
  s.source = 3;
  expect(deny({Action::Take}, s, 10.).empty(), "explicit take request may proceed when APP is absent");
  s = ready();
  s.soft = 2;
  expect(!movementDeny(s, 10.).empty(), "software emergency must block motion");
  expect(!deny({Action::Mode, 2}, s, 10.).empty(), "mode changes cannot clear emergency implicitly");
  expect(deny({Action::Recover}, s, 10.).empty(), "explicit software recovery is permitted");
  s.hardware = 2;
  expect(!deny({Action::Recover}, s, 10.).empty(), "software recovery cannot clear hardware emergency");
  s = ready();
  s.fatal = true;
  expect(!movementDeny(s, 10.).empty(), "reported serious fault must block motion");
  expect(deny({Action::Release}, s, 10.).empty(), "fault must not prevent releasing ownership");
  s = ready();
  expect(!deny({Action::Mode, 0}, s, 10.).empty() &&
         !deny({Action::Mode, 4}, s, 10.).empty(), "invalid mode values must reject");
  expect(!deny({Action::Speed, 0}, s, 10.).empty() &&
         !deny({Action::Speed, 4}, s, 10.).empty(), "invalid speed levels must reject");
  expect(movementDeny(ready(1), 10.).empty(), "GENERAL standing can Move");
  expect(movementDeny(ready(3), 10.).empty(), "official STAIR standing can Move");
  expect(!movementDeny(ready(2), 10.).empty(), "IN_PLACE must not use Move");
  for (int motion : {0, 1, 2, 3, 4, 8, 9, 10}) {
    s = ready(); s.motion = motion;
    expect(!movementDeny(s, 10.).empty(), "nonmoving posture must not permit Move");
  }
}

void real_transition_and_ownership_contract() {
  auto before = ready(1, 10.);
  auto current = ready(2, 11.);
  current.sequence = before.sequence + 1;
  const Request mode{Action::Mode, 2};
  expect(transitionConfirmed(mode, before, current, 11.1, true, 10.5),
         "ACK plus a new matching stable state completes mode switch");
  expect(!transitionConfirmed(mode, before, current, 11.1, false, 10.5),
         "matching state alone cannot manufacture an ACK");
  auto changed = current;
  changed.sequence = before.sequence;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "old cached status cannot complete a new command");
  changed = current; changed.received = 10.4;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "a received-before-send status cannot confirm a command");
  changed = current; changed.motion = 1;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "ACK and intermediate standing do not complete mode switch");
  changed = current; changed.motion = 5;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "another stable mode cannot complete the selected mode");
  changed = current; changed.connected = false;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "disconnect invalidates a posture completion");
  expect(!transitionConfirmed(mode, before, current, 14.1, true, 10.5),
         "stale matching telemetry cannot complete a command");
  expect(!transitionConfirmed(mode, before, current, 10.9, true, 10.5),
         "future telemetry cannot complete a command");
  changed = current; changed.owned = false;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "new final posture after loss must not appear successful");
  changed = current; changed.source = 1;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "APP source cannot confirm this manual posture transaction");
  changed = current; ++changed.loss_sequence;
  expect(!transitionConfirmed(mode, before, changed, 11.1, true, 10.5),
         "a loss/reacquisition race cannot complete an old command");

  before = ready(1, 20.); before.owned = false; before.source = 3;
  current = before; current.received = 21.; ++current.sequence; current.source = 2;
  expect(transitionConfirmed({Action::Take}, before, current, 21.1, true, 20.5),
         "fresh SDK source plus Take ACK establishes new explicit ownership");
  expect(!current.owned, "Take confirmation predicate itself does not alter ownership");
  expect(!transitionConfirmed({Action::Take}, before, current, 21.1, false, 20.5),
         "SDK telemetry alone is not a take-control result");
  changed = current; applyControlLost(changed);
  expect(!transitionConfirmed({Action::Take}, before, changed, 21.1, true, 20.5),
         "a delayed Take ACK cannot undo an intervening loss");
  before = ready(1, 22.); before.owned = false;
  current = before;
  expect(transitionConfirmed({Action::Take}, before, current, 22.1, true, 22.05),
         "Take ACK and still-fresh SDK source do not require a redundant new state sequence");
  expect(!transitionConfirmed({Action::Take}, before, current, 22.1, false, 22.05),
         "an unchanged SDK source cannot replace this request's Take ACK");
  expect(!transitionConfirmed({Action::Take}, before, current, 25.1, true, 22.05),
         "Take acknowledgement must not authorize motion on stale source telemetry");
  changed = current; changed.connected = false;
  expect(!transitionConfirmed({Action::Take}, before, changed, 22.1, true, 22.05),
         "a delayed Take acknowledgement cannot authorize a disconnected client");
  changed = current; applyControlLost(changed);
  expect(!transitionConfirmed({Action::Take}, before, changed, 22.1, true, 22.05),
         "unchanged SDK source cannot undo a loss during Take");
  before = ready(1, 30.); current = before; current.received = 31.; ++current.sequence;
  applyControlSource(current, 0);
  expect(transitionConfirmed({Action::Release}, before, current, 31.1, true, 30.5),
         "release ACK plus new non-SDK source confirms software release");
  current = before;
  expect(transitionConfirmed({Action::Release}, before, current, 30.1, true, 30.05),
         "Release success ACK confirms software release while source still reports SDK");
  expect(transitionConfirmed({Action::Release}, before, current, 40., true, 30.05),
         "stale status cannot turn successful Release ACK into an indefinite wait");
  expect(!transitionConfirmed({Action::Release}, before, current, 40., false, 30.05),
         "source telemetry cannot manufacture a missing Release ACK");
  expect(deny({Action::Release}, current, 40.).empty(),
         "software release must remain available when posture telemetry is stale");
  current.connected = false;
  expect(!transitionConfirmed({Action::Release}, before, current, 40., true, 30.05),
         "SDK disconnection must not manufacture a successful Release acknowledgement");
  expect(!deny({Action::Release}, current, 40.).empty(),
         "disconnected clients must report that Release cannot be sent");
  before = ready(1, 40.); current = before; current.received = 41.; ++current.sequence;
  applyControlLost(current); current.soft = 2;
  expect(transitionConfirmed({Action::Estop}, before, current, 41.1, true, 40.5),
         "an acknowledged emergency request can complete even if ownership changes");
  current.soft = 1;
  expect(!transitionConfirmed({Action::Estop}, before, current, 41.1, true, 40.5),
         "untriggered status cannot complete an emergency request");

  auto s = ready();
  applyControlSource(s, 2);
  expect(s.owned && s.loss_sequence == 0, "ordinary SDK reports retain explicit ownership");
  applyControlSource(s, 1);
  expect(!s.owned && s.source == 1 && s.loss_sequence == 1,
         "APP takeover invalidates and versions prior ownership");
  applyControlSource(s, 1);
  expect(s.loss_sequence == 1, "repeated APP states do not invent repeated losses");
  applyControlSource(s, 2);
  expect(!s.owned && s.source == 2 && s.loss_sequence == 1,
         "returning SDK source cannot silently reacquire ownership");
  applyControlLost(s);
  expect(!s.owned && s.loss_sequence == 2, "loss callback independently fences delayed ACKs");
  s.owned = true;
  applyControlSource(s, 3);
  expect(!s.owned && s.loss_sequence == 3,
         "another controller invalidates explicitly reacquired ownership");
}

void selected_mode_is_a_draft_until_stand() {
  auto s = ready(1);
  s.motion = 2;
  for (int selected = 1; selected <= 3; ++selected) {
    const auto stand = postureRequest(selected, s, Action::Stand);
    expect(stand.action == (selected == s.mode ? Action::Stand : Action::Mode),
           "standing applies a new mode only when necessary");
    if (selected != s.mode)
      expect(stand.value == selected, "standing selects the requested SDK mode");
    for (Action action : {Action::Lie, Action::Crawl, Action::Lock}) {
      const auto posture = postureRequest(selected, s, action);
      expect(posture.action == action,
             "lie/crawl/lock must not raise the robot by changing its mode first");
    }
  }
  expect(s.mode == 1 && s.motion == 2, "choosing a draft must not mutate telemetry");
}

void normalized_keyboard_motion() {
  const float power = .1f;
  for (const auto& pair : {std::pair<char, Velocity>{'w', {0, power, 0}},
                          {'s', {0, -power, 0}}, {'a', {power, 0, 0}},
                          {'d', {-power, 0, 0}}, {'j', {0, 0, power}},
                          {'l', {0, 0, -power}}}) {
    auto v = keyVelocity(pair.first, power);
    expect(v.lateral == pair.second.lateral && v.forward == pair.second.forward &&
           v.yaw == pair.second.yaw, "key directions must follow Move lateral/forward/yaw order");
    v = keyVelocity(static_cast<char>(pair.first - 'a' + 'A'), power);
    expect(v.lateral == pair.second.lateral && v.forward == pair.second.forward &&
           v.yaw == pair.second.yaw, "uppercase movement keys must match help text");
  }
  expect(keyVelocity('w', 1.f).forward == 1.f, "full normalized scale is valid");
  for (float invalid : {0.f, -.1f, 1.001f, std::numeric_limits<float>::infinity(),
                        std::numeric_limits<float>::quiet_NaN()}) {
    expect(!keyVelocity('w', invalid).nonzero(), "invalid amplitude must not generate motion");
  }
  expect(!keyVelocity('?', power).nonzero(), "unknown key must not generate motion");
}

void reported_telemetry_does_not_create_motion_authority() {
  const State empty;
  expect(!empty.actual_speed_present, "unreceived speed must not appear measured");
  expect(empty.head_direction == 0 && empty.robot_mode == 0,
         "unreceived heading and high-level mode remain unknown");
  expect(headDirectionName(1) == "头为前" && headDirectionName(2) == "尾为前" &&
         headDirectionName(0) == "未知", "reported head/tail directions must be explicit");
  expect(robotModeName(1) == "NAV" && robotModeName(2) == "SPORT" &&
         robotModeName(0) == "未知", "RobotMode must not be confused with SportMode");
  auto s = ready();
  s.head_direction = 2; s.robot_mode = 1;
  s.actual_speed_present = true;
  s.actual_forward = -.25; s.actual_lateral = .125; s.actual_yaw = .5;
  expect(movementDeny(s, 10.1).empty(), "observations do not change documented motion gates");
  s.actual_speed_present = false;
  s.actual_forward = std::numeric_limits<double>::quiet_NaN();
  expect(movementDeny(s, 10.1).empty(), "missing speed does not add an undocumented Move prerequisite");
  s.owned = false;
  expect(!movementDeny(s, 10.1).empty(), "heading and speed cannot manufacture ownership");
  s = ready(); s.motion = 10;
  expect(!movementDeny(s, 10.1).empty(), "telemetry changes must not relax the existing GAIT gate");
}

void terminal_sequences_are_not_commands() {
  TerminalKeyDecoder decoder;
  expect(decoder.feed('w', 1.) == 'w', "ordinary lowercase manual keys must pass");
  expect(decoder.feed('A', 1.01) == 'A', "ordinary CapsLock manual keys must pass");
  expect(decoder.feed(' ', 1.02) == ' ', "ordinary explicit stop must pass");
  expect(decoder.feed('\033', 2.) == -1, "a bare escape byte is not a control command");
  expect(decoder.feed('W', 2.06) == 'W',
         "bare escape expires after 50 ms without permanently swallowing real keys");
  expect(decoder.feed('\033', 3.) == -1, "Alt prefix must be swallowed");
  expect(decoder.feed('a', 3.01) == -1, "an Alt-A sequence must not become lateral motion");
  expect(decoder.feed('w', 3.02) == 'w', "a subsequent independent key must pass");

  double now = 4.;
  for (const auto& sequence : {std::string("\033[A"), std::string("\033[B"),
                               std::string("\033[C"), std::string("\033[D"),
                               std::string("\033[1;5D"), std::string("\033[15~"),
                               std::string("\033OA"), std::string("\033OD")}) {
    for (char c : sequence) {
      expect(decoder.feed(c, now) == -1, "complete CSI and SS3 sequences must be discarded");
      now += .001;
    }
    expect(decoder.feed('w', now) == 'w', "after a sequence a real new key must pass");
    now += 1.;
  }
  expect(decoder.feed('\033', 20.) == -1, "slow CSI starts with a swallowed escape");
  expect(decoder.feed('[', 20.01) == -1, "slow CSI prefix must be swallowed");
  expect(decoder.feed('A', 20.20) == -1,
         "a delayed arrow tail must never become the uppercase A movement command");
  expect(decoder.feed('w', 20.21) == 'w', "slow CSI completion releases the parser");
  expect(decoder.feed('\033', 21.) == -1, "slow SS3 starts with a swallowed escape");
  expect(decoder.feed('O', 21.01) == -1, "slow SS3 prefix must be swallowed");
  expect(decoder.feed('D', 21.20) == -1,
         "a delayed SS3 tail must never become the uppercase D movement command");
  expect(decoder.feed('w', 21.21) == 'w', "slow SS3 completion releases the parser");
  expect(decoder.feed('\033', 22.) == -1, "a new bare escape is swallowed");
  expect(decoder.feed('O', 22.06) == 'O',
         "after bare escape expiry the independent release-control key must remain available");

  now = 30.;
  for (char c : std::string("\033[200~")) {
    expect(decoder.feed(c, now) == -1, "bracketed-paste start must not become a menu command");
    now += .001;
  }
  for (char c : std::string("WwasdJjLleEXxmMtTqQ+- 1234\n\r\033[201X")) {
    expect(decoder.feed(c, now) == -1,
           "paste payload including movement, emergency and quit keys must be swallowed");
    now += .2;
  }
  for (char c : std::string("still pasted W A D E X")) {
    expect(decoder.feed(c, now) == -1, "an incorrect paste terminator must not expose commands");
    now += 1.;
  }
  for (char c : std::string("\033[201~")) {
    expect(decoder.feed(c, now) == -1, "bracketed-paste end itself must be swallowed");
    now += .001;
  }
  expect(decoder.feed('W', now) == 'W', "a new real key after paste termination must pass");
  expect(decoder.feed('E', now + .001) == 'E', "a real emergency key remains available after paste");
}

void intent_lifetime_and_explicit_resume() {
  KeyboardIntent intent;
  expect(!intent.sample(10.).nonzero(), "no keyboard intent exists at startup");
  intent.key('w', .1f, 10.);
  expect(intent.sample(10.299).forward == .1f, "fresh key intent permits bounded motion");
  expect(!intent.sample(10.30).nonzero(), "key intent expires after exactly 300 ms");
  expect(!intent.sample(10.9).nonzero(), "late sampling cannot revive expired keyboard intent");
  auto state = ready();
  intent.key('a', .1f, 20.);
  for (double now : {20.1, 20.2, 20.4}) {
    state.received = now; ++state.sequence;
    expect(fresh(state, now), "new telemetry itself is fresh");
  }
  expect(!intent.sample(20.4).nonzero(), "state refresh never renews key intent");
  intent.key('j', .1f, 30.);
  intent.key('j', .1f, 30.2);
  expect(intent.sample(30.499).yaw == .1f, "only another key repeat renews intent");
  expect(!intent.sample(30.5).nonzero(), "repeat has its own 300 ms expiry");
  intent.key('s', .1f, 40.);
  intent.stop();
  expect(!intent.sample(40.1).nonzero(), "explicit stop immediately clears intent");
  state = ready(1, 50.);
  intent.key('w', .1f, 50.);
  applyControlLost(state);
  intent.stop();
  expect(!movementDeny(state, 50.1).empty(), "loss of ownership rejects a still-connected SDK");
  applyControlSource(state, 1);
  expect(!movementDeny(state, 50.1).empty(), "APP ownership cannot send old demand");
  applyControlSource(state, 2); state.received = 50.15; ++state.sequence;
  expect(!movementDeny(state, 50.2).empty(), "SDK source telemetry cannot silently restore owned latch");
  state.owned = true;  // A successful new explicit Take transaction, not telemetry.
  expect(movementDeny(state, 50.2).empty(), "explicit reacquisition can permit new keyboard motion");
  expect(!intent.sample(50.2).nonzero(), "reacquiring control must not restore the old demand");
  intent.key('w', .1f, 50.2);
  expect(intent.sample(50.25).forward == .1f, "new explicit input is required after reacquisition");
}
}  // namespace

int main() {
  try {
    standing_and_posture();
    admission_and_freshness();
    real_transition_and_ownership_contract();
    selected_mode_is_a_draft_until_stand();
    normalized_keyboard_motion();
    reported_telemetry_does_not_create_motion_authority();
    terminal_sequences_are_not_commands();
    intent_lifetime_and_explicit_resume();
    std::cout << "manual_control_core: " << checks << " checks passed (no SDK/ROS)\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "manual_control_core failed at check " << checks << ": " << e.what() << '\n';
    return 1;
  }
}
