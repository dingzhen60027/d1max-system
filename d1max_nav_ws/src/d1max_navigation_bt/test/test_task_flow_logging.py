"""Read-only source wiring checks for event logs; no ROS or robot process.

Runtime transition semantics are exercised by the real BehaviorTree.CPP
tests in test_engine.cpp. These checks only prevent silently losing the
task-specific evidence again, or moving it into every control/status tick.
"""
from pathlib import Path
import re
import subprocess


SOURCE = (Path(__file__).parents[1] / 'src' / 'navigator_node.cpp').read_text()


def test_task_lifecycle_events_have_explicit_identity_and_original_goal_time():
    events = set(re.findall(r'logTaskEvent\([^;]*?,"([a-z_]+)"', SOURCE))
    assert events == {'goal_accepted', 'compute_requested', 'compute_rejected',
                      'compute_result', 'route_committed', 'follow_requested',
                      'follow_rejected', 'follow_result', 'task_finished',
                      'retirement_started', 'public_result'}
    function = SOURCE.split('  void logTaskEvent(', 1)[1].split('  bool taskFollower()', 1)[0]
    for field in ('task_id', 'route_id', 'route_hash', 'goal_source_ns',
                  'cancellation_requested', 'current_task', 'reason', 'sequence'):
        assert '"' + field + '"' in function
    assert 'goalStamp(task.goal)' in function
    assert 'noexcept' in function and 'catch(...)' in function


def test_diagnostic_log_is_not_a_per_tick_or_feedback_state_machine():
    for start, end in (('  void tick() {', '  void preparationTick()'),
                       ('  void publishStatus() {', '\n  std::string session_,')):
        assert 'logTaskEvent(' not in SOURCE.split(start, 1)[1].split(end, 1)[0]
    for match in re.finditer(r'options\.feedback_callback = \[task\]', SOURCE):
        callback = SOURCE[match.start():].split('\n    };', 1)[0]
        assert 'logTaskEvent(' not in callback


def test_late_results_and_public_stop_outcome_remain_separate_events():
    for operation in ('compute', 'follow'):
        callback = SOURCE.split(f'options.result_callback = [this, task](const {operation.title()}Handle', 1)[1]
        callback = callback.split('\n    };', 1)[0]
        assert callback.index('"' + operation + '_result"') < callback.index('if (!accepted) return;')
        assert '"result_accepted",accepted' in callback
        assert '"worker_retirement_confirmed"' in callback
    public = SOURCE.split('  void completePublicResult(', 1)[1].split('  void reclaimCompletedTasks()', 1)[0]
    assert public.index('if (!task->finished || task->public_terminal) return;') < public.index('"public_result"')
    assert '"physical_stop_required"' in public and '"measured_stop_confirmed"' in public


def test_public_result_separates_task_cancel_from_legal_action_transport_terminal():
    public = SOURCE.split('  void completePublicResult(', 1)[1].split('  void reclaimCompletedTasks()', 1)[0]
    assert 'publicResultSummary(' in public
    assert 'task->action && task->action->is_canceling()' in public
    assert 'task->cancellation_requested&&intentionalTaskCancellation(task->finish_reason)' in public
    assert '{"canceled",summary.outcome=="canceled"}' in public
    assert '{"action_canceled",completion==PublicCompletion::Canceled}' in public
    assert '{"action_status",task->public_action_status}' in public
    assert 'if (completion == PublicCompletion::Canceled) task->action->canceled(result);' in public
    assert 'else task->action->abort(result);' in public
    assert 'task->public_result_outcome = summary.outcome;' in public
    # Only the current task owns the displayed outcome; a late old result
    # stays in its Task object and cannot relabel a newer admitted goal.
    status = SOURCE.split('  void publishStatus()', 1)[1]
    assert 'out["result_outcome"] = current_->public_result_outcome;' in status
    assert 'out["result_action_status"] = current_->public_action_status;' in status


def test_late_stop_resolves_live_obligation_without_rewriting_delivered_result(tmp_path):
    # Compile the ACTUAL production cleanup method, with only its Task storage
    # and measured-stop reader replaced. No ROS graph, SDK or duplicated fix.
    method = SOURCE.split('  static void clearResolvedStopError(Task& task) {', 1)[1]
    method = '  static void clearResolvedStopError(Task& task) {' + method.split(
        '  bool softwareOperationsDone()', 1)[0]
    program = r'''
#include "d1max_navigation_bt/runtime_policy.hpp"
#include <cassert>
#include <string>
using namespace d1max_navigation_bt;
struct Task {
  bool execution=false,follower=true,physical=true,stopped=false;
  bool public_terminal=true,finish_success=false,cancellation_requested=true;
  std::string execution_retirement_error="physical_stop_unconfirmed",retirement_error;
  std::string phase="failed",reason="physical_stop_unconfirmed";
  std::string finish_reason="sdk_manual_takeover",public_result_outcome="failed";
};
bool physicalRequired(const Task& task){return task.physical;}
bool stopConfirmed(const Task& task){return task.stopped;}
struct Production {
''' + method + r'''
};
int main() {
  Task task;
  Production::clearResolvedStopError(task);
  assert(task.execution_retirement_error=="physical_stop_unconfirmed");
  assert(!replacementTaskMayTick(false,"previous_physical_stop_unconfirmed"));
  assert(task.phase=="failed"&&task.reason=="physical_stop_unconfirmed");
  task.stopped=true;
  Production::clearResolvedStopError(task);
  assert(task.execution_retirement_error.empty());
  assert(task.phase=="failed"&&task.reason=="physical_stop_unconfirmed");
  assert(task.public_result_outcome=="failed");
  assert(replacementTaskMayTick(true,""));
  assert(completedTaskReclaimable(false,true,true,false,false,true,true,true));
  Production::clearResolvedStopError(task); // repeated measured status is idempotent
  assert(task.phase=="failed"&&task.reason=="physical_stop_unconfirmed");
  Task pending;pending.public_terminal=false;pending.stopped=true;
  Production::clearResolvedStopError(pending);
  assert(pending.execution_retirement_error.empty());
  const auto result=publicResultSummary(true,false,false,false,false,
    intentionalTaskCancellation(pending.finish_reason),false);
  assert(result.outcome=="canceled"); // first result may use newly confirmed stop
  Task worker_fault;worker_fault.stopped=true;worker_fault.retirement_error="worker_error";
  Production::clearResolvedStopError(worker_fault);
  assert(worker_fault.execution_retirement_error.empty());
  assert(worker_fault.retirement_error=="worker_error");
  assert(worker_fault.phase=="failed"&&worker_fault.public_result_outcome=="failed");
  Task no_owner;no_owner.follower=false;no_owner.stopped=true;
  Production::clearResolvedStopError(no_owner);
  assert(no_owner.execution_retirement_error=="physical_stop_unconfirmed");
}
'''
    source = tmp_path / 'terminal_stop.cpp'
    source.write_text(program)
    executable = tmp_path / 'terminal_stop'
    subprocess.run(['g++', '-std=c++17', '-I',
                    str(Path(__file__).parents[1] / 'include'), str(source),
                    '-o', str(executable)], check=True, capture_output=True, text=True)
    subprocess.run([str(executable)], check=True, capture_output=True, text=True)
