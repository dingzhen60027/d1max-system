"""Passive Navigate result decoding; no ROS graph, cancel or SDK calls."""
from types import SimpleNamespace

import pytest

from d1max_pct_scan.bt_presentation import (
    intentional_task_cancellation, navigation_result_presentation, tree_presentation)


def wire(reason, success=False, schema_version=2):
    return SimpleNamespace(schema_version=schema_version, success=success, reason=reason)


@pytest.mark.parametrize('status', (5, 6))
def test_manual_takeover_task_cancel_is_not_an_algorithm_failure(status):
    shown=navigation_result_presentation(status,wire('sdk_manual_takeover'))
    assert shown['outcome']=='canceled' and shown['label']=='已手动接管'
    assert shown['action_status']==('canceled' if status==5 else 'aborted')
    assert shown['reason']=='sdk_manual_takeover'


@pytest.mark.parametrize('reason', (
    'user_cancelled','action_cancelled','superseded_by_new_task','sdk_software_emergency_stop',
    'navigator_shutdown','owned_supervisor_shutdown','lifecycle_transition_requested',
    'lifecycle_deactivated','lifecycle_shutdown','validated_initial_pose_requested:request-123'))
def test_known_operator_cancellations_preserve_their_exact_reason(reason):
    assert navigation_result_presentation(6,wire(reason))==dict(
        outcome='canceled', action_status='aborted', reason=reason,label='已取消')


@pytest.mark.parametrize('reason', (
    'physical_stop_unconfirmed','previous_worker_cancellation_timeout',
    'no_route','localization_identity_changed','bt_exception:failure','dependency_fault',
    'data_fault','lifecycle_error','validated_initial_pose_requested:',
    'sdk_manual_takeover:physical_stop_unconfirmed','sdk_manual_takeover_failed'))
def test_real_abort_is_not_hidden_by_cancellation_substring(reason):
    shown=navigation_result_presentation(6,wire(reason))
    assert shown['outcome']=='failed' and shown['label']=='任务失败'
    assert shown['reason']==reason
    assert not intentional_task_cancellation(reason)


def test_success_requires_compatible_wire_and_success_flag_not_only_action_status():
    assert navigation_result_presentation(4,wire('measured_arrival',True))['outcome']=='succeeded'
    assert navigation_result_presentation(4,wire('failed'))['outcome']=='failed'
    assert navigation_result_presentation(6,wire('sdk_manual_takeover',True))['outcome']=='failed'
    assert navigation_result_presentation(5,wire('cancel',schema_version=1))['outcome']=='unknown'
    assert navigation_result_presentation(None,wire('cancel'))['outcome']=='unknown'


def test_manual_takeover_label_requires_own_cancel_phase_not_old_reason():
    shown=tree_presentation(dict(phase='canceled',reason='sdk_manual_takeover',
        root_status='IDLE',task_id='old',result_outcome='canceled',result_action_status='aborted'))
    assert shown['label']=='已手动接管' and shown['task_id']=='old'
    assert shown['result_outcome']=='canceled' and shown['result_action_status']=='aborted'
    for phase,label in (('running','执行任务'),('failed','任务失败'),
                        ('switching_goal','切换目标'),('succeeded','任务完成')):
        assert tree_presentation(dict(phase=phase,reason='sdk_manual_takeover'))['label']==label


def test_retirement_error_remains_failure_even_when_worker_keeps_takeover_reason():
    shown=tree_presentation(dict(phase='failed',reason='physical_stop_unconfirmed',
        worker_reason='sdk_manual_takeover',result_outcome='failed',result_action_status='aborted'))
    assert shown['label']=='任务失败'
    assert 'physical_stop_unconfirmed' in shown['detail']
