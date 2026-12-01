"""Bounded, passive rendering of the real tree, never a navigation authority."""


def intentional_task_cancellation(reason):
    """Mirror BT runtime_policy's exact outcome reasons, not its halt mechanism."""
    return reason in {
        'sdk_manual_takeover', 'user_cancelled', 'action_cancelled',
        'superseded_by_new_task', 'sdk_software_emergency_stop',
        'navigator_shutdown', 'owned_supervisor_shutdown', 'lifecycle_transition_requested',
        'lifecycle_deactivated', 'lifecycle_shutdown'} or (
        reason.startswith('validated_initial_pose_requested:') and
        len(reason) > len('validated_initial_pose_requested:'))


def navigation_result_presentation(action_status, result):
    """Interpret Navigate v2 without confusing ROS ABORTED and operator cancel.

    A server-originated takeover cannot legally call GoalHandle.canceled()
    unless the client first sent CancelGoal. The wire reason therefore carries
    its task outcome; only these exact intentional reasons qualify. A retirement
    or physical-stop error replaces that reason and remains a real failure.
    This is presentation only: it does not cancel, retry or authorize a task.
    """
    reason = getattr(result, 'reason', '')
    reason = reason[:240] if isinstance(reason, str) else ''
    # action_msgs/GoalStatus terminal values (kept ROS-independent for tests).
    transport = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(action_status, 'unknown')
    if getattr(result, 'schema_version', None) != 2 or transport == 'unknown':
        return dict(outcome='unknown', action_status=transport,
                    reason=reason, label='任务结果不可用')
    success = getattr(result, 'success', None)
    intentional_cancel = intentional_task_cancellation(reason)
    if transport == 'succeeded' and success is True:
        outcome, label = 'succeeded', '任务完成'
    elif success is False and (transport == 'canceled' or
                              (transport == 'aborted' and intentional_cancel)):
        outcome = 'canceled'
        label = '已手动接管' if reason == 'sdk_manual_takeover' else '已取消'
    else:
        outcome, label = 'failed', '任务失败'
    return dict(outcome=outcome, action_status=transport, reason=reason, label=label)


def awaiting_goal_owner(status, *, pending=False, active=False, task_id=None):
    """A new heartbeat from the old task is not an ACK/result for a new goal.

    Only UUID-scoped Action feedback supplies the submitted goal's task ID.
    This affects presentation, never the retained owner cache or execution.
    A reopened view (no local outstanding request) reads the current owner.
    """
    return bool((pending or active) and
                (not task_id or not isinstance(status, dict) or
                 status.get('task_id') != task_id))


def tree_presentation(status):
    def text(value, limit=160):
        return value[:limit] if isinstance(value, str) else ''
    if not isinstance(status, dict) or not status:
        return dict(label='等待任务状态', detail='', nodes=[], transitions=[])
    phase = text(status.get('phase'))
    root = text(status.get('root_status'))
    labels = {'idle': '等待目标', 'running': '执行任务', 'paused': '等待输入恢复',
              'accepted': '目标已接收', 'computing_route': '计算全局路线',
              'computing': '计算全局路线', 'following_route': '沿路线规划',
              'waiting_worker': '等待全局规划器',
              'following': '沿路线规划', 'waiting_localization': '等待定位',
              'waiting_local_trajectory': '等待局部有效轨迹',
              'waiting_local_map': '等待局部地图', 'waiting_reference': '等待路线接收',
              'recovering_local_trajectory': '局部重新规划',
              'local_contract_failed': '局部接口异常',
              'switching_goal': '切换目标',
              'canceling': '正在取消', 'cancelling': '正在取消',
              'retiring': '等待旧任务退出', 'retiring_task': '等待任务退出', 'succeeded': '任务完成',
              'failed': '任务失败', 'canceled': '已取消', 'cancelled': '已取消'}
    label = labels.get(phase, {'SUCCESS': '任务完成', 'FAILURE': '任务失败',
                              'IDLE': '等待目标', 'RUNNING': '执行任务'}.get(root, '任务状态'))
    active = text(status.get('active_node'))
    reason = text(status.get('reason'), 240)
    worker_reason = text(status.get('worker_reason'), 240)
    # A canceled task may leave an IDLE tree. Show the operator outcome, not
    # FAILURE inferred from the ROS Action transport or stale worker feedback.
    if phase in ('canceled', 'cancelled') and 'sdk_manual_takeover' in (reason, worker_reason):
        label = '已手动接管'
    # This SDK code covers the entire observed working state, not mode alone:
    # mode=STAIR, MOTION_STATUS_STAIR, low gear and head-forward must match.
    # MOTION_STATUS_STAND_UP means the transition, not the required ready state.
    # Render an action hint only for a failed task; a retained old reason must
    # not overwrite a later running/successful task. This grants no authority.
    stair_state_rejected = (
        phase == 'failed' and
        'sdk_grant_rejected:fixed_stair_requires_selected_stair_mode'
        in (reason, worker_reason))
    if worker_reason and worker_reason != reason:
        reason = ' / '.join(x for x in (reason, worker_reason) if x)
    if stair_state_rejected:
        label = '未执行：请确认爬楼梯模式、站立、低速档、机头前向'
        reason = ('SDK 尚未确认所需工作状态。请先在遥控器选择爬楼梯模式，'
                  '确认已站立并显示“登阶模式运动状态”，以及低速档和机头前向；'
                  '待状态更新后重新提交目标。'
                  '原始原因：' + reason)
    task = text(status.get('task_id'), 128)
    nodes = status.get('nodes')
    transitions = status.get('transitions')
    # Never propagate arbitrary nested/oversized data into the panel's 16 KiB contract.
    nodes = [dict(name=text(n.get('name')), status=text(n.get('status'), 16))
             for n in nodes[:24] if isinstance(n, dict)] if isinstance(nodes, list) else []
    transitions = [dict(name=text(n.get('node', n.get('name'))), previous=text(n.get('previous'), 16),
                        current=text(n.get('current'), 16))
                   for n in transitions[-8:] if isinstance(n, dict)] if isinstance(transitions, list) else []
    return dict(label=label, root_status=root, active_node=active, task_id=task,
        result_outcome=text(status.get('result_outcome'), 16),
        result_action_status=text(status.get('result_action_status'), 16),
        detail=' · '.join(x for x in (active, reason) if x), nodes=nodes, transitions=transitions)
