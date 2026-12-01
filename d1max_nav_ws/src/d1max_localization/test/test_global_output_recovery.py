"""Field 2026-11-23 (session e89adc36): the paired map output went dark at
22:11:57 on the stairs and stayed dark for minutes while the matcher kept
verifying corrections and the route follower kept running on odometry.

Contracts pinned here:
- a same-seed consistency fault of the PRIVATE EKF still fails closed at once;
- the filter is rebuilt from the verified contract only after the matcher has
  re-verified a STABLE alignment, rate limited, never from the faulting sample;
- while the paired output is paused under the same identity, the display gets
  the real local odometry composed with the last real alignment, which is
  never a valid pose, typed state, EKF input or motion permission.
"""
import json

import pytest

from d1max_localization.estimation.navigation import NavigationLimits, NavigationState
from d1max_localization.math_utils import compose
from test_navigation_estimation import alignment, local, locked, push_filter
from test_realtime_navigation_output import realtime_boundary


def verified(stamp, x=0.0, seed="seed-a"):
    value = alignment(stamp, seed=seed)
    value["anchor"] = dict(position=[x, 0.0, 0.0], orientation=[0.0, 0.0, 0.0, 1.0])
    value["position"] = [x, 0.0, 0.0]
    return value


def advance(core, start, stop, anchors=lambda t: 0.0, step=0.1, filters=False):
    """Real local odometry plus verified matcher corrections at ~10 Hz."""
    t, last = start, None
    while t <= stop + 1e-9:
        last = round(t, 3)
        assert core.push_local(local(last), last)
        assert core.accept_map(verified(last, anchors(last)), last)
        if filters:
            push_filter(core, last)
        t += step
    return last


def jumped():
    core = locked()
    assert core.output(10.2)
    core.push_local(local(10.22), 10.22)
    push_filter(core, 10.22, x=0.2)
    assert core.output(10.22) is None and core.filter_fault == "global_correction_jump"
    return core


def resume(core, now, seconds=0.2):
    t = now
    while t < now + seconds - 1e-9:
        t = round(t + 0.02, 3)
        core.push_local(local(t), t)
        push_filter(core, t)
    return t


def test_same_seed_jump_fails_closed_then_rebuilds_from_stable_verified_alignment():
    core = jumped()
    now = advance(core, 10.3, 11.1)
    assert core.begin_reset(now) is None  # inside filter_heal_after: still closed
    assert core.filter_fault == "global_correction_jump"
    now = advance(core, 11.2, 11.4)
    key, stamp, target = core.begin_reset(now)
    assert key == core.filter_key == core.key() and not core.filter_fault
    assert target.position == pytest.approx((0.0, 0.0, 0.0))
    assert core.last_heal["reason"] == "global_correction_jump"
    assert core.last_heal["continuity"] == "blended" and core.heal_count == 1
    assert core.reset_ack(key, stamp, now)
    t = resume(core, now)
    output = core.output(t)
    assert output is not None and core.reason == "tracking" and not core.filter_fault


def test_unstable_matcher_alignment_never_rebuilds_the_filter():
    core = jumped()
    now = advance(core, 10.3, 12.5, anchors=lambda t: 0.3 if round(t * 10) % 2 else 0.0)
    assert core.begin_reset(now) is None
    assert core.filter_fault == "global_correction_jump" and core.heal_count == 0


def test_corrections_before_the_fault_are_not_evidence_for_its_repair():
    core = jumped()
    # No verified correction after the fault: the contract simply ages out.
    for t in (10.3, 10.6, 10.9, 11.2, 11.5):
        core.push_local(local(t), t)
    assert core.begin_reset(11.5) is None and core.filter_fault == "global_correction_jump"


def test_rebuilds_are_rate_limited():
    core = jumped()
    now = advance(core, 10.3, 11.4)
    key, stamp, _ = core.begin_reset(now)
    assert core.reset_ack(key, stamp, now)
    t = resume(core, now)
    assert core.output(t) is not None
    t2 = round(t + 0.02, 3)
    core.push_local(local(t2), t2)
    push_filter(core, t2, x=0.2)
    assert core.output(t2) is None and core.filter_fault == "global_correction_jump"
    early = advance(core, round(t2 + 0.1, 3), round(now + 2.5, 3))
    assert early - core.filter_fault_at >= core.limits.filter_heal_after
    assert core.begin_reset(early) is None and core.heal_count == 1
    late = advance(core, round(early + 0.1, 3), round(now + core.limits.filter_heal_interval + 0.1, 3))
    assert core.begin_reset(late) is not None and core.heal_count == 2


def test_stalled_private_filter_is_rebuilt_from_verified_contract():
    core = locked()
    assert core.output(10.2)
    now = advance(core, 10.3, 11.0)
    assert core.output(now) is None and core.reason == "filter_stale"
    assert core.heal_reason(now) == ""  # 0.8 s since the last admitted EKF sample
    now = advance(core, 11.1, 11.4)
    assert core.heal_reason(now) == "filter_stale"
    key, stamp, _ = core.begin_reset(now)
    assert core.last_heal["reason"] == "filter_stale"
    assert core.reset_ack(key, stamp, now)
    assert core.output(resume(core, now)) is not None


def test_unknown_reset_ack_is_still_never_retried_by_recovery():
    core = jumped()
    core.filter_fault = "filter_reset_unknown"
    now = advance(core, 10.3, 11.6)
    assert core.begin_reset(now) is None and core.heal_count == 0


@pytest.mark.parametrize("field,value", [
    ("filter_heal_after", 0.3),        # shorter than the 0.6 s alignment hold
    ("filter_heal_window", 0.1),
    ("filter_heal_interval", 1.0),     # shorter than the 2 s reset timeout
])
def test_recovery_limits_are_bounded(field, value):
    with pytest.raises(ValueError, match="unbounded"):
        NavigationState(NavigationLimits(**{field: value}))


def held_boundary():
    n = realtime_boundary()
    n.publish_global(*n.core.output(10.2))
    assert n.display_alignment[0] == n.core.key()
    n.core.push_local(local(10.22), 10.22)
    push_filter(n.core, 10.22, x=0.2)
    assert n.core.output(10.22) is None and n.core.filter_fault == "global_correction_jump"
    n.now_s.return_value = 10.22
    assert n.publish_local(n.core.local[-1])
    for pub in (n.global_pub, n.state_pair_pub, n.motion_pub, n.map_pub, n.tf, n.pose_continuity_pub):
        pub.reset_mock()
    return n


def test_paused_map_output_keeps_display_body_from_real_odometry_and_last_alignment():
    n = held_boundary()
    n.publish_pose_continuity(None)
    value = json.loads(n.pose_continuity_pub.publish.call_args.args[0].data)
    assert value["available"] and value["motion_usable"] is False
    assert value["quality"] == "map_alignment_held"
    assert value["hold_reason"] == "global_correction_jump"
    assert value["hold_age_sec"] == pytest.approx(0.02)
    state = n.core.local[-1]
    assert value["estimate_stamp_ns"] == round(state.stamp * 1e9)
    assert value["valid_until_ns"] == round(state.stamp * 1e9) + round(n.core.limits.local_timeout * 1e9)
    expected = compose(n.display_alignment[1], state.pose)
    assert value["position"] == pytest.approx(list(expected.position))
    # Only the display map->odom TF; never paired state, EKF input or motion.
    assert n.tf.sendTransform.call_count == 1
    for pub in (n.global_pub, n.state_pair_pub, n.motion_pub, n.map_pub):
        pub.publish.assert_not_called()
    status = n.pose_status(10.22)
    assert not status["valid"] and not status["pose_valid"] and not status["motion_usable"]
    assert n.display_hold_status(10.22) == {
        "active": True, "age_sec": value["hold_age_sec"], "reason": "global_correction_jump"}


def test_held_display_is_withdrawn_by_new_identity_local_fault_or_hold_bound():
    n = held_boundary()
    n.core.map_contract["seed_id"] = "new_seed"
    n.publish_pose_continuity(None)
    assert not json.loads(n.pose_continuity_pub.publish.call_args.args[0].data)["available"]
    n = held_boundary()
    n.core.fault = "local_clock_reset"
    n.publish_pose_continuity(None)
    assert not json.loads(n.pose_continuity_pub.publish.call_args.args[0].data)["available"]
    n = held_boundary()
    n.p["display_hold_max_sec"] = 0.01
    n.publish_pose_continuity(None)
    assert not json.loads(n.pose_continuity_pub.publish.call_args.args[0].data)["available"]
    assert n.display_hold_status(10.22) == {"active": False}


def test_no_held_display_while_a_real_paired_output_exists():
    n = realtime_boundary()
    n.publish_global(*n.core.output(10.2))
    n.publish_pose_continuity(None)
    value = json.loads(n.pose_continuity_pub.publish.call_args.args[0].data)
    assert not value["available"] and value["quality"] == "unavailable"
