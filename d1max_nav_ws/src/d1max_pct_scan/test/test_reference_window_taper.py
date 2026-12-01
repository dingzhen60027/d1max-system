"""Past the solver horizon, a window extends over general terrain only.

Stair terrain must enter the window no earlier than at the solver horizon (as
with a solver-horizon window), and every refresh must still extend the
previous window: SCAN treats a window whose end retreats as a replacement,
not a rolling update.
"""
import pytest

from test_continuous_reference import observation, project, reference

LONG, SOLVER = 5.72, 4.
STAIR_ARC = 8.  # the lower floor is 8 m long, then two 1.118 m stair flights


def long_crossfloor(policy='fixed_stair'):
    from d1max_pct_scan.source_route import SourceRouteBuilder
    from test_continuous_reference import IdentityGroundBridge
    xs = [i*.5 for i in range(37)]  # 0 .. 18 m; route points are at most 1 m apart
    points = [[x, 0., ground_z(x)] for x in xs]
    # lower_floor [0, 16], stair_lower [16, 18], stair_upper [18, 20], upper_floor [20, 36]
    bounds = [('lower_floor', 0, 16, 'floor1', 4), ('stair_lower', 16, 18, 'stair_lower', 4),
              ('stair_upper', 18, 20, 'stair_upper', 8), ('upper_floor', 20, 36, 'floor2', 12)]
    labels, layers = [], []
    for _, a, b, label, layer in bounds:
        labels += [label]*(b-a)
        layers += [layer]*(b-a)
    labels.append('floor2')
    layers.append(12)
    result = dict(layer_ids=layers, source_layer_ids=list(layers), direction='lower_to_upper',
        segments=[dict(name=name, first_index=a, last_index=b, **{'from': f'portal{i}', 'to': f'portal{i+1}'})
                  for i, (name, a, b, _, _) in enumerate(bounds)])
    source = SourceRouteBuilder(bridge=IdentityGroundBridge(), source_map_sha256='a'*64,
        conditioning_sha256='b'*64, tomogram_sha256='c'*64).build(result, points, labels, map_version_id='map')
    core = reference(source=source)
    core.execution_mode_policy = policy
    return core


def ground_z(x):
    return 0. if x <= 8. else (.5*(x-8.) if x <= 10. else 1.)


def window(core, sample, **kwargs):
    return core.window(current_source_ns=sample.body.source_ns,
                       now_monotonic=sample.received_monotonic, **kwargs)


def walk(core, stop_x, step=.25):
    """Yield (core, sample) at each step, crossing portals like the transport."""
    x, t = 0., 0.
    while x <= stop_x+1e-9:
        sample = observation(x=x, z=ground_z(x)+.55, t=t)
        project(core, sample)
        try:
            core.reached_adjacent_portal(current_source_ns=sample.body.source_ns,
                                         now_monotonic=sample.received_monotonic)
        except ValueError:
            pass
        else:
            core = core.prepare_segment_transition(sample, current_source_ns=sample.body.source_ns,
                                                   now_monotonic=sample.received_monotonic)
        yield core, sample
        x, t = x+step, t+step


def test_floor_far_from_stairs_keeps_the_long_window():
    core = long_crossfloor()
    sample = observation()
    project(core, sample)
    w = window(core, sample, horizon_m=LONG, solver_horizon_m=SOLVER)
    assert w.end_arc_m-w.start_arc_m == pytest.approx(LONG)
    assert set(w.point_required_modes) == {'general'}


def test_walk_up_the_stairs_keeps_stair_timing_and_a_forward_moving_end():
    previous = None
    seen_long = seen_taper = seen_stair = seen_upper_long = False
    for core, sample in walk(long_crossfloor(), 12.):
        w = window(core, sample, horizon_m=LONG, solver_horizon_m=SOLVER)
        solver = window(core, sample, horizon_m=SOLVER)
        to_stairs = STAIR_ARC-w.start_arc_m
        has_stair = 'stair' in w.point_required_modes
        on_stairs = core._segments[core._segment]['required_mode'] == 'stair'
        if on_stairs or 0. <= to_stairs < SOLVER-1e-9:
            # Stair terrain in reach: exactly the solver-horizon window.
            assert w.ground_source_xyz == solver.ground_source_xyz
            assert w.point_required_modes == solver.point_required_modes
            seen_stair = seen_stair or has_stair
        elif to_stairs > 0.:
            # Stairs still past the solver horizon: no stair terrain yet,
            # but more route than the solver horizon wherever possible.
            assert not has_stair
            length = w.end_arc_m-w.start_arc_m
            assert SOLVER-1e-9 <= length <= LONG+1e-9
            seen_long = seen_long or length == pytest.approx(LONG)
            seen_taper = seen_taper or SOLVER+.1 < length < LONG-.1
        else:
            assert w.end_arc_m-w.start_arc_m == pytest.approx(LONG)
            seen_upper_long = True
        if previous is not None:
            # SCAN's rolling contract: every refresh adds new route tail.
            assert w.end_arc_m > previous.end_arc_m+.02
        previous = w
    assert seen_long and seen_taper and seen_stair and seen_upper_long


def test_at_rest_just_beyond_the_solver_horizon_plans_on_floor_only():
    # The failed run: at rest about 5 m before the first step.
    *_, (core, sample) = walk(long_crossfloor(), STAIR_ARC-5.)
    w = window(core, sample, horizon_m=LONG, solver_horizon_m=SOLVER)
    assert set(w.point_required_modes) == {'general'}
    assert w.end_arc_m == pytest.approx(STAIR_ARC-5.+SOLVER+.5*(5.-SOLVER))


def test_mode_transaction_policy_floor_windows_are_unchanged():
    for core, sample in walk(long_crossfloor('segment_modes'), 7.5):
        assert (window(core, sample, horizon_m=LONG, solver_horizon_m=SOLVER).ground_source_xyz
                == window(core, sample, horizon_m=LONG).ground_source_xyz)


@pytest.mark.parametrize('solver_horizon', [LONG+.01, .01, '4', float('nan')])
def test_solver_horizon_must_lie_inside_the_window(solver_horizon):
    core = long_crossfloor()
    sample = observation()
    project(core, sample)
    with pytest.raises(ValueError, match='bounded_reference_window_required'):
        window(core, sample, horizon_m=LONG, solver_horizon_m=solver_horizon)
