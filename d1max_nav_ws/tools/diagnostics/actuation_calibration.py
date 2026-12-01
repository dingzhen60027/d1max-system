#!/usr/bin/env python3
"""Fit the robot's real response to SDK Move inputs from recorded writer traces.

Read-only. Uses the SDK writer's own 20 Hz trace (~/.ros/d1max-traces/sdk-*):
for every Move it records the SDK input fraction actually sent and the motion
controller's measured forward speed and yaw rate. Samples where the input has
been steady long enough are paired with the measured output, binned, and fitted
per axis with

    measured = gain * (|fraction| - deadzone),   |fraction| > deadzone

The fitted gains are what the runtime motion profile's linear basis needs
(`forward_scale_mps`, `yaw_scale_radps`) so that a commanded SI velocity is the
velocity the robot actually moves at. Nothing here is specific to one robot,
gait or site: re-run it on new traces after any change of mode, payload or SDK.

Coverage matters: the fit only describes inputs that were actually held. The
report prints the held range; a deadzone below the lowest held nonzero input is
an extrapolation, not a measurement (V4-era traces hold forward inputs only at
0, ~0.31 and 0.5). Measure low inputs with a dedicated held-input run.

--lag additionally fits each axis' response timing over every write segment:
the measured velocity as the input, scaled by the fitted gain, delayed by D and
passed through a first-order lag tau (least squares on a D x tau grid). A ramp
command is trailed by D + tau; the profile records both
(`forward_response_delay_s`, `forward_response_time_constant_s`, ...) and the
follower reads its feed-forward speed that far ahead. Needs numpy and scipy.

Usage:
  actuation_calibration.py [--traces DIR] [--since YYYY-MM-DD] [--lag] [--json]
"""
import argparse
import datetime as dt
import glob
import json
import math
import os
import statistics
from pathlib import Path

# Index of fields in a writer trace "M" event (sdk_command_trace.hpp).
SELECTED, SELECTED_NS, RAW_FORWARD, RAW_YAW = 7, 10, 19, 21
FORWARD, YAW, MEASURED_FORWARD, MEASURED_YAW = 22, 24, 35, 36


def load_session(directory):
    """Time-ordered (t, forward_fraction, yaw_fraction, measured_forward, measured_yaw)."""
    samples = []
    for path in sorted(glob.glob(os.path.join(directory, 'trace-*.jsonl'))):
        with open(path, errors='replace') as stream:
            for line in stream:
                try:
                    payload = json.loads(line).get('payload') or {}
                except ValueError:
                    continue
                base = payload.get('base_ns')
                for event in payload.get('events', []):
                    if (not event or event[0] != 'M' or len(event) <= MEASURED_YAW
                            or not event[SELECTED] or event[SELECTED_NS] is None or base is None):
                        continue
                    values = [event[i] for i in (FORWARD, YAW, MEASURED_FORWARD, MEASURED_YAW)]
                    if all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
                        samples.append(((base + event[SELECTED_NS]) * 1e-9, *values))
    samples.sort()
    return samples


def steady_pairs(samples, axis, settle_s, tolerance):
    """(|fraction|, measured in the same direction) after the input held still for settle_s."""
    fraction_index, measured_index = (1, 3) if axis == 'forward' else (2, 4)
    pairs, start = [], 0
    for i, sample in enumerate(samples):
        while samples[start][0] < sample[0] - settle_s:
            start += 1
        window = samples[start:i + 1]
        if len(window) < 3 or sample[0] - window[0][0] < .8 * settle_s:
            continue
        # A gap in writes (task boundary, stop) is not a steady input.
        if any(b[0] - a[0] > .25 for a, b in zip(window, window[1:])):
            continue
        value = sample[fraction_index]
        if value == 0. or max(abs(s[fraction_index] - value) for s in window) > tolerance:
            continue
        pairs.append((abs(value), math.copysign(1., value) * sample[measured_index]))
    return pairs


def binned(pairs, width, minimum_count):
    bins = {}
    for fraction, measured in pairs:
        bins.setdefault(math.floor(fraction / width), []).append((fraction, measured))
    rows = []
    for key in sorted(bins):
        values = bins[key]
        if len(values) >= minimum_count:
            rows.append((statistics.median(v[0] for v in values),
                         statistics.median(v[1] for v in values), len(values)))
    return rows


def fit(rows):
    """Weighted least squares of measured = gain * (fraction - deadzone)."""
    weight = sum(n for _, _, n in rows)
    if len(rows) < 2 or weight == 0:
        return None
    mean_f = sum(f * n for f, _, n in rows) / weight
    mean_m = sum(m * n for _, m, n in rows) / weight
    var = sum(n * (f - mean_f) ** 2 for f, _, n in rows)
    if var <= 0:
        return None
    gain = sum(n * (f - mean_f) * (m - mean_m) for f, m, n in rows) / var
    if gain <= 0:
        return None
    deadzone = max(0., mean_f - mean_m / gain)
    residual = sum(n * (m - gain * max(0., f - deadzone)) ** 2 for f, m, n in rows)
    total = sum(n * (m - mean_m) ** 2 for _, m, n in rows) or 1.
    return dict(gain=gain, deadzone_fraction=deadzone, r_squared=1. - residual / total, samples=weight)


def lag_fit(sessions, axis, gain, step=.01, grid=.02, maximum=.6):
    """Least-squares pure delay D and first-order lag tau of one axis' response."""
    import numpy as np
    from scipy.signal import lfilter
    fraction_index, measured_index = (1, 3) if axis == 'forward' else (2, 4)
    segments = []
    for directory in sessions:
        samples = np.array(load_session(directory))
        if len(samples) < 40:
            continue
        times = samples[:, 0]
        # A gap in writes (task boundary, stop) separates independent segments.
        for index in np.split(np.arange(len(times)), np.where(np.diff(times) > .25)[0] + 1):
            if len(index) < 60 or np.max(np.abs(samples[index, fraction_index])) < .05:
                continue
            t = times[index]
            uniform = np.arange(t[0], t[-1], step)
            held = np.searchsorted(t, uniform, side='right') - 1  # inputs are held between writes
            segments.append((samples[index, fraction_index][held],
                             np.interp(uniform, t, samples[index, measured_index])))
    count = sum(len(u) for u, _ in segments)
    if not segments:
        return None
    best = None
    for delay in np.arange(0., maximum + 1e-9, grid):
        shift = int(round(delay / step))
        for tau in np.arange(0., maximum + 1e-9, grid):
            pole = np.exp(-step / tau) if tau > 0 else 0.
            error = 0.
            for u, measured in segments:
                delayed = np.concatenate([np.full(shift, u[0]), u[:len(u) - shift]]) if shift else u
                response = lfilter([1 - pole], [1, -pole], delayed, zi=[pole * delayed[0]])[0] if tau > 0 else delayed
                error += float(np.sum((measured - gain * response) ** 2))
            if best is None or error < best[0]:
                best = (error, float(delay), float(tau))
    return dict(delay_s=round(best[1], 3), time_constant_s=round(best[2], 3),
                ramp_lag_s=round(best[1] + best[2], 3), rms=round((best[0] / count) ** .5, 4),
                segments=len(segments), samples=count, grid_s=grid)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--traces', type=Path, default=Path.home() / '.ros/d1max-traces')
    parser.add_argument('--since', help='only SDK sessions started on or after this date (YYYY-MM-DD)')
    parser.add_argument('--settle', type=float, default=.8, help='seconds the input must hold still')
    parser.add_argument('--tolerance', type=float, default=.012, help='allowed input change while held')
    parser.add_argument('--min-bin', type=int, default=15, help='minimum samples per bin')
    parser.add_argument('--lag', action='store_true', help='also fit response delay and time constant')
    parser.add_argument('--json', action='store_true', help='print only the fitted result as JSON')
    args = parser.parse_args()

    since = dt.datetime.fromisoformat(args.since).timestamp() if args.since else 0.
    sessions = []
    for directory in sorted(glob.glob(str(args.traces / 'sdk-*'))):
        try:
            started = int(directory.rsplit('-', 1)[1]) * 1e-9
        except (IndexError, ValueError):
            continue
        if started >= since:
            sessions.append(directory)
    result = dict(schema=1, method='steady_state_linear_with_deadzone', traces=str(args.traces),
                  sdk_sessions=len(sessions), settle_s=args.settle, tolerance=args.tolerance, axes={})
    for axis, width in (('forward', .025), ('yaw', .02)):
        pairs = []
        for directory in sessions:
            pairs.extend(steady_pairs(load_session(directory), axis, args.settle, args.tolerance))
        rows = binned(pairs, width, args.min_bin)
        held = [f for f, _, _ in rows if f > width]
        result['axes'][axis] = dict(fit=fit(rows), bins=[dict(fraction=round(f, 4), measured=round(m, 4), n=n)
                                                         for f, m, n in rows],
                                    held_nonzero_range=[round(min(held), 4), round(max(held), 4)] if held else None)
        model = result['axes'][axis]['fit']
        if args.lag and model:
            result['axes'][axis]['lag'] = lag_fit(sessions, axis, model['gain'])
    if args.json:
        print(json.dumps(result, indent=2))
        return
    print(f"{len(sessions)} SDK sessions from {args.traces}")
    for axis, unit in (('forward', 'm/s'), ('yaw', 'rad/s')):
        data = result['axes'][axis]
        print(f"\n== {axis}: steady SDK input fraction -> measured {unit}")
        print('  fraction  measured      n   measured/fraction')
        for row in data['bins']:
            print(f"  {row['fraction']:8.3f}  {row['measured']:8.3f}  {row['n']:5d}   {row['measured']/row['fraction']:8.3f}")
        model = data['fit']
        if model:
            print(f"  fit: gain={model['gain']:.3f} {unit} per unit, deadzone={model['deadzone_fraction']:.3f}, "
                  f"R^2={model['r_squared']:.3f}, samples={model['samples']}")
            low, high = data['held_nonzero_range'] or (None, None)
            if low is not None:
                print(f"  held nonzero inputs span {low:.3f}..{high:.3f}; below {low:.3f} the deadzone "
                      "is extrapolated, not measured")
        else:
            print('  fit: not enough steady data')
        lag = data.get('lag')
        if lag:
            print(f"  lag: delay={lag['delay_s']:.2f} s, time constant={lag['time_constant_s']:.2f} s "
                  f"(ramp lag {lag['ramp_lag_s']:.2f} s), rms={lag['rms']:.4f} {unit}, "
                  f"{lag['segments']} segments")


if __name__ == '__main__':
    main()
