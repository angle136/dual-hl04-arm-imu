"""Offline J7 red-line regression. Uses Python standard library and the versioned URDF model.

Run with python -B apps/arm_imu/validate_position_ik.py. This exercises a
numerical reference of arm_ik.c. No compilation, board access or MATLAB.
"""
import math
import random
import re
from typing import NamedTuple

import validate_retargeting as ref


MAX_STEP = ref.constant('ARM_IK_MAX_OUTPUT_DELTA_RAD')
MAX_CHANGE = ref.constant('ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD')
ATTITUDE = ref.constant('ARM_IK_ROTATION_WEIGHT')
MAX_TURN = ref.constant('ARM_IK_ROTATION_STEP_RAD')
PREDICT = ref.constant('ARM_IK_CONTINUITY_PREDICTOR_WEIGHT')
DAMPING = ref.constant('ARM_IK_DAMPING')
EXTRA = ref.constant('ARM_IK_EXTRA_DAMPING')
GAIN = ref.constant('ARM_IK_DAMPING_GAIN')
START = ref.constant('ARM_IK_DAMPING_START_M')
FINE_RANGE = ref.constant('ARM_IK_FINE_RANGE_M')
FINE_GAIN = ref.constant('ARM_IK_FINE_GAIN')
LENGTHS = [float(re.search(r'set\(ARM_IMU_' + name + r'_LENGTH_M\s+([\d.]+)', ref.CONFIG)[1])
           for name in ('UPPER', 'FOREARM', 'HAND')]
NEUTRAL = [0., ref.NEUTRAL_J2_OFFSET, 0., 0., 0., 0., 0.]
HOME, HOME_ROTATION, _ = ref.fk(NEUTRAL)
SHOULDER = ref.joint_center(NEUTRAL, 1)
SCALE = ref.norm(ref.sub(HOME, SHOULDER)) / sum(LENGTHS)


def stopping_step(distance):
    """Largest feasible speed with enough room for all subsequent braking steps."""
    return min([MAX_STEP] + [distance/n + MAX_CHANGE*(n-1)/2
                             for n in range(1, math.ceil(MAX_STEP/MAX_CHANGE)+1)])


def constrained_solve(hessian, rhs, low, high):
    """Active-set solve of the box-constrained 7D damped normal equations."""
    active = [0] * 7
    for count in range(1, ref.ITERATIONS + 1):
        matrix = [row[:] for row in hessian]
        vector = rhs[:]
        for i, side in enumerate(active):
            if side:
                matrix[i] = [0.] * 7
                matrix[i][i] = 1.
                vector[i] = low[i] if side < 0 else high[i]
        step = ref.solve_linear(matrix, vector)
        violation, index = 1e-7, None
        for i, x in enumerate(step):
            gap = max(low[i] - x, x - high[i])
            if not active[i] and gap > violation:
                violation, index = gap, i
        if index is not None:
            active[index] = -1 if step[index] < low[index] else 1
            continue
        violation = 1e-8
        for i, side in enumerate(active):
            gradient = sum(x*y for x, y in zip(hessian[i], step)) - rhs[i]
            if side * gradient > violation:
                violation, index = side * gradient, i
        if index is None:
            break
        active[index] = 0
    return [min(high[i], max(low[i], x)) for i, x in enumerate(step)], count


def advance(q, previous, target, rotation):
    """One IK update. The target contains the mapped hand point and orientation."""
    point, actual, jacobian = ref.fk(q)
    e = ref.sub(target, point)
    turn = ref.rotation_log(ref.matmul(rotation, ref.transpose(actual)))
    fraction = min(1., MAX_TURN / max(ref.norm(turn), 1e-10))
    damp2 = DAMPING**2 + min(EXTRA**2, max(0., GAIN*(ref.norm(e)-START)))
    gain = FINE_GAIN + (1-FINE_GAIN)*min(1., ref.norm(e)/FINE_RANGE)
    e = [x*gain for x in e]
    columns = ref.transpose(jacobian)
    hessian = [[sum(x[k]*y[k] + ATTITUDE**2*x[k+3]*y[k+3] for k in range(3))
                + damp2*(i == j) for j, y in enumerate(columns)] for i, x in enumerate(columns)]
    rhs = [sum(x[k]*e[k] + ATTITUDE**2*fraction*x[k+3]*turn[k] for k in range(3))
           + damp2*PREDICT*previous[i] for i, x in enumerate(columns)]
    low = [max(previous[i]-MAX_CHANGE, -stopping_step(q[i]-ref.LOW[i])) for i in range(7)]
    high = [min(previous[i]+MAX_CHANGE, stopping_step(ref.HIGH[i]-q[i])) for i in range(7)]
    assert all(a <= b+1e-8 for a, b in zip(low, high))
    step, count = constrained_solve(hessian, rhs, low, high)
    return [min(ref.HIGH[i], max(ref.LOW[i], q[i]+step[i])) for i in range(7)], count


def target_for(angles):
    """Three independent sensor rotations after KEY zero, with optional hand yaw."""
    up, uy, fp, fy, hp, hr, hy = (*angles, 0.) if len(angles) == 6 else angles
    rotations = [ref.rpy(v) for v in ((0, up, uy), (0, fp, fy), (hr, hp, hy))]
    hand = [sum(r[i][0]*length for r, length in zip(rotations, LENGTHS)) for i in range(3)]
    point = ref.add(SHOULDER, ref.mv(ref.MAP, [SCALE*x for x in hand]))
    relative = ref.matmul(ref.matmul(ref.MAP, rotations[-1]), ref.transpose(ref.MAP))
    return point, ref.matmul(relative, HOME_ROTATION)


class Frame(NamedTuple):
    mm: float
    degrees: float
    step: float
    change: float
    solves: int


def run(samples, initial=NEUTRAL):
    """Compute metrics from the transmitted joint positions, including all transient frames."""
    q, previous = initial[:], [0.]*7
    frames = []
    for target, rotation in samples:
        next_q, work = advance(q, previous, target, rotation)
        step = ref.sub(next_q, q)
        change = ref.sub(step, previous)
        residual = ref.residual(next_q, target, rotation)
        frame = Frame(1000*ref.norm(residual[:3]), math.degrees(ref.norm(residual[3:])),
                      max(map(abs, step)), max(map(abs, change)), work)
        assert all(math.isfinite(x) for x in frame)
        assert all(lo <= x <= hi for x, lo, hi in zip(next_q, ref.LOW, ref.HIGH))
        assert frame.step <= MAX_STEP+1e-6 and frame.change <= MAX_CHANGE+1e-6, frame
        assert 1 <= work <= ref.ITERATIONS
        frames.append(frame)
        previous, q = step, next_q
    return frames


def statistics(values):
    ordered = sorted(values)
    return (max(values), ordered[math.ceil(.95*len(ordered))-1],
            math.sqrt(sum(x*x for x in values)/len(values)))


def report(label, frames):
    mm, deg, step, change, work = zip(*frames)
    peak, p95, rms = statistics(mm)
    print(f'{label:21} {len(frames):5}  {peak:7.3f}/{p95:7.3f}/{rms:7.3f} mm  '
          f'rot95 {statistics(deg)[1]:6.2f} deg  step {max(step):.4f}  '
          f'change max/rms {max(change):.4f}/{statistics(change)[2]:.4f}  '
          f'solves mean/max {sum(work)/len(work):.2f}/{max(work)}')
    return peak, p95, rms


def trajectories():
    """First two trajectories retain the original benchmark parameters."""
    bend, compound = [], []
    for i in range(241):
        a = math.sin(2*math.pi*i/240)
        b = math.sin(math.pi*i/240)**2
        bend.append(target_for((.12*a, .32*a, .78*b, .22*a, -.52*a, .38*a)))
        compound.append(target_for((.22*a, .48*a, .62*b, -.35*a, .43*a, -.52*a)))
    yield 'bend-return', bend
    yield 'compound', compound
    for name, angles in [
        ('lower-and-bend', (.9, .12, .15, .1, .1, 0)),
        ('raise-forearm', (.2, -1., -1.35, -.2, -.87, .51)),
        ('diagonal-reach', (.6, .65, .64, .65, .61, .1)),
        ('overhead', (-1.4, 0, -1.4, 0, -1.4, 0)),
        ('side-sweep', (0, 1.48, 0, 1.48, 0, 0)),
        ('wrist-roll', (0, 0, 0, 0, 0, 1.2)),
        ('deep-down', (1.3, 0, 1.3, 0, 1.3, 0)),
    ]:
        yield name, [target_for([x*math.sin(math.pi*i/300)**2 for x in angles]) for i in range(301)]


def held_targets():
    """Use fixed samples so parameter changes are compared on identical data."""
    rng = random.Random(20261216)
    for spans in [[(-.35, .35), (-.65, .65), (0., .9), (-.6, .6), (-.65, .65), (-.8, .8)],
                  [(-1.5, 1.5)]*6]:
        yield [target_for([rng.uniform(lo, hi) for lo, hi in spans]) for _ in range(48)]


def red_line_floor(target, j2_min=None):
    """Conservative lower bound in mm, independent of the IK algorithm.

    J1 swings J3 around a circle. Relax J1's limits and minimize the distance
    to that circle for each sampled J2. Subtract the maximum half-grid travel
    to cover the continuous J2 range. Bound J3-to-J7 by the triangle inequality
    through selected points on the J4, J5 and J6 rotation axes.
    The inter-axis segment lengths stay constant under the joint rotations.
    """
    lo = ref.LOW[1] if j2_min is None else j2_min
    step = (ref.HIGH[1]-lo)/1000
    assert ref.XYZ[0][0:2] == [0., 0.] and ref.ORIGINS[0] == ref.rz(0.)
    nearest = math.inf
    for i in range(1001):
        j3 = ref.joint_center([0., lo+i*step, 0., 0., 0., 0., 0.], 2)
        nearest = min(nearest, math.hypot(math.hypot(*j3[:2])-math.hypot(*target[:2]), j3[2]-target[2]))
    nearest -= ref.norm(ref.XYZ[2])*step/2
    # Shift intermediate points along the corresponding joint axes. Each
    # link vector is then expressed in the previous joint's local frame.
    shifts = [0., 0., 0., .057, -.060, .069, 0.]
    reach = 0.
    for i in range(3, 7):
        link = ref.add(ref.XYZ[i], ref.mv(ref.ORIGINS[i], [0., 0., shifts[i]]))
        link[2] -= shifts[i-1]
        reach += ref.norm(link)
    return 1000*max(0., nearest-reach)


def check_noise_and_reversal():
    """Limit synthetic stationary jitter, rapid tracking and a discontinuous reversal."""
    rng = random.Random(17)
    angles = (.2, .1, .6, .24, .04, .15, .09)
    noisy = [target_for([x+rng.gauss(0., .002) for x in angles]) for _ in range(201)]
    frames = run([target_for(angles)]*150 + noisy)[150:]
    peak, _, _ = report('rest with noise', frames)
    assert peak < 1. and statistics([f.change for f in frames])[2] < .004
    fast = [target_for((.3*math.sin(i*.12), .75*math.sin(i*.061), .92*math.sin(i*.1),
                        .3*math.sin(i*.14), -.45*math.sin(i*.15), .82*math.sin(i*.04),
                        .3*math.sin(i*.09))) for i in range(401)]
    peak, p95, _ = report('rapid motion', run(fast))
    assert peak < 15 and p95 < 3
    left = target_for((.22, .9, .25, .9, .42, .2, .9))
    right = target_for((-.3, -.8, .1, -.9, -.3, -.1, -.8))
    reverse = run([left]*8 + [right]*14 + [left]*80)
    report('abrupt switches', reverse)
    assert max(f.mm for f in reverse[-10:]) < 5


def main():
    ref.check_sources()
    ref.check_math()
    assert ref.norm(ref.sub(target_for([0.]*6)[0], HOME)) < 2e-6
    assert max(f.mm for f in run([target_for([0.]*6)]*25)) < .002
    print('Red line max/P95/RMS, orientation P95, joint step and step change in rad per update')
    for name, samples in trajectories():
        frames = run(samples)
        peak, p95, _ = report(name, frames)
        if name == 'deep-down':
            floor = red_line_floor(samples[150][0])
            local = red_line_floor(samples[150][0], 0.)
            print(f'Deep-down error floors: all branches >= {floor:.2f} mm, J2 >= 0 branch >= {local:.2f} mm')
            assert 0 < floor <= local <= frames[150].mm <= local + 15
            assert peak < 75 and frames[-1].mm < 1
        else:
            assert peak < 5 and p95 < 3, name
        if name == 'wrist-roll':
            assert max(f.degrees for f in frames) < 5
    check_noise_and_reversal()
    for group, targets in zip(('standard', 'wide'), held_targets()):
        results = [run([target]*100) for target in targets]
        for tick in (24, 60, 100):
            frames = [row[tick-1] for row in results]
            report(f'{group} at {tick}', frames)
        count = sum(f.mm < 5 for f in frames)
        print(f'{group} within 5 mm after 100 updates: {count}/{len(frames)}')
        for index, frame in enumerate(frames):
            if frame.mm >= 5:
                floor = red_line_floor(targets[index][0])
                print(f'{group} #{index+1} residual {frame.mm:.2f} mm, lower bound {floor:.2f} mm')
                assert 5 < floor <= frame.mm
        assert count >= (48 if group == 'standard' else 47)

    # Approximate URDF-relative angles read from the viewer. The two sensor
    # goals are synthetic, since screenshots do not contain IMU quaternions.
    for index, (relative, angles) in enumerate([
        ([-.0593, 1.1905, .4509, -1.682, 1.1979, .9506, 1.5616], (1.16, .1, 0., .2, 0., 0.)),
        ([-.04, 1.8, .0976, -2.0323, 1.6379, 1.2785, 2.], (.08, .74, -1.35, .2, -.65, 0.)),
    ], 1):
        initial = [x*s for x, s in zip(relative, ref.SIGN)]
        target = target_for(angles)
        before = 1000*ref.norm(ref.residual(initial, *target)[:3])
        frames = run([target]*100, initial)
        print(f'Large offset {index} at 0/24/60/100 updates: {before:.2f}/'
              f'{frames[23].mm:.2f}/{frames[59].mm:.2f}/{frames[-1].mm:.2f} mm')
        assert before > 300 and max(f.mm for f in frames[-20:]) < 5
    print('PASS: numerical reference only. No firmware, MATLAB or board execution.')


if __name__ == '__main__':
    main()
