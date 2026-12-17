"""Offline numerical/static checks; does NOT compile C, start MATLAB or access a probe.

Uses only Python's standard library. C constants are read from arm_ik.c;
the reference model is the versioned JSON snapshot, compared against the live
URDF/MATLAB defaults too when that workspace is available. This is a mathematical
reference implementation, not execution of the MCU binary or a timing/stack test.
"""

import json
import math
from pathlib import Path
import random
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
SOURCE = (ROOT / 'single_board' / 'arm_ik.c').read_text(encoding='utf-8')
MODEL = json.loads((ROOT / 'new_arm_kinematics.json').read_text(encoding='utf-8'))


def numbers(text):
    return [float(x) for x in re.findall(r'(?<![\w.])[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?', text)]


def array(name):
    return numbers(re.search(r'\b' + name + r'\s*\[[^;]+?=\s*\{(.*?)\};', SOURCE, re.S)[1])


def constant(name):
    return float(re.search(r'^#define\s+' + name + r'\s+([\d.]+)', SOURCE, re.M)[1])


def chunks(values, size=3):
    return [values[i:i+size] for i in range(0, len(values), size)]


def transpose(a):
    return list(map(list, zip(*a)))


def matmul(a, b):
    return [[sum(x*y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def mv(a, v):
    return [sum(x*y for x, y in zip(row, v)) for row in a]


def add(a, b):
    return [x+y for x, y in zip(a, b)]


def sub(a, b):
    return [x-y for x, y in zip(a, b)]


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c,-s,0],[s,c,0],[0,0,1]]


def rpy(v):
    r, p, y = v
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    return matmul(rz(y), matmul([[cp,0,sp],[0,1,0],[-sp,0,cp]], [[1,0,0],[0,cr,-sr],[0,sr,cr]]))


def rotation_log(r):
    a = math.acos(max(-1, min(1, (sum(r[i][i] for i in range(3))-1)/2)))
    skew = [r[2][1]-r[1][2],r[0][2]-r[2][0],r[1][0]-r[0][1]]
    if a < 1e-5:
        return [x*.5 for x in skew]
    if math.pi-a < 1e-3:
        i = max(range(3), key=lambda j:r[j][j])
        v = [r[j][i]+(i == j) for j in range(3)]
        sign = -1 if sum(x*y for x,y in zip(v,skew)) < 0 else 1
        return [sign*a*x/norm(v) for x in v]
    return [a*x/(2*math.sin(a)) for x in skew]


XYZ = chunks(array('g_joint_origin_xyz'))
ORIGINS = [rpy(v) for v in chunks(array('g_joint_origin_rpy'))]
ZERO = array('g_urdf_zero_offset')
SIGN = array('g_urdf_direction')
LOW = array('g_protocol_joint_min')
HIGH = array('g_protocol_joint_max')
MOUNT = chunks(array('g_urdf_to_viewer_rotation'))
MAP = chunks(array('g_human_to_robot_local'))
WP = 20.0  # Historical full-pose baseline (53157aa)
WR = 1.0
PTOL = constant('ARM_IK_POSITION_TOLERANCE_M')
RTOL = constant('ARM_IK_ROTATION_TOLERANCE_RAD')
MAX_STEP = 0.20
MAX_OUTPUT = 0.10
CONFIG = (ROOT / 'robot.cmake').read_text(encoding='utf-8')
ITERATIONS = int(re.search(r'set\(ARM_DUAL_IMU_IK_MAX_ITERATIONS\s+(\d+)', CONFIG)[1])
NEUTRAL_J2_OFFSET = float(re.search(r'set\(ARM_IMU_NEUTRAL_J2_OFFSET_RAD\s+([-+0-9.eE]+)', CONFIG)[1])


def fk(q, xyz=XYZ, origins=ORIGINS):
    r, p, axes, centers = MOUNT, [0.,0.,0.], [], []
    for i in range(7):
        p = add(p, mv(r, xyz[i]))
        r = matmul(r, origins[i])
        axes.append([row[2] for row in r])
        centers.append(p[:])
        r = matmul(r, rz(ZERO[i]+SIGN[i]*q[i]))
    j = transpose([[SIGN[i]*x for x in cross(axes[i],sub(p,centers[i]))+axes[i]] for i in range(7)])
    return p, r, j


def joint_center(q, requested_index):
    """Return a zero-based joint rotation center in the displayed robot frame."""
    r, p = MOUNT, [0., 0., 0.]
    for i in range(requested_index + 1):
        p = add(p, mv(r, XYZ[i]))
        r = matmul(r, ORIGINS[i])
        center = p[:]
        r = matmul(r, rz(ZERO[i] + SIGN[i] * q[i]))
    return center


def residual(q, p, r):
    cp, cr, _ = fk(q)
    return sub(p,cp)+rotation_log(matmul(r,transpose(cr)))


def cost(e):
    return sum((WP if i < 3 else WR)**2*x*x for i,x in enumerate(e))


def converged(e):
    return norm(e[:3]) < PTOL and norm(e[3:]) < RTOL


def solve_linear(a, b):
    a, b = [row[:] for row in a], b[:]
    for i in range(7):
        pivot = max(range(i,7), key=lambda j:abs(a[j][i]))
        assert abs(a[pivot][i]) > 1e-8
        a[i], a[pivot], b[i], b[pivot] = a[pivot], a[i], b[pivot], b[i]
        d = a[i][i]
        a[i] = [x/d for x in a[i]]
        b[i] /= d
        for row in range(7):
            if row == i:
                continue
            factor = a[row][i]
            a[row] = [x-factor*y for x,y in zip(a[row],a[i])]
            b[row] -= factor*b[i]
    return b


def track(previous, p, r):
    """Legacy full-pose baseline for comparisons only. See validate_position_ik.py for current IK."""
    q = previous[:]
    initial = cost(residual(q,p,r))
    used = 0
    for iteration in range(ITERATIONS):
        e = residual(q,p,r)
        if converged(e):
            break
        _, _, j = fk(q)
        w2 = [WP*WP]*3+[WR*WR]*3
        a = [[sum(w2[k]*j[k][i]*j[k][l] for k in range(6)) for l in range(7)] for i in range(7)]
        b = [sum(w2[k]*j[k][i]*e[k] for k in range(6)) for i in range(7)]
        diagonal = [a[i][i] for i in range(7)]
        proxy = min(40,max(1,math.sqrt(max(diagonal)/min(x for x in diagonal if x > 1e-8))))
        damping = min(.35,max(.025,.025*(1+.18*proxy)))
        for i in range(7):
            a[i][i] += damping*damping
        step = solve_linear(a,b)
        scale = MAX_STEP / max(MAX_STEP,max(abs(x) for x in step))
        for backtrack in range(4):
            trial = [max(LOW[i],min(HIGH[i],q[i]+scale*step[i]/2**backtrack)) for i in range(7)]
            if cost(residual(trial,p,r)) < cost(e):
                q = trial
                used = iteration+1
                break
        else:
            break
    scale = MAX_OUTPUT/max(MAX_OUTPUT,max(abs(x-y) for x,y in zip(q,previous)))
    for backtrack in range(4):
        candidate = [y+scale*(x-y)/2**backtrack for x,y in zip(q,previous)]
        e = residual(candidate,p,r)
        if converged(e) or cost(e)+1e-8 < initial:
            assert max(abs(x-y) for x,y in zip(candidate,previous)) <= MAX_OUTPUT+1e-12
            assert all(LOW[i]-1e-12 <= candidate[i] <= HIGH[i]+1e-12 for i in range(7))
            return candidate, e, used
    return previous[:], residual(previous,p,r), used


def check_sources():
    for name, expected in [('g_joint_origin_xyz',MODEL['xyz']),('g_joint_origin_rpy',MODEL['rpy']),
                           ('g_urdf_to_viewer_rotation',MODEL['viewer_rotation'])]:
        assert array(name) == [x for row in expected for x in row], name
    assert ZERO == MODEL['zero'] and SIGN == MODEL['direction']
    for i, ((lo,hi),(elo,ehi)) in enumerate(zip(MODEL['urdf_limits'],MODEL['protocol_envelope'])):
        endpoints = sorted([(lo-ZERO[i])/SIGN[i],(hi-ZERO[i])/SIGN[i]])
        exact_lo, exact_hi = max(elo,endpoints[0]), min(ehi,endpoints[1])
        assert LOW[i] >= exact_lo-1e-9 and HIGH[i] <= exact_hi+1e-9
        assert LOW[i]-exact_lo < 1e-6 and exact_hi-HIGH[i] < 1e-6
    external = ROOT.parents[2] / 'new_matlab' / 'new_arm'
    if (external/'robot.urdf').is_file():
        joints = ET.parse(external/'robot.urdf').getroot().findall('joint')
        joints = [x for x in joints if x.get('type') != 'fixed']
        assert len(joints) == 7
        for i,joint in enumerate(joints):
            assert joint.get('name') == f'link_{i+2:03}_joint'
            assert numbers(joint.find('origin').get('xyz')) == MODEL['xyz'][i]
            assert numbers(joint.find('origin').get('rpy')) == MODEL['rpy'][i]
            assert numbers(joint.find('axis').get('xyz')) == [0,0,1]
            limit = joint.find('limit')
            assert [float(limit.get('lower')),float(limit.get('upper'))] == MODEL['urdf_limits'][i]
        matlab = (external/'new_arm_interactive.m').read_text(encoding='utf-8')
        assert numbers(re.search(r'qZero\s*=\s*\[(.*?)\]', matlab, re.S)[1].replace('...', '')) == ZERO
        assert numbers(re.search(r'directionSigns\s*=\s*\[(.*?)\]',matlab,re.S)[1]) == SIGN
        print('Live URDF / MATLAB defaults match firmware snapshot.')
    else:
        print('External new_arm workspace absent; checked versioned model snapshot only.')


def check_math():
    rng = random.Random(20261210)
    worst = 0
    for _ in range(40):
        q = [rng.uniform(max(lo,-1),min(hi,1)) for lo,hi in zip(LOW,HIGH)]
        p,r,j = fk(q)
        for i in range(7):
            changed = q[:]
            changed[i] += 1e-6
            p2,r2,_ = fk(changed)
            numerical = [x/1e-6 for x in sub(p2,p)+rotation_log(matmul(r2,transpose(r)))]
            worst = max(worst,max(abs(numerical[k]-j[k][i]) for k in range(6)))
        changed = q[:]
        changed[6] += .7
        assert norm(sub(fk(changed)[0],p)) < 1e-12
        assert norm([j[k][6] for k in range(3)]) < 1e-12
    assert worst < 2e-6, worst
    for a in [0,1e-7,math.pi-1e-4,-math.pi+1e-4]:
        assert abs(norm(rotation_log(rz(a)))-abs(a)) < 1e-6
        if abs(a) > 1e-5:
            assert rotation_log(rz(a))[2]*a > 0
    # The sensor-zero human chain is horizontal-forward and maps onto the
    # physical robot neutral pose (protocol J2 +90 deg), not protocol q=0.
    neutral_protocol = [0.]*7
    neutral_protocol[1] = NEUTRAL_J2_OFFSET
    home_position, _, _ = fk(neutral_protocol)
    home_shoulder = joint_center(neutral_protocol, 1)
    home_vector = sub(home_position, home_shoulder)
    x_axis = [x/norm(home_vector) for x in home_vector]
    z_axis = sub([0.,0.,1.], [x*sum(a*b for a,b in zip(x_axis,[0.,0.,1.])) for x in x_axis])
    if norm(z_axis) < 1e-6:
        z_axis = sub([1.,0.,0.], [x*sum(a*b for a,b in zip(x_axis,[1.,0.,0.])) for x in x_axis])
    z_axis = [x/norm(z_axis) for x in z_axis]
    y_axis = cross(z_axis, x_axis)
    y_axis = [x/norm(y_axis) for x in y_axis]
    expected_map = [[x_axis[row], y_axis[row], z_axis[row]] for row in range(3)]
    assert norm([MAP[r][c]-expected_map[r][c] for r in range(3) for c in range(3)]) < 2e-5
    assert sum(MAP[0][i]*(MAP[1][j]*MAP[2][k]-MAP[1][k]*MAP[2][j])
               for i,j,k in [(0,1,2),(1,2,0),(2,0,1)]) > 0.999
    human_length = .204 + .120 + .090
    home_scale = norm(home_vector) / human_length
    neutral_target = add(home_shoulder, mv(MAP, [home_scale*human_length,0.,0.]))
    assert norm(sub(neutral_target, home_position)) < 2e-6
    assert MAP[2][2] > 0.99, 'human +Z must map to viewer +Z'
    pitch = 0.1
    pitch_rotation = [[math.cos(pitch),0.,math.sin(pitch)],
                      [0.,1.,0.],
                      [-math.sin(pitch),0.,math.cos(pitch)]]
    identity = [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]
    neutral_tip = mv(MAP, [3.,0.,0.])
    for moving_segment in range(3):
        human_tip = [0.,0.,0.]
        for segment in range(3):
            local_rotation = pitch_rotation if segment == moving_segment else identity
            human_tip = add(human_tip, mv(local_rotation, [1.,0.,0.]))
        robot_tip = mv(MAP, human_tip)
        assert robot_tip[2] < neutral_tip[2], f'positive pitch for segment {moving_segment + 1} inverted in viewer Z'
    neutral_q, neutral_error, _ = track(neutral_protocol, neutral_target, fk(neutral_protocol)[1])
    assert max(abs(neutral_q[i]-neutral_protocol[i]) for i in range(7)) < 1e-8 and converged(neutral_error)
    print(f'40 configurations: 6x7 Jacobian max finite-difference error {worst:.3g}; J7 center invariant.')
    print(f'Neutral human zero maps to robot IMU-neutral J7 center: scale={home_scale:.6f}, residual={norm(sub(neutral_target,home_position))*1000:.4f} mm.')
    print('Human +Z maps to viewer +Z; positive pitch from each of the three rods moves its tip downward.')


def check_tracking():
    rng = random.Random(7)
    worst_position, worst_rotation = 0.,0.
    for _ in range(30):
        target_q = [rng.uniform(-.3,.3) for _ in range(7)]
        p,r,_ = fk(target_q)
        q = [0.]*7
        for _ in range(40):
            q,e,used = track(q,p,r)
            assert used <= ITERATIONS
            if converged(e):
                break
        assert converged(e), (norm(e[:3]),norm(e[3:]))
        worst_position = max(worst_position,norm(e[:3]))
        worst_rotation = max(worst_rotation,norm(e[3:]))
    print(f'30 nearby reachable targets passed: max residual {worst_position*1000:.3f} mm / {worst_rotation:.5f} rad.')
    neutral_protocol = [0.]*7
    neutral_protocol[1] = NEUTRAL_J2_OFFSET
    pref,rref,_ = fk(neutral_protocol)
    # Hand roll about the rod +X changes orientation without changing the
    # three-link endpoint. It must be solved jointly, not as a pitch-only J7.
    q = [0.]*7
    hand_roll_target = matmul(rpy([.5,0,0]),rref)
    for _ in range(40):
        q,e,_ = track(q,pref,hand_roll_target)
        if converged(e):
            break
    assert converged(e), ('hand roll',norm(e[:3]),norm(e[3:]))
    print(f'Fixed-endpoint hand roll: residual {norm(e[:3])*1000:.3f} mm / {norm(e[3:]):.5f} rad.')
    lengths = [.204,.120,.090]
    shoulder = joint_center(neutral_protocol, 1)  # URDF second revolute joint / shoulder point
    home_scale = norm(sub(pref, shoulder)) / sum(lengths)
    zero_human_target = add(shoulder, mv(MAP, [home_scale*sum(lengths),0,0]))
    assert norm(sub(zero_human_target, pref)) < 2e-6
    q = neutral_protocol[:]
    max_position, max_rotation = 0.,0.
    nonconverged = 0
    # Continuous bend/return trajectory, including hand tilt. The hand is
    # always part of BOTH position and orientation; no independent pitch J7.
    for frame in range(121):
        phase = math.sin(math.pi*frame/120)**2
        rotations = [rz(.15*phase),rz(.75*phase),rpy([.1*phase, .2*phase, .9*phase])]
        human = [sum(mv(rot,[length,0,0])[i] for length,rot in zip(lengths,rotations)) for i in range(3)]
        p = add(shoulder,mv(MAP,[home_scale*x for x in human]))
        r = matmul(matmul(matmul(MAP,rotations[2]),transpose(MAP)),rref)
        before = cost(residual(q,p,r))
        q,e,used = track(q,p,r)
        assert cost(e) <= before+1e-10
        max_position, max_rotation = max(max_position,norm(e[:3])), max(max_rotation,norm(e[3:]))
        nonconverged += not converged(e)
    print(f'Three-link trajectory: max residual {max_position*1000:.2f} mm / {max_rotation:.4f} rad; {nonconverged}/121 frames outside full-pose tolerance.')
    # Unreachable target must not jump, leave limits or falsely converge.
    q = [0.]*7
    for _ in range(10):
        q,e,_ = track(q,[10,10,10],rref)
        assert not converged(e) and all(math.isfinite(x) for x in q)
    print('Unreachable target stays finite, limited and explicitly unconverged.')


if __name__ == '__main__':
    check_sources()
    check_math()
    print('Historical full-pose baseline (53157aa). Run validate_position_ik.py for the current tracker.')
    check_tracking()
    print('PASS: geometry and historical baseline only. No firmware or MATLAB execution.')
