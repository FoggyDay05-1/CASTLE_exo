"""Does a smaller knee motor with springs help the muscles as much as the original motor?

Run from this folder, in a Python environment with OpenSim:   python muscle_effort.py
It takes about 20 minutes. Makes ../results/muscle_effort.csv: one row per device and starting point of the solver.

1. The torque of each device is worked out with the same equations as compare_designs.slx, for both knees.
2. OpenSim Moco then finds the muscle signals that produce the same walking with that torque added.
Muscle effort = sum over the 18 muscles of (signal squared) over one stride. It is not energy or calories.
The walking and ground forces stay the same in every run, and the weight of the device is left out.
"""
import csv, os, shutil, sys, tempfile
from multiprocessing import Pool
import numpy as np

ENV = os.path.dirname(sys.executable)                                         # lets OpenSim find its solver without activating conda
os.environ['PATH'] = os.pathsep.join([ENV, os.path.join(ENV, 'Library', 'bin'), os.environ['PATH']])
HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, 'solutions')          # the best run of each device goes here
STUDY = os.path.join(HERE, 'study')    # model, walking data, solver settings
TABLE = os.path.join(HERE, '..', 'results', 'muscle_effort.csv')

# ---- things you may want to change (the device values are the ones in castle_settings.m, design A) ----
SUPPORT = 0.50                          # the original motor gives this share of the knee's own torque
SPRING1, REST1 = 12, np.radians(10)     # N*m/rad, rest angle. Held through the whole stance
SPRING2, CLOSE, OPEN = 110, 12, 86      # N*m/rad, clutch closes and opens at this % of stance
STRAP = 304                             # N*m/rad
SIZES = [85, 75, 70, 50, 30, 20]        # motor's peak torque, % of the original
STARTS = ['standard', 'random 1', 'random 2', 'random 3']      # where the solver starts looking
WORKERS = 5                             # runs at the same time

# name: (motor size %, springs on, clutch late by ms)
CASES = {'no device': (0, False, 0), 'original motor': (100, False, 0), 'springs only': (0, True, 0)}
CASES.update({f'{n}% motor alone': (n, False, 0) for n in SIZES})
CASES.update({f'{n}% motor + springs': (n, True, 0) for n in SIZES})
CASES.update({f'50% motor + springs, clutch {ms} ms late': (50, True, ms) for ms in (30, 60)})

STANCE = {'r': [(0.6183, 1.4220)], 'l': [(0.0117, 0.8003), (1.2467, 2.0303)]}     # heel strike to toe-off, s


def ramp(t, a, b):
    return np.clip((t - a) / (b - a), 0, 1)


def device_torque(t, bend, knee_torque, stances, peak, size, springs, late_ms):
    """Torque of the device on one knee (+ straightens). Same blocks as design A in compare_designs.slx."""
    dt, late, total = t[1] - t[0], late_ms / 1000, np.zeros_like(t)
    for t0, t1 in stances:
        wanted = np.clip(SUPPORT * knee_torque, -peak, peak) * ramp(t, t0 - .06, t0) * (1 - ramp(t, t1, t1 + .02))
        grip1 = ramp(t, t0 - .06, t0 - .03) * (1 - ramp(t, t1, t1 + .02))
        a, b = t0 + CLOSE / 100 * (t1 - t0) + late, t0 + OPEN / 100 * (t1 - t0) + late
        grip2 = ramp(t, a, a + .04) * (1 - ramp(t, b - .02, b + .02))             # lets go over 40 ms
        give = felt = motor = caught = 0.0                                       # strap stretch, spring torque the motor knows of, motor torque, caught angle
        for i in range(len(t)):
            angle = bend[i] - give
            if grip2[i] <= 0:
                caught = angle
            spring = springs * (grip1[i] * SPRING1 * (angle - REST1) + grip2[i] * SPRING2 * (angle - caught))
            limit = size / 100 * peak
            motor += dt / .001 * (np.clip(wanted[i] - felt, -limit, limit) - motor)
            felt += dt / .001 * (spring - felt)
            total[i] += spring + motor
            give += dt / .003 * ((spring + motor) / STRAP - give)
    return total


def torques(C):
    """Device torque over time for every case and both knees, plus the largest gap to the original motor."""
    t = np.arange(0, 1.95, .0002)
    ti, q = C.knee_angles()
    rows = list(csv.DictReader(open(os.path.join(STUDY, 'results', 'inverse_dynamics.csv'))))
    tm = [float(r['time']) for r in rows]
    M = {s: np.interp(t, tm, [float(r[f'knee_angle_{s}_moment']) for r in rows]) for s in 'rl'}
    from scipy.interpolate import CubicSpline
    B = {s: -CubicSpline(ti, q[s])(t) for s in 'rl'}
    on = (t >= STANCE['r'][0][0]) & (t <= STANCE['r'][0][1])
    peak = SUPPORT * np.abs(M['r'][on]).max()                                     # the original motor, the same one on both knees
    out = {n: {s: device_torque(t, B[s], M[s], STANCE[s], peak, *c) for s in 'rl'} for n, c in CASES.items()}
    gap = {}
    for n in CASES:
        for s in 'rl':
            on = np.zeros_like(t, bool)
            for t0, t1 in STANCE[s]:
                on |= (t >= max(t0, C.T0)) & (t <= min(t1, C.T1))
            gap[n, s] = 100 * np.abs(out[n][s] - out['original motor'][s])[on].max() / peak
    return t, out, gap, peak


def one_run(job):
    name, start, t, tau, gap = job
    os.environ['OPENSIM_MOCO_PARALLEL'] = '1'
    sys.path.insert(0, os.path.join(STUDY, 'src'))
    import opensim as osim, common as C
    C.RESULTS = tempfile.mkdtemp(prefix='moco_')                                  # keeps the original study's results untouched
    os.chdir(C.RESULTS)
    model = C.base_model()
    if name != 'no device':
        for s in 'rl':
            C.add_knee_torque(model, s, t[::10], tau[s][::10])                    # one point every 2 ms
    guess = None
    if start != 'standard':
        guess = osim.MocoTrajectory(os.path.join(STUDY, 'results', 'solutions', 'baseline.sto'))
        rng = np.random.default_rng(int(start.split()[1]))
        n = guess.getNumTimes()
        for c in guess.getControlNames():
            low = -1 if 'reserve' in c or 'pelvis' in c or 'lumbar' in c else .01
            guess.setControl(c, osim.Vector(list(map(float, rng.uniform(low, 1, n)))))
        for x in guess.getStateNames():
            if 'activation' in x:
                guess.setState(x, osim.Vector(list(map(float, rng.uniform(.01, 1, n)))))
    sol = C.solve(model, 'run', guess=guess)
    m = C.metrics(sol)[0]
    row = dict(case=name, motor_size_percent=CASES[name][0], springs=int(CASES[name][1]), clutch_late_ms=CASES[name][2], start=start,
               solved=m['success'], muscle_effort=round(m['muscle_effort'], 4), knee_straightening_muscles=round(m['knee_ext_effort'], 4),
               knee_bending_muscles=round(m['knee_flex_effort'], 4), largest_helper_torque_Nm=round(m['joint_reserve_peak'], 2),
               cost=round(sol.getObjective(), 5), gap_right_percent=round(gap['r'], 1), gap_left_percent=round(gap['l'], 1))
    print(row['case'], '|', start, '|', row['solved'], row['muscle_effort'], flush=True)
    return row, os.path.join(C.RESULTS, 'solutions', 'run.sto')


if __name__ == '__main__':
    sys.path.insert(0, os.path.join(STUDY, 'src'))
    import common as C
    t, tau, gap, peak = torques(C)
    print(f'Original motor: {peak:.1f} Nm peak')
    for n in CASES:
        print(f"{n:45s} largest gap: right {gap[n, 'r']:5.1f} %, left {gap[n, 'l']:5.1f} %")
    if 'torques' in sys.argv:                                                     # only show the torques, do not solve
        sys.exit()
    jobs = [(n, s, t, tau[n], {k: gap[n, k] for k in 'rl'}) for n in CASES for s in STARTS]
    with Pool(WORKERS) as p:
        done = p.map(one_run, jobs, chunksize=1)
    rows = [r for r, _ in done]
    os.makedirs(RUNS, exist_ok=True)
    for n in CASES:                                                               # keep the best solution of each case, for the OpenSim GUI
        best = min((d for d in done if d[0]['case'] == n and d[0]['solved']), key=lambda d: d[0]['cost'], default=None)
        for r in rows:
            if r['case'] == n:
                r['best_start'] = int(best is not None and r is best[0])
        if best:
            shutil.copy(best[1], os.path.join(RUNS, n.replace('%', '').replace(',', '').replace(' + ', '_').replace(' ', '_') + '.sto'))
    np.savez_compressed(os.path.join(RUNS, 'device_torques.npz'), t=t[::10], **{f'{n}|{s}': tau[n][s][::10] for n in CASES for s in 'rl'})
    base = next(r['muscle_effort'] for r in rows if r['case'] == 'no device' and r['best_start'])
    for r in rows:
        r['change_percent'] = round(100 * (r['muscle_effort'] / base - 1), 2)     # against the best run without a device
    with open(TABLE, 'w', newline='') as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
