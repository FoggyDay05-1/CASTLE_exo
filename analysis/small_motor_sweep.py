"""
CASTLE: can a motor with half the torque, helped by passive parts, match a large knee motor at every moment of the step?

Run:   python small_motor_sweep.py --out on_joint.csv
       python small_motor_sweep.py --out remote.csv --cable 0.77            (motor away from the knee, 77 % efficient cable)
       python small_motor_sweep.py --out softer.csv --straps 150 --design "fixed spring + fixed ratchet + timed spring"    (one design, softer straps)

What it does, for each of 207 people (level walking, stance phase, already published data):
  1. target  = half of the person's own knee torque.   P = the large motor's peak torque (covers 95 % of the person's tuning steps).
  2. For each set of passive parts, find the settings that need the smallest motor. This uses half of the person's steps,
     with 10 ms of random clutch timing error, so that the settings can forgive small timing mistakes.
  3. Score those settings on the other half of the steps.
     A step matches if the support stays within 15 % of P at every moment, with the motor never giving more than 50 % of P.
     A person counts as matched if at least 95 % of their steps match.

Signs: knee bend is positive, torque that straightens the knee is positive. Torque is per kg of body mass inside this file.
"""
import argparse, csv, os
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from scipy.io import loadmat

# ---------------------------------------------------------------- SETTINGS: change these to play with the baseline
SUPPORT     = 0.50      # share of the knee's own torque that the device supplies
BAND        = 0.15      # allowed error, as a share of the large motor's peak torque P
TUNE_ERROR_MS = 10      # random clutch timing error (standard deviation) used while tuning. 0 = tune for perfect timing
FADE_MS     = 40        # a clutch lets go gradually over this time, centred on its opening time. 0 = instantly, which gives a kick
SMALL_MOTOR = 0.50      # small motor's torque limit, as a share of P
STRAPS      = 304       # stiffness of straps and flesh, N*m/rad (paper: 81 to 304, Shamaei 2014). np.inf = perfectly stiff
STEPS_OK    = 0.95      # a person counts if this share of their steps match
K_MAX       = 4.0       # stiffest spring allowed, N*m/rad per kg of body mass
B_MAX       = 0.25      # strongest damper allowed, N*m*s/rad per kg
TIMING_ERRORS_MS = (0, 5, 10, 15, 20, 30, 40)     # random clutch timing error (standard deviation), used for scoring
UNCORRECTED_MS   = 60   # clutch delay if nobody corrects for it (Shamaei 2014)

# ---------------------------------------------------------------- PASSIVE PARTS
# timed spring  : a clutch closes at one moment and opens at another. The spring counts from the knee angle when it closed.
# timed ratchet : the same, but it only pulls one way (like a cable that can go slack).
# fixed spring  : pulls towards one fixed knee angle all through stance. Its clutch closes before the foot lands and opens for swing.
# fixed ratchet : the same, but it only pulls one way.
# damper        : resists knee speed between two moments.
# All fixed parts share ONE clutch. Each timed part or damper needs its own. Two powered clutches is the limit.
DESIGNS = {
    'motor alone':                            [],
    'damper':                                 ['damper'],
    'fixed spring':                           ['fixed spring'],
    'fixed ratchet':                          ['fixed ratchet'],
    'two fixed ratchets':                     ['fixed ratchet', 'fixed ratchet'],
    'timed spring':                           ['timed spring'],
    'timed ratchet':                          ['timed ratchet'],
    'timed spring + damper':                  ['timed spring', 'damper'],
    'two timed springs':                      ['timed spring', 'timed spring'],
    'two timed ratchets':                     ['timed ratchet', 'timed ratchet'],
    'fixed spring + damper':                  ['fixed spring', 'damper'],
    'fixed spring + timed spring':            ['fixed spring', 'timed spring'],
    'fixed ratchet + timed ratchet':          ['fixed ratchet', 'timed ratchet'],
    'fixed spring + fixed ratchet + timed spring': ['fixed spring', 'fixed ratchet', 'timed spring'],
}
is_fixed = lambda kind: kind.startswith('fixed')
clutches = lambda parts: any(map(is_fixed, parts)) + sum(not is_fixed(k) for k in parts)
TUNE_POINTS = 51                                                                                         # moments per step while tuning (scoring uses 401)
WINDOWS = np.array([(i, j) for i in range(0, 93, 4) for j in range(i + 8, 101, 4)], float)               # close and open times to try
ANGLES = np.arange(-10, 61, 4.)                                                                          # fixed angles to try, degrees


class Steps:
    """Some steps of one person, with a clutch timing error for each step (seconds, late is positive)."""
    def __init__(self, data, rows, P, points=101, copies=1, error_s=0., seed=0, parts=3):
        rows = np.repeat(rows, copies); self.n, self.P, self.i = len(rows), P, np.linspace(0, 100, points)
        self.one_pct = data['stance_s'][rows] / 100
        support = np.clip(SUPPORT * data['torque'][rows], -P, P)                                          # what the large motor delivers, N*m per kg
        self.bend = data['bend'][rows] - support * data['body_kg'][rows][:, None] / data['straps']        # angle of the DEVICE: soft straps let it move ahead of the knee
        self.speed = np.gradient(self.bend, axis=1) / self.one_pct[:, None]
        lo = np.minimum(self.i.astype(int), 99); f = self.i - lo
        fine = lambda y: y[:, lo] * (1 - f) + y[:, lo + 1] * f                                            # straight lines between the 101 data points
        self.bend_i, self.speed_i = fine(self.bend), fine(self.speed)                                     # the same curves at the moments that are checked
        self.target = fine(support) / P
        self.fade = np.maximum(FADE_MS / 1000 / self.one_pct, 1e-6)[:, None]                              # clutch release time, % of stance
        self.error = np.random.default_rng(seed).normal(0, 1, (parts, 2, self.n)) * error_s / self.one_pct   # % of stance; [part, close or open, step]

    def part(self, kind, side, settings, slot):
        """Torque per unit of strength, as a share of P. Shape: (settings, steps, moments)."""
        if is_fixed(kind): x = self.bend_i[None] - np.deg2rad(np.atleast_1d(settings))[:, None, None]
        else:
            w = np.atleast_2d(np.asarray(settings, float)); close, open_ = w[:, :1] + self.error[slot, 0], w[:, 1:] + self.error[slot, 1]
            on = np.clip(.5 + (open_[..., None] - self.i) / self.fade, 0, 1)                                 # 1 = holding, 0 = open, in between = slipping
            if kind == 'damper': return self.speed_i[None] * on * np.clip(.5 + (self.i - close[..., None]) / self.fade, 0, 1) / self.P
            on = on * (self.i >= close[..., None] - 1e-9)
            c = np.clip(close, 0, 100); lo = np.minimum(c.astype(int), 99); f, s = c - lo, np.arange(self.n)[None]
            x = (self.bend_i[None] - (self.bend[s, lo] * (1 - f) + self.bend[s, lo + 1] * f)[..., None]) * on
        return (x if side == 'both' else np.maximum(x, 0) if side == 'bending' else np.minimum(x, 0)) / self.P

    def motor_needed(self, left_over, cable):
        """Smallest motor (share of P) that keeps each step inside the band. left_over = target - passive torque."""
        x = np.maximum(np.abs(left_over) - BAND, 0)
        if cable < 1:                                                    # cable friction hurts while the motor drives the knee and helps while the knee drives the motor
            v = self.speed_i; x = x * np.where((np.sign(left_over) * -v > 0) | (np.abs(v) < .2), 1 / cable, cable)
        return x.max(-1)

    def passive(self, parts):
        return sum((p['strength'] * self.part(p['kind'], p['side'], p['setting'], s)[0] for s, p in enumerate(parts) if p), np.zeros_like(self.target))


def cost(motor): return np.percentile(motor, 95, axis=-1) + .1 * motor.mean(-1)

def best_setting(st, others, kind, slot, cable, near=None):
    """Best setting and strength for one part, given the torque of the others."""
    if near is None: tries = ANGLES if is_fixed(kind) else WINDOWS
    elif is_fixed(kind): tries = near + np.arange(-3, 4.)
    else: tries = np.array([w for a in (-2, 0, 2) for b in (-2, 0, 2) if 0 <= (w := (near[0] + a, near[1] + b))[0] and w[0] + 6 <= w[1] <= 100])
    top = B_MAX if kind == 'damper' else K_MAX; best = dict(cost=np.inf)
    for side in (('bending', 'straightening') if 'ratchet' in kind else ('both',)):
        x, tr, grid = st.part(kind, side, tries, slot), tries, np.linspace(0, 1, 13)**1.5 * top
        for zoom in range(3):                                            # coarse search, then two finer ones around the best strength
            c = np.array([cost(st.motor_needed(st.target - others - k * x, cable)) for k in grid]); a, b = np.unravel_index(c.argmin(), c.shape)
            if c[a, b] < best['cost'] - 1e-12: best = dict(cost=c[a, b], kind=kind, side=side, setting=tr[b], strength=grid[a])
            if zoom == 0: keep = c.min(0).argsort()[:12]; x, tr = x[keep], tr[keep]
            grid = np.linspace(grid[max(a - 1, 0)], grid[min(a + 1, len(grid) - 1)], 9)
    return best

def tune(st, kinds, cable):
    """Tune the parts in turn until nothing improves. Goes through the parts in both orders and keeps the better result."""
    if not kinds: return []
    results = []
    first = tuple(range(len(kinds)))
    for order in dict.fromkeys([first, first[::-1]]):
        now, last = [None] * len(kinds), np.inf; others = lambda s: st.passive([p if i != s else None for i, p in enumerate(now)])
        for _ in range(8):
            for s in order: now[s] = best_setting(st, others(s), kinds[s], s, cable)
            if len(kinds) == 1 or now[s]['cost'] > last - 1e-4: break
            last = now[s]['cost']
        for s in order * 2:
            new = best_setting(st, others(s), kinds[s], s, cable, near=now[s]['setting'])
            if new['cost'] < min(p['cost'] for p in now): now[s] = new
        results.append((cost(st.motor_needed(st.target - st.passive(now), cable)), now))
    return min(results, key=lambda r: r[0])[1]

def load(path):
    d = {k: np.squeeze(v) for k, v in loadmat(path).items() if k[0] != '_'}
    if 'scoring' in d:                                                   # data/people.mat uses shorter names than the files made by make_k2muse.py
        return dict(person=d['person'], scoring=d['scoring'] == 1, stance_s=d['stance_s'], bend=d['bend'].astype(float), torque=d['torque_per_kg'].astype(float),
                    body_kg=d['body_kg'], study=np.array([str(np.squeeze(x)).strip("[]' ") for x in d['study']]))
    return dict(person=d['person'], scoring=d['held_out'] == 1, stance_s=d['stance_duration_s'], bend=d['knee_flexion_rad'].astype(float), torque=d['knee_moment_Nm_per_kg'].astype(float),
                body_kg=d['body_mass_kg'], study=np.array([str(np.squeeze(x)).strip("[]' ") for x in d['dataset']]))

def describe(parts):
    return '; '.join('%s, %s, %s, %.4f' % (p['kind'], p['side'], '%.0f deg' % p['setting'] if is_fixed(p['kind']) else '%d-%d %%' % tuple(p['setting']), p['strength']) for p in parts)

def one_person(job):
    data, person, designs, cable = job; mine = data['person'] == person
    tune_rows, score_rows = np.flatnonzero(mine & ~data['scoring']), np.flatnonzero(mine & data['scoring'])
    P = np.percentile(np.abs(SUPPORT * data['torque'][tune_rows]).max(1), 95); kg = float(data['body_kg'][score_rows].mean())
    straight, bent = np.maximum(data['torque'][tune_rows], 0).max(1).mean(), np.maximum(-data['torque'][tune_rows], 0).max(1).mean(); out = []
    a = Steps(data, tune_rows, P, points=TUNE_POINTS, copies=5 if TUNE_ERROR_MS else 1, error_s=TUNE_ERROR_MS / 1000)
    exam = {e: Steps(data, score_rows, P, points=401, copies=20 if e else 1, error_s=e / 1000, seed=1) for e in TIMING_ERRORS_MS}
    late = Steps(data, score_rows, P, points=401); late.error[:] = UNCORRECTED_MS / 1000 / late.one_pct
    for name in designs:
        parts = tune(a, DESIGNS[name], cable)
        row = dict(person=int(person), study=data['study'][score_rows[0]], body_mass_kg=round(kg, 1), straighten_to_bend_ratio=round(straight / bent, 3), large_motor_peak_Nm=round(P * kg, 3), design=name,
                   clutches=clutches(DESIGNS[name]), cable_efficiency=cable, tuned_for_error_ms=TUNE_ERROR_MS, clutch_fade_ms=FADE_MS, strap_stiffness_Nm_per_rad=data['straps'], scored_steps=len(score_rows))
        motor = exam[0].motor_needed(exam[0].target - exam[0].passive(parts), cable)
        row.update(motor_needed_share=round(float(np.percentile(motor, 95)), 4), motor_needed_typical_step=round(float(np.median(motor)), 4))
        for e, st in exam.items():
            row['steps_ok_%dms' % e] = round(float((st.motor_needed(st.target - st.passive(parts), cable) <= SMALL_MOTOR + 1e-9).mean()), 4)
        row['steps_ok_uncorrected_%dms' % UNCORRECTED_MS] = round(float((late.motor_needed(late.target - late.passive(parts), cable) <= SMALL_MOTOR + 1e-9).mean()), 4)
        row['parts'] = describe(parts); out.append(row)
    return out

if __name__ == '__main__':
    q = argparse.ArgumentParser(); q.add_argument('--data', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'people.mat')); q.add_argument('--out', required=True); q.add_argument('--cable', type=float, default=1.)
    q.add_argument('--design'); q.add_argument('--straps', type=float, default=STRAPS); q.add_argument('--every-nth-person', type=int, default=1); q = q.parse_args()
    data = load(q.data) | dict(straps=q.straps); people = np.unique(data['person'][data['person'] > 0])[::q.every_nth_person]
    with ProcessPoolExecutor() as pool: rows = [r for x in pool.map(one_person, [(data, p, [q.design] if q.design else list(DESIGNS), q.cable) for p in people]) for r in x]
    with open(q.out, 'w', newline='') as f: w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
    print('design'.ljust(46), 'people matched')
    for name in dict.fromkeys(r['design'] for r in rows): v = [r['steps_ok_0ms'] >= STEPS_OK for r in rows if r['design'] == name]; print(name.ljust(46), '%d of %d (%.0f %%)' % (sum(v), len(v), 100 * np.mean(v)))
