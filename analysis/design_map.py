"""How small can the motor go, and how stiff must the straps be? Every combination, for all 207 people. Exploratory.

python design_map.py           motor on the knee. About 45 minutes on 4 cores. Reads ../data/people.mat, writes the four files below
python design_map.py cable     motor at the hip, 77 % efficient cable, today's stiffest straps only. About 10 minutes, files named cable_sweep_*

1. For each strap stiffness, the best set of parts (fixed + one-way + timed spring) is tuned again for each person, on half
   of their steps, with small_motor_sweep.py. The tuning looks for the smallest motor, so it is not repeated per motor size.
2. Those parts go through the full physics of detailed_physics.py on up to 12 of the other steps, once per motor size.
   The same is done for the motor alone.
3. With a big motor the parts can do more harm than good. So for each person and size the full physics is also run on up to
   12 of the TUNING steps, and the clutches stay open if the motor alone does better there ('parts if useful').
   Not useful: from 85 to 90 % this did worse than simply keeping the parts on, so the graphs don't use it.
A step matches if the torque on the leg stays within 15 % of the large motor's peak at every moment.
A person matches if at least 95 % of their steps do. Level ground, stance only.

results/design_map_summary.csv                    share of people matched in the full physics, one row per combination
analysis/per_person_tables/design_map_simple.csv   share matched in the simpler tuning model, with random clutch timing errors too
analysis/per_person_tables/design_map_people.csv   full physics, one row per person and combination
analysis/per_person_tables/design_map_parts.csv    the tuned parts, one row per person and strap stiffness
"""
import csv, os, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import small_motor_sweep as S
import detailed_physics as F

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, '..', 'results'); PEOPLE = os.path.join(HERE, 'per_person_tables')
DESIGN = 'fixed spring + fixed ratchet + timed spring'
STRAPS = [150, 200, 250, 304, 450, 700, 1200, np.inf]      # N*m/rad. Published straps: 81 to 304. inf = rigid (5000 in the full physics)
SIZES = list(range(100, 19, -5))                                    # the motor's peak torque, from the original (100 %) down, % of the large motor's
CHOICE_FROM = 70                                                    # from this size up, also ask whether the parts are worth using (below it a motor alone almost never works)
LATE_MS = [-30, -20, -10, 10, 20, 30, 40, 60]                       # every clutch early (-) or late by this much, half-size motor
FINE = [304, np.inf]                                                # these straps get every size and the clutch timing runs, the others every 10 % only
ERRORS_MS = (0, 10, 20, 30)                                         # random timing error, simpler model only
MAXSTEPS = 12
d, T, P = F.load()
data = dict(person=d['person'], scoring=d['held_out'] == 1, stance_s=d['stance_duration_s'], bend=d['knee_flexion_rad'].astype(float), torque=d['knee_moment_Nm_per_kg'].astype(float), body_kg=d['body_mass_kg'], study=d['dataset'])
people = [int(p) for p in np.unique(d['person']) if p > 0]
label = lambda k: 'rigid' if np.isinf(k) else str(int(k))

os.makedirs(PEOPLE, exist_ok=True)
CABLE = 'cable' in sys.argv[1:]; NAME = 'cable_sweep' if CABLE else 'design_map'
if CABLE: STRAPS = [304]

def tune(job):
    p, straps = job; eta = F.C['eta_cable'] if CABLE else 1.; D = data | dict(straps=straps); S.TIMING_ERRORS_MS = (0,); r = S.one_person((D, p, [DESIGN], eta))[0]
    rows = np.flatnonzero((data['person'] == p) & data['scoring']); parts = read_parts(r['parts'], simple=True); need = {}
    PP = r['large_motor_peak_Nm'] / data['body_kg'][rows].mean()
    for e in ERRORS_MS:
        st = S.Steps(D, rows, PP, points=401, copies=20 if e else 1, error_s=e / 1000, seed=1); m = np.sort(st.motor_needed(st.target - st.passive(parts), eta))
        need['motor_needed_%dms' % e] = round(float(m[int(np.ceil(S.STEPS_OK * len(m) - 1e-9)) - 1]), 4)      # smallest motor that keeps 95 % of the steps in the band
    return {k: r[k] for k in ('person', 'study', 'body_mass_kg', 'straighten_to_bend_ratio', 'large_motor_peak_Nm')} | dict(straps=label(straps)) | need | dict(parts=r['parts'])

def read_parts(text, simple=False):
    out = []
    for q in text.split('; '):
        kind, side, setting, k = q.split(', '); a = setting.split()[0]; fixed = kind.startswith('fixed'); way = {'both': 0, 'bending': 1, 'straightening': -1}[side]
        if simple: out.append(dict(kind=kind, side=side, strength=float(k), setting=float(a) if fixed else tuple(map(float, a.split('-')))))
        elif float(k) > 0: out.append(('spring', float(k), 0., 100., way, np.deg2rad(float(a))) if fixed else ('spring', float(k), *map(float, a.split('-')), way))
    return out

def physics(job):
    p, tuned = job; out = []
    base, train = [[dict(flex=d['knee_flexion_rad'][i], S=np.clip(T[i], -P[p], P[p]), dur=float(d['stance_duration_s'][i]), kg=float(d['body_mass_kg'][i]), P=P[p], late=0., remote=0, frac=1., parts=[]) for i in np.flatnonzero((d['person'] == p) & (d['held_out'] == h))[:MAXSTEPS]] for h in (1, 0)]
    for straps in STRAPS:
        c = dict(k_int=5000., c_int=3.) if np.isinf(straps) else dict(k_int=float(straps)); parts = read_parts(tuned[label(straps)])
        big = {k: F.simulate([dict(b, c=c) for b in B]) for k, B in (('test', base), ('tune', train))}
        def go(kind, size, late=0, steps='test'):
            z = [F.score(x, y, P[p]) for x, y in zip(big[steps], F.simulate([dict(b, c=c, remote=int(CABLE), frac=size / 100, late=late / 1000, parts=parts if kind == 'parts' else []) for b in (base if steps == 'test' else train)]))]
            ok = float(np.mean([x['match'] for x in z])); return dict(person=p, straps=label(straps), device=kind, motor_size_percent=size, clutch_late_ms=late, steps=len(z), steps_match=round(ok, 4), person_matches=int(ok >= .95), typical_worst_gap=round(float(np.median([x['worst'] for x in z])), 4), motor=z[0]['motor'])
        for size in (SIZES if straps in FINE else [x for x in SIZES if x % 10 == 0]):
            two = [go('parts', size), go('motor alone', size)]; use = 0
            if size >= CHOICE_FROM: t = [go(k, size, steps='tune') for k in ('parts', 'motor alone')]; use = int((t[1]['steps_match'], -t[1]['typical_worst_gap']) > (t[0]['steps_match'], -t[0]['typical_worst_gap']))
            out += two + [dict(two[use], device='parts if useful', clutches_open=use)]
        if straps in FINE: out += [go('parts', 50, l) for l in LATE_MS]
    return out

def save(name, R):
    with open(os.path.join(PEOPLE if name.endswith(('_people.csv', '_parts.csv', '_simple.csv')) else OUT, name), 'w', newline='') as f: w = csv.DictWriter(f, R[0].keys()); w.writeheader(); w.writerows(R)
def share(m, seed=0):
    m = np.asarray(m, float); b = np.random.default_rng(seed).choice(m, (4000, len(m))).mean(1)
    return dict(people=len(m), people_matched=int(m.sum()), people_matched_percent=round(100 * m.mean(), 1), low_percent=round(100 * np.percentile(b, 2.5), 1), high_percent=round(100 * np.percentile(b, 97.5), 1))

def finish(R):
    R = [dict(o, clutches_open=o.get('clutches_open', '')) for o in R]; save(NAME + '_people.csv', R); G = {}
    for o in R: G.setdefault((o['straps'], o['device'], o['motor_size_percent'], o['clutch_late_ms']), []).append(o['person_matches'])
    save(NAME + '_summary.csv', [dict(zip(('straps', 'device', 'motor_size_percent', 'clutch_late_ms'), k)) | share(v) for k, v in G.items()])
def tune_all(ex):
    f = os.path.join(PEOPLE, NAME + '_parts.csv')                      # delete this file to tune again
    if not os.path.exists(f): save(NAME + '_parts.csv', list(ex.map(tune, [(p, k) for k in STRAPS for p in people], chunksize=4)))
    tuned = list(csv.DictReader(open(f))); by = {}; [by.setdefault(int(r['person']), {}).__setitem__(r['straps'], r['parts']) for r in tuned]
    save(NAME + '_simple.csv', [dict(straps=label(k), motor_size_percent=s, timing_error_ms=e) | share([float(r['motor_needed_%dms' % e]) <= s / 100 + 1e-9 for r in tuned if r['straps'] == label(k)]) for e in ERRORS_MS for k in STRAPS for s in SIZES])
    return by

if __name__ == '__main__':
    with ProcessPoolExecutor() as ex:
        by = tune_all(ex); R = [o for x in ex.map(physics, [(p, by[p]) for p in people]) for o in x]
    finish(R)
