"""Large knee motor against a small motor plus passive parts: the full physics as plain code. Exploratory.

Checked against a Simscape model of the same knee (not included here): 255 runs, same match or no match every time.
That check used a clutch that slips; the clutch here fades its torque evenly, as in compare_designs.slx.
Chain: leg | soft straps | device shaft with the passive parts | cable (or stiff mount) | gearbox and motor.
The knee is free to move: the wearer holds their normal motion with some stiffness, as in knee_mechanical.slx.
Angles and torques: + = straightening. Stance only. Target S = half the person's knee torque, clipped to +-P,
P = 95th percentile of the peak |half knee torque| over the person's training steps.
Motor output is limited to frac*P. The controller knows S ahead, reads the passive torque with a 5 ms lag,
and makes up for gear friction, rotor inertia and the average cable loss.

A design is up to 3 passive parts: (kind, strength per kg, lock %, release %, direction)
  kind 'spring' [N*m/rad/kg] or 'damper' [N*m*s/rad/kg]; direction 0 both, +1 only against bending, -1 only against
  straightening (a ratchet or one-way clutch). lock 0 and release 100 means always on, no powered clutch;
  such a spring takes a 6th entry, the knee bend [rad] at which it is relaxed. It is already loaded at heel strike.
One-way parts come in two kinds. Ratchet: runs free one way and grips again from the furthest point reached.
Slack cable: only pulls once the knee is past the angle where it was locked. An always-on one-way spring is a slack
cable (its angle is fixed); a timed one is a ratchet, or a slack cable if case['slack'] = 1.
case['strict'] = 1: gear drag and rotor inertia must also fit inside the motor limit. 0: they come on top.
"""
import os, numpy as np
from scipy.io import loadmat
from scipy.interpolate import CubicSpline
from numba import njit                                       # pip install numpy scipy numba
ROOT = os.path.dirname(os.path.abspath(__file__))
CURVES = os.path.join(ROOT, '..', 'data', 'people.mat')
#        name      Kt     R      L       J        N  peak  drag  kg    USD   (cubemars.com, Dec 2026)
MOTORS = [('AK80-9', .105, .170, 57e-6, 607e-7, 9, 18, .51, .485, 479.90), ('AK70-10', .123, .272, 100e-6, 753.5e-7, 10, 24.8, .48, .621, 398.90),
          ('AK10-9', .198, .195, 181e-6, 1002e-7, 9, 48, .80, .960, 698.90), ('AKH70-16', .230, .560, 200e-6, 1170e-7, 16, 78, .78, .879, 598.90)]
#   inductance of AK70-10 and AKH70-16 is ASSUMED; the 1 ms current loop hides it
C = dict(k_int=304., c_int=1., J_shaft=.002, K_human=100., B_human=8., I_leg_per_kg=.482/75, tau_i=.001, tau_read=.001, V=48., eta_g=.90, eta_inv=.95,
         w_fric=.05, e_dir=.5, T_ramp=.040, lead=.060, E_switch=4.05*.060, J_pulley=5e-4,
         k_mount=5000., c_mount=3.,                  # on-joint motor: stiff mount
         k_cable=300., c_cable=1., eta_cable=.77)    # remote motor: cable stretch [GUESS: 2 mm steel, 1 m, 5 cm pulley, soft sheath];
#   efficiency .77: 68 to 79 % measured on 0.44 to 0.55 m worn cables, pmc.ncbi.nlm.nih.gov/articles/PMC9352506

def load():
    d = {k: np.squeeze(v) for k, v in loadmat(CURVES).items() if k[0] != '_'}
    d.update(knee_flexion_rad=d['bend'], knee_moment_Nm_per_kg=d['torque_per_kg'], body_mass_kg=d['body_kg'], held_out=d['scoring'], stance_duration_s=d['stance_s'], dataset=np.array([str(np.squeeze(x)) for x in d['study']]))
    return d, .5 * d['torque_per_kg'] * d['body_kg'][:, None], np.r_[np.nan, d['peak_knee_torque'] / 2]      # data, target torque, P per person

def motor_for(limit): return next(M for M in MOTORS if M[6] >= limit or M is MOTORS[-1])

def signals(flex, S, dur, dt=1e-3):
    """1 ms tables from 60 ms before heel strike to toe-off. Before heel strike the knee moves at constant speed and S ramps up from 0."""
    t = np.arange(-C['lead'], dur + dt/2, dt); x = np.linspace(0, dur, 101); f = CubicSpline(x, -flex); tt = np.maximum(t, 0)
    w = f(tt, 1); return t, f(tt) + np.minimum(t, 0) * w, w, np.where(t < 0, 0, f(tt, 2)), np.where(t < 0, S[0] * (1 + t / C['lead']), np.interp(tt, x, S))

KEYS = ('k_int', 'c_int', 'J_shaft', 'K_human', 'B_human', 'I_leg', 'tau_i', 'tau_read', 'V', 'eta_g', 'w_fric', 'e_dir', 'T_ramp', 'k_c', 'c_c', 'eta', 'Kt', 'R', 'L', 'J', 'N', 'drag', 'lim', 'lim_all')

@njit(cache=False)
def slopes(X, q0, w0, a0, S, G, p, k, b, d, dX, o):
    """How fast every state changes. States: knee angle and speed, device angle and speed, motor-side angle and speed, current, measured passive torque, spring stretches."""
    k_int, c_int, J_shaft, K_human, B_human, I_leg, tau_i, tau_read, V, eta_g, w_fric, e_dir, T_ramp, k_c, c_c, eta, Kt, R, L, J, N, drag, lim, lim_all = p
    q, w, qs, ws, qm, wm, cur, read = X[:8]
    passive = 0.
    for i in range(len(k)):                                   # springs and dampers; one-way parts act on one side only
        x, v = X[8 + i], ws
        if d[i] > 0: x, v = min(x, 0.), min(v, 0.)
        elif d[i] < 0: x, v = max(x, 0.), max(v, 0.)
        passive -= G[i] * (k[i] * x + b[i] * v)
    strap = k_int * (qs - q) + c_int * (ws - w)               # torque the leg feels
    wearer = K_human * (q0 - q) + B_human * (w0 - w)          # wearer holds the normal motion
    cable = k_c * (qm - qs) + c_c * (wm - ws)                 # torque in the cable, or in the stiff mount
    slip = np.tanh(wm / w_fric); miss = S - read
    want = min(max(miss * eta ** (-np.tanh(miss * wm / e_dir)), -lim), lim)                    # controller: fill in what is missing, limited
    drive = min(max(want + drag * slip + J * a0, -lim_all), lim_all) / (1 - (1 - eta_g) * np.tanh(20 * want) * slip)
    motor = N * Kt * cur; emf = Kt * N * wm
    volt = min(max(R * cur + emf + L * (drive / (N * Kt) - cur) / tau_i, -V), V)               # battery voltage limit
    out = motor - (drag + (1 - eta_g) * abs(motor)) * slip    # gearbox friction
    dX[0], dX[1], dX[2], dX[3] = w, (I_leg * a0 - S + wearer + strap) / I_leg, ws, (passive + cable - strap) / J_shaft
    dX[4], dX[5] = wm, (out - cable * eta ** (-np.tanh(cable * wm / e_dir))) / J               # cable friction helps or hurts
    dX[6], dX[7] = (volt - R * cur - emf) / L, (passive - read) / tau_read
    for i in range(len(k)): dX[8 + i] = ws if G[i] > 0 else 0.
    o[0], o[1], o[2], o[3], o[4], o[5] = strap, wearer, passive, cable, out, volt * cur

@njit(cache=False)
def step_by_step(tab, lead, h, p, k, b, d, slack, on, off, G, x0):
    n = tab.shape[1]; sub = int(round(1e-3 / h)); X = np.zeros(8 + len(k)); X[0] = X[2] = X[4] = tab[0, 0]; X[1] = X[3] = X[5] = tab[1, 0]; X[8:] = x0
    O = np.zeros((9, n)); o = np.zeros(6); no = np.zeros(6); D = np.zeros((4, len(X))); energy = 0.; at = np.zeros((3, 4))
    for i in range((n - 1) * sub + 1):
        j = i // sub; f = (i % sub) / sub; j2 = min(j + 1, n - 1); t = -lead + i * h
        for z in range(3): at[z] = tab[:, j] + (tab[:, j2] - tab[:, j]) * (f + .5 * z / sub)
        slopes(X, at[0, 0], at[0, 1], at[0, 2], at[0, 3], G, p, k, b, d, D[0], o)
        if t >= 0: energy += max(o[5], 0.) * h
        if i % sub == 0: O[0, j], O[1, j], O[2:7, j], O[7, j], O[8, j] = X[0], at[0, 0], o[:5], X[6], at[0, 3]
        slopes(X + h/2 * D[0], at[1, 0], at[1, 1], at[1, 2], at[1, 3], G, p, k, b, d, D[1], no); slopes(X + h/2 * D[1], at[1, 0], at[1, 1], at[1, 2], at[1, 3], G, p, k, b, d, D[2], no)
        slopes(X + h * D[2], at[2, 0], at[2, 1], at[2, 2], at[2, 3], G, p, k, b, d, D[3], no); X = X + h/6 * (D[0] + 2*D[1] + 2*D[2] + D[3])
        for s in range(len(k)):                                    # clutches open and close gradually
            G[s] = min(max(G[s] + (h if on[s] - 1e-9 <= t < off[s] - 1e-9 else -h) / p[12], 0.), 1.); x = X[8 + s]
            if not slack[s]: x = min(x, 0.) if d[s] > 0 else max(x, 0.) if d[s] < 0 else x      # a ratchet runs free the other way
            X[8 + s] = x if G[s] > 0 and k[s] > 0 else 0.
    return O, energy

def simulate(cases, h=1e-4):
    """cases: list of dict(flex, S, dur, kg, P, frac, parts, late [s], remote, optional c = changes to C). Returns one dict of traces per case (1 ms)."""
    out = []
    for c in cases:
        p = dict(C, **c.get('c', {})); lim = c['P'] * c['frac']; M = motor_for(lim); rem = c['remote'] > 0; sg = signals(c['flex'], c['S'], c['dur'])
        p.update(I_leg=p['I_leg_per_kg'] * c['kg'], Kt=M[1], R=M[2], L=M[3], N=M[5], J=M[4] * M[5]**2 + p['J_pulley'], drag=M[7], lim=lim, lim_all=lim if c.get('strict', 0) else 9e9,
                 k_c=p['k_cable'] if rem else p['k_mount'], c_c=p['c_cable'] if rem else p['c_mount'], eta=p['eta_cable'] if rem else 1.)
        n = max(3, len(c['parts'])); k, b, d, on, off, G, x0 = np.zeros((7, n)); slack = np.zeros(n, bool); on[:] = off[:] = 9e9; sw = 0
        for i, (kind, s, lo, hi, di, *rest) in enumerate(c['parts']):
            timed = not (lo <= 0 and hi >= 100); sw += 2 * timed; d[i] = di; slack[i] = di != 0 and (not timed or c.get('slack', 0))
            (k if kind == 'spring' else b)[i] = s * c['kg']
            if timed: on[i] = lo/100 * c['dur'] + c['late']; off[i] = hi/100 * c['dur'] + c['late'] - p['T_ramp']/2 if hi < 100 else 9e9
            else: on[i] = -9.; G[i] = 1; x0[i] = sg[1][0] + rest[0] if rest else 0.
        O, E = step_by_step(np.array(sg[1:]), p['lead'], h, np.array([p[n] for n in KEYS], float), k, b, d, slack, on, off, G, x0)
        out.append(dict(zip(('q', 'q_ref', 'tau', 'wearer', 'passive', 'cable', 'motor', 'current', 'S'), O), t=sg[0], motor_type=M[0], limit=lim, battery_J=E/p['eta_inv'] + sw * p['E_switch']))
    return out

def score(big, dev, P):
    """Largest gap to the large motor's delivered torque in stance (share of P), share of time outside 15 %, and side effects."""
    w = big['t'] >= -1e-9; e = np.abs(dev['tau'] - big['tau'])[w] / P
    return dict(worst=e.max(), time_out=(e > .15).mean(), match=e.max() <= .15, when=float(np.argmax(e) / (len(e) - 1)), worst_vs_target=(np.abs(dev['tau'] - dev['S'])[w] / P).max(), knee_deg=np.degrees(np.abs(dev['q'] - dev['q_ref'])[w].max()),
                wearer_Nm=np.abs(dev['wearer'])[w].max(), motor_peak=np.abs(dev['motor'])[w].max(), battery_J=dev['battery_J'], motor=dev['motor_type'])
