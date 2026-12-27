"""Shared set-up for every simulation in this repository.

Pipeline: scaled 2D gait model (gait10dof18musc, 18 muscles, 72.6 kg),
measured walking kinematics + ground forces, OpenSim Moco MocoInverse
(kinematics prescribed, muscle excitations solved to minimise effort).

Everything is driven from this file so all conditions share identical
settings; only the knee device changes between runs.
"""
import os
import numpy as np
import opensim as osim

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'data')
RESULTS = os.path.join(ROOT, 'results')
FIGS = os.path.join(ROOT, 'figures')

MODEL = os.path.join(DATA, 'gait10dof18musc.osim')
IK = os.path.join(DATA, 'subject01_walk_IK.mot')
GRF_XML = os.path.join(DATA, 'subject01_walk_grf_f6.xml')   # from filter_grf.py

# One right gait cycle (right heel strike to right heel strike), from GRF.
T0, T1 = 0.6183, 1.8533
HS = {'r': [0.6183, 1.8533], 'l': [1.2467]}   # heel strikes inside/at cycle
CYCLE = T1 - T0

CUTOFF_HZ = 6.0          # kinematics and GRF filtered identically
RESID_F = 100.0          # optimal force of pelvis residuals + lumbar reserve
MESH = 0.01              # s, mesh interval (finer than 0.02 to resolve 10 ms latencies)
TOL = 1e-4

KNEE_EXT = ['vasti', 'rect_fem']                 # knee extensors
KNEE_FLEX = ['hamstrings', 'bifemsh', 'gastroc']  # knee flexors

osim.Logger.setLevelString('error')


def base_model():
    """Processed model: DeGroote-Fregly muscles, rigid tendons, reserves."""
    mp = osim.ModelProcessor(MODEL)
    mp.append(osim.ModOpAddExternalLoads(GRF_XML))
    mp.append(osim.ModOpIgnoreTendonCompliance())
    mp.append(osim.ModOpReplaceMusclesWithDeGrooteFregly2016())
    mp.append(osim.ModOpIgnorePassiveFiberForcesDGF())
    mp.append(osim.ModOpScaleActiveFiberForceCurveWidthDGF(1.5))
    mp.append(osim.ModOpAddReserves(1.0))
    m = mp.process()
    for i in range(m.getForceSet().getSize()):
        f = m.getForceSet().get(i)
        if 'ground_pelvis' in f.getName() or 'lumbar' in f.getName():
            osim.CoordinateActuator.safeDownCast(f).setOptimalForce(RESID_F)
    return m


def kinematics():
    kin = osim.TableProcessor(IK)
    kin.append(osim.TabOpConvertDegreesToRadians())
    kin.append(osim.TabOpLowPassFilter(CUTOFF_HZ))
    kin.append(osim.TabOpUseAbsoluteStateNames())
    return kin


def knee_angles():
    """Filtered knee angles (rad) exactly as the solver sees them."""
    m = osim.Model(MODEL)
    m.initSystem()
    tab = kinematics().process(m)
    t = np.array(tab.getIndependentColumn())
    labels = list(tab.getColumnLabels())
    q = {s: np.array(tab.getDependentColumn(
            '/jointset/knee_%s/knee_angle_%s/value' % (s, s)).to_numpy())
         for s in 'rl'}
    return t, q


def add_knee_torque(model, side, t, tau, name=None):
    """Apply a prescribed knee torque tau(t) [N*m] on one knee.

    Implemented as equal and opposite pure couples about the ground z axis
    on tibia (+) and femur (-). In this planar model the knee axis is z, so
    this is exactly a generalised force on knee_angle (positive = extension).
    Motion is prescribed in MocoInverse, so a passive device's torque is a
    known function of time and can be pre-computed.
    """
    name = name or 'exo_knee_' + side
    for body, sgn in (('tibia_' + side, 1.0), ('femur_' + side, -1.0)):
        pf = osim.PrescribedForce('%s_on_%s' % (name, body),
                                  model.getBodySet().get(body))
        fz = osim.PiecewiseLinearFunction()
        for ti, vi in zip(t, tau):
            fz.addPoint(float(ti), float(sgn * vi))
        zero = osim.Constant(0.0)
        pf.setTorqueFunctions(zero.clone(), zero.clone(), fz)
        pf.set_forceIsGlobal(True)
        model.addForce(pf)


def solve(model, tag, ideal_peak=None, ideal_weight=1e-6, guess=None):
    """Run MocoInverse; optionally add bounded 'ideal' knee actuators.

    ideal_peak: if given, each knee gets a CoordinateActuator bounded to
    +/- ideal_peak N*m. ideal_weight is the cost per (N*m)^2*s of using it:
    1e-6 = practically free (the 'ideal' upper bound); run_hybrid.py uses a
    larger weight so the motor is used only where it pays off.
    """
    if ideal_peak:
        for s in 'rl':
            ca = osim.CoordinateActuator('knee_angle_' + s)
            ca.setName('ideal_knee_' + s)
            ca.setOptimalForce(1.0)
            ca.setMinControl(-ideal_peak)
            ca.setMaxControl(ideal_peak)
            model.addForce(ca)
    model.finalizeConnections()
    model.initSystem()

    inv = osim.MocoInverse()
    inv.setModel(osim.ModelProcessor(model))
    inv.setKinematics(kinematics())
    inv.set_initial_time(T0)
    inv.set_final_time(T1)
    inv.set_mesh_interval(MESH)
    inv.set_kinematics_allow_extra_columns(True)
    inv.set_convergence_tolerance(TOL)
    inv.set_constraint_tolerance(TOL)
    study = inv.initialize()
    problem = study.updProblem()
    if ideal_peak:
        for s in 'rl':
            problem.setControlInfo('/forceset/ideal_knee_' + s,
                                   [-ideal_peak, ideal_peak])
        eff = osim.MocoControlGoal.safeDownCast(
            problem.updGoal('excitation_effort'))
        for s in 'rl':
            eff.setWeightForControl('/forceset/ideal_knee_' + s, ideal_weight)
    if guess is not None:          # warm start from an earlier solution (same variables)
        solver = osim.MocoCasADiSolver.safeDownCast(study.updSolver())
        solver.resetProblem(study.getProblem())   # build the variable list first
        solver.setGuess(guess)
    sol = study.solve()
    if not sol.success():
        sol.unseal()
    os.makedirs(os.path.join(RESULTS, 'solutions'), exist_ok=True)
    sol.write(os.path.join(RESULTS, 'solutions', tag + '.sto'))
    return sol


def metrics(sol):
    """Effort numbers from a MocoSolution (muscle excitations only)."""
    t = np.array(sol.getTimeMat())
    names = list(sol.getControlNames())
    U = np.array(sol.getControlsTrajectoryMat())
    trap = getattr(np, 'trapezoid', None) or np.trapz
    out = {'success': int(sol.success())}
    per = {}
    for j, n in enumerate(names):
        if 'reserve' in n or 'ideal' in n:
            continue
        per[n.split('/')[-1]] = trap(U[:, j] ** 2, t)
    out['muscle_effort'] = sum(per.values())
    out['knee_ext_effort'] = sum(v for k, v in per.items()
                                 if any(k.startswith(p) for p in KNEE_EXT))
    out['knee_flex_effort'] = sum(v for k, v in per.items()
                                  if any(k.startswith(p) for p in KNEE_FLEX))
    for k, v in per.items():
        out['eff_' + k] = v
    res = [j for j, n in enumerate(names) if 'reserve' in n
           and 'ground_pelvis' not in n and 'lumbar' not in n]
    out['joint_reserve_peak'] = float(np.abs(U[:, res]).max())
    for j, n in enumerate(names):
        if 'ideal' in n:
            out['peak_' + n.split('/')[-1]] = float(np.abs(U[:, j]).max())
    return out, t, names, U
