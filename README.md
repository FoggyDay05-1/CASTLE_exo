<h1 align="center">CASTLE</h1>
<p align="center"><b>Half the motor, same support: shrinking a knee exoskeleton's motor with springs and clutches</b></p>
<p align="center">
  <img src="https://img.shields.io/badge/MATLAB-Simulink%20%7C%20Simscape-orange" alt="MATLAB, Simulink, Simscape">
  <img src="https://img.shields.io/badge/Python-NumPy%20%7C%20SciPy%20%7C%20Numba-blue" alt="Python, NumPy, SciPy, Numba">
  <img src="https://img.shields.io/badge/OpenSim-Moco-green" alt="OpenSim Moco">
  <img src="https://img.shields.io/badge/CAD-Fusion-lightgrey" alt="Fusion">
</p>

![Three simulated legs walking, with the knee torque of each device below](docs/walking.gif)

<p align="center"><em>Simscape legs above, knee torque below. For this walker, a half-size motor with springs follows the large motor almost exactly. <a href="docs/simulink_walking.mp4">Video</a></em></p>

## The idea

Powered knee exoskeletons need big, expensive motors. CASTLE is a simulation study that lets springs and clutches carry part of the load, then asks how small the motor can get before support suffers.

## Key results

| | Half-size motor alone | Half-size motor + springs |
|---|:---:|:---:|
| People matched, out of 207 | 2 % | **48 %** |
| People matched, 41 new people | 0 % | **41 %** |
| Muscle effort saved, one walker (large motor: 34 %) | 26 % | **34 %** |

*Matched: in at least 95 % of a person's steps, torque stays within 15 % of the large motor's peak throughout stance.*

![People matched against motor size](docs/motor_size.png)

## Hardware concepts

![Fusion renders of the wearable concept and the bench rig](docs/fusion_renders.png)

<p align="center"><em>Fusion models: the wearable concept (left) and a 175-part bench rig (right). Neither is built yet.</em></p>

## How it works

| Step | What it does | File |
|---|---|---|
| 1. Tune | Finds the spring stiffness and clutch timing that need the smallest motor, for each person | [`small_motor_sweep.py`](analysis/small_motor_sweep.py) |
| 2. Verify | Simulates motor, gearbox, straps, clutches and cable in detail | [`detailed_physics.py`](analysis/detailed_physics.py) |
| 3. Map | Repeats both for every motor size and strap stiffness | [`design_map.py`](analysis/design_map.py) |
| 4. Compare | Runs three devices side by side in Simulink, with 3D legs | [`compare_designs.slx`](compare_designs.slx), [`leg_3d.slx`](leg_3d.slx) |
| 5. Muscles | Solves for muscle activity with the device on | [`muscle_effort.py`](muscles/muscle_effort.py) |

<details>
<summary><b>See the Simulink model</b></summary>

![Simulink model](docs/simulink_model.png)

</details>

## Run it

```matlab
run_everything   % MATLAB R2026b, Simulink, Simscape Multibody. Settings are in castle_settings.m
```

```bash
pip install -r requirements.txt
python analysis/design_map.py   # full 207-person sweep, about 45 minutes on 4 cores
```

Output tables are in [`results/`](results), CAD files and parts lists in [`cad/`](cad).

## Limits

- Everything is simulated: level walking, stance phase only.
- The 207-person result is exploratory. The test on 41 new people had its rules fixed before that data was opened, and its 95 % interval is 27 to 56 %.
- Clutch timing matters: 30 ms late lowers the 48 % to 33 %. Only 1 of the 11 older people in the new group matched.
- It doesn't save weight, and with ordinary shop clutches it doesn't save money. Two earlier, simpler designs missed some of the targets set for them.

<details>
<summary><b>Data sources and licences</b></summary>

- **207 people** (`data/people.mat`): Lavikainen and Stenroth, [walking dataset from 5 open datasets](https://doi.org/10.5281/zenodo.19494071), CC BY 4.0. It combines data by Camargo et al., Fukuchi et al., Horst et al., Schreiber and Moissenet, and Lavikainen et al. Variables were renamed and steps split into tuning and scoring sets.
- **41 new people** (summary results only): Li et al., [K2MUSE](https://doi.org/10.1177/02783649261444046), CC BY-NC 4.0.
- **Muscle model and walker**: OpenSim `gait10dof18musc` and `subject01`, CC BY 3.0. Authors are credited in the model file.

</details>
