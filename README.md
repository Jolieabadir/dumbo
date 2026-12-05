# Dumbo

Dumbo is a four-legged robot I built for Robotics Studio (MECE 4611, Columbia, Fall 2026). It walks on four legs and rolls on four removable ball casters. Each leg has two bus servos (a hip and a crank that drives the knee through a four-bar), and a Raspberry Pi runs everything on board.

Project page with photos and video: https://www.jolieabadir.com/robotics-studio

## Video

The real robot doing tricks with the casters off (lowering to the floor, standing back up, pitching its body). Full clip: [`media/tricks_real.mp4`](media/tricks_real.mp4).

<img src="media/tricks_real.gif" width="250" alt="Dumbo on a wood floor with its casters removed, lowering its body, standing back up and pitching forward and back">

The simulation. Left: the fastest gait, a trot on the casters at 0.389 m/s. Right: the tricks, starting with a spin on the casters. Full clips: [`sim/media/trot_fastest_sim.mp4`](sim/media/trot_fastest_sim.mp4), [`sim/media/tricks_sim.mp4`](sim/media/tricks_sim.mp4).

<img src="media/trot_sim.gif" width="400" alt="Simulated Dumbo trotting on its four ball casters in PyBullet"> <img src="media/tricks_sim.gif" width="400" alt="Simulated Dumbo doing labelled tricks in PyBullet: spin, sit, bow, push-ups and more">

This repo holds the code for three parts of the project.

## What's here

| Folder | What it is |
|---|---|
| `pi/` | The scripts that run on the Raspberry Pi: servo bus driver, calibration, walking, tricks |
| `sim/` | A PyBullet simulation of the robot: URDF generator, gaits, parameter sweeps, tricks |
| `cad/` | The Autodesk Fusion Python scripts that generate the CAD model, plus the parameter files |

## pi/

Runs on a Raspberry Pi 4 with eight Hiwonder HTD-35H bus servos on a BusLinker (USB serial). Needs `pyserial`.

| File | What it does |
|---|---|
| `servo.py` | Bus servo packet driver and a small command-line tool (move, read, scan, set ID) |
| `cal.py` | Keyboard joint calibration; saves each joint's straight position to `dumbo_calib.json` |
| `straight.py` | Jog the four cranks until the legs are straight, then save that as straight |
| `dumbo.py` | Keyboard walking (crawl, trot, sync) with live stride, lift, height and per-joint offsets |
| `drive.py` | Simpler keyboard walking controller |
| `dumbo_web.py` | Browser control page served from the Pi |
| `tricks.py` | One key per trick (sit, bow, push-ups, lie down, wiggle, rock, wave, taps, turn, spin) and the simulated walking gaits |
| `health.py`, `shutdown.py` | Battery, temperature and response check; sit and power down |

`dumbo_calib.json` is not included because it is specific to how my servos are mounted. `cal.py` creates it.

## sim/

A PyBullet model built from the CAD numbers: 21 links, 1.91 kg, with the knee four-bar closed in software. Needs `pybullet`, `numpy`, `trimesh`, `shapely`, `pillow` and `imageio`.

```
cd sim
python3 tricks.py            # run every trick once and print tilt, turn rate and drift
python3 make_tricks.py       # render the tricks video
```

| File | What it does |
|---|---|
| `legkin.py` | Leg kinematics: forward and inverse kinematics and the four-bar crank solution |
| `gen_urdf.py` | Builds the URDFs and meshes (`dumbo.urdf`, plus no-shell and no-caster versions) |
| `dumbo_sim.py` | The simulator class, servo model (torque and speed limits) and the walking gaits |
| `tricks.py`, `make_tricks.py` | The tricks as joint-angle functions of time, and the video render |
| `make_all.py` | Figures, plots and videos for the course simulation report |
| `sweep*.py`, `t8.py`, `t9.py` | Random-search gait tuning runs |
| `results.json`, `best.json` | Measured results and the tuned gait parameters |
| `media/` | Two rendered clips: the fastest trot and the tricks |

Headline results (simulation only): 0.389 m/s sinusoidal trot with the casters down, 0.264 m/s with them raised, and a 73°/s spin on the casters.

Things the simulation assumes and I have not measured: caster ball friction (0.2), and the servo torque and speed limits (taken from the rated figures). Self-collision is off. The real robot is much slower so far (about 2.1 cm/s crawl), so treat the simulated speeds as an upper bound.

`gen_urdf.py` reads printed-part STLs that are not in this repo, so it will not run as is. The generated URDFs and meshes are checked in, and everything else in `sim/` runs from them.

## cad/

Python scripts for the Autodesk Fusion API. They build the model part by part (frame, servo pods, legs, casters, shell, electronics) and export renders, the bill of materials and the mass table. `v10/` holds the later scripts for the frame corners, tube casters, shell and ears, which run outside Fusion with `trimesh`.

These are working scripts from the build, kept in the order I wrote them, so there are several versions of some parts (`v8_`, `v9_`, `v10/`). Many of them have paths from my machine hard-coded and will need editing to run elsewhere.

| File | What it holds |
|---|---|
| `params.json` | Leg and four-bar dimensions used by the CAD and the simulation |
| `mass.json`, `bom.csv` | Mass by part and the bill of materials, exported from Fusion |
| `s3_legframe.py`, `s3_lib.py` | Leg frame placement and shared helpers |
