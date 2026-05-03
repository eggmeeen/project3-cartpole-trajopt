# Project 3: Cart-Pole Trajectory Optimization

Student: 李皓宁  
Student ID: 2023112386

This repository contains the simplified Python implementation for Project 3: constrained cart-pole trajectory optimization with TVLQR tracking.

The script solves a nonlinear trajectory optimization problem, tracks the optimized trajectory with a time-varying LQR controller, prints optimization metrics, generates plots, and opens a real-time simulation animation.

## File

- `simple.py`: main code for dynamics, trajectory optimization, TVLQR tracking, plotting, metric output, and real-time animation.

## Requirements

Install the required packages:

```bash
pip install numpy scipy matplotlib
```

## Run

Run the full program with real-time animation:

```bash
python3 simple.py
```

Run without opening the animation window:

```bash
python3 simple.py --no-show
```

## What The Code Generates

After running `python3 simple.py`, the code creates an `outputs/` folder in the same directory as `simple.py`.

It generates:

```text
outputs/
├── figures/
│   ├── trajectory_and_tracking.png
│   └── lqr_R_ablation.png
├── metrics.json
└── optimized_trajectory.npz
```

### 1. Console Metrics

The terminal prints:

- student name and ID
- SLSQP optimization status
- number of optimization iterations
- objective value
- maximum dynamics defect
- maximum cart displacement
- maximum control force
- final TVLQR tracking state
- maximum cart displacement during tracking
- maximum control force during tracking
- LQR `R`-matrix ablation results

These metrics are also saved to:

```text
outputs/metrics.json
```

### 2. Trajectory And Tracking Plot

Generated file:

```text
outputs/figures/trajectory_and_tracking.png
```

This figure contains three curves:

- cart position `x`
- pole angle `theta`
- control force `u`

It compares the optimized open-loop trajectory with the closed-loop TVLQR tracking trajectory. The cart position limit and force limit are also drawn as dashed reference lines.

### 3. LQR R-Matrix Ablation Plot

Generated file:

```text
outputs/figures/lqr_R_ablation.png
```

This figure compares TVLQR tracking behavior under different control penalty scales:

```text
R scale = 0.2, 1.0, 5.0
```

It shows how changing the LQR control cost affects pole angle recovery and force usage.

### 4. Optimized Trajectory Data

Generated file:

```text
outputs/optimized_trajectory.npz
```

This NumPy archive stores:

- optimized time nodes
- optimized states
- optimized control inputs
- TVLQR tracking time samples
- TVLQR tracking states
- TVLQR tracking control inputs

It can be loaded later with:

```python
import numpy as np

data = np.load("outputs/optimized_trajectory.npz")
```

### 5. Real-Time Animation Window

By default, the script opens a Matplotlib window showing the cart-pole motion in real time.

The animation displays:

- the cart moving horizontally
- the pole swinging from the hanging position to the upright position
- the current simulation time

No GIF is generated. The animation is shown directly as an interactive Matplotlib window.

Use `--no-show` if you only want to generate plots and metrics:

```bash
python3 simple.py --no-show
```

## Method Summary

The state is:

```text
z = [x, theta, x_dot, theta_dot]
```

where:

- `theta = 0` is the upright equilibrium
- `theta = pi` is the hanging initial pose

The optimization uses direct transcription with trapezoidal dynamics defects:

```text
z[k+1] - z[k] - dt/2 * (f(z[k], u[k]) + f(z[k+1], u[k])) = 0
```

Hard constraints:

```text
|x| <= 2.4 m
|u| <= 30 N
```

After the open-loop trajectory is optimized, the code linearizes the nonlinear dynamics along that trajectory and computes a finite-horizon TVLQR controller:

```text
u = u_ref[k] + K[k] (z - z_ref[k])
```

This makes the trajectory robust to small initial disturbances.
