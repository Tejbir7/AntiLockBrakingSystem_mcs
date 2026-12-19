# Quarter-Car Anti-Lock Braking System (ABS)

![MATLAB](https://img.shields.io/badge/MATLAB-R2018b%2B-0076A8?logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-Required-0076A8)
![Toolbox](https://img.shields.io/badge/Toolbox-Control%20System-informational)
![License](https://img.shields.io/badge/License-MIT-green)

A simulation and control-design project for a **quarter-car Anti-Lock Braking System (ABS)** in MATLAB and Simulink (`ICDC0303` — Modern Control Systems). It models a nonlinear 2-state vehicle/wheel system with brake-modulator lag and Burckhardt tyre–road friction, synthesizes **integral state-feedback controllers (LQR & pole placement)** paired with a **hybrid state observer**, and benchmarks them against an **industry-style hysteresis relay ABS** and a **locked-wheel baseline**.

> **Note:** Simulation only. For a detailed signal-flow diagram and mathematical derivation, see [`architecture.md`](architecture.md).

---

## Key Features

- **Nonlinear Plant & Actuator:** 2-state quarter-car dynamics ($v$, $\omega$) with first-order brake-modulator lag ($\tau = 0.04\text{ s}$) and Burckhardt $\mu(\lambda)$ friction curves for dry, wet, and snow surfaces.
- **State-Feedback Control:** Integral state-feedback controllers (`K_lqr` and `K_pp`) with anti-windup designed around the nominal braking trajectory ($\lambda_0 = 0.2$, $v_0 = 15\text{ m/s}$).
- **Hybrid Observer:** 2-state Luenberger observer for $[\hat{\omega}, \hat{T}_b]$ combined with accelerometer integration for $\hat{v}$ to overcome loss of speed observability at the friction peak.
- **Programmatic Simulink Model:** `build_abs_model.m` generates a colour-coded `abs_mcs.slx` diagram with a live Manual Switch between state-feedback and relay ABS.
- **Full Control-Theory Analysis Suite:** `abs_analysis.m` covers linearisation, controllability/observability (Kalman, PBH, Gilbert), separation principle, phase portraits, describing function, Lyapunov ROA, Popov criterion, and controller benchmarks.

---

## Repository Structure

| File | Description |
|---|---|
| [`abs_get_params.m`](abs_get_params.m) | Physical constants, Burckhardt road parameters, operating point, noise/bias, and speed limits |
| [`abs_friction.m`](abs_friction.m) | Burckhardt tyre–road friction $\mu(\lambda)$ and slope $d\mu/d\lambda$ (dry, wet, snow) |
| [`abs_plant.m`](abs_plant.m) | Level-1 M-file S-function implementing the nonlinear quarter-car plant |
| [`abs_lin.m`](abs_lin.m) | Frozen 3-state linearisation $(A, B, C)$ about $\lambda_0 = 0.2$ |
| [`abs_design.m`](abs_design.m) | Pole placement (`K_pp`), LQR (`K_lqr`), and observer (`Lo`) synthesis |
| [`abs_init_ws.m`](abs_init_ws.m) | Simulink `InitFcn` workspace initialiser and scenario defaults |
| [`abs_sim_nl.m`](abs_sim_nl.m) | Standalone fixed-step RK4 (`ode4`) MATLAB simulator (`'pp'`, `'lqr'`, `'relay'`, `'lock'`) |
| [`build_abs_model.m`](build_abs_model.m) | Programmatically builds and opens `abs_mcs.slx` |
| [`abs_analysis.m`](abs_analysis.m) | Runs syllabus sections 1–5 and exports 9 figures to `abs_figures/` |
| [`architecture.md`](architecture.md) | System architecture, Mermaid signal-flow diagram, and module details |

---

## Prerequisites

- **MATLAB** R2018b or newer
- **Simulink**
- **Control System Toolbox** (`place`, `acker`, `lqr`, `ctrb`, `obsv`, `minreal`)

---

## Quick Start

### 1. Run the Control Analysis Suite
In the MATLAB Command Window (from the repository root):
```matlab
abs_analysis
```
Runs all analyses for syllabus sections 1–5, prints numerical results, and saves plots in `abs_figures/`.

### 2. Build and Run the Simulink Model
```matlab
build_abs_model          % Builds and opens abs_mcs.slx (defaults to state feedback)
build_abs_model('relay') % Optional: starts with the relay ABS selected
```
In Simulink:
1. Double-click the **Manual Switch** (right side) to toggle between **State Feedback** and **Relay ABS**.
2. Press **Run**.

### 3. Run Scenarios
Set any of these variables in the MATLAB Command Window **before** pressing **Run**:
```matlab
road_t = 0.8;      % Dry-to-wet road transition at 0.8 s
load_scale = 1.2;  % +20% vehicle mass perturbation
lam_init = 0.6;    % High initial slip
K_sel = K_pp;      % Use pole placement instead of default K_lqr
```
After simulation, logged signals are available in `abs_log` (`[v, w, slip, Tb, Tcmd, v_hat, slip_hat, distance]`) with time vector `tout`.

**Simulink block colour legend:**
- **Orange:** Plant & actuator
- **Yellow:** Sensors
- **Cyan:** Hybrid observer
- **Green:** State-feedback controller
- **Pink:** Relay ABS
- **Grey:** Logging & scopes

---

## Model & Control Summary

- **States:** Vehicle speed $v$, wheel angular speed $\omega$, brake torque $T_b$ (first-order lag $\tau = 0.04\text{ s}$).
- **Dynamics:**
  $$\lambda = \frac{v - R\omega}{v}, \quad m\dot{v} = -mg\mu(\lambda), \quad J\dot{\omega} = Rmg\mu(\lambda) - T_b, \quad \mu(\lambda) = c_1(1 - e^{-c_2\lambda}) - c_3\lambda$$
- **Open-Loop Instability:** Target slip $\lambda_0 = 0.2$ lies just past the dry friction peak ($0.17$), making the wheel mode open-loop unstable ($\approx +61/v$).
- **Sensors:** Wheel speed ($\sigma_\omega = 0.1\text{ rad/s}$) and accelerometer ($\sigma_a = 0.1\text{ m/s}^2$, bias $0.05\text{ m/s}^2$).
- **Linearisation & Design:** Linearised about $\lambda_0 = 0.2$, $T_{b0} = 888\text{ N}\cdot\text{m}$ at frozen $v_0 = 15\text{ m/s}$. Integral state feedback acts on $[\delta\omega, \delta T_b, z = \int \delta\omega\,dt]$ (pole placement at $-10, -25, -40$ or LQR), paired with a 2-state observer for $[\omega, T_b]$ (poles $-60, -80$). ABS hands over to conventional braking below $5\text{ m/s}$.

---

## Syllabus Mapping

| Section | Topics Covered | Location |
|---|---|---|
| **1** | State space, linearisation, friction curves, poles vs. speed | `abs_lin.m`, `abs_analysis.m` (Section 1) |
| **2** | Controllability & observability (Kalman, PBH, Gilbert, cancellation), Ackermann/`place`, full & reduced observers, separation principle | `abs_analysis.m` (Section 2) |
| **3** | Linearisation validity, phase portraits, describing function of the relay | `abs_analysis.m` (Section 3) |
| **4** | Lyapunov region of attraction ($V = x^T P x$ from Riccati $P$), Popov criterion | `abs_analysis.m` (Section 4) |
| **5** | LQR, Riccati residual, LQR vs. pole placement vs. relay vs. locked wheel | `abs_analysis.m` (Section 5) |

---

## Results

<!--
Add your exported figures here once committed, for example:

![Stopping distance comparison](abs_figures/YOUR_FILE.png)
![Phase portrait](abs_figures/YOUR_FILE.png)
![Observer estimation](abs_figures/YOUR_FILE.png)
![Simulink model](abs_figures/simulink_model.png)
-->

### Reference Benchmark Values

The values below come from an independent Python implementation of the same equations and serve as a cross-check. Running `abs_analysis` in MATLAB reproduces the analyses; small differences are expected from random noise seeds.

**Stopping distance ($30\text{ m/s} \to 5\text{ m/s}$):**

| Scenario | LQR | Pole Placement | Relay ABS | Locked Wheel |
|---|---|---|---|---|
| **Dry** | `38.2 m` | `38.2 m` | `39.2 m` | `58.2 m` |
| **Dry $\to$ Wet at 0.8 s** | `47.4 m` | `47.5 m` | `48.4 m` | Does not reach $5\text{ m/s}$ by $4\text{ s}$ (`72 m`) |

- **Control Effort (Dry):** LQR `10.5` vs. Pole Placement `16.2` (same stopping distance and slip `0.18–0.20`).
- **Observer Accuracy:** Speed estimation error $\approx 0.07\text{ m/s}$ RMS; initial slips in `0.05–0.70` all converge to `0.2`.
- **Describing Function ($v = 15\text{ m/s}$):** Predicted limit cycle `63.9 rad/s`, slip amplitude `0.130`; simulation `64.8 rad/s`, `0.127`.
- **Lyapunov ROA (Conservative):** $V < 2.3$ (slip error up to $\approx 0.23$); nonlinear simulations converge from much larger deviations.
- **Popov Criterion:** Holds ($q = 0$, i.e. circle criterion) for slip deviations in $[-0.2, 0.8]$.

---

## Limitations & Notes

- **Speed Observability:** A single wheel cannot reconstruct vehicle speed from wheel speed alone—observability vanishes at the friction peak (`abs_analysis` Figure 02). A model-based observer at $\lambda_0 = 0.2$ diverges when slip crosses the peak, which is why the observer integrates the accelerometer ($\text{error} \approx \text{bias} \times t \approx 0.1\text{ m/s}$ over a stop).
- **Low-Speed Handover:** Vehicle speed $v$ is treated as a slow frozen parameter. Gains designed at $15\text{ m/s}$ lose linear stability below $\approx 5\text{ m/s}$, where ABS hands over.
- **Literature Parameters:** Uses textbook Burckhardt curves and a $250\text{ kg}$ quarter-car model rather than a measured vehicle.
- **Simulation Only:** Results come from simulation with literature parameters and have not been validated on hardware.
