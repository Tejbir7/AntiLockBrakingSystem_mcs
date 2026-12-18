# ABS (Anti-Lock Braking System) — Project Architecture

## 1. Overview
This project models, analyses, and controls a **quarter-car Anti-Lock Braking System (ABS)** in MATLAB and Simulink (`ICDC0303` — Modern Control Systems). It compares **integral state-feedback control** (LQR and Pole Placement) paired with a **hybrid state observer** against an **industry-style hysteresis relay ABS** and a **locked-wheel baseline** across dry, wet, load-perturbed, and high-initial-slip scenarios.

---

## 2. System Architecture & Signal Flow

```mermaid
flowchart LR
    subgraph Controller ["Controller (Select via Manual Switch)"]
        SF["State Feedback (Green)<br/>K_lqr / K_pp + Anti-Windup Integral z<br/>u = Tb0 - K*[dw; dTb; z], sat [0, 1800]"]
        RL["Relay ABS (Pink)<br/>Hysteresis h = 0.04<br/>0 / 1800 N m"]
    end

    SW{"Manual Switch<br/>(SwCtrl)"}
    ACT["Brake Actuator (Orange)<br/>1st-order lag tau = 0.04 s<br/>X0 = Tb0"]
    ROAD["Road Step (Orange)<br/>1: dry -> 2: wet @ road_t"]
    PLANT["Nonlinear Plant S-Fn (Orange)<br/>abs_plant: [v; w]<br/>Burckhardt mu(lambda)"]

    subgraph Sensors ["Sensors (Yellow)"]
        SW_SENS["Wheel Speed Sensor<br/>w + noise (sig_w = 0.1 rad/s)"]
        SA_SENS["Accelerometer<br/>ax + noise (0.1) + bias (0.05)"]
    end

    subgraph Observer ["Hybrid Observer (Cyan)"]
        INTV["Integrator<br/>v_hat = int(a_m) dt"]
        LUEN["2-State Luenberger Observer<br/>Ao, Bo, Lo (poles -60, -80)<br/>Estimates [w_hat; Tb_hat]"]
    end

    STOP["Stop Condition<br/>v < vhand (5 m/s)"]
    LOG["Logging & Scopes (Grey)<br/>abs_log: [v w slip Tb Tcmd v_hat slip_hat dist]"]

    SF --> SW
    RL --> SW
    SW -->|Tcmd| ACT
    SW -->|Tcmd| LUEN
    ACT -->|Tb| PLANT
    ROAD -->|road| PLANT

    PLANT -->|v| STOP
    PLANT -->|w| SW_SENS
    PLANT -->|ax| SA_SENS

    SW_SENS -->|y_w| LUEN
    SW_SENS -->|y_w| RL
    SA_SENS -->|a_m| INTV
    SA_SENS -->|a_m| LUEN

    INTV -->|v_hat| SF
    INTV -->|v_hat| RL
    LUEN -->|w_hat, Tb_hat| SF

    PLANT --> LOG
    ACT --> LOG
    SW --> LOG
    INTV --> LOG
```

---

## 3. File & Module Structure

| File | Role | Key Responsibilities |
|---|---|---|
| [`abs_get_params.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_get_params.m) | Configuration | Defines physical constants ($m = 250\text{ kg}$, $J = 1.0\text{ kg}\cdot\text{m}^2$, $R = 0.3\text{ m}$, $\tau = 0.04\text{ s}$), Burckhardt road table (dry, wet, snow), operating point ($\lambda_0 = 0.2$, $v_0 = 15\text{ m/s}$, $T_{b0} \approx 888\text{ N}\cdot\text{m}$), sensor noise/bias, relay thresholds, and speed limits ($v_{\text{init}} = 30\text{ m/s}$, $v_{\text{hand}} = 5\text{ m/s}$). |
| [`abs_friction.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_friction.m) | Tyre-Road Model | Computes Burckhardt friction $\mu(\lambda) = c_1(1 - e^{-c_2 \lambda}) - c_3 \lambda$ and its slope $d\mu/d\lambda$ for dry (`1`), wet (`2`), and snow (`3`). |
| [`abs_plant.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_plant.m) | Simulink Plant | Level-1 M-file S-function implementing the 2-state nonlinear quarter-car dynamics $[v; \omega]$ with input $[T_b; \text{road}]$, output $[v; \omega; \lambda; a_x]$, and a non-negative wheel-speed clamp ($\omega \ge 0$). |
| [`abs_lin.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_lin.m) | Linearisation | Computes the frozen 3-state linearised matrices $(A, B, C)$ for $\delta x = [\delta v; \delta\omega; \delta T_b]$, $\delta u = \delta T_{\text{cmd}}$, $y = \delta\omega$ around $\lambda_0 = 0.2$ at speed $v_0$. |
| [`abs_design.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_design.m) | Control & Observer Synthesis | Extracts the fast 2-state subsystem $[\delta\omega; \delta T_b]$, augments it with integral slip error $z = \int \delta\omega\,dt$, and synthesizes `K_pp` (poles `-10, -25, -40`), `K_lqr` ($Q = \text{diag}(1, 10^{-4}, 100)$, $R = 10^{-3}$), and the 2-state observer gain `Lo` (poles `-60, -80`). |
| [`abs_init_ws.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_init_ws.m) | Workspace Initialiser | Called by the Simulink `InitFcn` to populate base workspace parameters and default scenario overrides (`K_sel`, `road_t`, `load_scale`, `lam_init`). |
| [`build_abs_model.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/build_abs_model.m) | Simulink Builder | Programmatically constructs and saves `abs_mcs.slx` (`ode4`, fixed step `5e-4 s`) with colour-coded blocks, scopes, `To Workspace` (`abs_log`), and a Manual Switch between state feedback and relay ABS. |
| [`abs_sim_nl.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_sim_nl.m) | Standalone Simulator | Fixed-step RK4 (`ode4`, `dt = 5e-4 s`) MATLAB implementation of the exact same nonlinear plant, sensors, observer, and controllers (`'pp'`, `'lqr'`, `'relay'`, `'lock'`) for scripted batch runs. |
| [`abs_analysis.m`](file:///c:/Users/singh/OneDrive/Desktop/abs_mcs_project/abs_analysis.m) | Syllabus Analysis Suite | Runs Sections 1–5 (linearisation, controllability/observability checks, full/reduced observers, separation principle, phase portraits, describing function, Lyapunov ROA, Popov criterion, LQR vs. PP vs. relay vs. locked) and exports 9 figures to `abs_figures/`. |

---

## 4. Mathematical Model & Control Design

### 4.1 Nonlinear Quarter-Car Dynamics
- **States:** vehicle speed $v$, wheel angular speed $\omega$, brake torque $T_b$ (actuator lag $\tau = 0.04\text{ s}$).
- **Slip:** $\lambda = \frac{v - R\omega}{v}$
- **Equations of motion:**
  $$m\dot{v} = -mg\mu(\lambda), \qquad J\dot{\omega} = \text{load}\cdot mgR\mu(\lambda) - T_b, \qquad \tau\dot{T}_b = T_{\text{cmd}} - T_b$$

### 4.2 Frozen-Speed Linearisation & Integral State Feedback
Because $v$ evolves slowly compared to wheel and hydraulic dynamics, controller synthesis freezes $v = v_0 = 15\text{ m/s}$ and operates on the fast subsystem $\delta x_2 = [\delta\omega; \delta T_b]$ augmented with the integral state $\dot{z} = \delta\omega = \omega - \frac{v_0(1-\lambda_0)}{R}$:
- **Control law:** $T_{\text{cmd}} = \text{sat}_{[0,\,1800]}\big(T_{b0} - K\,[\delta\hat{\omega};\,\delta\hat{T}_b;\,z]\big)$, with anti-windup clamping $|z| \le 2$.
- **Pole Placement (`K_pp`):** Closed-loop poles at $\{-10, -25, -40\}$.
- **LQR (`K_lqr`):** Minimises $\int (\delta x_a^T Q \delta x_a + R \delta u^2)\,dt$ with $Q = \text{diag}(1, 10^{-4}, 100)$ and $R = 10^{-3}$.

---

## 5. Problems Encountered & Improvements Made

### 1. Open-Loop Instability Beyond the Friction Peak
- **Problem:** The target slip $\lambda_0 = 0.2$ lies just past the dry Burckhardt friction peak ($\sim 0.17$), where $d\mu/d\lambda < 0$. Consequently, the open-loop wheel mode is unstable (eigenvalue $\sim +61/v$, e.g., $+4.07\text{ s}^{-1}$ at $v_0 = 15\text{ m/s}$), causing the wheel to lock rapidly under constant torque.
- **Improvement:** Stabilised the wheel dynamics using integral-augmented state feedback (`K_pp` / `K_lqr`) with integral anti-windup ($|z| \le 2$) and actuator saturation $[0, 1800\text{ N}\cdot\text{m}]$, ensuring zero steady-state slip error even under road transitions (dry $\to$ wet) and $+20\%$ wheel-load variations.

### 2. Loss of Vehicle-Speed Observability at the Friction Peak
- **Problem:** As shown in `abs_analysis.m` (Section 2, Figure `02_observability`), the ratio $\sigma_{\min}/\sigma_{\max}$ of the observability matrix using only the wheel-speed sensor $\omega$ collapses near the friction peak ($d\mu/d\lambda \approx 0$). A full-order 3-state observer relying solely on $\omega$ diverged whenever slip crossed the peak.
- **Improvement:** Replaced wheel-speed-only speed estimation with a **hybrid observer**:
  - $\hat{v}$ is obtained by integrating the accelerometer measurement $a_m$ (keeping speed error around $\sim 0.07\text{ m/s}$ RMS despite $0.05\text{ m/s}^2$ bias).
  - $[\hat{\omega}; \hat{T}_b]$ is estimated by a 2-state Luenberger observer (poles at $-60, -80$) driven by $a_m$, $T_{\text{cmd}}$, and $\omega_m$.

### 3. Low-Speed Instability of Fixed-Gain Linear Control
- **Problem:** Because the wheel-mode pole scales inversely with vehicle speed ($\sim 1/v$), gains designed at $v_0 = 15\text{ m/s}$ lose stability below roughly $5\text{ m/s}$.
- **Improvement:** Added an automatic ABS handover threshold at $v_{\text{hand}} = 5\text{ m/s}$ (`CmpStop` / `StopSim` in `abs_mcs.slx` and `v < P.vhand` in `abs_sim_nl.m`).

### 4. Relay Limit-Cycle Chatter & High Pole-Placement Control Effort
- **Problem:** Industry-style hysteresis relay ABS ($h = 0.04$) induces a limit cycle (describing-function prediction: $63.9\text{ rad/s}$, amplitude $0.130$; nonlinear simulation: $64.8\text{ rad/s}$, amplitude $0.127$), increasing stopping distance. Meanwhile, pole placement achieves short stops but demands higher actuator effort ($16.2$).
- **Improvement:** Tuned LQR (`Q = diag([1, 1e-4, 100])`, `Rr = 1e-3`) to match pole placement's stopping distance ($38.2\text{ m}$ dry, $47.4\text{ m}$ dry $\to$ wet vs. $39.2\text{ m}$ / $48.4\text{ m}$ relay and $58.2\text{ m}$ / $72\text{ m}$ locked) while reducing control effort $\int (T_{\text{cmd}} - T_{b0})^2\,dt$ from $16.2$ to $10.5$ (~35% reduction).

### 5. Reproducibility Across Simulink and Scripted Analysis
- **Problem:** Manual Simulink block wiring is error-prone and difficult to batch-test across all 5 syllabus sections.
- **Improvement:** Built a programmatic Simulink generator (`build_abs_model.m`) alongside a matching fixed-step RK4 script (`abs_sim_nl.m`), allowing `abs_analysis.m` to automatically run all stability proofs (Lyapunov ROA, Popov circle criterion, describing function) and scenario comparisons.
