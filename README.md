# UAV Quadrotor Control & Observer Design

A modular **MATLAB / Simulink** framework for 6-DOF nonlinear quadrotor flight control, active disturbance rejection, and finite/fixed-time observer design.

---

## 1. System & Control Architecture

- **Plant State:** $x = [x, y, z, v_x, v_y, v_z, \phi, \theta, \psi, p, q, r]^T \in \mathbb{R}^{12}$
- **Control Input:** $u = [T, \tau_\phi, \tau_\theta, \tau_\psi]^T \in \mathbb{R}^4$
- **Disturbance Feedforward:** $\hat{d} = [\hat{F}_x, \hat{F}_y, \hat{F}_z, \hat{M}_x, \hat{M}_y, \hat{M}_z]^T \in \mathbb{R}^6$

---

## 2. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **Parameters** | `src/plant/quadrotor_params.m` | Physical & actuator limits | — | `params` struct ($m, J, T_{\max}, \tau_{\max}$) |
| **6-DOF Plant** | `src/plant/quadrotor_dynamics.m` | Newton–Euler ($Z\text{–}Y\text{–}X$ Euler) | $x \in \mathbb{R}^{12}, u \in \mathbb{R}^4, d_{\text{ext}} \in \mathbb{R}^6$ | $\dot{x} \in \mathbb{R}^{12}$ |
| **PD Baseline** | `src/controllers/pid_baseline.m` | Cascaded outer/inner PD | $x$, `ref` $(p, v, a, \psi)$, `params` | $u \in \mathbb{R}^4$ |
| **SMC** | `src/controllers/smc_controller.m` | `tanh` boundary-layer SMC | $x$, `ref`, `params`, $\hat{d}$ | $u \in \mathbb{R}^4$ |
| **FTCSMC** | `src/controllers/ftcsmc_controller.m` | Bi-power fixed-time terminal SMC | $x$, `ref`, `params`, $\hat{d}$ | $u \in \mathbb{R}^4$ |
| **ADRC** | `src/controllers/adrc_controller.m` | Bandwidth PD + $-\hat{d}/m$ cancellation | $x$, `ref`, `params`, $\hat{d}$ | $u \in \mathbb{R}^4$ |
| **LESO** | `src/observers/eso_linear.m` | 3rd-order linear ESO ($\omega_o$) | $\hat{z} \in \mathbb{R}^3, y, u_{\text{ch}}, b_0, \omega_o$ | $\dot{\hat{z}} \in \mathbb{R}^3, \hat{d}$ |
| **Tanh-NLESO** | `src/observers/nleso_tanh.m` | Smooth $\phi(e) = e + 0.5\tanh(\gamma e)$ | $\hat{z}, y, u_{\text{ch}}, b_0, \omega_o, \gamma$ | $\dot{\hat{z}} \in \mathbb{R}^3, \hat{d}$ |
| **FTESO** | `src/observers/fteso_observer.m` | Bi-power fixed-time ESO | $\hat{z}, y, u_{\text{ch}}, b_0, k_{1..3}$ | $\dot{\hat{z}} \in \mathbb{R}^3, \hat{d}$ |

---

## 3. Simulation & Key Parameters

| Parameter | Value | Description |
| :--- | :--- | :--- |
| $m, g, L$ | $1.2\text{ kg}, 9.81\text{ m/s}^2, 0.225\text{ m}$ | Mass, gravity, arm length |
| $I_{xx}, I_{yy}, I_{zz}$ | $0.0114, 0.0114, 0.0225\text{ kg}\cdot\text{m}^2$ | Principal moments of inertia |
| $\Delta t, T_{\text{end}}$ | $0.005\text{ s}, 10.0\text{ s}$ | RK4 integration step & duration |
| $\alpha, \beta$ | $0.7, 1.3$ | Fixed-time bi-power exponents |

---

## 4. Run Commands (MATLAB)

```matlab
run('scripts/run_simulation.m')       % Closed-loop baseline simulation
run('scripts/compare_controllers.m')  % PID vs SMC vs FTCSMC + NLESO under wind
run('scripts/build_simulink_model.m') % Programmatically generate quadrotor_control_sim.slx
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
