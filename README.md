# UAV Quadrotor Control & Observer Design

A modular **MATLAB / Simulink** framework for 6-DOF quadrotor UAV modeling, disturbance estimation, and flight control design (PID/PD baseline, Sliding Mode Control, Fixed-Time Terminal SMC, Extended State Observers, and ADRC).

## Repository Structure

```text
uav-quadrotor-control/
├── scripts/
│   ├── run_simulation.m        # Main entry point for closed-loop 6-DOF simulation
│   └── compare_controllers.m   # Benchmark PID vs SMC vs FTCSMC + NLESO
├── src/
│   ├── plant/
│   │   ├── quadrotor_params.m  # Physical & aerodynamic parameters
│   │   └── quadrotor_dynamics.m# 6-DOF nonlinear Newton-Euler dynamics
│   ├── controllers/
│   │   ├── pid_baseline.m      # Cascaded position & attitude controller
│   │   ├── smc_controller.m    # Sliding Mode Control (tanh boundary layer)
│   │   ├── ftcsmc_controller.m # Fixed-Time Terminal SMC (FTCSMC)
│   │   └── adrc_controller.m   # Active Disturbance Rejection Control (ADRC)
│   └── observers/
│       ├── eso_linear.m        # Linear Extended State Observer (LESO)
│       ├── nleso_tanh.m        # Smooth tanh Nonlinear ESO (NLESO)
│       └── fteso_observer.m    # Fixed-Time Extended State Observer (FTESO)
├── docs/                       # Derivations, block diagrams, and notes
├── results/                    # Generated plots and simulation logs
├── .gitignore
├── LICENSE
└── README.md
```

## Getting Started

1. Clone the repository:
   ```bash
   git clone https://github.com/sailajasyam/uav-quadrotor-control.git
   cd uav-quadrotor-control
   ```
2. Open MATLAB and run:
   ```matlab
   run('scripts/run_simulation.m')      % Single baseline simulation
   run('scripts/compare_controllers.m') % Compare PID, SMC, and FTCSMC + NLESO
   ```

## Implemented Modules

- **Plant:** 6-DOF nonlinear quadrotor dynamics with thrust/torque saturation and external disturbances
- **Controllers:**
  - `pid_baseline.m` — Cascaded PD position & attitude controller
  - `smc_controller.m` — Sliding Mode Control with smooth `tanh` boundary layer
  - `ftcsmc_controller.m` — Fixed-Time Terminal Sliding Mode Control with disturbance feedforward
  - `adrc_controller.m` — Active Disturbance Rejection Control
- **Observers:**
  - `eso_linear.m` — Bandwidth-parameterized Linear ESO
  - `nleso_tanh.m` — Smooth `tanh` Nonlinear ESO
  - `fteso_observer.m` — Fixed-Time ESO (bi-power error injection)

## Author

- **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam))

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
