# UAV Quadrotor Control & Observer Design

A modular **MATLAB / Simulink** framework for 6-DOF quadrotor UAV modeling, disturbance estimation, and flight control design (PID/PD baseline, Sliding Mode Control, Extended State Observer, and ADRC).

## Repository Structure

```text
uav-quadrotor-control/
├── scripts/
│   └── run_simulation.m        # Main entry point for closed-loop 6-DOF simulation
├── src/
│   ├── plant/
│   │   ├── quadrotor_params.m  # Physical & aerodynamic parameters
│   │   └── quadrotor_dynamics.m# 6-DOF nonlinear Newton-Euler dynamics
│   ├── controllers/
│   │   └── pid_baseline.m      # Cascaded position & attitude controller
│   └── observers/
│       └── eso_linear.m        # Linear Extended State Observer (LESO) template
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
   run('scripts/run_simulation.m')
   ```

## Roadmap

- [x] 6-DOF nonlinear quadrotor plant model
- [x] Baseline cascaded position & attitude controller
- [x] Linear Extended State Observer (LESO) template
- [ ] Nonlinear ESO / Fixed-Time ESO (FTESO)
- [ ] Sliding Mode / Terminal Sliding Mode Control (SMC / FTCSMC)
- [ ] Simulink model integration

## Author

- **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam))

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
