# FMO-MPC

**First-Move-Oriented Model Predictive Control for Computationally Efficient Nonlinear Vehicle Control**

*K. Winston Liu*

A vehicle executes only the first command of each MPC plan. FMO-MPC uses that fact to concentrate the online nonlinear correction on two variables, acceleration and steering rate. It optimizes the other 38 inputs conditionally, adjusts the search directions at active input bounds, and checks each candidate against the nonlinear four-wheel model over the full 20-step horizon.

In a 3 s circular tracking experiment with a 14-DOF passenger vehicle, FMO-MPC achieved **0.10511 m lateral RMSE** with **4.99 ms mean online computation** per update. Full NMPC achieved 0.10570 m and averaged 769.37 ms in the same benchmark.

![FMO-MPC lateral and speed errors over three seconds. The four-wheel and 14-DOF vehicles follow similar lateral paths, while their speed errors differ.](tracking.png)

## Quick start

Download or clone the repository and open its root folder in MATLAB. The two stages run independently and share the controller in [src](src/).

| Entry point | Experiment | Requirements |
| --- | --- | --- |
| [Stage_I.m](Stage_I.m) | Nonlinear four-wheel closed loop | Base MATLAB, with an optional Simulink mode |
| [Stage_II.m](Stage_II.m) | Cross-model tests on 14-DOF and 3-DOF plants | MATLAB R2024b, Simulink and Vehicle Dynamics Blockset |
| [verify_fmo.m](verify_fmo.m) | Numerical checks and optional controller replay | Base MATLAB |

### Stage I · Four-wheel model

```matlab
r = Stage_I();                 % Run 60 updates and plot the results
disp(r.performance)
verify_fmo();                  % Run the numerical regression tests
```

The default path uses a fourth-order Runge–Kutta integrator and a two-variable quadratic solver implemented in MATLAB. It needs no Optimization Toolbox or training data. Use `Stage_I('matlab',false)` to disable plotting or `Stage_I('simulink')` to build and run the discrete Simulink model.

### Stage II · Cross-model simulation

```matlab
r14 = Stage_II('14DOF');       % Passenger vehicle with steering and pedals
r3  = Stage_II('3DOF');        % Dual-track body with wheel forces
verify_fmo(r14,r3);            % Recompute commands from recorded feedback
```

Run either plant directly in a fresh MATLAB session. The predictor and weights stay fixed. The 14-DOF model uses second gear and a 5 ms actuator interface. The 3-DOF model receives front wheel angles and individual longitudinal tire forces at a 1 ms integration step.

The builders use the locally installed R2024b block libraries and reference application. They create working copies in `work/` and generated models in `models/`. Each Stage II run saves a timestamped `results/` folder. To replay a saved run in base MATLAB, load its `run.mat` file and pass the `result` field to `verify_fmo`. Replay checks the controller against recorded states. A fresh plant simulation requires the blockset.

## Experiment

The reference is a 60 m radius arc at 10 m/s with an initial lateral offset of −0.25 m. Each run uses a 50 ms sampling period, a 1 s prediction horizon and 60 control intervals. The seven feedback states are global position, heading, longitudinal and lateral velocities, yaw rate and equivalent front steering angle.

The controller limits longitudinal speed to 3–20 m/s, front steering angle to ±30°, acceleration requests between −3 and 2.5 m/s² and steering rate to ±30°/s. The lateral tracking error is unconstrained.

### FMO-MPC across three plants

| Simulation plant | Lateral RMSE (m) | Realized cost | Mean (ms) | P99 (ms) | Updates over 50 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Stage I · Four-wheel | 0.10494 | 0.18929 | 5.68 | 31.20 | 0/60 |
| Stage II · 14 DOF | 0.10511 | 0.37016 | 4.99 | 12.90 | 0/60 |
| Stage II · 3 DOF | 0.27829 | 1.14435 | 6.11 | 16.06 | 0/60 |

Across the 180 FMO-MPC updates, each correction used seven nonlinear rollouts of 20 steps. Seven updates had at least one active tail bound. All 180 accepted the full correction. Predicted and measured states and commands stayed within the tested bounds at a tolerance of 10⁻⁵.

The 14-DOF vehicle tracked the arc closely but required larger acceleration commands. Speed error and acceleration effort accounted for about 91% of its cost increase relative to Stage I. The 3-DOF vehicle showed a persistent lateral error. Both vehicle parameters and actuator interfaces changed across plants.

### Controller comparison on the 14-DOF vehicle

| Controller | Lateral RMSE (m) | Realized cost | Mean (ms) | P99 (ms) | Updates over 50 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| NMPC | 0.10570 | 0.36678 | 769.37 | 1078.81 | 60/60 |
| SINDy-MPC | 0.10464 | 0.38677 | 833.10 | 1042.15 | 60/60 |
| Koopman-MPC | 5.73021 | 451.00 | 2.04 | 7.08 | 0/60 |
| RTI-NMPC | 0.10571 | 0.37923 | 6.14 | 10.74 | 0/60 |
| **FMO-MPC** | **0.10511** | **0.37016** | **4.99** | **12.90** | **0/60** |

FMO-MPC used 18.7% less mean online time than RTI-NMPC in this run. RTI-NMPC had the lower P99. The two learned predictors used 5,000 samples from the Stage I model and retained their parameters in Stage II. This repository contains the FMO-MPC implementation. The other four controllers appear here as benchmark results.

### Interpreting the numbers

- **Tracking.** Lateral RMSE uses the 60 measurements after the initial state. The plot includes the initial state. Realized cost sums the weighted error and control effort over the 60 intervals, scaled by the sampling period.
- **Timing.** The tables summarize one Simulink Normal-mode run per controller and plant on Windows 11, MATLAB R2024b Update 10, AMD Ryzen 9 6900HX. Online time includes reference generation and controller execution, including the first update. It excludes initialization, plant integration and plotting.
- **Scope.** A separate timer for the whole Simulink controller block reached 50.83 ms on the first Stage I update. Simulation applied commands on schedule even when computation ran long. These measurements describe one maneuver in software and establish no hard real-time guarantee.

## Source guide

[Controller and nonlinear model](src/fmo_prepare.m) · [First move and warm start](src/fmo_control.m) · [Stage I builder](src/build_stage1.m) · [Stage II builder](src/build_stage2.m) · [Feedback checks](src/fmo2_unpack.m)

© 2026 K. Winston Liu. All rights reserved.
