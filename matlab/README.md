# Joint 4 NARX identification and GA-PI control

Recovered original MATLAB and Simulink files for the Joint 4 plant and PI controller study.

| Artifact | Purpose |
| --- | --- |
| [simulacion_narxito_cl_2025b_ppt.slx](simulacion_narxito_cl_2025b_ppt.slx) | Closed-loop PI model with embedded NARX plant, reference, saturation and recorded outputs |
| [bloque_narx_servo4.slx](bloque_narx_servo4.slx) | Exported NARX plant block |
| [simulacion_narxito_2025b.slx](simulacion_narxito_2025b.slx) | Open-loop identification model exported for R2025b |
| [optiPI.m](optiPI.m) | Original GA search for Kp and Ki with ITAE and control-effort penalty |
| [narx_planta_servo4.m](narx_planta_servo4.m) | Original generated NARX training script |
| [hw_sin_torque_joint4full.csv](hw_sin_torque_joint4full.csv) | Original numeric four-joint position, velocity, current and reference record |
| [prepare_data.m](prepare_data.m), [validate_reported_pi.m](validate_reported_pi.m) | Reproduction entry points added during portfolio recovery |

## Reproduce the paper's PI baseline

Open this directory in MATLAB R2025b with Simulink installed.

```matlab
validate_reported_pi()
```

The script loads the original data, applies the same transient cut as the original GA script, sets the published rounded gains (Kp = 92.7, Ki = 8.99) and runs the recovered PI model. The aligned RMSE uses the measured time span for the reference, excluding out-of-range samples.

| Result | Value |
| --- | ---: |
| Paper simulation RMSE | 0.0459 rad |
| Re-execution in MATLAB R2025b | 0.04561 rad |
| Valid aligned simulation samples | 6,079 / 6,281 |
| Input samples after transient cut | 6,299 |
| Mean input sample period | 0.010000 s |

![Re-executed Joint 4 PI tracking](../assets/ga_pi_reproduced_tracking.png)

To export the same plot:

```matlab
validate_reported_pi('ga_pi_tracking.png')
```

The recovered embedded plant and the rounded published gains closely reproduce the reported simulation metric. The exact reason for the small difference is unresolved because the original evaluation sample mask and unrounded gains are unavailable.

## Original optimization and identification

The original script `optiPI.m` runs the genetic-algorithm search with two variables, a population of 20 and up to 30 generations. It uses the Global Optimization Toolbox and the Simulink model. The archived objective combines ITAE with a squared control-current effort penalty (weight 0.005). The stochastic search was not rerun during this recovery.

The generated NARX training script requires Deep Learning Toolbox and input variables `xdat` and `ydat`. The recovered CSV provides the original numeric current and measured position signals for Joint 4. For example, the following initializes those inputs for exploration:

```matlab
T = readtable('hw_sin_torque_joint4full.csv');
T = T(T.t >= 2.010151, :);
xdat = T.curr_meas4.';
ydat = T.q4.';
narx_planta_servo4
```

The code uses the original randomly divided time-series data. Reconstructing the exact training run requires its original random state and complete training records. The embedded closed-loop model was executed successfully, and the two identification models were opened in R2025b. The R2025b open-loop export carries the original conversion notification from R2026a.

The full six-controller hardware comparison remains in the [technical paper](../docs/openmanipulator_x_control_study.pdf).
