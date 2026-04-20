# Vision Target Estimator (VTEST)

The Vision Target Estimator (VTEST) estimates where a target is, relative to the vehicle, by combining a camera-based detection of the target (for example an ArUco fiducial marker) with one or more absolute position references: the vehicle's own GNSS, the mission landing waypoint, and/or a GNSS receiver mounted on the target itself.
Its main use is [precision landing](../advanced_features/precland.md), where the vehicle needs to touch down on a small, well-defined spot rather than the approximate mission waypoint.

This page is for developers who want to enable VTEST on a custom build, tune it for their vehicle, or integrate a new vision pipeline that publishes landing-target observations.
It assumes familiarity with PX4 and basic state estimation, but does not require prior knowledge of the module itself.
For tuning workflows, log analysis guidance, and instructions on extending the estimator, see the [Vision Target Estimator deep dive](../advanced_features/vision_target_estimator_advanced.md).

::: warning
VTEST is a beta feature, disabled in default board configurations, and should only be enabled on custom builds after careful bench and flight testing.
:::

It runs alongside the primary vehicle estimator and publishes:

- `landing_target_pose` - relative and absolute target pose in NED for precision landing.
- `vision_target_est_position` - the full position-state vector (with covariances) for logging and tuning.
- `vision_target_est_orientation` - target yaw and yaw-rate estimates with associated uncertainty.
- `vision_target_est_input` - downsampled NED acceleration and attitude quaternion used by the position prediction step.
- `vte_bias_init_status` - raw and low-pass filtered GNSS/vision bias, plus the consecutive raw-bias delta norm, during the initial bias averaging phase.
- `vte_aid_*` - innovation logs per sensor, used for observability checks and noise tuning.

When [`VTE_EKF_AID`](../advanced_config/parameter_reference.md#VTE_EKF_AID)=1 and the target is static, the relative velocity estimate is forwarded to the main EKF2 estimator (see [EKF2 aiding](#ekf2-aiding) for the required conditions).

## Table of Contents

[[toc]]

## Architecture Overview

VTEST is implemented as two tightly coupled, but independent, estimators managed by the `VisionTargetEst` work item:

- **Position filter (`VTEPosition`)** - three decoupled 1D Kalman filters (one per NED axis) that estimate relative position, vehicle velocity, and GNSS bias.
  This bias is the offset between the active absolute target reference (target-mounted GNSS or the mission landing waypoint) and the vision-based target position, so the absolute reference can still point to the target if vision is lost.
  When the firmware is built with `CONFIG_VTEST_MOVING`, target velocity and acceleration states are also estimated (experimental).
- **Orientation filter (`VTEOrientation`)** - a planar yaw filter that estimates the target's heading and yaw rate.

Both filters run at a fixed 20 ms interval (`kPosUpdatePeriodUs = kYawUpdatePeriodUs`), so the target rate is 50 Hz.
The position loop downsamples vehicle acceleration, rotates it into NED, forwards attitude/local position/local velocity data to `VTEPosition`, and publishes `vision_target_est_input`.
The yaw loop advances `VTEOrientation` on the same scheduler cadence using its own measurement subscriptions.
The work item also enforces timeouts, parameter reloads, and task activation.

::: warning
The moving-target mode `CONFIG_VTEST_MOVING=y` is experimental and has not yet been flight tested.
:::

## Building the Module

The estimator is not part of the default PX4 board configurations.
Build a board variant that enables the module, or add `CONFIG_MODULES_VISION_TARGET_ESTIMATOR=y` to a custom `.px4board` file.

Set `CONFIG_MAVLINK_DIALECT="development"` so the [MAVLink messages](#mavlink-messages) for relative and absolute target measurements are available, and disable the landing target estimator by adding `CONFIG_MODULES_LANDING_TARGET_ESTIMATOR=n` (both modules publish `landing_target_pose` and will conflict if enabled together).

Common build targets that already include the module are:

- `make px4_fmu-v6c_visionTargetEst`
- `make px4_sitl_default`

Other boards provide the same `_visionTargetEst` suffix.
Enable `CONFIG_VTEST_MOVING=y` in the board configuration if you need the experimental moving-target states.
Orientation estimation can be enabled at runtime with [`VTE_YAW_EN`](../advanced_config/parameter_reference.md#VTE_YAW_EN), while [`VTE_POS_EN`](../advanced_config/parameter_reference.md#VTE_POS_EN) controls the position filter.

## Dynamic Models

### Position State

For a static target the per-axis state is $x = [ r, v^{uav}, b ]^T$, where $r$ is the relative NED displacement (target minus vehicle), $v^{uav}$ is the vehicle velocity, and $b$ is the constant offset between GNSS-based target position and the relative target position from vision.
Once this offset is known, GNSS can keep the estimate centred on the target even if vision drops out.
The discrete prediction model, assuming constant NED acceleration input $a^{uav}$ over the integration interval $dt$, is

$$
\begin{aligned}
r_{k+1} &= r_k - dt\thinspace v^{uav}_k - \tfrac{1}{2}\thinspace dt^2\thinspace a^{uav} \\
v^{uav}_{k+1} &= v^{uav}_k + dt\thinspace a^{uav} \\
b_{k+1} &= b_k
\end{aligned}
$$

When `CONFIG_VTEST_MOVING` is enabled, two additional states capture the target dynamics: $x = [ r, v^{uav}, b, a^{t}, v^{t} ]^T$, where $a^{t}$ and $v^{t}$ are the target acceleration and velocity along the axis.
The prediction model becomes

$$
\begin{aligned}
r_{k+1} &= r_k - dt\thinspace (v^{uav}_k - v^{t}_k) - \tfrac{1}{2}\thinspace dt^2\thinspace (a^{uav} - a^{t}_k) \\
v^{uav}_{k+1} &= v^{uav}_k + dt\thinspace a^{uav} \\
v^{t}_{k+1} &= v^{t}_k + dt\thinspace a^{t}_k \\
a^{t}_{k+1} &= a^{t}_k \\
b_{k+1} &= b_k
\end{aligned}
$$

Process noise is assumed diagonal.
The parameters [`VTE_ACC_D_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_D_UNC), [`VTE_ACC_T_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_T_UNC), and [`VTE_BIAS_UNC`](../advanced_config/parameter_reference.md#VTE_BIAS_UNC) set the input variance on the vehicle acceleration, target acceleration (moving mode), and GNSS bias terms.
Initial variances are seeded from [`VTE_POS_UNC_IN`](../advanced_config/parameter_reference.md#VTE_POS_UNC_IN), [`VTE_VEL_UNC_IN`](../advanced_config/parameter_reference.md#VTE_VEL_UNC_IN), [`VTE_BIA_UNC_IN`](../advanced_config/parameter_reference.md#VTE_BIA_UNC_IN), and [`VTE_ACC_UNC_IN`](../advanced_config/parameter_reference.md#VTE_ACC_UNC_IN) (moving mode).

### Orientation state

The yaw filter tracks $x = [ \psi, \dot{\psi} ]^T$ and propagates it with a constant-rate model:

$$
\begin{aligned}
\psi_{k+1} &= \text{wrap}\negthinspace\left(\psi_k + dt\thinspace\dot{\psi}_k\right) \\
\dot{\psi}_{k+1} &= \dot{\psi}_k
\end{aligned}
$$

Yaw angles are wrapped to $[-\pi, \pi]$.

### Outlier detection

Measurement residuals are gated with the Normalized Innovation Squared (NIS) test.
[`VTE_POS_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_POS_NIS_THRE) applies to every position-axis update, [`VTE_YAW_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_YAW_NIS_THRE) applies to yaw updates, and the defaults (3.84) correspond to a $95\%$ chi-squared confidence interval.
Innovations and gate ratios are published on the `vte_aid_*` topics for log review.

### Time Alignment

Vision and GNSS observations can arrive delayed due to transport and processing latency.
The position and orientation filters therefore support an **Out-of-Sequence Measurements (OOSM)** approximation which uses a **history-consistent projected correction** strategy.
More details can be found in [Vision Target Estimator deep dive](../advanced_features/vision_target_estimator_advanced.md)

## Estimator Lifecycle

1. **Task activation**: `VisionTargetEst` scans the priority-ordered `VteTask` registry and selects the first task whose bit is enabled in [`VTE_TASK_MASK`](../advanced_config/parameter_reference.md#VTE_TASK_MASK). Bit 0 activates precision landing, while bit 1 keeps the estimator running continuously for debugging; future task bits can enable additional mission profiles.
2. **Initialization**: The position filter starts only after it has at least one position-like observation and a recent vehicle velocity estimate.
   This velocity is needed to initialize the `v^{uav}` state.
   The orientation filter starts on the first valid vision yaw sample and initializes yaw rate to zero.
   For the position state, VTEST uses the first source it can trust:
   - If the GNSS bias is not observable yet (for example, only vision is available), it starts from the best direct position source: vision first, otherwise target GNSS or mission position.
   - If GNSS and vision are both available and the bias can be trusted immediately, it initializes with `r = pos_rel_vision` and `b = pos_rel_gnss(t_vision) - pos_rel_vision`.
     If needed, the GNSS-relative sample is propagated to the vision timestamp using UAV velocity before the subtraction.
   - If GNSS is already the active position reference when vision first becomes available, it initializes from the GNSS-relative source and keeps `b = 0` until the low-pass filter finishes.
     Once that filtered bias is activated, the filter resets to `r = pos_rel_gnss(t_vision) - b_filtered`, `b = b_filtered`.

3. **Bias estimation**: The bias becomes observable only when a GNSS-relative position source and vision are both available.
   VTEST forms raw samples as `b_raw = pos_rel_gnss(t_vision) - pos_rel_vision`; if the GNSS sample is older than the vision sample but still valid, it is propagated forward with the UAV velocity estimate before the subtraction.
   For the design details see [Bias initialization design](../advanced_features/vision_target_estimator_advanced.md#bias-initialization-design).
   - The behavior is intentionally asymmetric.
     If GNSS is the active position reference first, VTEST delays vision until the bias is ready so it does not mix a GNSS-referenced state with an uncorrected vision measurement.
     If vision is the active position reference first, VTEST keeps trusting vision and activates the bias immediately on the first joint GNSS+vision sample, which is safer because the relative position state stays vision-based.
   - The low-pass filter (LPF) phase is skipped when [`VTE_BIA_AVG_TOUT`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_TOUT)=0 and also whenever the estimator is already vision-referenced before bias activation.
     That includes the case where vision was available first and GNSS arrives later.
   - When averaging is enabled, the low-pass filter is updated at the vision rate.
     This only happens in the GNSS-first case.
     GNSS remains the active position source during this phase, and vision samples update the low-pass filter but are not fused into the position state yet.
   - The low-pass filter exits when either 5 consecutive raw-bias delta norms stay below [`VTE_BIA_AVG_THR`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_THR) and at least `2 * tau` has elapsed (`tau = 0.3 s`), or [`VTE_BIA_AVG_TOUT`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_TOUT) expires.
   - When the averaged bias is activated, the filter uses `b = b_filtered` and resets the relative position to `r = pos_rel_gnss(t_vision) - b_filtered`.
   - If GNSS goes stale while averaging, VTEST aborts the averaging phase, keeps the current filtered bias, switches the position state to the current vision measurement, and starts fusing vision immediately.
   - Once the bias has been activated for the current estimator run, a temporary vision dropout does not restart bias initialization when vision returns.

4. **Prediction**: Predictions run whenever the fixed 20 ms scheduler interval elapses (50 Hz).
5. **Update**: When new sensor observations are available, measurement handlers check the validity of the measurement (timestamp, value, and fusion requested in [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK)), process it, and populate observation buffers. The observations that pass the NIS gates defined by [`VTE_POS_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_POS_NIS_THRE) and [`VTE_YAW_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_YAW_NIS_THRE) are then fused.
6. **Timeout handling** - if no position measurement is fused for [`VTE_BTOUT`](../advanced_config/parameter_reference.md#VTE_BTOUT), the filters are stopped; the published pose/yaw is flagged invalid once [`VTE_TGT_TOUT`](../advanced_config/parameter_reference.md#VTE_TGT_TOUT) elapses without fresh data.

## Measurement Sources

All measurements are fused sequentially.
For each observation `z` a one-row Jacobian is formed and applied to a single axis (position filter) or to the yaw state (orientation filter).
Enabled sensors are defined by the [`VTE_AID_MASK`](#sensor-fusion-selection) bitmask.

| Source                             | uORB topic                   | H structure                                                           | Notes                                                                                                                                                                                                                                                                                                                                                                                                              |
| ---------------------------------- | ---------------------------- | --------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Target GNSS position               | `target_gnss`                | $z = r + b$ once the bias is observable, otherwise $z = r$            | The vehicle GNSS sample is interpolated to the target timestamp using the vehicle velocity so the two receivers share a common epoch. Requires [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) bit 0. Before bias activation, this source is held back if the estimator is already vision-referenced.                                                                                     |
| Mission landing waypoint           | `navigator_mission_item` with validated `position_setpoint_triplet` fallback | $z = r$ | Provides a fallback absolute reference when target GNSS is unavailable. At precision-land task start VTEST caches the logical landing waypoint published by Navigator and keeps using that cached point even after precland rewrites the live triplet. The triplet remains a fallback for modes that do not publish `navigator_mission_item`. Enable [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) bit 3 and avoid combining it with target GNSS because only one GNSS bias can be estimated. Before bias activation, this source is held back if the estimator is already vision-referenced. |
| Vision pose                        | `fiducial_marker_pos_report` | $z = r$ after rotating the measurement (`rel_pos`) into NED using `q` | Uses the message variances, lower-bounded by [`VTE_EVP_NOISE`](../advanced_config/parameter_reference.md#VTE_EVP_NOISE). Recent vision fusions are required for EKF aiding. During the initial GNSS/vision bias averaging phase, valid vision samples update the bias low-pass filter but are not fused into the position state yet. This averaging phase only exists when GNSS became the active reference first. |
| Vehicle GNSS velocity              | `sensor_gps`                 | $z = v^{uav}$                                                         | Removes rotation-induced velocity using `sensor_gps.antenna_offset_{x,y,z}`, which are populated from the vehicle GPS antenna offset parameters (`SENS_GPS0_OFF*`). Enable [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) bit 1.                                                                                                                                                         |
| Target GNSS velocity (moving mode) | `target_gnss`                | $z = v^{t}$                                                           | Available only when `CONFIG_VTEST_MOVING=y` and [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) bit 4 is set.                                                                                                                                                                                                                                                                             |
| Vision yaw                         | `fiducial_marker_yaw_report` | $z = \psi$                                                            | Only source used by the orientation filter. Requires [`VTE_YAW_EN`](../advanced_config/parameter_reference.md#VTE_YAW_EN) and [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) bit 2. Variance is taken from the message and lower-bounded by [`VTE_EVA_NOISE`](../advanced_config/parameter_reference.md#VTE_EVA_NOISE).                                                                  |

All innovation data are published on dedicated topics (`vte_aid_gps_pos_target`, `vte_aid_fiducial_marker`, `vte_aid_ev_yaw`, etc.), making it easy to inspect residuals and test ratios in logs. Rejected measurements still emit innovation messages with `fused=false` so tuning sessions can identify time skew or noise mismatches.

::: info
UWB and IRLock are candidates for future development once representative test data is available.
:::

### Measurements Validity

Two time horizons guard incoming data: [`VTE_M_REC_TOUT`](../advanced_config/parameter_reference.md#VTE_M_REC_TOUT) defines how old a sample can be and still be considered for fusion, while [`VTE_M_UPD_TOUT`](../advanced_config/parameter_reference.md#VTE_M_UPD_TOUT) bounds how long cached measurements remain valid in the estimator state.
The published outputs toggle `*_valid` false after [`VTE_TGT_TOUT`](../advanced_config/parameter_reference.md#VTE_TGT_TOUT) (and the estimators fully stop once [`VTE_BTOUT`](../advanced_config/parameter_reference.md#VTE_BTOUT) is exceeded).
Measurements timestamped in the future relative to the latest prediction are always rejected and reported on the innovation topics.

## Configuration

### Module Enable and Scheduling

- [`VTE_EN`](../advanced_config/parameter_reference.md#VTE_EN) - global module enable (reboot required).
- [`VTE_POS_EN`](../advanced_config/parameter_reference.md#VTE_POS_EN) / [`VTE_YAW_EN`](../advanced_config/parameter_reference.md#VTE_YAW_EN) - enable the position and orientation filters respectively (reboot required).
- [`VTE_BTOUT`](../advanced_config/parameter_reference.md#VTE_BTOUT), [`VTE_TGT_TOUT`](../advanced_config/parameter_reference.md#VTE_TGT_TOUT) - timeouts for estimator shutdown and published validity flags.
- [`VTE_M_REC_TOUT`](../advanced_config/parameter_reference.md#VTE_M_REC_TOUT), [`VTE_M_UPD_TOUT`](../advanced_config/parameter_reference.md#VTE_M_UPD_TOUT) - maximum ages for measurements to be fused or retained.

### Task Selection

[`VTE_TASK_MASK`](../advanced_config/parameter_reference.md#VTE_TASK_MASK) selects runtime tasks during which the estimators perform computations and estimate the state of the target.

| Bit | Value | Meaning              |
| --- | ----- | -------------------- |
| 0   | `1`   | precision landing    |
| 1   | `2`   | DEBUG, always active |

::: warning
Precision landing yaw control is disabled by default.
Enable [PLD_YAW_EN](../advanced_config/parameter_reference.md#PLD_YAW_EN) when you want the mission controller to align the vehicle with the target heading, and configure the landing waypoint for precision landing (see [Mission precision landing](../advanced_features/precland.md#mission)).
Without both settings the aircraft will only track the position estimate from the Vision Target Estimator.
:::

### Sensor Fusion Selection

[`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) defines which measurements can be fused:

| Bit | Value | Meaning                                 |
| --- | ----- | --------------------------------------- |
| 0   | `1`   | Target GNSS position                    |
| 1   | `2`   | Vehicle GNSS velocity                   |
| 2   | `4`   | Vision-relative position                |
| 3   | `8`   | Mission landing waypoint                |
| 4   | `16`  | Target GNSS velocity (moving mode only) |

Bit 2 also enables processing of `fiducial_marker_yaw_report` in the orientation filter.

### Noise and Gating

- Adjust [`VTE_POS_UNC_IN`](../advanced_config/parameter_reference.md#VTE_POS_UNC_IN), [`VTE_VEL_UNC_IN`](../advanced_config/parameter_reference.md#VTE_VEL_UNC_IN), [`VTE_BIA_UNC_IN`](../advanced_config/parameter_reference.md#VTE_BIA_UNC_IN), [`VTE_ACC_UNC_IN`](../advanced_config/parameter_reference.md#VTE_ACC_UNC_IN), and [`VTE_YAW_UNC_IN`](../advanced_config/parameter_reference.md#VTE_YAW_UNC_IN) to reflect initial uncertainty.
  These parameters seed the estimator state at initialization.
  Updating them while the estimator is already running has no immediate effect; the new values are used the next time the estimator initializes or resets.
  Larger numbers slow initial convergence but reduce the chance of aggressive transients.
- [`VTE_ACC_D_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_D_UNC), [`VTE_ACC_T_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_T_UNC), [`VTE_BIAS_UNC`](../advanced_config/parameter_reference.md#VTE_BIAS_UNC), [`VTE_YAW_ACC_UNC`](../advanced_config/parameter_reference.md#VTE_YAW_ACC_UNC) - process noise for vehicle acceleration, target acceleration, GNSS bias, and yaw acceleration.
  Increase [`VTE_ACC_D_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_D_UNC) if the estimator lags behind real motion, raise [`VTE_BIAS_UNC`](../advanced_config/parameter_reference.md#VTE_BIAS_UNC) if GNSS bias corrections should respond more quickly, and use [`VTE_YAW_ACC_UNC`](../advanced_config/parameter_reference.md#VTE_YAW_ACC_UNC) to match expected target heading dynamics. In moving-target builds, use [`VTE_ACC_T_UNC`](../advanced_config/parameter_reference.md#VTE_ACC_T_UNC) to match expected target manoeuvrability.
- [`VTE_BIA_AVG_THR`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_THR), [`VTE_BIA_AVG_TOUT`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_TOUT) - control the first GNSS/vision bias averaging step in the GNSS-first case.
  Stability requires 5 consecutive raw-bias delta norms below the threshold and at least `2 * tau` of low-pass filter runtime (`tau = 0.3 s`); the timeout is the fallback exit.
  Set [`VTE_BIA_AVG_TOUT`](../advanced_config/parameter_reference.md#VTE_BIA_AVG_TOUT)=0 to skip averaging and activate the bias immediately.
- [`VTE_POS_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_POS_NIS_THRE), [`VTE_YAW_NIS_THRE`](../advanced_config/parameter_reference.md#VTE_YAW_NIS_THRE) - chi-squared thresholds (e.g. 3.84 corresponds to $95\%$ confidence).
  Runtime values are lower-bounded by `kMinNisThreshold = 0.1`.
- Measurement variance floors: [`VTE_GPS_P_NOISE`](../advanced_config/parameter_reference.md#VTE_GPS_P_NOISE), [`VTE_GPS_V_NOISE`](../advanced_config/parameter_reference.md#VTE_GPS_V_NOISE), [`VTE_EVP_NOISE`](../advanced_config/parameter_reference.md#VTE_EVP_NOISE), [`VTE_EVA_NOISE`](../advanced_config/parameter_reference.md#VTE_EVA_NOISE).
  Runtime values are floored at `kMinObservationNoise = 1e-2` (see `src/modules/vision_target_estimator/common.h`) to keep the Kalman gains bounded.

### Sensor-specific Settings

- **GNSS antenna offsets** - `VisionTargetEst` reads `sensor_gps.antenna_offset_{x,y,z}` to remove position- and rotation-induced velocity offsets before forming GNSS measurements.
  Configure the vehicle GPS antenna location with [`SENS_GPS0_OFFX`](../advanced_config/parameter_reference.md#SENS_GPS0_OFFX), [`SENS_GPS0_OFFY`](../advanced_config/parameter_reference.md#SENS_GPS0_OFFY), and [`SENS_GPS0_OFFZ`](../advanced_config/parameter_reference.md#SENS_GPS0_OFFZ);

### EKF2 aiding

When [`VTE_EKF_AID`](../advanced_config/parameter_reference.md#VTE_EKF_AID)=1, `VisionTargetEst` sets `landing_target_pose.rel_vel_valid` so EKF2 can fuse the relative target velocity. This requires all of the following:

- `landing_target_pose.is_static = true`, which is only the case when `CONFIG_VTEST_MOVING` is disabled.
- `landing_target_pose.rel_pos_valid = true` and a recent relative measurement (within [`VTE_M_REC_TOUT`](../advanced_config/parameter_reference.md#VTE_M_REC_TOUT)).
- A vision-relative position measurement has been fused.

If any condition fails, `rel_vel_valid` is cleared and EKF2 ignores the input.

### MAVLink Messages

To run the vision target estimator, `CONFIG_MAVLINK_DIALECT="development"` is required to expose `TARGET_RELATIVE` for vision-based observations and `TARGET_ABSOLUTE` for target-mounted GNSS data, two PX4-specific messages that feed the estimator. Note that there are open discussions to include them into the common MAVLink dialect.

#### TARGET_RELATIVE (ID 511)

`TARGET_RELATIVE` extends the `LANDING_TARGET` message with a full 3D report that includes orientation and measurement uncertainty:

- A coordinate frame selector (`TARGET_OBS_FRAME`) and a sensor quaternion (`q_sensor`) that, when provided, rotates the measurement into vehicle-carried NED.
- Target pose (`x`, `y`, `z`, `q_target`) and variances (`pos_std`, `yaw_std`), collected from onboard vision pipelines.

`mavlink_receiver` validates the frame/type and handles the message differently depending on the Vision Target Estimator status:

- When `VTE_EN=0`, the measurement is rotated (using `q_sensor` or the vehicle attitude for body-frame reports) and published straight to `landing_target_pose` so precision-landing can operate without the estimator.
- When `VTE_EN=1`, the message is split into `fiducial_marker_pos_report` and `fiducial_marker_yaw_report`.
  `VisionTargetEst` consumes these uORB topics to drive the position and orientation filters (using `fiducial_marker_pos_report.q` to rotate `fiducial_marker_pos_report.rel_pos` into NED at `timestamp_sample`).

#### TARGET_ABSOLUTE (ID 510)

`TARGET_ABSOLUTE` reports the target's absolute state when it carries its own GNSS (and optionally IMU).
A capability bitmap advertises which fields are valid.
PX4 maps the available content into the `target_gnss` uORB topic:

- Bit 0 (position) triggers publication of latitude/longitude/altitude along with the horizontal and vertical accuracy estimates (`position_std`).
- Bit 1 (velocity) forwards the NED velocity vector (`vel`) and its standard deviations (`vel_std`).
- Additional fields (acceleration, quaternion `q_target`, rates, uncertainties) are not supported and reserved for future fusion logic once flight testing is available.

### Moving-target projection parameters (experimental)

When `CONFIG_VTEST_MOVING` is active, [`VTE_MOVING_T_MIN`](../advanced_config/parameter_reference.md#VTE_MOVING_T_MIN) and [`VTE_MOVING_T_MAX`](../advanced_config/parameter_reference.md#VTE_MOVING_T_MAX) determine how far ahead the target position is projected when publishing the absolute landing setpoint.
The estimator computes an intersection time $\Delta t$ by constraining $|z_{rel}| / |v_{descent}|$ between the two parameters, then shifts the absolute landing target by $\Delta t$ along the estimated target velocity (with a correction from the target acceleration state).
The goal is to command the vehicle towards where the moving target will be at touchdown, not where it was at the last measurement.

## Gazebo Classic Simulation

Run the SITL world `gazebo-classic_iris_irlock` to simulate precision landing using the VTEST fusing vision (ArUco-based) and target GNSS aiding.
The world name is retained for historical reasons.
The models were introduced in [PX4/PX4-SITL_gazebo-classic#950](https://github.com/PX4/PX4-SITL_gazebo-classic/pull/950).

::: tip
The ArUco vision observation path implemented in `Tools/simulation/gazebo-classic/sitl_gazebo-classic/src/gazebo_aruco_plugin.cpp` provides a concrete example of how to obtain a vision-based observation of a target and how to publish the `TARGET_RELATIVE` message.
:::

1. Launch the simulator with:

   ```sh
   make px4_sitl gazebo-classic_iris_irlock
   ```

2. If CMake cannot locate the expected OpenCV version, query the version present on your system (`opencv_version --short` or `pkg-config --modversion opencv4`) and update `Tools/simulation/gazebo-classic/sitl_gazebo-classic/CMakeLists.txt` accordingly, for example:

   ```cmake
   find_package(OpenCV 4.2.0 REQUIRED EXACT)
   ```

   Re-run the build after adjusting the `find_package` line.

::: tip

- **Pad visibility**: In `Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/land_pad/land_pad.sdf`, increase the visual box size to `1.5 1.5 0.01` so the pad stays in view longer while the vehicle descends.
- **Mission waypoint bias**: Enable vision and mission position aiding in [`VTE_AID_MASK`](../advanced_config/parameter_reference.md#VTE_AID_MASK) (set bits 2 and 3, disable bit 0).
  Place the landing waypoint 3 to 4 m away from the pad in QGroundControl to watch the UAV correct towards the pad once it is detected.
  In the logs, observe how the GNSS bias compensates for the distance between the land waypoint and the actual pad.
- **Measurement noise experiments**: The ArUco plugin publishes nominal standard deviations through `set_std_x` and `set_std_y` in `Tools/simulation/gazebo-classic/sitl_gazebo-classic/src/gazebo_aruco_plugin.cpp`.
  Modify these assignments, and optionally the camera noise block in `.../models/aruco_cam/aruco_cam.sdf`, to see how innovation gates react to noisier vision.
- **Moving target trials**: To emulate a moving pad, edit `<initial_velocity>` in `.../models/land_pad/land_pad.sdf` (for example `0.5 0 0`) and enable `CONFIG_VTEST_MOVING` so the estimator tracks the target velocity.

:::

## Generated SymForce Functions

The symbolic models live in:

- `src/modules/vision_target_estimator/Position/vtest_derivation/derivation.py` for the position filter
- `src/modules/vision_target_estimator/Orientation/vtest_derivation/derivation.py` for the yaw filter

During the build:

- By default, CMake copies the committed pre-generated source-tree files from `Position/vtest_derivation/generated` (or `generated_moving` when `CONFIG_VTEST_MOVING=y`) into `build/<target>/src/modules/vision_target_estimator/vtest_derivation/generated/`, and from `Orientation/vtest_derivation/generated` into `build/<target>/src/modules/vision_target_estimator/vte_orientation_derivation/generated/`.
- Setting `VTEST_SYMFORCE_GEN=ON` and having SymForce available regenerates both the position and orientation files at configure time.
- Developers can refresh the committed reference outputs with `-DVTEST_UPDATE_COMMITTED_DERIVATION=ON`.

The position filter uses generated `state.h`, `predictState.h`, `predictCov.h`, `computeInnovCov.h`, `getTransitionMatrix.h`, and `applyCorrection.h`.
The orientation filter uses generated `predictState.h`, `predictCov.h`, and `getTransitionMatrix.h`; innovation computation and correction remain hand-written in `Orientation/KF_orientation.cpp` so yaw innovations and corrected states can be wrapped to $[-\pi, \pi]$.

These generated files are included from the build directory and must not be edited manually.
See the [Vision Target Estimator deep dive](../advanced_features/vision_target_estimator_advanced.md#regenerating-the-symbolic-model) for regeneration prerequisites and troubleshooting tips.

## Monitoring

For a detailed log analysis guidance, see the [Vision Target Estimator deep dive](../advanced_features/vision_target_estimator_advanced.md).

- `landing_target_pose.rel_pos_valid` and `.abs_pos_valid` indicate whether recent measurements support relative and absolute positioning.
- `vision_target_est_position` exposes every state component (relative position, vehicle velocity, GNSS bias, and optional target motion) together with diagonal covariance entries.
- `vision_target_est_orientation` provides yaw, yaw-rate, and their variances.
- `vision_target_est_input` records the downsampled NED acceleration and attitude quaternion actually fed to the position prediction step.
- `vte_bias_init_status` shows raw and filtered GNSS/vision bias while the initial averaging phase is active.
- Innovations published on `vte_aid_*` topics include the raw measurement, innovation, innovation variance, and chi-squared test ratio for post-flight analysis.

## Operational Notes

- Accurate timestamp alignment between measurement sources is critical.
  Large skews will cause innovations to fail the NIS gate and be rejected.
- Absolute target pose is only published when `vehicle_local_position` reports a valid local frame.
- When you expect yaw alignment during landing, enable [`PLD_YAW_EN`](../advanced_config/parameter_reference.md#PLD_YAW_EN) and configure the mission land item for precision landing as described in [Precision landing](../advanced_features/precland.md#mission).
  In practice this means setting the QGroundControl land waypoint `Precision landing` drop-down (or `MAV_CMD_NAV_LAND` `param2`) to Opportunistic or Required so the controller requests the estimator output.
  Otherwise only positional cues are used.
- For extended parameter descriptions, log analysis checklists, and developer workflows, refer to the [Vision Target Estimator deep dive](../advanced_features/vision_target_estimator_advanced.md).

::: warning
The moving-target mode is experimental and has not been flight tested; use it only for controlled experiments.
:::
