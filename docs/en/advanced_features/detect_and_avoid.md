# Detect and Avoid

PX4 Detect and Avoid (DAA) monitors traffic from `transponder_report`, evaluates conflict severity, and can warn, change navigator mode, or block arming when a conflict already requires an automatic response.

DAA runs inside navigator. It is a traffic monitoring and high-level response system, not a trajectory planner.

## Table of Contents

- [Overview](#overview)
- [How It Works](#how-it-works)
- [Conflict Standards](#conflict-standards)
- [Automated Actions](#automated-actions)
- [Arming, Preflight, and Ground Behavior](#arming-preflight-and-ground-behavior)
- [Traffic Inputs and Identification](#traffic-inputs-and-identification)
- [Key Parameters](#key-parameters)
- [Telemetry and Logging](#telemetry-and-logging)
- [Testing and Simulation](#testing-and-simulation)
- [Current Limitations](#current-limitations)

## Overview

DAA supports two conflict models:

- `Crosstrack` mode preserves the existing traffic avoidance logic and parameterization.
- `F3442` mode adds graded conflict levels based on nested alert volumes.

At runtime the module can:

- Process queued traffic reports from `transponder_report`.
- Filter self-detections using configured ownship identifiers.
- Remove stale traffic after a configurable timeout.
- Keep the most important active conflicts in a fixed-size buffer.
- Publish both per-traffic and most-urgent DAA status topics.
- Trigger configured navigator actions when a conflict requires more than a warning.
- Prevent arming if DAA is enabled and the current most urgent conflict requires an automatic action.

## How It Works

Each navigator cycle, DAA:

1. Reads all queued `transponder_report` messages for that cycle.
2. Rejects invalid or stale traffic reports.
3. Filters self-detections using ownship ICAO, ADS-B callsign, and UAS ID information.
4. Evaluates the conflict with the selected DAA standard.
5. Publishes the per-traffic result on `detect_and_avoid`.
6. Updates the active-conflict buffer and selects the most urgent conflict.
7. Publishes the most urgent conflict summary on `detect_and_avoid_most_urgent`.
8. Sends warnings and, if configured, requests a navigator action.

Conflict priority is determined by:

- Higher conflict level first.
- Shorter aircraft distance when conflict levels are equal.

## Conflict Standards

### Crosstrack Mode

Set [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD) to `0`.

This mode is compatibility-focused and uses the legacy traffic avoidance parameters:

- [NAV_TRAFF_AVOID](../advanced_config/parameter_reference.md#NAV_TRAFF_AVOID)
- [NAV_TRAFF_A_HOR](../advanced_config/parameter_reference.md#NAV_TRAFF_A_HOR)
- [NAV_TRAFF_A_VER](../advanced_config/parameter_reference.md#NAV_TRAFF_A_VER)
- [NAV_TRAFF_COLL_T](../advanced_config/parameter_reference.md#NAV_TRAFF_COLL_T)

Behavior:

- Requires valid traffic coordinates, altitude, heading, and velocity.
- Produces a single conflict level: `HIGH`.
- Maps the action directly from `NAV_TRAFF_AVOID`.

Legacy action mapping:

- `0`: Disabled
- `1`: Warn only
- `2`: Return
- `3`: Land
- `4`: Hold

### F3442 Mode

Set [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD) to `1`.

This mode supports four conflict levels:

- `LOW`
- `MEDIUM`
- `HIGH`
- `CRITICAL`

The levels are defined by the `F34_*` parameters:

- [F34_LVL_CRIT_RAD](../advanced_config/parameter_reference.md#F34_LVL_CRIT_RAD)
- [F34_LVL_CRIT_HGT](../advanced_config/parameter_reference.md#F34_LVL_CRIT_HGT)
- [F34_LVL_HIGH_RAD](../advanced_config/parameter_reference.md#F34_LVL_HIGH_RAD)
- [F34_LVL_HIGH_HGT](../advanced_config/parameter_reference.md#F34_LVL_HIGH_HGT)
- [F34_LVL_MED_TIME](../advanced_config/parameter_reference.md#F34_LVL_MED_TIME)
- [F34_LVL_LOW_TIME](../advanced_config/parameter_reference.md#F34_LVL_LOW_TIME)

Interpretation:

- `CRITICAL` corresponds to the configured NMAC volume.
- `HIGH` corresponds to the configured Well Clear volume.
- `MEDIUM` expands the critical volume using predicted aircraft motion over `F34_LVL_MED_TIME`.
- `LOW` expands the high volume using predicted aircraft motion over `F34_LVL_LOW_TIME`.

Each level can request its own action through:

- [DAA_LVL_LOW_ACT](../advanced_config/parameter_reference.md#DAA_LVL_LOW_ACT)
- [DAA_LVL_MED_ACT](../advanced_config/parameter_reference.md#DAA_LVL_MED_ACT)
- [DAA_LVL_HIGH_ACT](../advanced_config/parameter_reference.md#DAA_LVL_HIGH_ACT)
- [DAA_LVL_CRIT_ACT](../advanced_config/parameter_reference.md#DAA_LVL_CRIT_ACT)

If a breached inner level is configured as `Disabled`, DAA falls back to the next broader breached level that still has an enabled action.

Traffic data requirements in F3442 mode:

- Valid coordinates and altitude are required.
- Traffic velocity is optional. If it is invalid, the velocity is treated as zero.
- If [DAA_EN_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_EN_DFLT_VEL) is enabled, the reported traffic vertical velocity is replaced by [DAA_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_DFLT_VEL).

## Automated Actions

The DAA action parameters use these values:

- `0`: Disabled
- `1`: Warn only
- `2`: Hold
- `3`: Return
- `4`: Land
- `5`: Terminate

Navigator action mapping:

- `Hold`: switch to Auto Loiter.
- `Return`: trigger RTL and enforce the minimum return altitude.
- `Land`: trigger Auto Land.
- `Terminate`: trigger flight termination.

Action behavior:

- DAA only sends an automatic action when the requested action is more severe than the current navigator state.
- DAA continues to publish status updates even when no automatic action is sent.
- Conflict de-escalation is conservative. DAA does not automatically resume the mission after a hold is cleared.
- `OFFBOARD` is handled conservatively: DAA does not inject an automatic mode change there, so arming and operating procedures need to account for that.

## Arming, Preflight, and Ground Behavior

The commander health checks subscribe to `detect_and_avoid_most_urgent`.

Preflight behavior:

- If DAA is enabled and the most urgent conflict requires an automatic action, arming is rejected until the conflict clears.
- If the most urgent conflict is configured as `Warn only`, arming is not blocked.

Ground behavior:

- If the vehicle is landed and a conflict requires an action, DAA reports a ground warning instead of changing flight mode.
- If the vehicle is disarmed, the operator is warned not to arm.
- If the vehicle is already armed on the ground, the operator is warned not to take off until the conflict is resolved.

This is especially important for:

- Ground operations with nearby traffic already inside an action-triggering volume.
- `OFFBOARD` use cases where arming protection may be the primary safeguard.

## Traffic Inputs and Identification

DAA consumes the `transponder_report` topic, which can be populated from ADS-B, FLARM, UTM, or other integrations that publish compatible traffic reports.

DAA uses the best available traffic identifier in this order:

1. ICAO address
2. ADS-B callsign
3. UAS ID

Self-filtering uses:

- [ADSB_ICAO_ID](../advanced_config/parameter_reference.md#ADSB_ICAO_ID)
- [ADSB_ICAO_ID_2](../advanced_config/parameter_reference.md#ADSB_ICAO_ID_2)
- [ADSB_CALLSIGN_1](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_1)
- [ADSB_CALLSIGN_2](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_2)

DAA also removes conflicts that stop receiving updates after [DAA_TRAFF_TOUT](../advanced_config/parameter_reference.md#DAA_TRAFF_TOUT).

## Key Parameters

General DAA behavior:

- [DAA_EN](../advanced_config/parameter_reference.md#DAA_EN): enable or disable DAA.
- [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD): select `Crosstrack` or `F3442`.
- [DAA_TRAFF_TOUT](../advanced_config/parameter_reference.md#DAA_TRAFF_TOUT): stale-traffic timeout.
- [DAA_NOTIF_STATE](../advanced_config/parameter_reference.md#DAA_NOTIF_STATE): most-urgent status notification period.
- [DAA_EN_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_EN_DFLT_VEL): enable traffic vertical-speed replacement.
- [DAA_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_DFLT_VEL): fallback traffic vertical speed.

F3442 action configuration:

- [DAA_LVL_LOW_ACT](../advanced_config/parameter_reference.md#DAA_LVL_LOW_ACT)
- [DAA_LVL_MED_ACT](../advanced_config/parameter_reference.md#DAA_LVL_MED_ACT)
- [DAA_LVL_HIGH_ACT](../advanced_config/parameter_reference.md#DAA_LVL_HIGH_ACT)
- [DAA_LVL_CRIT_ACT](../advanced_config/parameter_reference.md#DAA_LVL_CRIT_ACT)

Crosstrack configuration:

- [NAV_TRAFF_AVOID](../advanced_config/parameter_reference.md#NAV_TRAFF_AVOID)
- [NAV_TRAFF_A_HOR](../advanced_config/parameter_reference.md#NAV_TRAFF_A_HOR)
- [NAV_TRAFF_A_VER](../advanced_config/parameter_reference.md#NAV_TRAFF_A_VER)
- [NAV_TRAFF_COLL_T](../advanced_config/parameter_reference.md#NAV_TRAFF_COLL_T)

## Telemetry and Logging

The main DAA topics are:

- `detect_and_avoid`: the conflict assessment for each processed traffic report.
- `detect_and_avoid_most_urgent`: the current most urgent active conflict.
- `transponder_report`: raw traffic input to DAA.

`detect_and_avoid` and `detect_and_avoid_most_urgent` are logged by default.

These topics are useful for:

- Flight review
- Integration testing
- Preflight debugging
- Verifying conflict escalation and action selection

## Testing and Simulation

DAA includes synthetic traffic generation through the navigator shell command:

```sh
navigator fake_traffic
```

Available modes:

- `unique_ids`
- `escalation`
- `spam_same`
- `spam_new`
- `flags`

Example:

```sh
navigator fake_traffic escalation
```

The synthetic traffic generator publishes `transponder_report` samples around the current vehicle position to exercise warning, prioritization, and ID-handling behavior.

## Current Limitations

- DAA does not generate lateral or vertical avoidance trajectories.
- DAA selects high-level navigator actions; it does not solve conflict geometry beyond the selected conflict model.
- Mission resume after a cleared hold is not automatic.
- Crosstrack mode provides a single conflict level and is intended mainly for compatibility with the legacy configuration.
- Conflict handling is bounded by a fixed-size active-conflict buffer.
- DAA quality depends on the quality and freshness of both traffic data and ownship state.
