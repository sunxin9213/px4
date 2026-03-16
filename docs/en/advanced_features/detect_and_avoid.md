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
- Automatic actions are one-shot per conflict escalation. If the same conflict stays at the same level, DAA does not retry the same mode-change command again.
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

Run these scenarios with a valid vehicle position, because the synthetic reports are generated around the current ownship latitude, longitude, and altitude.

The synthetic traffic generator publishes `transponder_report` samples around the current vehicle position to exercise warning, prioritization, ID handling, and buffer management behavior.

Scenario guide:

- `unique_ids`: Publishes three short approach sequences that all move from about `1500 m` to `200 m`, but each sequence removes one identifier source. The first traffic uses a valid ICAO address, the second removes ICAO so DAA must fall back to the ADS-B callsign, and the third removes ICAO plus a valid callsign so DAA must fall back to UAS ID. Use this to verify identifier priority and confirm that repeated updates for the same aircraft keep the same buffer entry.
- `escalation`: Publishes one aircraft roughly once per second while its range decreases from about `3000 m` to `100 m`. Use this to watch conflict levels rise, confirm when the most urgent conflict changes, and verify that the configured action thresholds trigger at the expected ranges.
- `spam_same`: Publishes the same aircraft `40` times at `10 Hz` while keeping it at about `200 m`. Use this to confirm that repeated updates from one target refresh the existing conflict instead of generating repeated "new traffic" behavior or excessive notifications.
- `spam_new`: Publishes `30` different ICAO identities, one per second, with random distances between about `100 m` and `1500 m`. Because DAA keeps only a fixed-size active-conflict buffer, this scenario is useful for checking prioritization, least-urgent eviction, and ignored-traffic throttling once the buffer fills.
- `flags`: Publishes one aircraft with valid position, altitude, heading, and callsign, but with the velocity-valid flag intentionally cleared. In `F3442` mode the report is still accepted because only coordinates and altitude are mandatory; the missing traffic velocity is treated as zero, and if [DAA_EN_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_EN_DFLT_VEL) is enabled the vertical speed is replaced by [DAA_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_DFLT_VEL). In `Crosstrack` mode the same report is rejected because velocity is required there.

What to watch while running a scenario:

- `detect_and_avoid`: per-traffic conflict output for each traffic item that is currently relevant to DAA processing.
- `detect_and_avoid_most_urgent`: the single conflict that currently drives the main DAA status and any automatic action decision.
- MAVLink log and events: new conflict, escalation, reduction, ignored traffic, and stale or evicted traffic messages.

Useful shell commands:

```sh
listener detect_and_avoid
listener detect_and_avoid_most_urgent
```

## Current Limitations

- DAA does not generate lateral or vertical avoidance trajectories.
- DAA selects high-level navigator actions; it does not solve conflict geometry beyond the selected conflict model.
- Mission resume after a cleared hold is not automatic.
- Crosstrack mode provides a single conflict level and is intended mainly for compatibility with the legacy configuration.
- Conflict handling is bounded by a fixed-size active-conflict buffer.
- DAA quality depends on the quality and freshness of both traffic data and ownship state.
