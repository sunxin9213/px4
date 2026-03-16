# Detect and Avoid

PX4 Detect and Avoid (DAA) monitors traffic from `transponder_report`, evaluates conflict severity, and can warn, change navigator mode, or block arming when a conflict requires an automatic response. DAA runs inside navigator. It is a traffic monitoring and high-level response system, not a trajectory planner.

## Table of Contents

- [Detect and Avoid](#detect-and-avoid)
  - [Table of Contents](#table-of-contents)
  - [Overview](#overview)
  - [How It Works](#how-it-works)
  - [Conflict Standards](#conflict-standards)
    - [Crosstrack Mode](#crosstrack-mode)
      - [Overview](#overview-1)
      - [Data Requirements](#data-requirements)
      - [Parameters](#parameters)
      - [Actions](#actions)
    - [F3442 Mode](#f3442-mode)
      - [Overview](#overview-2)
      - [Conflict Levels \& Volumes](#conflict-levels--volumes)
      - [Data Requirements](#data-requirements-1)
      - [Parameters](#parameters-1)
      - [Actions](#actions-1)
  - [Automated Actions](#automated-actions)
  - [Arming, Preflight, and Ground Behavior](#arming-preflight-and-ground-behavior)
  - [Traffic Inputs and Identification](#traffic-inputs-and-identification)
  - [Key Parameters](#key-parameters)
  - [Telemetry and Logging](#telemetry-and-logging)
  - [Testing and Simulation](#testing-and-simulation)
  - [Current Limitations](#current-limitations)

## Overview

DAA supports two conflict models:

- `Crosstrack` mode raises one conflict level when ownship is close to the traffic's predicted track, vertically close, and within a configured collision-time threshold. Use it when you want one threshold driven by `NAV_TRAFF_*`.
- `F3442` mode evaluates traffic against four nested cylindrical alert volumes designed to comply with the ASTM F3442 standard. Use it when you want staged alerting and per-level actions.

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

#### Overview
Set [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD) to `0`.

This mode provides a single actionable threshold for track-crossing traffic. It evaluates the traffic geometry using three gates. If all three conditions are met, DAA publishes a single conflict level: `HIGH`.
- The ownship must lie within `NAV_TRAFF_A_HOR` of the traffic's projected ground track.
- Vertical separation must be below `NAV_TRAFF_A_VER`.
- Estimated time to collision must be below `NAV_TRAFF_COLL_T`.

#### Data Requirements
- **Mandatory:** Valid traffic coordinates, altitude, heading, and velocity.
- *Note on Heading:* Required because the mode projects a future ground-track line from the reported traffic heading. The horizontal distance reported by `detect_and_avoid` is the crosstrack distance when the projection is valid.

#### Parameters
- [NAV_TRAFF_AVOID](../advanced_config/parameter_reference.md#NAV_TRAFF_AVOID)
- [NAV_TRAFF_A_HOR](../advanced_config/parameter_reference.md#NAV_TRAFF_A_HOR)
- [NAV_TRAFF_A_VER](../advanced_config/parameter_reference.md#NAV_TRAFF_A_VER)
- [NAV_TRAFF_COLL_T](../advanced_config/parameter_reference.md#NAV_TRAFF_COLL_T)

#### Actions
Action mapping is defined by `NAV_TRAFF_AVOID`:
- `0`: Disabled
- `1`: Warn only
- `2`: Return
- `3`: Land
- `4`: Hold

---

### F3442 Mode

#### Overview
Set [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD) to `1`.

This mode is based on the ASTM F3442/F3442M-23 standard, which defines performance targets for avoiding near mid-air collisions (NMAC) and maintaining well clear (WC) distances from other aircraft.
- **NMAC** is defined as coming within 100 ft (30 m) vertically and 500 ft (153 m) horizontally from other aircraft.
- **Loss of Well Clear (LoWC)** is defined more conservatively at 250 ft (76 m) vertically and 2000 ft (610 m) horizontally from other aircraft.

![volumes](../../assets/advanced/ASTMF3442.png)
*Figure 1: Illustration from the ASTM F3442/F3442M − 23 standard showing the near mid-air collision (NMAC) and Well clear (WC) safety zones, the NMAC Risk Ratio (RR), and the LoWC risk ratio (LR).*

#### Conflict Levels & Volumes
PX4 models NMAC and WC zones as cylindrical volumes. A level is breached when both the current horizontal and vertical separations fall inside the combined bounds of the ownship and traffic cylinders. The conflict test is intentionally symmetric and conservative, utilizing absolute horizontal and vertical speed magnitudes to account for sudden manoeuvres and the often-imprecise nature of broadcast vertical speed data.

Use the following notation:

- `d_h`, `d_v`: absolute horizontal and vertical separation between the aircraft.
- `R_nmac`, `H_nmac`: per-aircraft NMAC radius and height.
- `R_wc`, `H_wc`: per-aircraft WC radius and height.
- `t_med`, `t_low`: augmentation times for the `MEDIUM` and `LOW` levels.
- `v_{own,h}`, `v_{own,v}`: ownship absolute horizontal and vertical speed magnitudes.
- `v_{traf,h}`, `v_{traf,v}`: traffic absolute horizontal and vertical speed magnitudes.

A level is breached only when both the horizontal and vertical inequalities for that level are satisfied. PX4 evaluates four nested conflict levels:

1. **CRITICAL: NMAC zone**

   Per-aircraft volume:

   $$
   R = R_{nmac},\qquad H = H_{nmac}
   $$

   Combined breach condition:

   $$
   d_h \leq 2R_{nmac},\qquad d_v \leq 2H_{nmac}
   $$

2. **HIGH: Well Clear (WC) zone**

   Per-aircraft volume:

   $$
   R = R_{wc},\qquad H = H_{wc}
   $$

   Combined breach condition:

   $$
   d_h \leq 2R_{wc},\qquad d_v \leq 2H_{wc}
   $$

3. **MEDIUM: Augmented NMAC**

   Each aircraft starts with the NMAC cylinder and expands it using `t_med`:

   $$
   R_{own} = R_{nmac} + v_{own,h} \cdot t_{med}
   $$

   $$
   H_{own} = H_{nmac} + v_{own,v} \cdot t_{med}
   $$

   $$
   R_{traf} = R_{nmac} + v_{traf,h} \cdot t_{med}
   $$

   $$
   H_{traf} = H_{nmac} + v_{traf,v} \cdot t_{med}
   $$

   Combined breach condition:

   $$
   d_h \leq R_{own} + R_{traf} = 2R_{nmac} + (v_{own,h} + v_{traf,h}) \cdot t_{med}
   $$

   $$
   d_v \leq H_{own} + H_{traf} = 2H_{nmac} + (v_{own,v} + v_{traf,v}) \cdot t_{med}
   $$

4. **LOW: Augmented WC**

   Each aircraft starts with the WC cylinder and expands it using `t_low`:

   $$
   R_{own} = R_{wc} + v_{own,h} \cdot t_{low}
   $$

   $$
   H_{own} = H_{wc} + v_{own,v} \cdot t_{low}
   $$

   $$
   R_{traf} = R_{wc} + v_{traf,h} \cdot t_{low}
   $$

   $$
   H_{traf} = H_{wc} + v_{traf,v} \cdot t_{low}
   $$

   Combined breach condition:

   $$
   d_h \leq R_{own} + R_{traf} = 2R_{wc} + (v_{own,h} + v_{traf,h}) \cdot t_{low}
   $$

   $$
   d_v \leq H_{own} + H_{traf} = 2H_{wc} + (v_{own,v} + v_{traf,v}) \cdot t_{low}
   $$

*Note: After the velocity augmentation is computed, PX4 forces nested clamping to ensure volumes remain logical (`MEDIUM` is never smaller than `HIGH`; `LOW` is never smaller than `MEDIUM`).*

#### Data Requirements
- **Mandatory:** Valid coordinates and altitude. Heading is *not* required.
- **Optional:** Traffic velocity.
  - If missing, PX4 evaluates F3442 assuming zero traffic horizontal/vertical speed.
  - If [DAA_EN_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_EN_DFLT_VEL) is enabled, the traffic vertical speed is replaced by [DAA_DFLT_VEL](../advanced_config/parameter_reference.md#DAA_DFLT_VEL) (preserving the reported sign if known, otherwise assuming positive climb).

#### Parameters
- [F34_LVL_CRIT_RAD](../advanced_config/parameter_reference.md#F34_LVL_CRIT_RAD) = $R_{nmac}$
- [F34_LVL_CRIT_HGT](../advanced_config/parameter_reference.md#F34_LVL_CRIT_HGT) = $H_{nmac}$
- [F34_LVL_HIGH_RAD](../advanced_config/parameter_reference.md#F34_LVL_HIGH_RAD) = $R_{wc}$
- [F34_LVL_HIGH_HGT](../advanced_config/parameter_reference.md#F34_LVL_HIGH_HGT) = $H_{wc}$
- [F34_LVL_MED_TIME](../advanced_config/parameter_reference.md#F34_LVL_MED_TIME) = $t_{med}$
- [F34_LVL_LOW_TIME](../advanced_config/parameter_reference.md#F34_LVL_LOW_TIME) = $t_{low}$

#### Actions
Each level requests its own action through the following parameters. If a breached inner level is configured as `Disabled`, DAA safely falls back to the next broader breached level that still has an enabled action.
- [DAA_LVL_CRIT_ACT](../advanced_config/parameter_reference.md#DAA_LVL_CRIT_ACT): NMAC Zone breach
- [DAA_LVL_HIGH_ACT](../advanced_config/parameter_reference.md#DAA_LVL_HIGH_ACT): LoWC
- [DAA_LVL_MED_ACT](../advanced_config/parameter_reference.md#DAA_LVL_MED_ACT): Augmented NMAC
- [DAA_LVL_LOW_ACT](../advanced_config/parameter_reference.md#DAA_LVL_LOW_ACT): Augmented WC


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

- DAA only sends an automatic action when the requested action is more severe than the current navigator state. Severity is defined as Terminate > Land > Return > Hold > Warn only.
- DAA continues to publish status updates even when no automatic action is sent.
- Automatic actions are one-shot per conflict escalation. If the same conflict stays at the same level, DAA does not retry the same mode-change command again.
- Conflict de-escalation is conservative. E.g., DAA does not automatically resume the mission after a hold conflict is cleared.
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

Reports without a usable identifier are ignored before they enter the active-conflict buffer.

DAA chooses one identifier per traffic report in this order:

1. ICAO address
2. ADS-B callsign
3. UAS ID

DAA stores both the `unique_id` value and the `unique_id_encoding` namespace. That means an ICAO address and a callsign can encode to the same integer and still remain separate traffic entries, because the encoding type is part of the key.

Identifier details:

| Identifier source | When PX4 accepts it | How PX4 encodes it internally | How PX4 decodes or displays it |
| --- | --- | --- | --- |
| ICAO address | `icao_address != 0` | Stored directly in the low bits of `unique_id` with `UNIQUE_ID_ENCODING_ICAO` | Converted to a 6-character uppercase hexadecimal string |
| ADS-B callsign | `PX4_ADSB_FLAGS_VALID_CALLSIGN` is set and the `callsign[9]` field is null-terminated | Packs up to 8 callsign characters into a `uint64`. Byte `0` is the first character. Bytes `0-3` correspond to [ADSB_CALLSIGN_1](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_1) and bytes `4-7` correspond to [ADSB_CALLSIGN_2](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_2). | Unpacks the bytes back into a string and stops at the first `\0` |
| UAS ID | Any non-zero byte is present in `uas_id[18]` | Packs the last 8 bytes of the 18-byte `uas_id` into a `uint64` with `UNIQUE_ID_ENCODING_UAS_ID` | Converts the reduced internal value back to bytes for comparison and renders a shortened hexadecimal string in warnings and debug output |

Important implications of that priority order:

- PX4 stops at the first usable identifier. It does not compare a later callsign or UAS ID once a non-zero ICAO address has been accepted.
- Callsign self-filtering only works if the incoming report either has no ICAO address or the ICAO address is also configured as ownship.
- UAS ID self-filtering is the last fallback. On boards that expose a PX4 UUID, DAA compares the reduced UAS ID against the reduced tail bytes of the board UUID.

Self-filtering uses:

- [ADSB_ICAO_ID](../advanced_config/parameter_reference.md#ADSB_ICAO_ID)
- [ADSB_ICAO_ID_2](../advanced_config/parameter_reference.md#ADSB_ICAO_ID_2)
- [ADSB_CALLSIGN_1](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_1)
- [ADSB_CALLSIGN_2](../advanced_config/parameter_reference.md#ADSB_CALLSIGN_2)

The selected identifier is published back out on both `detect_and_avoid` and `detect_and_avoid_most_urgent` using:

- `unique_id`: the encoded 64-bit identifier value
- `unique_id_encoding`: `ICAO`, `ADSB_CALLSIGN`, or `UAS_ID`

DAA also removes conflicts that stop receiving updates after [DAA_TRAFF_TOUT](../advanced_config/parameter_reference.md#DAA_TRAFF_TOUT).

## Key Parameters

General DAA behavior:

- [DAA_EN](../advanced_config/parameter_reference.md#DAA_EN): enable or disable DAA.
- [DAA_STANDARD](../advanced_config/parameter_reference.md#DAA_STANDARD): select `Crosstrack` or `F3442`.
- [DAA_TRAFF_TOUT](../advanced_config/parameter_reference.md#DAA_TRAFF_TOUT): stale-traffic timeout.
- [DAA_NOTIF_STATE](../advanced_config/parameter_reference.md#DAA_NOTIF_STATE): most-urgent status notification period. To prevent information overload, especially in denser airspace.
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
- Mission resume after a cleared DAA action is not automatic.
- Conflict handling is bounded by a fixed-size active-conflict buffer.
- DAA quality depends on the quality and freshness of both traffic data and vehicle state.
