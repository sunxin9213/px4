# ADS-B/FLARM/UTM Receivers: Air Traffic Avoidance

PX4 uses its Detect and Avoid (DAA) module to assess cooperative air traffic reported by [ADS-B](https://en.wikipedia.org/wiki/Automatic_dependent_surveillance_%E2%80%93_broadcast), [FLARM](https://en.wikipedia.org/wiki/FLARM), or [UTM](https://www.faa.gov/uas/advanced_operations/traffic_management) systems that use the standard MAVLink interfaces.
Depending on configuration, PX4 can warn the operator or request automatic actions such as Hold, Return, Land, or Terminate.

## When This Page Applies

This page is for operators and integrators who need to connect an ADS-B receiver, FLARM receiver, or UTM traffic source and perform the basic PX4 configuration.

DAA is most relevant for operations in shared airspace, especially beyond visual line of sight (BVLOS), where an unmanned aircraft must help maintain safe separation from manned aviation without relying on an onboard pilot to see and avoid traffic.

PX4 currently evaluates only cooperative traffic: aircraft that broadcast their position and related state through ADS-B, FLARM, UTM, or another compatible integration. If your vehicle does not provide that traffic data to PX4, this page is probably not relevant.

If you need the detailed conflict logic, alert volumes, notifications, testing scenarios, or extension points, see [Detect and Avoid](../advanced_features/detect_and_avoid.md).

## Supported Hardware

PX4 traffic avoidance works with ADS-B, FLARM, and UTM products that supply compatible traffic data over MAVLink.

It has been tested with the following devices:

- [PingRX ADS-B Receiver](https://uavionix.com/product/pingrx-pro/) (uAvionix)
- [FLARM](https://www.flarm.com/en/drones/)

## Hardware Setup

Any of the devices can be connected to any free/unused serial port on the flight controller.
Most commonly they are connected to `TELEM2` (if this is not being used for some other purpose).

### PingRX

The PingRX MAVLink port uses a JST ZHR-4 mating connector with pinout as shown below.

| Pin     | Signal   | Volt         |
| ------- | -------- | ------------ |
| 1 (red) | RX (IN)  | +5V tolerant |
| 2 (blk) | TX (OUT) |
| 3 (blk) | Power    | +4 to 6V     |
| 4 (blk) | GND      | GND          |

The PingRX comes with connector cable that can be attached directly to the TELEM2 port (DF13-6P) on an [mRo Pixhawk](../flight_controller/mro_pixhawk.md).
For other ports or boards, you will need to obtain your own cable.

## FLARM

FLARM has an on-board DF-13 6 Pin connector that has an identical pinout to the [mRo Pixhawk](../flight_controller/mro_pixhawk.md).

| Pin     | Signal   | Volt        |
| ------- | -------- | ----------- |
| 1 (red) | VCC      | +4V to +36V |
| 2 (blk) | TX (OUT) | +3.3V       |
| 3 (blk) | RX (IN)  | +3.3V       |
| 4 (blk) | -        | +3.3V       |
| 5 (blk) | -        | +3.3V       |
| 6 (blk) | GND      | GND         |

::: info
The TX and RX on the flight controller must be connected to the RX and TX on the FLARM, respectively.
:::

## Software Configuration

### Port Configuration

The receivers are configured in the same way as any other [MAVLink Peripheral](../peripherals/mavlink_peripherals.md).
The only _specific_ setup is that the port baud rate must be set to 57600 and a low-bandwidth profile (`MAV_X_MODE`).

Assuming you have connected the device to the TELEM2 port, [set the parameters](../advanced_config/parameters.md) as shown:

- [MAV_1_CONFIG](../advanced_config/parameter_reference.md#MAV_1_CONFIG) = TELEM 2
- [MAV_1_MODE](../advanced_config/parameter_reference.md#MAV_1_MODE) = Normal
- [MAV_1_RATE](../advanced_config/parameter_reference.md#MAV_1_RATE) = 0 (default sending rate for port).
- [MAV_1_FORWARD](../advanced_config/parameter_reference.md#MAV_1_FORWARD) = Enabled

Then reboot the vehicle.

You will now find a new parameter called [SER_TEL2_BAUD](../advanced_config/parameter_reference.md#SER_TEL2_BAUD), which must be set to 57600.

### Configure Traffic Avoidance

This section covers the operator-facing DAA configuration that is needed after the receiver is connected.
For the detailed behavior of each conflict model, see [Detect and Avoid > Conflict Standards](../advanced_features/detect_and_avoid.md#conflict-standards) and [Detect and Avoid > Automated Actions](../advanced_features/detect_and_avoid.md#automated-actions).

Start with these parameters:

| Parameter      | Description                                                     |
| -------------- | --------------------------------------------------------------- |
| `DAA_EN`       | Enables or disables the DAA module.                             |
| `DAA_STANDARD` | Selects the conflict model: `0` = `Crosstrack`, `1` = `F3442`. |

`NAV_TRAFF_AVOID` and `DAA_LVL_*_ACT` share the same mapping for `Disabled`, `Warn only`, `Return`, `Land`, and `Hold`.
Only `DAA_LVL_*_ACT` adds `5 = Terminate`.

#### Crosstrack

Use `DAA_STANDARD = 0` if you want the single-threshold traffic avoidance behavior.

| Parameter                                                                                           | Description                                                                                                                                         |
| --------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| [NAV_TRAFF_AVOID](../advanced_config/parameter_reference.md#NAV_TRAFF_AVOID)                       | Action requested when the crosstrack threshold is breached. `0`: Disabled, `1`: Warn only, `2`: Return, `3`: Land, `4`: Hold.                    |
| [NAV_TRAFF_A_HOR](../advanced_config/parameter_reference.md#NAV_TRAFF_A_HOR)                       | Maximum signed crosstrack distance from the projected traffic track.                                                                                |
| [NAV_TRAFF_A_VER](../advanced_config/parameter_reference.md#NAV_TRAFF_A_VER)                       | Maximum vertical separation from the traffic aircraft.                                                                                              |
| [NAV_TRAFF_COLL_T](../advanced_config/parameter_reference.md#NAV_TRAFF_COLL_T)                     | Maximum conservative time-to-collision estimate. A conflict is raised only if the horizontal, vertical, and time conditions are all met.           |

#### F3442

Use `DAA_STANDARD = 1` if you want staged alerting based on ASTM F3442/F3442M-23 volumes.
PX4 evaluates four conflict levels and maps each level to an action:

| Parameter          | Description                                       |
| ------------------ | ------------------------------------------------- |
| `DAA_LVL_LOW_ACT`  | Action for the augmented well clear alert volume. |
| `DAA_LVL_MED_ACT`  | Action for the augmented NMAC alert volume.       |
| `DAA_LVL_HIGH_ACT` | Action for Loss of Well Clear (LoWC).             |
| `DAA_LVL_CRIT_ACT` | Action for Near Mid-Air Collision (NMAC).         |

Changing `NAV_TRAFF_AVOID` or `DAA_LVL_*_ACT` at runtime does not re-evaluate already buffered conflicts.
The updated setting is used on later conflict transitions, and automatic mode changes are only issued on escalation.

These parameters use the same action scale:
`0`: Disabled, `1`: Warn only, `2`: Hold, `3`: Return, `4`: Land, `5`: Terminate.

PX4 also exposes advanced F3442 tuning parameters such as `F34_LVL_*`, `DAA_EN_DFLT_VEL`, and `DAA_DFLT_VEL`. Most users can start with the defaults and tune them only if needed.
See [Detect and Avoid > F3442 Mode](../advanced_features/detect_and_avoid.md#f3442-mode) and [Detect and Avoid > F3442 Volume Appendix](../advanced_features/detect_and_avoid.md#f3442-volume-appendix).

### Arming Check

PX4 can be configured to check for the presence of a traffic avoidance system (for example an ADS-B or FLARM receiver) before arming.
This ensures that a traffic avoidance system is connected and functioning before flight.

This check only verifies that a traffic source is present. It is separate from DAA rejecting arming because active traffic already requires an automatic action; that behavior is described in [Detect and Avoid > Arming, Preflight, and Ground Behavior](../advanced_features/detect_and_avoid.md#arming-preflight-and-ground-behavior).

The check is configured using the [COM_ARM_TRAFF](../advanced_config/parameter_reference.md#COM_ARM_TRAFF) parameter:

| Value | Description                                                                                                                |
| ----- | -------------------------------------------------------------------------------------------------------------------------- |
| 0     | Disabled (default). No check is performed.                                                                                 |
| 1     | Warning only. A warning is issued if no traffic avoidance system is detected, but arming is allowed.                       |
| 2     | Enforce for all modes. Arming is denied if no traffic avoidance system is detected, regardless of flight mode.             |
| 3     | Enforce for mission modes only. Arming is denied if no traffic avoidance system is detected and a mission mode is planned. |

When a traffic avoidance system is detected, the system tracks its presence with a 3-second timeout.
If the system is lost or regained, corresponding events are logged ("Traffic avoidance system lost" / "Traffic avoidance system regained").

To test your DAA configuration using simulated traffic, see [Detect and Avoid > Testing and Simulation](../advanced_features/detect_and_avoid.md#testing-and-simulation).

<!-- See also implementation PR: https://github.com/PX4/PX4-Autopilot/pull/21283 -->
<!-- See also bug to make this work without uncommenting: https://github.com/PX4/PX4-Autopilot/issues/21810 -->

## Further Information

- [Detect and Avoid](../advanced_features/detect_and_avoid.md)
- [MAVLink Peripherals](../peripherals/mavlink_peripherals.md)
- [Serial Port Configuration](../peripherals/serial_configuration.md)
