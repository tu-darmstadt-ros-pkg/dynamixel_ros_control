# dynamixel_ros_control

![Lint](https://github.com/tu-darmstadt-ros-pkg/dynamixel_ros_control/actions/workflows/lint_build_test.yaml/badge.svg)

A [ros2_control](https://control.ros.org) hardware interface for
[Robotis Dynamixel](https://www.robotis.us/dynamixel/) actuators with Protocol 2.0.

## Features

* Control tables for the X (XM, XMExt), MX 2.0, P (PH, PM), PRO (H42, H54, L54, M42, M54) and RH
  series
* Support for mixed models on one bus
* Every readable register as a state interface, in SI units
* Command interfaces `position`, `velocity`, the caps `max_current` and `max_velocity`, and
  `torque_off`
* The Dynamixel operating mode is set automatically from the claimed command interfaces
* Sync read and write over indirect addresses
* Bus watchdog, hardware error handling and a reboot service
* Status LEDs and diagnostics topics
* A bus emulator and a Gazebo plugin for running without hardware

## Installation

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/tu-darmstadt-ros-pkg/dynamixel_ros_control.git
vcs import --recursive < dynamixel_ros_control/dependencies.repos
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

`vcs` comes from `python3-vcstool`. Some dependencies are not available through rosdep, the
`.repos` file fetches them.

## Quick start

Start a controller manager with one motor and a trajectory controller:

```bash
ros2 launch dynamixel_ros_control controller_manager.launch.yaml port_name:=/dev/ttyUSB0 id:=1 baud_rate:=57600
```

Move the joint to 1 rad in two seconds:

```bash
ros2 topic pub --once /trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1], points: [{positions: [1.0], time_from_start: {sec: 2}}]}"
```

The launch takes a few more arguments for bench work:

| Argument | Default | Effect |
|---|---|---|
| `torque_on_startup` | `true` | `false` brings the bus up limp, until the trajectory controller starts |
| `id2` | `0` | ID of a second motor on the bus, `0` for none. No controller claims it |
| `velocity_limit` | `1.0` | `velocity_limit` register of both joints, rad/s |
| `current_limit` | `0` | `current_limit` register of both joints, A. `0` keeps the motor's value |

### Without hardware

`dynamixel_bus_emulator` serves simulated motors on a pseudo terminal, so the plugin runs unchanged
through the SDK. Pass the port to create and the motors as `<id>:<model number>`:

```bash
ros2 run dynamixel_ros_control dynamixel_bus_emulator $XDG_RUNTIME_DIR/dxl/ttyUSB0 1:2020
ros2 launch dynamixel_ros_control controller_manager.launch.yaml port_name:=$XDG_RUNTIME_DIR/dxl/ttyUSB0 baud_rate:=57600 id:=1
```

The SDK accepts port paths of at most 99 characters. One emulator serves one bus.

`dynamixel_ros_control_gz` provides the same motors in Gazebo, one `DynamixelBusSystem` per bus:

```xml
<plugin filename="dynamixel_ros_control_gz-system" name="dynamixel_ros_control_gz::DynamixelBusSystem">
  <port>/run/user/1000/dxl_sim/athena/ttyUSB_manipulator_arm</port>
  <servo joint="arm_joint_1" id="11" model="2020" reduction="1.0" offset="-0.785" initial="0.0"/>
</plugin>
```

`reduction` and `offset` must match the transmission in the ros2_control description, since Gazebo
does not see it. `gz.msgs.Boolean` true on `/<model>/dynamixel/power_cut` cuts the power of every bus
of the model, false boots them. The servo model is a velocity servo under a current limit, see
`dynamixel_ros_control_gz/config/servo_models.yaml` and the package sources for its limits.

## Configuration

The motors are configured in the `ros2_control` tag of the robot description:

```xml
<ros2_control name="hardware_interface" type="system">
  <hardware>
    <plugin>dynamixel_ros_control/DynamixelHardwareInterface</plugin>
    <param name="port_name">/dev/ttyUSB0</param>
    <param name="baud_rate">57600</param>
    <param name="torque_on_startup">true</param>
  </hardware>
  <joint name="joint_1">
    <param name="id">1</param>
    <param name="position_control_mode">extended_position</param>
    <param name="registers.velocity_limit">2.0</param>
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
    <state_interface name="present_input_voltage"/>
  </joint>
</ros2_control>
```

A state interface can be any register name, like `present_input_voltage` above. The names
`position`, `velocity` and so on map to registers in
[interface_to_register_names.yaml](dynamixel_ros_control/devices/interface_to_register_names.yaml).

Every declared command interface is written each cycle, also while no controller claims it, so
declare only the interfaces a joint is commanded through. Joints of one bus may declare different
ones, at the cost of one more sync write packet per cycle.

Hardware parameters. An unknown name or a value that does not parse fails `on_init`.

| Parameter | Default | Effect |
|---|---|---|
| `port_name` | required | Serial device of the bus |
| `baud_rate` | required | Baud rate of all motors on the bus |
| `torque_on_startup` | `false` | Torque on at activation. Otherwise a joint gets torque when a controller of it starts |
| `torque_off_on_shutdown` | `false` | Torque off at deactivation |
| `bus_watchdog_cycles` | `4` | Bus watchdog window in control cycles, `0` disables it, values below 3 are refused |
| `allow_velocity_without_watchdog` | `false` | Allow velocity mode on joints without an armed bus watchdog |
| `use_dummy` | `false` | Use motors simulated in process, for tests only. Use the emulator instead |
| `debug` | `false` | Log this component at DEBUG level |
| `publish_goal_joint_states`, `publish_read_joint_states`, `publish_write_joint_states` | `false` | Debug topics, see [Diagnostics](#diagnostics) |

Joint parameters:

| Parameter | Default | Effect |
|---|---|---|
| `id` | required | Motor ID |
| `position_control_mode` | `position` | Mode of a position claim: `position`, `extended_position` or `current_based_position` |
| `do_not_reset_on_ctrl_change` | `false` | Keep the goal across controller changes and NaN commands, so a gripper keeps its grip |
| `registers.<name>` | | Written on configure and after a reboot. SI units where the register has a unit |
| `model_number` | `2020` | Model the tests simulate, ignored on hardware |

## Control modes

The main interface a controller claims, `position` or `velocity`, selects the operating mode of the
joint. The caps `max_current` (Goal Current, A) and `max_velocity` (Profile Velocity, rad/s) limit
it beside a main interface. A joint with a `torque_off` command interface is limp while a controller
claims it, and gets torque back when another of its command interfaces starts. Current mode is not
supported yet, a `current` or `effort` claim is refused.

### Motion profiles

Without a profile, a motor runs to each new position goal as fast as it can, which makes streamed
commands jerky. Profiles are set with `registers.*` in raw register units. For streaming controllers
use a time based profile, bit 2 of `drive_mode`, with durations in ms:

```xml
<param name="registers.drive_mode">4</param>
<param name="registers.profile_velocity">20</param>     <!-- profile duration, one 50 Hz cycle -->
<param name="registers.profile_acceleration">8</param>  <!-- acceleration time -->
```

The older PRO series and the original RH-P12-RN have `goal_acceleration` instead of profile
registers.

## Safety

When all controllers of a joint are deactivated, the joint keeps its torque and holds its last
position. The LEDs show this state in magenta. The interface has no e-stop input, so an e-stop has
to stop the controllers or command a safe state through them.
[hector_controller_manager](https://github.com/tu-darmstadt-ros-pkg/hector_controller_manager)
deactivates the controllers on a software e-stop and activates them again on release. With the
upstream controller manager, implement the e-stop in the controllers.

### Bus watchdog

The bus watchdog stops a motor that hears nothing on the bus for `bus_watchdog_cycles` control
cycles, 80 ms at 50 Hz with the default of 4. It is armed at the end of activation. Models without
the register (older PRO series without the A suffix, original RH-P12-RN) are skipped with a warning.
Velocity mode is refused on a joint without an armed watchdog, since it would keep running when the
bus goes silent, unless `allow_velocity_without_watchdog` is set.

### Hardware errors

When a motor reports a hardware error (overload, overheating, ...), `read()` fails, the controller
manager stops the controllers of the component, and the motors are secured: velocity joints are
stopped and the joints hold or go limp. The component ends unconfigured. To recover:

```bash
ros2 service call /<hardware_interface>_node/reboot std_srvs/srv/Trigger
ros2 control set_hardware_component_state <hardware_interface> active
```

then start the controllers again. The reboot only works on an unconfigured component and reboots
only the motors with an error. It verifies the error is cleared and restores the torque state. A
gripper releases its grasp on recovery.

### LEDs

| Color | State |
|---|---|
| ⚪ White | Component inactive or unconfigured |
| 🔵 Blue | Torque on, a controller commands the joint |
| 🟣 Magenta | Torque on, no controller, the joint holds its position (e.g. after an e-stop) |
| 🟢 Green | Torque off, safe to move by hand |
| 🟡 Yellow | Torque could not be read back, treat it as on |
| 🔴 Red | Hardware error on this motor |

## Diagnostics

* `/<hardware_interface>_node/manifest`: static motor info read from EEPROM, published on configure
  and after a reboot
* `/<hardware_interface>_node/diagnostics`: runtime state at 1 Hz, for `rqt_robot_monitor` and
  `diagnostic_aggregator`
* `goal_joint_states`, `read_joint_states`, `write_joint_states` under the same namespace, enabled by
  the `publish_*_joint_states` parameters: the joint goal before the transmission, the actuator state
  before the transmission and the actuator goal as written, for debugging transmissions

`on_configure`, `on_activate`, mode switches and securing log their durations with a `[timing]`
prefix.

## Transmissions and mimic joints

A [SimpleTransmission](https://docs.ros.org/en/ros2_packages/jazzy/api/transmission_interface/generated/classtransmission__interface_1_1SimpleTransmission.html)
in the description maps reduction and offset. `current` and the caps bypass the transmission and stay
in motor units.

The `AdjustableOffsetTransmission` of
[hector_transmission_interface](https://github.com/tu-darmstadt-ros-pkg/hector_transmission_interface)
adds offset calibration at runtime from external measurements. Offsets are stored and restored after
a reboot, and a 2π jump of the motor position after a power loss is corrected:

```bash
ros2 service call /<hardware_interface>_node/adjust_transmission_offsets \
  hector_transmission_interface_msgs/srv/AdjustTransmissionOffsets \
  "{external_joint_measurements: {name: [joint_1], position: [0.0]}}"
```

A mimic joint listed in the `ros2_control` tag with state interfaces gets them from its mimicked
joint, using the multiplier and offset of the URDF.

## Troubleshooting

**Slow communication.** The controller manager statistics show the read and write durations.

* USB latency timer: many adapters buffer for 16 ms. Set it to 1 ms with a udev rule,
  `ATTR{latency_timer}="1"`. Configure warns about a higher value, and the manifest reports it.
* Baud rate: use the highest the motors allow, e.g. 3M or 4.5M.
* Return Delay Time: keep it near 0 on every motor.

**Configure fails with "indirect address layout ... does not match".** The layout lives in EEPROM,
which a motor only writes with torque off. After a change of the interfaces or the driver, motors
left torqued by `torque_off_on_shutdown: false` keep the old layout. Power cycle them or turn their
torque off, then configure again.

## Testing

```bash
colcon build --packages-select dynamixel_ros_control
colcon test --packages-select dynamixel_ros_control
colcon test-result --verbose
```

The tests run against mock motors, see [test/README.md](dynamixel_ros_control/test/README.md).
`tools/run_sanitizers.sh` runs the suite under ASan with UBSan and under TSan, each in its own
build tree, see `--help`.
## Adding a model

[model_list.yaml](dynamixel_ros_control/devices/model_list.yaml) maps model numbers to control
tables. If the new model matches an existing table, add an entry there. Otherwise add a table to
[devices/models/](dynamixel_ros_control/devices/models/) with precise conversion ratios to SI units.
