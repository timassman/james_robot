# james_robot
ROS2 bringup and description for James robot

| Package | Contents |
|---|---|
| `james_bringup` | Launch files to start the robot (arm, Roomba, sensors) |
| `james_description` | URDF of the robot: beer crate with the arm (Roomba and camera to follow) |

## Repositories

The split follows the TurtleBot3 repositories:

| Repository | Contents | Runs on | TurtleBot3 equivalent |
|---|---|---|---|
| [james_robot](https://github.com/timassman/james_robot) | Bringup and robot description | Jetson + laptop | `turtlebot3` |
| [james_manipulation](https://github.com/timassman/james_manipulation) | MoveIt config and bottle picking | Jetson + laptop | `turtlebot3_manipulation` |
| [james_perception](https://github.com/timassman/james_perception) | Bottle detection in the crate | Jetson | — |
| [james_simulations](https://github.com/timassman/james_simulations) | Gazebo models and worlds | Laptop only | `turtlebot3_simulations` |
| [james_docker](https://github.com/timassman/james_docker) | Docker image, container, Jetson setup | Jetson + laptop | — |

The container, devices and daily startup of the Jetson are described in the README of
james_docker.

---

## Robot arm (OpenManipulator-X)

Uses the official ROBOTIS packages (`open_manipulator_x_*`, humble branch) that are built
into the Docker image. `arm.launch.py` starts the hardware interface with its controllers
and MoveIt `move_group` on the Jetson; RViz runs on the laptop.

### Step by step

Prerequisite: the Jetson is on, its clock is synchronized and the container is running —
see "Daily startup" in the [james_docker](https://github.com/timassman/james_docker) README.

**1. Jetson, container terminal 1 — start the arm**

Power the arm first: 12 V supply + switch on the controller board.

```bash
docker exec -it robojames bash
source ~/git/james_robot/install/local_setup.bash
ros2 launch james_bringup arm.launch.py
```

The `source` selects the synced build (see Development workflow below). It is needed
until the next image build: the current image (2026-05-17) predates `arm.launch.py`, so
without it `ros2 launch` reports that `arm.launch.py` was not found in the share directory
of `james_bringup`.

Expected output: five Dynamixels (ID 11–15, XM430-W350) answer the ping, `Dynamixel Hardware
Start!`, three controllers activated and `You can start planning now!`.
At startup the arm does not move: the current position is taken as the target before the
torque is enabled.

**2. Jetson, container terminal 2 — check**

```bash
docker exec -it robojames bash
ros2 topic hz /joint_states                  # ~100 Hz
ros2 param get /move_group use_sim_time      # Boolean value is: False
```

**3. Laptop — RViz**

Needs a workspace with the ROBOTIS humble packages (for the meshes and MoveIt config),
e.g. `~/ros2_ws3`:

```bash
ros2 daemon stop                             # clear cached discovery
source ~/ros2_ws3/install/setup.bash
ros2 topic hz /joint_states                  # ~100 Hz = DDS connection to the Jetson works
echo "jetson: $(ssh jetson-orin date +%s)  laptop: $(date +%s)"   # should differ by 0-1 s
ros2 launch open_manipulator_x_moveit_config moveit_rviz.launch.py
```

MotionPlanning panel → Planning tab:
1. Planning Group `gripper` → Goal State `open`, Plan & Execute → `close`, Plan & Execute
   (safe first move: the base does not rotate)
2. Planning Group `arm` → Goal State `home` → check the preview → Plan & Execute
3. Planning Group `arm` → Goal State `init` (folded) → Plan & Execute

**4. Stop — warning**

Stopping `arm.launch.py` (Ctrl+C, closing the terminal, a dropped SSH/VS Code connection)
**disables the torque and the arm drops**. First move the arm to `init` (folded) or
support it by hand. Run the launch file inside `tmux` to survive connection drops
(see "Keep processes running with tmux" in the james_docker README).

### Launch options

| Option | Effect |
|---|---|
| `moveit:=false` | Hardware and controllers only, no `move_group` |
| `use_fake_hardware:=true` | Simulated arm, no hardware needed (testing on the laptop) |
| `port_name:=/dev/ttyUSB0` | Other serial port (default `/dev/openmanipulator`, set by `run.sh`) |

### Test without hardware (laptop)

```bash
source ~/ros2_ws3/install/setup.bash
ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 ros2 launch james_bringup arm.launch.py use_fake_hardware:=true
```

The separate domain and localhost-only setting keep the simulated arm from mixing with
the real robot on the network. Use the same two variables for RViz in that test.

### Troubleshooting

**MoveIt: "Joint 'joint2' from the starting state is outside bounds", nothing moves**

The arm is outside the URDF joint limits (e.g. `joint2` > 1.5 rad after it dropped).
MoveIt cannot plan from an invalid start state. Either:

- Support the arm, stop `arm.launch.py`, move the arm upright by hand and start again, or
- Move it back into range with the controller directly (it does not check URDF limits):

```bash
ros2 topic echo /joint_states --once       # note joint1..joint4 (match by name)
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4],
    points: [{positions: [J1, 1.3, J3, J4], time_from_start: {sec: 4}}]}}"
```

Replace `J1`, `J3`, `J4` with the current values; only `joint2` moves.

**Harmless messages**

- `FastSyncRead Rx Fail ... -3001` once at startup — a single read timeout, the driver only
  fails if errors persist for 500 ms
- `Could not enable FIFO RT scheduling` — the container has no realtime permission;
  `/joint_states` still runs at a stable 100 Hz
- `error_timeout_ms parameter not found` — parameter name mismatch between ROBOTIS packages
- Octomap `No 3D sensor plugin(s) defined` — no camera is connected to MoveIt (yet)

---

## Roomba base

Status: driving the Roomba 500 with the Xbox controller in Safe mode works (`create_driver`,
tested 2026-12-19).

The Roomba driver is `create_driver` from a fork of `create_robot`
([timassman/create_robot](https://github.com/timassman/create_robot), branch `humble-james`).
The fork drives in Safe mode (see Safe mode below) and adds a `resume` service. The image
still contains the upstream driver (apt, `ros-humble-create-*`), which drives in Full mode;
until the image gets the fork, build it yourself (step 0b).

The joystick configuration is James-specific and lives in
`james_bringup/config/teleop_xbox360.yaml` instead of the `create_bringup` one (right stick,
no deadman):

| Control | Action |
|---|---|
| Hold **A** | Deadman: `cmd_vel` is only published while A is held |
| Left stick up/down | Forward/backward, at most 0.2 m/s |
| Left stick left/right | Turn, at most 1.0 rad/s (left = counterclockwise) |

The controller is read with `joy_linux` from `/dev/input/js0`. The standard Humble `joy_node`
uses SDL2, which needs `/dev/input/event*` and udev; the container gets neither.

### Step by step

Prerequisite: the Jetson is on and the container is running with the wired Xbox 360
controller plugged in — see "Daily startup" in the
[james_docker](https://github.com/timassman/james_docker) README. All commands below run on
the Jetson, inside the container. Sync this repo (see Development workflow below); no build
is needed, the nodes read the config file directly.

**0. Once per container — install the missing packages**

Until the next image build, the image lacks `joy_linux` and `ros2 run`, and `joy_linux`
needs a newer `diagnostic_updater` than the image has:

```bash
docker exec -it robojames bash
sudo apt-get update
sudo apt-get install -y ros-humble-joy-linux ros-humble-ros2run ros-humble-diagnostic-updater
```

The packages survive a container restart, but are gone when `run.sh` recreates the container.

**0b. Once — build the driver fork**

```bash
# On the laptop, from james_docker:
./sync_to_jetson.sh create_robot

# Inside the container (takes about 1.5 minutes):
cd ~/git/create_robot
colcon build --packages-select create_driver
```

`~/git` lives on the Jetson itself, so the build survives recreating the container. A colcon
warning about packages in the workspace that were not built is harmless.

**1. Container terminal 1 — start the driver**

```bash
docker exec -it robojames bash
source ~/git/create_robot/install/local_setup.bash
ros2 run create_driver create_driver --ros-args -p dev:=/dev/roomba -p robot_model:=CREATE_2
```

Expected output: `"CREATE_2" selected`, `Connection established.`, `Mode set to SAFE`, the
battery level and `Ready.` Without the `source`, `ros2 run` starts the upstream driver from
the image (Full mode, no `resume` service); `ros2 pkg prefix create_driver` shows which one
the terminal uses.

- `dev`: `/dev/roomba` is the fixed udev name of the Roomba's USB serial cable. The driver
  default `/dev/ttyUSB0` is not stable: the arm's cable is a `ttyUSB` device as well.
- `robot_model`: this Roomba 500 works with the Create 2 protocol (115200 baud, odometry
  from the wheel encoders). `CREATE_1` would use 57600 baud.

The driver switches the Roomba to Safe mode, see Safe mode below. Stop the driver with
Ctrl-C; it then switches the Roomba back to normal operation and the Roomba beeps once.

**2. Container terminal 2 — check the connection**

```bash
docker exec -it robojames bash
ros2 topic echo --once /battery/voltage          # about 16 V when charged
ros2 topic echo --once /battery/charge_ratio     # 0.0 - 1.0
ros2 topic hz /odom                              # 10 Hz
ros2 topic echo /mode create_msgs/msg/Mode       # mode: 2 (Safe)
```

Give the message type for `/mode`; without it `echo` may fail with
`Could not determine the type for the passed topic`.

**3. Container terminal 2 — drive without the controller**

The robot moves. Run one command at a time:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"   # slowly forward
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"   # turn left on the spot
```

Ctrl-C stops the robot: `create_driver` stops by itself 0.2 s after the last `cmd_vel`
(`latch_cmd_duration`), hence the repeat rate `-r 10`. `ros2 topic echo /odom --field
pose.pose` shows the position change.

**4. Container terminal 3 — controller to `/joy`**

```bash
docker exec -it robojames bash
CFG=~/git/james_robot/james_bringup/config/teleop_xbox360.yaml
ros2 run joy_linux joy_linux_node --ros-args --params-file $CFG
```

Expected output: `Opened joystick: /dev/input/js0`. Pressing buttons prints nothing here.

**5. Container terminal 4 — `/joy` to `/cmd_vel`**

```bash
docker exec -it robojames bash
CFG=~/git/james_robot/james_bringup/config/teleop_xbox360.yaml
ros2 run joy_teleop joy_teleop --ros-args --params-file $CFG
```

Hold A and steer with the left stick. Releasing A stops the messages without a final zero
message; the driver then stops the robot after 0.2 s.

To check the controller chain without driving, leave the driver off and run in terminal 2:

```bash
ros2 topic hz /joy                           # ~20 Hz, also when nothing is pressed
ros2 topic echo /cmd_vel
```

Nothing appears on `/cmd_vel` until A is held; then `linear.x` follows the left stick up to
0.2 and `angular.z` up to 1.0.

### Safe mode

The driver drives the Roomba in Safe mode of the iRobot Open Interface. In Safe mode the
Roomba watches its own sensors: on a lifted wheel, a cliff (from the OI spec, not tested
yet) or a powered charger it stops its motors and drops to Passive mode. This also works
when the driver or the Jetson fails: with the driver killed (`kill -9`) while the Roomba was
turning, lifting a wheel stopped it. The bumpers do not stop it, which matters because the
crate presses them. The Roomba does not charge in Safe mode.

To drive again after a stop, call the `resume` service in a free container terminal:

```bash
ros2 service call /resume std_srvs/srv/Trigger
```

It answers `success=True` only when the Roomba reports Safe mode again.

| Event | Driver log | To drive again |
|---|---|---|
| Wheel lifted, standing still or driving | `Safety stop: robot dropped from SAFE to PASSIVE` | Put the wheel down, call `resume` |
| `resume` with the wheel still lifted | `Mode set to SAFE`, after about 3 s `Safety stop` again; in those 3 s the Roomba can drive | Put the wheel down, call `resume` |
| Charger plugged in | `Safety stop`; the Roomba charges | Unplug, see the next row |
| Charger unplugged | Within 1 s `No sensor data from the robot ... probably asleep`; `resume` refuses | Press Clean once to wake the Roomba (`Sensor data from the robot is back`), call `resume` |

A sleeping Roomba ignores all serial commands; only a button wakes it. Whenever the driver
reports `No sensor data`, the values it publishes are stale and the serial status in
`/diagnostics` is ERROR.

With `-p oi_mode:=full` the driver uses Full mode instead: no safety checks at all and no
charging. Use it only with the Roomba on blocks (hanging wheels count as lifted) or when the
cliff sensors stop it without reason.

### Troubleshooting

**The Roomba does not drive**

Look for `Safety stop` or `No sensor data` in the driver log in terminal 1, see Safe mode.

**`/dev/input/js0` missing in the container**

The controller was not plugged in when `run.sh` created the container: devices are only
passed in at creation. Plug it in and run `run.sh` again.

**`docker exec` reports that the container is not running**

The command ran on the laptop, which has its own stopped `robojames` container; `ros2 topic`
then finds no Roomba topics either. Log in to the Jetson first (`ssh jetson-orin`, see
"Daily startup" in the james_docker README).

**Errors from the ROS 2 command line**

`invalid choice: 'run'`, `error while loading shared libraries` and
`xmlrpc.client.Fault: ... !rclpy.ok()` are container issues, not Roomba issues: see
Troubleshooting in the james_docker README.

**Harmless**

- The Xbox logo keeps blinking — the Jetson kernel is built without xpad LED support
  (`CONFIG_JOYSTICK_XPAD_LEDS`), so the controller never gets a player number. Input works.
- `Couldn't open joystick force feedback: Bad file descriptor` — no rumble: the kernel is
  built without `CONFIG_JOYSTICK_XPAD_FF`.

---

## Robot model (james_description)

`james.urdf.xacro` combines the beer crate (boxes; the measurements are at the top of
`crate.urdf.xacro`) with the arm. Slot frames are named `slot_r<row>c<col>`: seen from the arm
looking into the crate, row 1 is nearest to the arm and column 1 is on the left.

Check the model in RViz on the laptop:

```bash
source ~/ros2_ws3/install/setup.bash
ros2 launch james_description display.launch.py                  # move the arm with sliders
ros2 launch james_description display.launch.py use_gui:=false   # follow the real arm
```

Edits to the xacro files show up in RViz within a second. The preview runs in the `/preview`
namespace with frame prefix `preview/`, so it does not interfere with the real arm.

---

## Development workflow

Edit on the laptop, sync to the Jetson and build inside the container. How the sync and
the `~/git` mount work is described in Scenario H of the
[james_docker](https://github.com/timassman/james_docker) README.

```bash
# On the laptop (from james_docker):
./sync_to_jetson.sh james_robot

# Inside the container:
cd ~/git/james_robot
colcon build --symlink-install --packages-select james_bringup
source install/local_setup.bash
ros2 pkg prefix james_bringup     # expect /home/james/git/james_robot/install/james_bringup
```

The `source` applies to that terminal only; without it, `ros2 launch` uses the older
`james_bringup` built into the image.

## Known issues

- `james.launch.py` still includes `rtabmap_kinect_xbox_360.launch.py`, which does not
  exist (old Kinect setup). Do not use it; see Roomba base for the current state.
