# Software

Runs on the Pi 5 during development and on the CM5 later: Raspberry Pi OS, with ROS 2 Jazzy in Docker.

Packages in `ros2_ws/src/`:
- `vector_description`: URDF and `config/legs.yaml`, the one place leg lengths and hip positions live; `vector_cad.urdf.xacro` is the full Fusion 360 model, generated from the raw export `vector_cad_raw.urdf.xacro` by `tools/cad_urdf.py` (run it after every export; view the result with `ros2 launch vector_bringup view_cad.launch.py`)
- `vector_gait`: kinematics and gait in plain C++ (`vector_core`, no ROS), plus `gait_node`
- `vector_hw`: ros2_control hardware for the leg nodes over SocketCAN, plus `sim_legs` (the leg firmware logic with simulated servos) and `leg_config.py` (calibration and settings over CAN)
- `vector_bringup`: launch files, controller config, rviz config, Gazebo worlds
- `vector_link`: ExpressLRS (`elrs.py`), the cmd_vel mux and link watchdog, the operator page
- `vector_nav`: GPS waypoint follower, lidar SLAM with a goal planner, obstacle grid
- `vector_tof`: the nose board's VL53L8CX
- `vector_io`: the carrier's IO MCU over UART2 (lidar, GNSS, ELRS frames, LoRa, housekeeping) and its flasher
- `vector_imu`: LSM6DSV16X on the carrier and MMC5983MA on the nose board -> `imu`, `mag`
- later: `vector_perception`

## Desktop setup (Mint 22.3 / Ubuntu 24.04)

```sh
sudo apt install curl
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $UBUNTU_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard ros-jazzy-plotjuggler-ros \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-robot-localization \
  ros-jazzy-nmea-navsat-driver ros-jazzy-slam-toolbox ros-jazzy-joint-state-publisher-gui \
  python3-colcon-common-extensions python3-can can-utils
pip install --user --break-system-packages cantools
```

On Mint the `UBUNTU_CODENAME` line resolves to `noble`, which is what the ROS repo needs.

## Kinematic sim

```sh
cd software/ros2_ws
source /opt/ros/jazzy/setup.zsh          # setup.bash in bash
colcon build --symlink-install && source install/setup.zsh

ros2 launch vector_bringup robot.launch.py               # mock joints
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # second terminal
ros2 param set /gait_node gait ripple                     # tripod / ripple / wave, while standing
ros2 param set /gait_node body_pitch 0.15                 # body_x/y/z/roll/pitch/yaw, live
```

Teleop keys (the teleop terminal needs focus). By default a key latches: the robot keeps doing it until the next key, and `k` stops. For hold-to-move instead, `ros2 param set /gait_node cmd_timeout 0.6`: it walks while the key is held (keyboard auto-repeat) and stops 0.6 s after release.

| Key | Motion |
|---|---|
| `i` `,` | forward / back |
| `j` `l` | turn left / right |
| `u` `o` `m` `.` | forward or back while turning |
| `J` `L` (shift) | strafe left / right |
| `U` `O` `M` `>` (shift) | diagonal |
| `t` `b` | body 5 mm up / down per press, −5 to +30 mm; doesn't stop the walk |
| `k` | stop |
| `q`/`z`, `w`/`x`, `e`/`c` | all / linear / turn speed ±10% |

Teleop starts at 0.5 m/s but the gait caps walking at about 0.12 m/s (6 cm stride), so the speed keys only show once you're below that. Speed changes ramp at 0.25 m/s² (`accel`, `turn_accel`), so starting, stopping and switching direction take about half a second. Switching gait needs the robot standing: press `k` first. In rviz the camera follows the robot, so strafing shows as the grid and foot trails sliding sideways.

Mock hardware, so the joints go exactly where they're told. Useful for checking foot paths (the coloured trails), reach and joint speeds (PlotJuggler on `/joint_states`), not loads. Change geometry in `legs.yaml` and relaunch.

## Gazebo

```sh
ros2 launch vector_bringup sim_gazebo.launch.py                      # flat ground
ros2 launch vector_bringup sim_gazebo.launch.py world:=slope level:=true
ros2 launch vector_bringup sim_gazebo.launch.py world:=rough rviz:=true
```

Same controllers and gait node, with masses from `legs.yaml` and the joint effort capped at MG996R stall (1.08 N·m). Joint torques are in the `effort` field of `/joint_states`, ground truth pose on `/ground_truth`, IMU on `/imu`. Gazebo's position control is an idealised servo, so trust standing torques more than walking peaks.

Worlds: `flat`, `slope` (8°), `rough` (40 slabs, 1–3 cm, fixed layout), `rooms` (two rooms with a 1.1 m door, for SLAM). `level:=true` (or `ros2 param set /gait_node level true`) feeds the IMU tilt back into the body pose. On the 8° slope the body goes from −8.0° to 0.0°.

The lidar and the leg ToF sensors are simulated too: a 360-ray GPU lidar on `/scan` (5 Hz, 0.15–6 m, like the LDS02RR, at the `lidar` frame on the cover) and one ray per `<leg>_tof` (1.3 m), which `sim_tof.py` turns into the same `legs/<leg>/tof` Range messages `leg_monitor` publishes. So `nav:=true` runs the obstacle map on them. They render, so a headless Gazebo starts with `--headless-rendering`. Standing on flat ground every leg ray meets the ground about 0.4 m out; a wall put 1 m ahead reads 0.94 m on the lidar and 0.92 m in the map (`test_gazebo_sensors.py`).

## Sentinel Stance

```sh
ros2 service call /gait_node/sentinel std_srvs/srv/Trigger   # stop, lower onto the belly, legs off
ros2 service call /gait_node/wake std_srvs/srv/Trigger        # legs on, wait for all six, stand up
ros2 topic echo /gait_node/mode                                # walk, stopping, spreading, lowering, sentinel, powering, raising, gathering, halted
ros2 service call /gait_node/estop std_srvs/srv/SetBool "{data: true}"   # e-stop; false releases, then wake
```

The legs switch through the `leg_power` GPIO controller (`legs/enable`): on CAN it sets the enable bit in `LEG_CMD`, and its state reads 1 only when all six legs report active. If they don't within `power_timeout` (10 s) the robot stays down. The node repeats the enable and e-stop state four times a second, so a restarted controller gets it too. On CAN the legs start switched off: the node begins in sentinel and stands up by itself once `leg_power` reports (with `links:=true` it waits for a wake), and a leg that just came on moves to its commanded pose at 1 rad/s at most. Keys are ignored while sitting or getting up. Sitting down, the feet first step out to `sentinel_reach` (140 mm) in wave order, so five legs carry the body while one moves, then the hip goes down to `sentinel_height` (30 mm), just above where the belly touches; getting up does the same in reverse. At the standing reach the tibia limit would stop the hip at about 41 mm. `gait_report` checks the whole sequence (the `sentinel` row). In Gazebo there is no leg power, so it only does the moves.

If a leg drops out while walking (a fault, see below), the node stops in `halted`: the other legs finish their step and stand, keys are ignored. Sentinel then wake power-cycles the legs, which clears the fault if its cause is gone.

E-stop sets the flag in SYNC (`legs/estop`): every leg switches off at once, which drops the body, and the node goes straight to sentinel. Wake is refused until the e-stop is released; `gait_node/estopped` (latched Bool) shows it. The hardware e-stop line to the legs does the same without ROS.

## Touchdown (off by default)

`touchdown:=true` makes each foot stop where it meets the ground late in its swing, or probe up to 20 mm deeper into a hole; stance feet then keep their own height. Contact comes from `contact_from: position` (measured foot higher than anything commanded in the last 40 ms, from the pots) or `load` (femur + tibia torque, leg current on the robot).

In Gazebo it isn't convincing yet: on the rough world tilt goes from 2.7° to 2.0–2.5° RMS, but on flat ground the body bobs 2–5 mm more, and the gain with `load` came from feet pressing down, not from contact being sensed. Gazebo's servo is ideal and stiff; tune this against the real MG996R (pot error and leg current when a foot is blocked) before turning it on.

## CAN without hardware

`sim_legs` runs the actual leg firmware logic (`firmware/leg-node`) six times, each with three simulated MG996Rs that behave like the bench measurements (wiper noise, speed, the restart quirk), on a virtual CAN bus. `vector_hw` builds it.

```sh
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0   # again after a reboot
ros2 run vector_hw sim_legs vcan0 --calibrated --limits -45.8,45.8,-80.2,80.2,-149,17   # joint limits from legs.yaml
ros2 launch vector_bringup robot.launch.py hardware:=can can_interface:=vcan0
candump vcan0 | cantools decode ../../protocol/vector.dbc      # watch the traffic
```

Without `--calibrated` the legs start like fresh boards and refuse to wake until calibrated. Try the calibration mode on them:

```sh
ros2 run vector_hw leg_config.py --channel vcan0 status
ros2 run vector_hw leg_config.py --channel vcan0 calibrate R1 --mode limits
ros2 run vector_hw leg_config.py --channel vcan0 push     # docs/servos.md + legs.yaml, run from the repo
```

On the real robot it's the same launch with `can_interface:=can0` (CANable on the Pi 5, MCP251863 on the carrier). The hardware waits for all six legs before activating, starts from their measured angles, and drops out if a leg is silent for 100 ms; SYNC then stops, and every leg crouches and powers down on its own. Walking at 200 Hz uses about 32% of the 1 Mbit/s bus.

With `hardware:=can` the launch also starts `leg_monitor`, which listens on the same bus:

```sh
ros2 topic echo /diagnostics          # per leg: state, faults, current, battery, servo rail, temperature, ToF
ros2 run rqt_robot_monitor rqt_robot_monitor
ros2 topic echo /legs/L1/tof          # sensor_msgs/Range in frame L1_tof (+inf: nothing in range)
```

Fault changes also go to the log as they happen. The `<leg>_tof` frames sit on the tibia links where the CAD has the sensor (`tof` in `legs.yaml`), with x along the beam.

## Power board

`sim_power` runs the power board firmware (`firmware/power-node`) against models of the BQ76942 and BQ25798 and a 4S pack that drains with what is switched on. `power_monitor` (started with `hardware:=can`) turns its frames into ROS:

```sh
ros2 run vector_hw sim_power vcan0 --soc 40          # ends when the board switches itself off
ros2 topic echo /battery                             # BatteryState at 10 Hz, current negative while discharging
ros2 service call /power/shutdown std_srvs/srv/Trigger              # the board asks the CM5 to halt
ros2 run vector_hw leg_config.py --channel vcan0 power              # state, cells, charger, settings
ros2 run vector_hw leg_config.py --channel vcan0 power set charge_ma 2500 --save
ros2 run vector_hw leg_config.py --channel vcan0 power set cell_ntc 1 --save   # DIY pack with a thermistor; next power-up
```

`power_monitor` also puts battery, board and charger entries in `/diagnostics` and a latched `power/estop`. When the board starts a shutdown, or the charge falls under `sentinel_soc` (10 %) while discharging, it calls `gait_node/sentinel` so the robot sits down before the power goes. `kill -USR1` / `-USR2` on `sim_power` press the power button and plug / unplug USB-C.

## Radio and links

With `links:=true` (`LINKS=true` in `/etc/vector.env`, the default with `can0`) `link_manager.py` is the only node that writes `cmd_vel`, from the first of: the ExpressLRS radio while armed (`cmd_vel/elrs`), an operator over Wi-Fi or LTE (`cmd_vel/teleop`), the GPS mission (`cmd_vel/nav`). The operator counts as connected while teleop commands or `operator/heartbeat` (std_msgs/Empty, about 1 Hz, e.g. from a Foxglove publish panel) keep coming. With no radio and no operator for 5 s the robot walks back to its home point if it has one and a GNSS fix (`return_home`, on by default; needs `nav:=true`), and sits down there; without them it sits down where it is. It walks home only from standing, and gives up after 15 minutes, or longer when home is further than 36 m (0.04 m/s made good). Either way it stays down until woken, and a link coming back on the way home cancels the walk and hands control back. Home is the first GNSS fix after start, or wherever Set home on the page puts it (`home/set`, latched on `home`). Otherwise a mission only moves while a link is up (`missions_alone` to change that). A mission ends when the robot sits down, is e-stopped or halts, and doesn't resume after a wake. With links the gait node stops after 0.5 s without `cmd_vel`, so nothing keeps walking if the link manager dies; it and `elrs.py` are restarted.

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel/teleop
ros2 topic pub -r 1 /operator/heartbeat std_msgs/msg/Empty
ros2 topic echo /links/active          # elrs, teleop, nav or idle
```

The operator page, `http://<robot>:8080` on a phone or laptop (started with `links:=true`): the YOLO video, battery, links and gait mode, a joystick (forward and turn, or sideways), Sit / Wake / E-STOP, a map with the GNSS position where tapping adds waypoints to send as a mission, and a systems panel (antenna button) with the carrier's battery, 5 V rail and board temperature, the GNSS, lidar, receiver, IMU and compass state, the LoRa beacon count and the last packet received, the LTE supply switch and a Beep button to find the robot. The map button shows a mini map in the bottom-left corner (the joystick moves to its right), north up, centred on the robot with its track and route; tapping it opens the big map; the tiles button picks which small readouts stay on screen (ELRS link quality and RSSI, Wi-Fi, LTE, LoRa RSSI and SNR, position, GNSS, altitude, heading, tilt, speed, battery, carrier rail, nearest obstacle, distance home, mission, latency). Both choices are kept in the browser. The battery shows the time left at the last minute's average draw, from the power board's capacity and charge (a warning at 10 minutes).

The systems panel also has Save black box and Calibrate legs. `blackbox.py` (always running) keeps the last two minutes of the joints, commands, gait mode, diagnostics, battery, IMU, GNSS, links, mission and obstacles in memory and writes them 10 s after an e-stop, a leg fault, a new leg, power or link error, a fall (tilt over 45°) or the button, as an MCAP bag in `~/.ros/blackbox` (`/var/lib/vector/blackbox` on the host in Docker; the newest 30 kept). Open it in Foxglove or play it back with `ros2 bag play`. The calibration wizard runs `leg_config.py`'s sweep on one leg over CAN (`can_interface`) with the legs off: sit the robot down, support the body so the leg hangs free, pick the leg, the joints and the range, Start; then Save to the leg, or copy the rows for `docs/servos.md`. While it's open it sends the operator heartbeat; commands stop 0.4 s after the last one, so a phone that drops out doesn't leave the robot walking. The map tiles come from OpenStreetMap, so they need internet on the phone; the rest doesn't. Anyone who can reach port 8080 can drive the robot: keep it on Tailscale, or set `page_key:=...` (`PAGE_KEY` for `setup.sh`) and open `http://<robot>:8080/?key=...`.

`elrs.py` reads an ExpressLRS receiver in CRSF mode (420000 baud) on UART2 (GPIO4 TX, GPIO5 RX, `/dev/ttyAMA2`) on the Pi; on the carrier the receiver hangs off the IO MCU and `elrs_port:=io` takes its frames from `io_bridge`. Mode 2: right stick forward / sideways, left stick sideways turns and up / down sets the top speed (30-100 % of 0.1 m/s). AUX1 arms, AUX2 high sits down (low wakes), AUX3 high is the e-stop, repeated every second while it's high. After 5 s without a link the radio has to disarm once before the sticks count again. The handset shows the battery (voltage, current, used mAh, %) and the gait mode as telemetry. Set the receiver to failsafe "no pulses", so a lost link stops the sticks.

On the carrier the LTE modem is the A7670E plug-in board on J801: UART4 (`/dev/ttyAMA4`), PWRKEY on GPIO17, SLEEP on GPIO27, no RTS/CTS. `sudo LTE=/dev/ttyAMA4 LTE_APN=<apn> software/host/setup.sh` enables UART4, installs ppp and the `vector-lte` service. Before every dial `host/lte_modem.py` wakes the modem (out of a call left open by a reset, at any common speed, then a PWRKEY pulse if it still doesn't answer, and a power cycle as the last resort; `LTE_PWRKEY=high` if the board inverts the pin, `none` if it starts by itself), moves it from 115200 to `LTE_BAUD` (921600), checks the SIM, sets the APN and waits up to 90 s for the network; then pppd dials `*99***1#`, and systemd dials again 10 s after the link drops. The default route over LTE has metric 700, so Wi-Fi stays first; public DNS servers are used only when nothing else gives any. pppd holds the only UART, so the signal in `/diagnostics` (`links: lte`) is the reading from the last dial, kept in `/run/vector/lte.json`; `journalctl -u vector-lte` shows the AT exchange and the PPP log. 921600 baud is about 90 kB/s: enough for control, telemetry and a small video stream, not for full video.

A USB A7670E (RNDIS / ECM) is a wired interface to Linux instead; `setup.sh` adds a NetworkManager profile that matches it by driver and puts it behind Wi-Fi the same way, and `LTE_AT=/dev/ttyUSB2` gives its signal (the AT port number can differ; `AT+CSQ` is plain 3GPP). Its APN and USB mode are set once with its own AT commands, see SIMCom's A76XX documents.

The helper's tests run against a simulated modem: `python3 -m pytest software/host`.

## GNSS and waypoints

Position is GNSS first: `robot_localization` runs two EKFs (leg odometry `odom/legs` from `gait_node` plus the IMU for `odom -> base_link`; the same plus GNSS through `navsat_transform` for `map -> odom`), and `waypoints.py` walks GPS points. Config in `vector_nav/config/localization.yaml`.

```sh
ros2 launch vector_bringup robot.launch.py hardware:=can gnss_port:=/dev/ttyAMA0 nav:=true
ros2 launch vector_bringup sim_gazebo.launch.py nav:=true                 # simulated GNSS, 0.5 m noise
ros2 run vector_nav waypoints.py send 44.42690,26.10280 44.42700,26.10260
ros2 topic echo /mission/status
ros2 run vector_nav waypoints.py cancel
```

The receiver is any NMEA module on UART0 (GPIO14 TX, GPIO15 RX, 3.3 V), 115200 baud (`gnss_baud`); `setup.sh` enables the UART and passes `/dev/ttyAMA0` into the container (`GNSS=` and `NAV=` in `/etc/vector.env`). A mission is refused until there is a fix, and the robot stops while the fix or the filtered position is stale. It only sends `cmd_vel` while a mission runs, so teleop still works otherwise; the Gazebo world's origin is 44.4268 N, 26.1025 E.

`obstacles.py` (also started by `nav.launch.py`) keeps what sticks out of the ground for 3 s in `odom`: where YOLO's objects meet the ground (the lowest mask pixel per column, projected from the camera pose on flat ground), the nose ToF zones and the six leg ToF rays more than 5 cm above the ground. It publishes `obstacles/grid` (OccupancyGrid, for Foxglove) and `obstacles/clearance` (free metres straight ahead, and the side with more room). The follower stops with less than 0.6 m free, and after 2 s steps sideways around it; without obstacle data it walks on GNSS alone.

`navsat_transform` needs an absolute heading from the IMU (0 = east). Gazebo's IMU has one; on the robot it comes from `imu_node.py` with the nose board's compass (below). Without the nose board the IMU's yaw is gyro only and `nav:=true` has no heading.

## SLAM and goals on the map

For indoors and near buildings: `slam:=true` next to `nav:=true` swaps GNSS and the compass for the lidar. `slam_toolbox` matches the scans against its map (`map -> odom`), `ekf_odom` stays, and `map_goal.py` walks to a point on the map. Config in `vector_nav/config/slam.yaml`.

```sh
ros2 launch vector_bringup robot.launch.py hardware:=can io_port:=/dev/ttyAMA2 imu:=true nav:=true slam:=true
ros2 launch vector_bringup sim_gazebo.launch.py world:=rooms nav:=true slam:=true rviz:=true   # two rooms and a door
ros2 run vector_nav map_goal.py send 4.8 -0.6 -90      # x, y in m from where it started, heading in deg (optional)
ros2 run vector_nav map_goal.py cancel
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: /tmp/rooms}"
```

A goal can also come from the 2D goal button in rviz or Foxglove (`goal_pose`). Every second it plans again with A* over `map` and `obstacles/grid`, so things only the camera or the ToF sensors see count too; it keeps the body centre 0.3 m from everything and may cross parts it hasn't seen yet. It stops while the lidar or the position is stale, ends when the robot sits down or is e-stopped, and gives up after 30 s without a way. Progress is on `mission/status`. On the robot: `NAV=true` and `SLAM=true` in `/etc/vector.env`.

In Gazebo (`test_gazebo_slam.py`) it walks 6.8 m into the other room, around a crate put in its way after it set off, and stops 0.11 m from the goal. The position is 4.5 cm off at the end; legs and gyro alone are 41 cm off. `slam_toolbox` takes about 2 % of a desktop core and 55 MB. The lidar sees 6 m and is weak in direct sun, so open ground stays with GNSS.

## Operator page demo

Everything the page shows, on the desktop with no hardware: the mock robot and gait, the link manager and the page, the carrier's IO MCU simulated on a pseudo-terminal (`sim_io.py`, speaking the real link protocol to the real `io_bridge`) and `imu_node` on simulated chips. Walking from the page moves the GNSS position (`gnss_scale` multiplies it, so the map shows it), the heading, the lidar's view of a 6 x 4 m yard and the battery current; ELRS link quality wanders, a LoRa "ping" arrives every 20 s, Beep and the LTE switch reach the simulated MCU. The nav stack runs too, so missions and Go home work, and switching the radio off (below) with the page closed walks the robot home. The calibration wizard talks to `sim_legs` on `vcan0` when that runs (the `sim` profile in Docker).

```sh
ros2 launch vector_bringup demo.launch.py gnss_scale:=20       # then http://localhost:8080
ros2 param set /sim_io radio false                              # also lidar, gnss, lora
ros2 param set /sim_io vbat 13.3                                # low battery
```

On the desktop there's no video; the page shows NO VIDEO until a stream answers.

The robot view draws the CAD model seen from above (`vector_description/config/silhouette.json`, written by `tools/cad_urdf.py` with the URDF, about 14 kB gzipped), moved by the real joint angles; without that file it falls back to lines. The 3D button on that card shows the CAD model in 3D instead (`robot3d.json`, the meshes simplified on a 2 mm grid: 87k triangles, about 460 kB gzipped, loaded with three.js only when opened); drag to look around, `?view=3d` opens the page in it. Without WebGL or the file it stays 2D.

On the Pi (or the robot) in Docker: `sudo DEMO=true software/host/setup.sh` (or `DEMO=true` in `/etc/vector.env` until the next setup) makes the robot container start the demo instead, `DEMO_GNSS_SCALE` sets the scale (default 20). `sudo systemctl restart vector-stack`, then `http://<pi>:8080`; with the vision profile the page also shows the camera with YOLO. `DEMO=false` and another restart go back to the robot.

## Carrier IO MCU and IMU

The STM32C092 next to the CM5 (`firmware/io-node`) carries the ELRS receiver, the lidar (Xiaomi LDS02RR, or an LD06/LD19 with `lidar_model:=ld19`), the MAX-M10S, the RFM95W and the battery / 5 V / NTC sensing, and talks to the CM5 on UART2 at 1 Mbaud. `io_bridge.py` turns that into `scan` (LaserScan, frame `lidar`), `gnss/nmea_sentence` (and through `nmea_topic_driver` the usual `gnss/fix`, `gnss/vel`), `io/crsf` for `elrs.py`, `lora/rx` / `lora/tx` and an `io: mcu` entry in `/diagnostics`. The MCU sends a LoRa position beacon every 30 s on its own (`beacon_s`, 0 = off), so a lost robot can be found with any SX127x receiver.

```sh
ros2 launch vector_bringup robot.launch.py hardware:=can io_port:=/dev/ttyAMA2 elrs_port:=io imu:=true nav:=true
ros2 service call /io/lte_power std_srvs/srv/SetBool "{data: true}"
ros2 param set /io_bridge lidar_rpm 0                      # LDS02RR motor off (300 = 5 scans/s); an LD06/LD19 always runs at 10 Hz
ros2 run vector_io io_flash.py io-node.bin                 # new IO firmware through the ROM bootloader
```

`imu_node.py` reads the LSM6DSV16X (0x6A) and the MMC5983MA (0x30) on I2C1 and publishes `imu` with the orientation in ENU, fused from gyro, accelerometer and compass, and `mag`. Keep the robot still for the first 2 s (gyro bias). `imu_axes` / `mag_axes` map each chip onto `base_link` and `declination_deg` (6 for Bucharest) turns magnetic north into true north. Calibrate the compass once it sits in the robot: `ros2 service call /imu/calibrate_mag std_srvs/srv/Trigger`, then turn the robot through every orientation for 30 s; the correction is kept in `~/.ros/state/compass.json` (`/var/lib/vector/state` on the host in Docker). The axes and the declination are in `vector_imu/config/imu.yaml`. On a CM5 `software/host/setup.sh` turns all of this on (`CARRIER=true`), with the carrier's CAN controller and the power board's shutdown lines.

## On the robot (Docker)

The robot runs the same packages in one image (no Gazebo or rviz), built natively on the Pi / CM5 in about 2.5 minutes:

```sh
docker build -f software/docker/Dockerfile -t vector .                        # from the repo root
docker build -f software/docker/Dockerfile --target build -t vector:build .   # with the tests
CAN_INTERFACE=can0 docker compose -f software/docker/compose.yaml up -d      # robot + foxglove_bridge
CAN_INTERFACE=vcan0 docker compose -f software/docker/compose.yaml --profile sim up -d   # with sim_legs
```

`.dockerignore` keeps the CAD meshes and the raw Fusion export out of the image: the robot has no rviz, and the operator page only needs `silhouette.json`. To update a Pi without git, copy the tree over from the desktop and build there:

```sh
rsync -a --exclude build/ --exclude install/ --exclude log/ --exclude meshes/ -R software firmware protocol docs .dockerignore pi@<pi>:vector/
```

Always run ROS containers with a normal open-files limit (`nofile: 65536`, set in `compose.yaml`). Docker's default is about 2^30, and LTTng, which every ROS 2 process loads through `tracetools`, allocates a bitmap sized by it: 128 MB per process, 1.4 GB for this stack.

Measured on a Pi 5 2 GB (`software/tools/`): the stack uses 481 MB system-wide, Docker itself 133 MB of that; SYNC runs at 5.00 ms with a worst gap of 8 ms idle and 15 ms with all four cores busy (the legs crouch after 100 ms); the control loop gets SCHED_FIFO 50.

To make a fresh Pi OS install start everything on its own, run once from the repo root:

```sh
sudo software/host/setup.sh                                  # real legs on can0, vision on; on a CM5 also the carrier's parts
sudo CAN=vcan0 PROFILES=sim,vision software/host/setup.sh    # bench, with sim_legs
```

It installs Docker (default nofile 65536, logs to journald) and adds `vector-can` (can0 at 1 Mbit/s or vcan0), `vector-camera` (rpicam-vid) and `vector-stack` (`docker compose up -d`), and arms the hardware watchdog at 15 s. Settings given to it are kept in `/etc/vector.setup`, so a rerun only needs what changes; it writes `/etc/vector.env` from them. From power-on on the Pi 5 (NVMe): Linux ready in 10.7 s, legs active at 13.3 s, first YOLO result at about 18 s.

### A card for the robot (CM5 on microSD)

```sh
software/image/make_card.sh vector.img --ssid Home --ssh-key ~/.ssh/pi5.pub      # an image file, flash it later
sudo software/image/make_card.sh /dev/sdX --ssid Home --ssh-key ~/.ssh/pi5.pub   # straight to a card
```

It takes the latest Raspberry Pi OS Lite (arm64, checked against its SHA-256), and puts in the boot partition a cloud-init `user-data` (hostname `vector`, user `pi` with only the SSH key, Wi-Fi or Ethernet) and this checkout's code as `vector.tar.gz` (the GitHub repo is private, so nothing is cloned; `VERSION` in it says which commit, and whether there were local changes). On first boot `firstboot.sh` runs `setup.sh`, builds the three images, exports the YOLO model and reboots into the running stack: about 20 minutes with internet, log in `/var/log/vector-firstboot.log`. `--can vcan0 --profiles sim,vision` makes a test box.

`setup.sh` also looks after the card: the journal stays in RAM (64 MB), swap only in zram, `fsck.repair=yes`. The root filesystem stays writable, since Docker's storage can't sit on an overlay root without a partition of its own; a clean halt through the power board is what keeps it intact.

## Camera and YOLO

The camera stays on the host, where libcamera is native, and hands raw frames to the vision container over a local socket; nothing is encoded twice. YOLO runs from ONNX with ONNX Runtime (`software/vision/yolo_onnx.py`), no PyTorch on the robot; PyTorch and Ultralytics live only in an export image, used once:

```sh
docker build -f software/vision/Dockerfile --target export -t vector-yolo-export .
SIZES="320 480" docker run --rm -e SIZES -v docker_models:/models vector-yolo-export    # yolo26n(-seg)-<size>.onnx
docker build -f software/vision/Dockerfile -t vector-vision .
docker compose -f software/docker/compose.yaml --profile vision up -d                    # YOLO + MediaMTX
YOLO_MODEL=yolo26n-480.onnx docker compose -f software/docker/compose.yaml --profile vision up -d
```

The Pi AI Camera runs the network itself. With `CAMERA_NET` in `/etc/vector.env` (an `.rpk`, or a name from `/usr/share/imx500-models`), the camera service runs `software/host/imx500_camera.py` instead of `rpicam-vid`: the same raw frames on port 9000, plus the sensor's detections per frame on UDP 9001, with each object's soft mask for segmentation networks. `yolo_node.py` uses those while they keep coming, and the ONNX model only when they stop.

The frame is a 2:1 band across the sensor's full width, 1920×960 (`CAMERA_WIDTH`/`CAMERA_HEIGHT`; the shape picks the band, centred): it fills a wide browser window or a phone on its side, at 66×36 degrees instead of 66×52. The network sees the same band. Both networks are YOLO11n at 640×320, detection and segmentation, the newest YOLO the IMX500 takes (YOLO26 doesn't export to it yet): 640 pixels across the full width, the same detail as 640×480 over the whole sensor, with a third less to compute. `software/vision/export_imx.sh` builds it on an x86 PC (with `PI=pi@<host>` it also packages and installs it). The Pi reads every output value through Python, about 30 ms per 216k values, so the segmentation export pools the mask prototypes 2× inside the network (32×40×80 instead of 32×80×160): with full prototypes the camera service needs a whole core and drops to 12 fps. INT8 calibration uses 200 COCO val2017 images; for the 640×480 version that scored box mAP50-95 0.308 and mask 0.239 on 500 others, against 0.395 and 0.327 for the float model, and calibrating on Ultralytics' coco128 gave box 0.304, so more images buy little.

The page's Boxes / Masks / Off switch (next to the detections) picks the camera's network: `boxes` is the YOLO11n detector at 640×320 (`CAMERA_NET`, the default; box mAP50-95 0.293 against 0.271 for the segmentation model at the same size, and half the Pi's CPU), `masks` YOLO11n-seg for outlines, `off` video only (`CAMERA_NETS` in `/etc/vector.env`). The choice survives restarts. Off and back to the same network take seconds; the other network has to be uploaded into the camera again, which keeps only one, 1.5–3 minutes on the busy Pi, with video meanwhile and "loading…" on the switch. The IMX500 takes inputs up to 640 wide: 768×384 and 960×480 exports fit its memory but never give a result.

The Pi doesn't draw on the video: `yolo_node` streams the camera's own frames to MediaMTX and publishes `~/overlay` (boxes, labels, ToF distances, masks as small PNGs), which the operator page gets as server-sent events and draws over its WebRTC video, held back `overlay_delay` ms (page parameter, default 150) to line up with it. Drawing on the Pi as well (`stream_overlay`, for VLC) costs a third of the frame rate at this size. Measured on the Pi 5 with the demo stack running:

| Network, frames, overlay | Results/s | Frame to result | CPU (camera, node, encoder) |
|---|---|---|---|
| YOLO11n 640×320 on the sensor, 1920×960, in the browser | 15 | 15 ms | 0.7 core |
| YOLO11n-seg 640×320 on the sensor, 1920×960, in the browser | 15 | 12 ms | 1.0 core |
| YOLO11n-seg 640×480 on the sensor, 1920×960, drawn on the Pi | 9.5 | 45 ms | |
| YOLO11n-seg 640×480 on the sensor, 1280×960, drawn on the Pi | 14 | 50 ms | 1.2 cores |
| YOLO26n-seg 320 on the CPU (ONNX), 1280×960, drawn on the Pi | 3.7 | 256 ms | over 2 cores |

The sensor takes 53 ms per frame for a 640×480 network, so the camera runs at 15 fps. A network takes 1–2 minutes to load onto the sensor the first time (several on a busy Pi), a few seconds after that. Whatever the source, `track.py` keeps the detections steady: a new object shows after two frames in a row (at once from 0.5), a missed one stays for three, boxes are smoothed and each track keeps its id (`Detection2D.id`).

`yolo_node.py` publishes `/yolo/detections` (vision_msgs), `/yolo/mask` (class id + 1 per pixel), `/yolo/overlay` and `/yolo/debug/compressed` (annotated, 2 Hz), and streams the video through MediaMTX:

- VLC: `rtsp://<robot>:8554/yolo`
- any browser: `http://<robot>:8889/yolo` (WebRTC), or the operator page with the overlay

On the Pi 5 2 GB, CPU only, with the control stack running alongside (SYNC never gaps more than 8 ms):

| Model | fps | frame to result | node memory |
|---|---|---|---|
| yolo26n-seg, 320 px | 12.2 | 112 ms | 147 MB |
| yolo26n-seg, 480 px | 5.2 | 225 ms | 182 MB |
| yolo26n, 320 px | 14.4 (camera-limited) | 86 ms | 136 MB |
| yolo26n, 480 px | 7.2 | 167 ms | 162 MB |

The stream is the camera's frame size, H.264 at `stream_kbps` (default 2500). The vertical angle the ToF fusion and the obstacle projection use comes from the frame's shape (66 degrees across, square pixels). `tools/calibrate_camera.py rtsp://<robot>:8554/yolo` measures the angle with a printed checkerboard; put it in `cam_hfov_deg` in `localization.yaml` and in `CAMERA_HFOV` (with a decimal point) for compose. The CPU fallback gets a 320 px copy of the frame.

With the nose board fitted, `tof_front` (`vector_tof`, started with `hardware:=can`) runs the VL53L8CX through ST's ULD on `/dev/i2c-1`: `nose/tof/points` (a point per zone) and `nose/tof/depth` (8x8 metres, NaN = nothing). `yolo_node` takes the zones behind each box, uses a low percentile so the object wins over the background, prints the distance on the stream and publishes `~/detections_3d`. The ULD sources, with the sensor's firmware, are downloaded at build time from ST's X-CUBE-TOF1 (BSD-3-Clause), pinned by hash. `tools/check_tof.py` finds which way round the zone grid is: it asks for a hand over the top half of the view, then the left half, and prints the `flip_x` and `flip_y` to set.

Ultralytics itself runs the same ONNX model at half the speed and needs 430 MB, most of it PyTorch. The YOLO26 weights are AGPL-3.0 (Ultralytics), fine for an open project.

## Checks

```sh
ros2 run vector_gait gait_report src/vector_description/config/legs.yaml --mass 3.38 --com-x -0.0086
colcon test --ctest-args -LE gazebo          # unit tests, kinematic sim, CAN loop (skips without vcan0)
                                             # also checks that the DBC, firmware, C++ and leg_config.py agree
colcon test --ctest-args -L gazebo           # headless Gazebo: flat walk, slope leveling, rough walk, GNSS, sensors, SLAM
colcon test-result --verbose
```

`gait_report` runs every gait offline and flags joint speeds over the servo limit, joints near their limits, low stability margin and static torques over half of stall. Rerun it whenever `legs.yaml` changes.

With the CAD legs (coxa 51 / femur 67.6 / tibia 118.6 mm), 3 kg and the stance in `legs.yaml` (reach 108 mm, hip 100 mm): standing takes 2.9 kg·cm on the femur; the static worst case is 7.4 kg·cm walking forward and 8.3 sideways (tripod), so the femur servos work at up to about 75% of stall. Walking steadily, every joint keeps at least 10° from its limits in every gait, the stability margin is at least 73 mm, and walking stays in range from about 95 to 130 mm hip height (hence `height_min` -0.005 in `gait.yaml`). Femur torque follows the reach: each 4 mm less saves about 0.4 kg·cm but costs tibia margin. On the first strides, with a low hip or a tilted body, a foot is lifted less than 35 mm where the leg would otherwise fold past a limit. Leveling tilts the body by up to 0.3 rad standing and 0.1 walking (`level_walk_max`). Wave runs at a 2 s period (`wave_period`) to stay under the servo speed; tripod and ripple keep 1 s. Sitting down (Sentinel) peaks at 7.8 kg·cm while the feet step out.

`tools/` holds bring-up scripts (python-can, cantools), the CAN flasher and the robot-side tests: `sync_jitter.py` (SYNC timing), `mem_report.py` (memory per process), `walk_test.py` (walk, turn, Sentinel and wake in a loop while watching the legs, run inside the robot container) and `soak.py` (a line a minute of memory, temperature, CPU, SYNC and YOLO rate).

## When the robot doesn't move

1. Leftovers from earlier runs. A closed terminal or a crashed launch can leave a Gazebo server or an old `gait_node` running; the next launch then talks to the old controller manager and the new robot gets no controllers. `sim_gazebo.launch.py` prints a warning if it finds an old Gazebo. Clean up with:
   ```sh
   pkill -f "gz sim"; pkill -f gait_node; pkill -f ros2_control_node; ros2 daemon stop
   ```
2. Controllers: `ros2 control list_controllers` should show `joint_state_broadcaster` and `leg_controller` as active.
3. Commands arrive: `ros2 topic echo /cmd_vel` while pressing keys, and `ros2 node list` should show one `/gait_node`. The teleop terminal needs keyboard focus.
4. After pulling changes to C++ code, rebuild (`colcon build --symlink-install`) and re-source `install/setup.zsh` in every terminal.
