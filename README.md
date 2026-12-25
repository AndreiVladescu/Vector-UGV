![V.E.C.T.O.R.](docs/img/banner.png)

# V.E.C.T.O.R.

A hexapod that walks somewhere, lies down and keeps watch. It lowers its body to the ground, switches all 18 servos off and stays there as a low-power sensor station with a camera, lidar, GNSS, radio and a 4G link. To move on, it reads where every joint really is and starts each servo there, so it stands up without a jerk.

Built for the [PCBWay 9th Project Design Contest](https://www.pcbway.com/activity/9th-project-design-contest.html).

![The robot from the front](docs/img/view-front.png)

| | |
|---|---|
| Legs | 6 legs, 18 MG996R servos, each with its potentiometer wired out for position feedback |
| Size | 183 mm to the top of the lidar, 58 mm under the belly |
| Weight | about 3.4 kg (from the CAD) |
| Battery | 4S 5000 mAh LiPo, charged over USB-C at 60 W |
| Runtime | 40–70 min walking, 4–6.5 h keeping watch (estimated) |
| Speed | up to 120 mm/s (calculated) |
| Sensors | AI camera, lidar, 8 × 8 zone distance sensor in the nose, one distance sensor per leg, IMU, compass, GNSS |
| Links | Wi-Fi, 4G, ExpressLRS, LoRa |

## Inside

| Printed parts | Electronics |
|---|---|
| ![Printed parts, pulled apart](docs/img/robot-mechanical.png) | ![Boards, battery and lidar in the body](docs/img/view-electronics.png) |
| **Wiring** | **Modules** |
| ![Cables and their ties](docs/img/view-wiring.png) | ![Pluto+ on the robot, dome camera and HackRF beside it](docs/img/view-modules.png) |

In the electronics picture the side boards are green, the carrier blue, the power board red, the nose board yellow, the battery orange and the lidar teal.

Four board designs, five boards per robot, KiCad projects in `hardware/`:

| Board | Qty | What it does |
|---|---|---|
| Side board | 2 | three leg controllers each: STM32C092, CAN, a 6 V 10 A buck, current and temperature sensing |
| Power board | 1 | 4S battery protection, USB-C charging, soft power button, charge gauge |
| CM5 carrier | 1 | Raspberry Pi CM5, CAN, two USB 3 Type-C ports, M.2, LoRa, IMU, controller for the radio link, lidar and GNSS |
| Nose board | 1 | front distance sensor, compass, camera mount |

| | |
|---|---|
| ![Side board](docs/img/board-side.png) | ![Power board](docs/img/board-power.png) |
| ![CM5 carrier](docs/img/board-carrier.png) | ![Nose board](docs/img/board-nose.png) |

One CAN bus at 1 Mbit/s connects the eight controllers. If the main computer goes quiet for 100 ms, the legs lower the body and switch off by themselves.

## Body

![The robot from behind](docs/img/robot-back.png)

The boards sit in one layer: the side boards in the hull, the carrier and the power board under the cover. The lidar stands on the cover, and the battery lies behind it in a vented case and slides out to the side after two screws. The charging port and the power button are in the back wall.

Everything is printed in PETG, with TPU feet: 2 mm walls where there is load, at least 1 mm elsewhere. M3 screws bite into 3.1 mm holes in the light parts, and the loaded joints have captive nuts.

A module mount on four hex standoffs fits over the lidar. There are plates for a Pluto+ SDR, a HackRF One and a small dome camera.

## Software

ROS 2 Jazzy in Docker on the robot: gaits that keep every joint inside its limits, outdoor navigation on GNSS and compass, lidar SLAM indoors and near buildings, obstacle maps from camera, lidar and distance sensors, and a web page to drive it from a phone. The camera runs YOLO11n on its own sensor. The leg, power and IO controllers have their own C firmware with a CAN bootloader.

## Status

- Tested on development boards: leg, power and IO firmware, the CAN bus at full load (638,000 frames, no errors), the camera and the control loop on a Raspberry Pi 5.
- Tested in simulation: walking, slopes, rough ground, GNSS navigation, SLAM through two rooms (6.8 m walked, 4.5 cm position error).
- Not built yet: the boards are designed but not ordered, and the body is still to be printed. `docs/todo.md` has what's left.

## Repository

- `docs/`: spec, connector pinouts, power budget, servo names and calibration. Start with `docs/spec.md`.
- `hardware/`: one KiCad project per board, shared library in `lib/`, cable and parts list
- `mechanical/`: print files (STL) and STEP for the cover, battery case, lidar case, nose and module mounts
- `firmware/`: STM32C092 code for the leg, power and IO nodes, CAN bootloader
- `software/`: CM5 / Pi 5 side: ROS 2 workspace, tools, Docker
- `protocol/vector.dbc`: CAN message definitions, used by firmware and host
- `test-tools/`: bench sketches, e.g. `servo_test` (Arduino Uno, set a servo angle over serial and read the pot)

## Try it without hardware

Everything below runs on a PC with Ubuntu 24.04 or Linux Mint 22 and ROS 2 Jazzy (install commands in [`software/README.md`](software/README.md#desktop-setup-mint-223--ubuntu-2404)). The leg nodes run their real firmware logic against simulated servos on a virtual CAN bus.

```sh
cd software/ros2_ws
source /opt/ros/jazzy/setup.zsh                 # or setup.bash
colcon build --symlink-install && source install/setup.zsh

# virtual CAN bus (again after every reboot)
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0

ros2 run vector_hw sim_legs vcan0 --calibrated --limits -45.8,45.8,-80.2,80.2,-149,17  # terminal 1: six legs
ros2 launch vector_bringup robot.launch.py hardware:=can can_interface:=vcan0   # terminal 2: robot + rviz
ros2 run teleop_twist_keyboard teleop_twist_keyboard                           # terminal 3: drive (i, j, l, J, L, t, b, k)
candump vcan0 | cantools decode ../../protocol/vector.dbc                      # optional: watch the bus
```

Each new terminal needs the two `source` lines. Stop `sim_legs` while the robot runs and the hardware drops out after 100 ms, the same as it would with a dead leg. Without `--calibrated` the legs start like fresh boards; `leg_config.py` calibrates them (see `software/README.md`).

Without CAN: `robot.launch.py` alone (mock joints), or `sim_gazebo.launch.py world:=rough level:=true` for physics.
