# V.E.C.T.O.R.: a six-legged robot that walks out, lies down and keeps watch

Theme: Robotics.

## Elevator pitch

V.E.C.T.O.R. is an open-source hexapod that maps its surroundings with lidar SLAM, walks through them on its own, and is built on custom PCBs with swappable modules on top.

## Description

V.E.C.T.O.R. is an open 18-servo walking robot, built as a research platform for outdoor work. It walks to a spot, lowers its body to the ground and switches its legs off completely. From then on it is a sensor station with a camera, radio, GNSS and a 4G link, using an estimated 9–15 W instead of the 40–70 W of walking. When it has to move, it reads where every joint really is and starts each servo there, so it stands up without a jerk.

Hobby servos can't normally do that: they don't tell anyone their position and jump to the first command they get. Each MG996R here has one extra wire on its own potentiometer. A small controller per leg calibrates that signal, checks at every wake-up that each servo follows, and cuts the leg's power on overload, heat or a lost link.

## The boards

| Board | Qty | What it does |
|---|---|---|
| Side board, 4 layers | 2 | three leg controllers each: STM32C092, CAN, a 6 V 10 A buck, current and temperature sensing |
| Power board, 4 layers, 2 oz | 1 | 4S battery protection, USB-C PD charging at 60 W, soft power button, charge gauge |
| CM5 carrier, 4 layers, 100 × 70 mm | 1 | Raspberry Pi CM5, 5 V supply, CAN, two USB 3 Type-C ports, M.2, LoRa, IMU, and a controller for the radio link, lidar and GNSS |
| Nose board, 4 layers | 1 | 8 × 8 zone distance sensor, compass, camera mount |

All eight STM32s are the same part. One CAN bus at 1 Mbit/s runs from the front leg board through the carrier to the rear leg board and the power board, and all but the carrier's controller take firmware updates over it.

## Safety

- When the main computer goes quiet for 100 ms, the legs lower the body slowly and switch off 2 s later.
- The e-stop works from the radio, the operator page and ROS.
- Every leg has its own fuse, buck and controller, so one bad servo doesn't take the others down.
- The pack is off at the FETs when the robot is off (about 1 µA), and plugging it in doesn't spark.

## Software

ROS 2 Jazzy in Docker: gaits that keep every joint inside its limits on slopes, outdoor navigation on GNSS and compass, lidar SLAM indoors and near buildings, obstacle maps from camera, lidar and distance sensors, and a web page to drive it from a phone. The camera runs the detection network (YOLO11n) on its own sensor at 15 results a second. The links fail over from Wi-Fi to 4G, with ExpressLRS for direct control.

## Measured

| | |
|---|---|
| Leg controller answers a control tick | 0.5 ms, 99 % within 1 ms |
| E-stop flag on CAN to servo power off | 18 ms |
| Loop hangs | hardware watchdog restarts the controller, the leg stays off |
| CAN soak at the robot's full load | 638,000 frames, no errors |
| Control loop on a Raspberry Pi 5, every 5 ms | worst gap 8 ms idle, 15 ms with all cores busy |
| SLAM through two rooms, 6.8 m walked | position 4.5 cm off; 41 cm with legs and gyro alone |

The SLAM figure is from the simulator. The leg figures come from the real firmware on an STM32C092 board with simulated servos.

## Try it

The whole stack runs on a PC without the robot: the leg controllers' real firmware logic drives simulated servos on a virtual CAN bus. The commands are in the README. Schematics, layouts, bills of material, firmware, software and CAD are all in the repository.
