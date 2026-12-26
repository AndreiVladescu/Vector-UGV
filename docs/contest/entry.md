# V.E.C.T.O.R.: open-source hexapod with SLAM and modular boards

Theme: Robotics.

## Elevator pitch

V.E.C.T.O.R. is an open-source hexapod, using SLAM for autonomous walking and built with customizable modular extension boards.

## Description

V.E.C.T.O.R. is an open-source hexapod, using SLAM for autonomous walking and built with customizable modular extension boards. It has 18 servos with position feedback, a controller for each leg on a shared CAN bus, and a Raspberry Pi CM5 running ROS 2.

When stationary, the robot can rest on its belly with the servos unpowered. The camera, radio, GNSS and 4G link stay on, at an estimated 9–15 W, compared with 40–70 W for the servos alone when walking. This mode is called Sentinel Stance.

Standard hobby servos do not report their position and jump to the first command they receive. Each MG996R here has a wire added to its potentiometer, so its angle can be measured. The leg controller calibrates this signal, powers each servo up at its measured angle, and cuts power to the leg on overload, overheating or loss of communication.

## The boards

| Board | Qty | What it does |
|---|---|---|
| Side board, 4 layers | 2 | three leg controllers each: STM32C092, CAN, a 6 V 10 A buck, current and temperature sensing |
| Power board, 4 layers, 2 oz | 1 | 4S battery protection, USB-C PD charging at 60 W, soft power button, charge gauge |
| CM5 carrier, 4 layers, 100 × 70 mm | 1 | Raspberry Pi CM5, 5 V supply, CAN, two USB 3 Type-C ports, M.2, LoRa, IMU, and a controller for the radio link, lidar and GNSS |
| Nose board, 4 layers | 1 | 8 × 8 zone distance sensor, compass, camera mount |

All eight STM32s are the same part. One CAN bus at 1 Mbit/s runs from the front leg board through the carrier to the rear leg board and the power board, and all but the carrier's controller take firmware updates over it.

## Safety

- If the main computer stops responding for 100 ms, the legs lower the body slowly and switch off 2 s later.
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
