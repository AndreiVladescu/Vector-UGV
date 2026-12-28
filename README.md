![V.E.C.T.O.R.](docs/img/banner.png)

# V.E.C.T.O.R.

V.E.C.T.O.R. is an open-source hexapod, using SLAM for autonomous walking and built with customizable modular extension boards. Built for the [PCBWay 9th Project Design Contest](https://www.pcbway.com/activity/9th-project-design-contest.html).

![The robot from the front](docs/img/view-front.png)

**Everything about it is in the [wiki](https://github.com/AndreiVladescu/Vector-UGV/wiki).**

| | |
|---|---|
| The build, in photos | [Build log](https://github.com/AndreiVladescu/Vector-UGV/wiki/Build-log) |
| Electronics | [Boards](https://github.com/AndreiVladescu/Vector-UGV/wiki/Boards), [Connectors](https://github.com/AndreiVladescu/Vector-UGV/wiki/Connectors), [Power](https://github.com/AndreiVladescu/Vector-UGV/wiki/Power) |
| Building one | [Cables and parts](https://github.com/AndreiVladescu/Vector-UGV/wiki/Cables-and-parts), [Servos](https://github.com/AndreiVladescu/Vector-UGV/wiki/Servos), [Mechanical](https://github.com/AndreiVladescu/Vector-UGV/wiki/Mechanical), [Assembly](https://github.com/AndreiVladescu/Vector-UGV/wiki/Assembly) |
| Run it on a PC, without a robot | [Simulation](https://github.com/AndreiVladescu/Vector-UGV/wiki/Simulation) |
| Firmware and software | [Firmware](https://github.com/AndreiVladescu/Vector-UGV/wiki/Firmware), [Software](https://github.com/AndreiVladescu/Vector-UGV/wiki/Software) |
| What's left | [To do](https://github.com/AndreiVladescu/Vector-UGV/wiki/To-do) |

The boards are designed but not ordered yet, and the body is still to be printed.

## Repository

- `hardware/`: one KiCad project per board, with Gerbers, BOM and centroid files
- `mechanical/`: print files (3MF plates, STL) and STEP
- `firmware/`: STM32C092 code for the leg, power and IO nodes, CAN bootloader
- `software/`: ROS 2 workspace, Docker, camera and tools for the Raspberry Pi CM5 / Pi 5
- `protocol/`: CAN message definitions
- `test-tools/`: bench sketches

Licence: CERN-OHL-P-2.0.
