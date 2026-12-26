# Firmware

- `common/`: CAN frames and the bootloader protocol
- `stm32c0/`: shared by every node: clocks, FDCAN, bootloader, linker scripts, `flash_swd.sh`
- `leg-node/`, `power-node/`, `io-node/`: logic in `src/`, tested on the PC, and a thin `stm32/` layer for the chip

In the wiki: [Firmware](https://github.com/AndreiVladescu/Vector-UGV/wiki/Firmware), [Leg node](https://github.com/AndreiVladescu/Vector-UGV/wiki/Leg-node), [Power node](https://github.com/AndreiVladescu/Vector-UGV/wiki/Power-node), [IO node](https://github.com/AndreiVladescu/Vector-UGV/wiki/IO-node), [CAN protocol](https://github.com/AndreiVladescu/Vector-UGV/wiki/CAN-protocol).
