# Leg node

One STM32C092 per leg. Pins, behaviour, calibration, bootloader and bring-up: [Leg node](https://github.com/AndreiVladescu/Vector-UGV/wiki/Leg-node) in the wiki.

```sh
cmake -S firmware/leg-node -B build/leg-node && cmake --build build/leg-node && build/leg-node/test_leg
cmake -S firmware/leg-node/stm32 -B build/leg-stm32 -DBOARD=side && cmake --build build/leg-stm32
```
