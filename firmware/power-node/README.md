# Power node

STM32C092 on the power board. States, protections and pins: [Power node](https://github.com/AndreiVladescu/Vector-UGV/wiki/Power-node) in the wiki.

```sh
cmake -S firmware/power-node -B build/power-host && cmake --build build/power-host && build/power-host/test_power
cmake -S firmware/power-node/stm32 -B build/power-stm32 && cmake --build build/power-stm32
```
