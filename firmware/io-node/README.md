# IO node

STM32C092 on the CM5 carrier. Pins, the UART link, lidar, LoRa and flashing: [IO node](https://github.com/AndreiVladescu/Vector-UGV/wiki/IO-node) in the wiki.

```sh
cmake -S firmware/io-node -B build/io && cmake --build build/io && ctest --test-dir build/io
cmake -S firmware/io-node/stm32 -B build/io-stm32 && cmake --build build/io-stm32
```
