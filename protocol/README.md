# CAN protocol

`vector.dbc` defines every message on the leg bus. What the values, keys and states mean: [CAN protocol](https://github.com/AndreiVladescu/Vector-UGV/wiki/CAN-protocol) in the wiki.

```sh
cantools generate_c_source vector.dbc -o ../firmware/common/
candump can0 | cantools decode vector.dbc
```
