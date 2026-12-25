#ifndef LEG_ID_H
#define LEG_ID_H

#include <stdint.h>

/* Node ID from the ID jumpers, rear << 2 | position (see stm32/board.c). Position 1, 2, 3 is cell
   A, B, C. The same PCB sits across the hull twice, facing the same way: on the front board A, B, C
   serve R1, R2, L1, on the rear one L2, R3, L3, each cell the leg nearest to it. L1-L3 = nodes 1-3,
   R1-R3 = 4-6 (legs.yaml). 0: position not set. */
static inline uint8_t leg_node_from_straps(uint8_t straps)
{
    static const uint8_t node[8] = {0, 4, 5, 1, 0, 2, 6, 3};
    return node[straps & 7];
}

#endif
