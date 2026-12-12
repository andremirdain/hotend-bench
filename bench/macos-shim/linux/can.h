// macOS stand-in for Linux <linux/can.h>: only the frame layout is needed to
// compile Klipper's serial code (CAN bus itself is not used on this bench).
#ifndef BENCH_SHIM_CAN_H
#define BENCH_SHIM_CAN_H
#include <stdint.h>
struct can_frame {
    uint32_t can_id;
    uint8_t can_dlc;
    uint8_t __pad;
    uint8_t __res0;
    uint8_t __res1;
    uint8_t data[8] __attribute__((aligned(8)));
};
#endif
