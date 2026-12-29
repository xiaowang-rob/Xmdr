#ifndef XDR_H7_EXAMPLE_H
#define XDR_H7_EXAMPLE_H
#ifdef XDR_H7_MOCK
typedef struct MockCan FDCAN_HandleTypeDef;
#else
#include "stm32h7xx_hal.h"
#endif
#include "xdr_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Example only. This instance owns the FDCAN peripheral and FIFO0. */
typedef struct {
    FDCAN_HandleTypeDef *can;
    uint32_t pending;
} xdr_h7_bus_t;

bool xdr_h7_init(xdr_h7_bus_t *bus, FDCAN_HandleTypeDef *can, uint8_t node);
bool xdr_h7_send(xdr_h7_bus_t *bus, const xdr_can_frame_t *frame);
/* 1 = received, 0 = empty or ignored, -1 = controller error */
int xdr_h7_receive(xdr_h7_bus_t *bus, xdr_can_frame_t *frame);

typedef enum {
    H7_OFF, H7_CHECK, H7_PROBE, H7_ARM, H7_SWITCH, H7_RUN, H7_STOPPING, H7_TRIP
} xdr_h7_state_t;
typedef struct {
    xdr_h7_bus_t bus;
    xdr_command_t cmd;
    xdr_h7_state_t state;
    bool failed, released, confirmed, target_sent;
    uint32_t feedback_ms, target_ms, sent_ms;
    float origin_rad, max_delta_rad;
    xdr_feedback_t feedback;
} xdr_h7_demo_t;

bool xdr_demo_init(xdr_h7_demo_t *d, FDCAN_HandleTypeDef *can, uint8_t node, float max_delta_rad);
void xdr_demo_tick(xdr_h7_demo_t *d, uint32_t now, bool start_edge, bool stop,
                   const xdr_command_t *fresh);
#ifdef __cplusplus
}
#endif
#endif
