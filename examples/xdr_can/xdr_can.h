#ifndef XDR_CAN_H
#define XDR_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Classic CAN, standard data frames. len is a byte count, not a HAL DLC. */
typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} xdr_can_frame_t;

typedef enum {
    XDR_MODE_NONE, XDR_MODE_POSITION, XDR_MODE_VELOCITY, XDR_MODE_CURRENT,
    XDR_MODE_TORQUE, XDR_MODE_MIT, XDR_MODE_OPEN_ANGLE, XDR_MODE_OPEN_SPEED
} xdr_mode_t;

typedef enum {
    XDR_ENABLE, XDR_TARGET, XDR_RELEASE, XDR_QUERY, XDR_READ_PARAM, XDR_READ_DATA
} xdr_action_t;

typedef struct {
    uint8_t node;
    xdr_mode_t mode;
    float position_rad, velocity_rad_s, current_a, torque_nm;
    float kp, kd;         /* MIT enable only */
    float duty_percent;   /* open loop uses electrical angle or speed */
    uint8_t index;        /* parameter or observation index */
} xdr_command_t;

typedef enum { XDR_ACK, XDR_NACK, XDR_STATUS, XDR_VALUE } xdr_reply_t;

typedef struct {
    uint8_t node, code;    /* raw command code from the arbitration ID */
    xdr_reply_t kind;
    float position_rad, velocity_rad_s, iq_a;
    bool position_valid, velocity_valid, iq_valid;
    uint8_t fault;
    uint8_t index, size, value[4]; /* little endian, index only for parameters */
} xdr_feedback_t;

/* One action produces one standard CAN data frame. Never send on failure. */
bool xdr_can_pack(xdr_can_frame_t *out, const xdr_command_t *cmd, xdr_action_t action);
/* Automatically identify node, command and payload. No outstanding-request state. */
bool xdr_can_unpack(xdr_feedback_t *out, const xdr_can_frame_t *rx);
/* Check the reply against the action and command used to send the request. */
bool xdr_can_matches(const xdr_feedback_t *rx, const xdr_command_t *cmd, xdr_action_t action);

#ifdef __cplusplus
}
#endif
#endif
