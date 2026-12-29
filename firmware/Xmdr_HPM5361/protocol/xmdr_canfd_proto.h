#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "control/safety_fsm.h" /* FAULT_* wire bits */

enum {
    FD_VERSION = 1, FD_SYNC_ID = 0x080, FD_COMMAND_ID = 0x100,
    FD_STATUS_BASE = 0x180, FD_FAULT_BASE = 0x040,
    FD_STOP = 0, FD_IMPEDANCE = 1
};
/* Standard 11-bit, FD+BRS only. len is bytes, not a DLC code. */
typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[64];
} fd_frame_t;
typedef struct {
    uint8_t session;
    uint16_t seq;
    uint64_t master_us;
    uint16_t flags;
} fd_sync_t;
typedef struct {
    int32_t q_urad, dq_mrad_s;
    uint16_t kp_centi, kd_milli;
    int16_t ff_mnm;
    uint16_t flags;
} fd_axis_t;
typedef struct {
    uint8_t mode, session, mask;
    uint16_t seq, ttl_us;
    uint32_t apply_us;
    fd_axis_t axis[2];
} fd_command_t;
typedef struct {
    uint16_t seq, state;
    uint32_t applied_us;
    int32_t q_urad, dq_mrad_s;
    int16_t iq_ma;
    uint16_t bus_mv;
    int16_t temp_deci_c;
} fd_status_t;
typedef struct {
    uint16_t source, faults, seq;
    uint32_t local_us, snapshot;
} fd_fault_t;

bool fd_pack_sync(fd_frame_t *f, const fd_sync_t *s);
bool fd_unpack_sync(const fd_frame_t *f, fd_sync_t *s);
bool fd_pack_command(fd_frame_t *f, const fd_command_t *c);
bool fd_unpack_command(const fd_frame_t *f, fd_command_t *c);
bool fd_pack_status(fd_frame_t *f, unsigned axis, const fd_status_t *s);
bool fd_unpack_status(const fd_frame_t *f, unsigned axis, fd_status_t *s);
bool fd_pack_fault(fd_frame_t *f, unsigned axis, const fd_fault_t *e);
bool fd_unpack_fault(const fd_frame_t *f, unsigned axis, fd_fault_t *e);
/* Check at scheduled application time, after validating clock lock. */
bool fd_command_due(const fd_command_t *c, unsigned axis, uint8_t session,
                    uint16_t previous_seq, uint32_t now_us);
