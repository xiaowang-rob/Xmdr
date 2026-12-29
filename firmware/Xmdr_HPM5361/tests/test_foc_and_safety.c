#include "app/app_control_loop.h"
#include "board/xdr_s_v2_board_cfg.h"
#include "board/xdr_s_v2_pinmap.h"
#include "bsp/bsp_encoder.h"
#include "control/foc_core.h"
#include "control/joint_compliance.h"
#include "protocol/xmdr_canfd_proto.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Keep checks enabled in Release too. */
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(EXIT_FAILURE); \
} } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 1e-5f)

static void test_board(void)
{
    unsigned count = 0;
    for (unsigned pin = 1; pin <= 48; ++pin) count += xdr_is_gpio_pin(pin);
    CHECK(count == 29 && !xdr_is_gpio_pin(13));
    CHECK(XDR_PIN_LIN2 == XDR_PAD_PA09 && XDR_PIN_OCP_FAULT_N == 39);
    NEAR(XDR_SENSE_V_PER_A, 0.025f);
    CHECK(fabsf((1.65f - 3.3f * 1.5f / 6.3f) / XDR_SENSE_V_PER_A - XDR_HW_OCP_A) < 0.01f);
    NEAR(XDR_BUS_FULL_V * XDR_BUS_ADC_RATIO, 1.131232f);
    encoder_pads_t pads;
    CHECK(bsp_encoder_plan(ENCODER_SPI, &pads));
    CHECK(pads.spi2 && pads.miso_pullup && !pads.analog_pb12_pb13);
    CHECK(bsp_encoder_plan(ENCODER_SINCOS, &pads));
    CHECK(!pads.spi2 && !pads.miso_pullup && pads.analog_pb12_pb13);
}

static void test_math(void)
{
    NEAR(foc_limit(-31, 30), -30);
    NEAR(foc_limit(NAN, 30), 0);
    foc_ab_t ab = foc_clarke_uw(2, -1);
    NEAR(ab.alpha, 2);
    NEAR(ab.beta, 0);
    foc_ab_t restored = foc_inverse_park(foc_park(ab, 0.7f), 0.7f);
    NEAR(restored.alpha, ab.alpha);
    NEAR(restored.beta, ab.beta);
    foc_pi_t pi = {1, 10, 0};
    NEAR(foc_pi_step(&pi, 20, 0.1f, 0, 10), 10);
    NEAR(pi.integral, 0);
    NEAR(foc_pi_step(&pi, -1, 0.1f, 0, 10), -2);
    foc_duty_t duty;
    CHECK(!foc_svpwm(ab, 0, &duty));
    CHECK(foc_svpwm(ab, 24, &duty));
    NEAR(duty.u, 0.5625f);
    CHECK(foc_svpwm(ab, 1, &duty));
    NEAR(duty.u, 1);
    NEAR(duty.w, 0);
    joint_target_t target = {1, 0, 10, 2, 1};
    NEAR(joint_torque(target, 0, 1, 10), 9);
    NEAR(joint_torque(target, 0, 1, 3), 3);
}

static safety_inputs_t good(void)
{
    return (safety_inputs_t){
        .bus_v = 25.2f, .temp_c = 25, .samples_ok = true, .observer_ok = true,
        .encoder_ok = true, .command_fresh = true, .arm = true
    };
}

static void test_safety(void)
{
    safety_fsm_t f = {0};
    safety_inputs_t in = good();
    CHECK(!safety_step(&f, in) && f.state == SAFE_IDLE); /* held high at boot */
    in.arm = false;
    CHECK(!safety_step(&f, in));
    in.arm = true;
    CHECK(safety_step(&f, in));
    in.hw_ocp = true;
    CHECK(!safety_step(&f, in) && f.faults == FAULT_OCP);
    in.hw_ocp = false;
    in.clear = true;
    CHECK(!safety_step(&f, in) && f.state == SAFE_LATCHED);
    in.arm = false;
    CHECK(!safety_step(&f, in) && f.state == SAFE_IDLE && !f.faults);
    in = good();
    CHECK(safety_step(&f, in));
    in.encoder_ok = false;
    CHECK(!safety_step(&f, in) && f.state == SAFE_DEGRADED);
    in.encoder_ok = true;
    for (unsigned i = 0; i < XDR_DEGRADED_TICKS; ++i) CHECK(!safety_step(&f, in));
    CHECK(f.state == SAFE_LATCHED && f.faults == FAULT_OBSERVER);
    in.bus_v = XDR_OV_TRIP_V;
    in.temp_c = XDR_OT_TRIP_C;
    in.command_fresh = false;
    in.stalled = true;
    CHECK(!safety_step(&f, in));
    CHECK(f.faults == (FAULT_OV | FAULT_OT | FAULT_STALL | FAULT_COMMS | FAULT_OBSERVER));
    f = (safety_fsm_t){0};
    in = good();
    in.bus_v = 17;
    CHECK(!safety_step(&f, in) && f.faults == FAULT_UV);
    in.bus_v = NAN;
    CHECK(!safety_step(&f, in) && (f.faults & FAULT_SAMPLE));
}

static void test_replay(void)
{
    app_loop_t loop = {0};
    observer_inputs_t a = {.encoder = {3.13f, true}};
    safety_inputs_t idle = good();
    idle.arm = false;
    app_control_step(&loop, idle, a, 1, 0);
    for (int i = 1; i < 40; ++i) app_control_step(&loop, good(), a, 1, 0);
    CHECK(loop.fast_ticks == 40 && loop.slow_ticks == 2 && loop.safety.state == SAFE_RUN);
    a.encoder.qualified = false;
    a.high_speed = true;
    a.smo = (angle_sample_t){-3.13f, true};
    app_control_step(&loop, good(), a, 1, 0);
    CHECK(loop.observer.source == OBS_SMO && loop.safety.state == SAFE_DEGRADED);
    NEAR(loop.observer.rad, 3.13f);
    a.high_speed = false;
    a.hfi = (angle_sample_t){1.0f, true}; /* excessive handoff residual */
    app_control_step(&loop, good(), a, 1, 0);
    CHECK(loop.safety.state == SAFE_LATCHED && loop.safety.faults == FAULT_OBSERVER);
}

static void test_fd(void)
{
    fd_frame_t f;
    fd_sync_t s = {3, 0x1234, UINT64_C(0x1122334455667788), 0}, sync;
    /* Independently calculated with Python binascii.crc_hqx, init 0xffff. */
    const uint8_t golden[] = {1,3,0x34,0x12,0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11,0,0,0xb4,0x66};
    CHECK(fd_pack_sync(&f, &s) && !memcmp(golden, f.data, sizeof golden));
    CHECK(fd_unpack_sync(&f, &sync) && sync.master_us == s.master_us);
    fd_command_t c = {.mode = FD_IMPEDANCE, .session = 3, .mask = 3, .seq = 0,
                      .apply_us = UINT32_MAX - 1, .ttl_us = 10,
                      .axis = {{INT32_MIN, -22, 42, 1, INT16_MIN, 0}, {17, 33, 55, 12, -3, 0}}};
    fd_command_t cmd;
    CHECK(fd_pack_command(&f, &c) && f.len == 48 && fd_unpack_command(&f, &cmd));
    CHECK(cmd.axis[0].q_urad == INT32_MIN && cmd.axis[0].ff_mnm == INT16_MIN);
    CHECK(cmd.axis[1].ff_mnm == -3 && cmd.axis[1].kp_centi == 55);
    CHECK(fd_command_due(&cmd, 2, 3, 65535, 0));
    CHECK(!fd_command_due(&cmd, 2, 3, 0, 0)); /* duplicate */
    CHECK(!fd_command_due(&cmd, 2, 3, 65535, 8)); /* expired */
    CHECK(!fd_command_due(&cmd, 2, 3, 65535, UINT32_MAX - 2));
    CHECK(!fd_command_due(&cmd, 2, 4, 65535, 0));
    f.data[9] ^= 1;
    CHECK(!fd_unpack_command(&f, &cmd));
    f.len = 255;
    CHECK(!fd_unpack_command(&f, &cmd));
    fd_status_t tx = {9, SAFE_IDLE, 1234, -876, 7, -30000, 25200, -23}, rx;
    CHECK(fd_pack_status(&f, 1, &tx) && !fd_unpack_status(&f, 2, &rx));
    CHECK(fd_unpack_status(&f, 1, &rx) && rx.iq_ma == -30000 && rx.temp_deci_c == -23);
    f.id = FD_STATUS_BASE + 2;
    CHECK(!fd_unpack_status(&f, 2, &rx)); /* ID included in CRC */
    fd_fault_t event = {1, FAULT_OCP | FAULT_OV, 4, 250, 300}, fault;
    CHECK(fd_pack_fault(&f, 2, &event) && fd_unpack_fault(&f, 2, &fault));
    CHECK(fault.faults == event.faults && fault.snapshot == 300);
}

int main(void)
{
    test_board();
    test_math();
    test_safety();
    test_replay();
    test_fd();
    puts("PASS board, FOC, safety, replay, FD v1");
    return 0;
}
