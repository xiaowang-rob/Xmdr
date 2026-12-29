#include "app/app_control_loop.h"
#include "board/xdr_s_v2_board_cfg.h"
#include "bsp/bsp_canfd.h"
#include "bsp/bsp_clock.h"
#include "bsp/bsp_encoder.h"
#include "bsp/bsp_fault_io.h"
#include "bsp/bsp_pwm_adc.h"
#include "bsp/bsp_uart_debug.h"
#include "control/foc_core.h"
#include <math.h>

static app_loop_t live;
static struct {
    fd_sync_t sync;
    fd_command_t preview;
    uint32_t rejected;
    bool report_pending;
} rx; /* Background only. No direct path to PWM. */

bool app_init(void)
{
    live = (app_loop_t){0};
    if (!bsp_clock_init()) return false;
    bsp_pwm_inhibit();
    return bsp_fault_io_init() && bsp_pwm_adc_init() && bsp_encoder_init(ENCODER_SPI)
        && bsp_canfd_init() && bsp_uart_debug_init();
}

static void slow_step_1khz(app_loop_t *loop)
{
    ++loop->slow_ticks;
    /* TODO: joint feedback -> joint_torque -> calibrated Kt, slew, RMS
     * and thermal limits. Never infer multi-turn position from SMO/HFI. */
}

void app_control_step(app_loop_t *loop, safety_inputs_t health,
                      observer_inputs_t angles, float iu_a, float iw_a)
{
    ++loop->fast_ticks;
    health.samples_ok = health.samples_ok && isfinite(iu_a) && isfinite(iw_a);
    health.observer_ok = observer_select(&loop->observer, angles, 0.2f, 0.005f);
    health.encoder_ok = health.observer_ok && loop->observer.source == OBS_ENCODER;
    bool permitted = safety_step(&loop->safety, health);
    loop->measured_a = (foc_dq_t){0};
    if (permitted) {
        loop->measured_a = foc_park(foc_clarke_uw(iu_a, iw_a), loop->observer.rad);
        /* TODO: PI + decoupling -> vector limit -> SVPWM shadow.
         * Dead time, minimum pulse and scaled current limits are not validated. */
    }
    if (++loop->divider == XDR_PWM_HZ / XDR_SLOW_HZ) {
        loop->divider = 0;
        slow_step_1khz(loop);
    }
}

void app_fast_isr(void)
{
    bsp_sample_t raw = {0};
    bool ocp = bsp_fault_active();
    if (ocp) bsp_pwm_inhibit();
    bool fresh = bsp_adc_read(&raw) && raw.fresh;
    safety_inputs_t health = {
        .hw_ocp = ocp, .samples_ok = fresh, .bus_v = raw.bus_v, .temp_c = raw.temp_c,
        .arm = false, .command_fresh = false
    };
    observer_inputs_t angles = {.encoder = bsp_encoder_read()};
    app_control_step(&live, health, angles, raw.iu_a, raw.iw_a);
    bsp_pwm_inhibit(); /* Skeleton never arms, even with a valid frame. */
}

void app_comm_task(void)
{
    fd_frame_t f;
    if (!bsp_canfd_receive(&f)) return;
    /* Decode at most one frame per poll. Add synchronized clock, TTL, range
     * checks and atomic handoff before accepting any motion command. */
    if (fd_unpack_sync(&f, &rx.sync) || fd_unpack_command(&f, &rx.preview)) return;
    ++rx.rejected;
    rx.report_pending = true;
}

void app_diagnostic_task(void)
{
    static const char msg[] = "FD frame rejected\r\n";
    if (rx.report_pending && bsp_uart_debug_write(msg, sizeof(msg) - 1)) {
        rx.report_pending = false;
    }
}
