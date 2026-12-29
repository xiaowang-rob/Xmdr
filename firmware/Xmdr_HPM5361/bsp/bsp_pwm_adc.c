#include "bsp/bsp_pwm_adc.h"
#include "board/xdr_s_v2_pinmap.h"
#include "board/xdr_s_v2_board_cfg.h"

void bsp_pwm_inhibit(void)
{
    /* TODO SDK: force P2..P7 low, even on a stale shadow update.
     * External hardware must keep gates disabled before clocks exist. */
}

bool bsp_pwm_adc_init(void)
{
    bsp_pwm_inhibit();
    /* TODO: keep P0/1 disabled. Pair P2/3,4/5,6/7, center aligned at
     * XDR_PWM_HZ with measured dead time. Route CH8REF once per period to
     * both ADC preemption queues, ADC0_IN6 U and ADC1_IN7 W.
     * Stagger ADC0_IN11 bus and ADC1_IN1 NTC outside the sampling window. */
    return false;
}

bool bsp_adc_read(bsp_sample_t *sample)
{
    /* TODO: verify paired DMA sequence, window, offsets and slow-data age. */
    if (sample) *sample = (bsp_sample_t){0};
    return false;
}

bool bsp_pwm_stage(foc_duty_t duty)
{
    /* TODO: enforce bootstrap refresh and measurement windows before staging. */
    (void)duty;
    return false;
}
