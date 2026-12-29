#pragma once

#include <stdbool.h>
#include "control/foc_types.h"

typedef struct {
    float iu_a, iw_a, bus_v, temp_c;
    bool fresh;
} bsp_sample_t;

bool bsp_pwm_adc_init(void);
void bsp_pwm_inhibit(void);
bool bsp_adc_read(bsp_sample_t *sample);
bool bsp_pwm_stage(foc_duty_t duty);
