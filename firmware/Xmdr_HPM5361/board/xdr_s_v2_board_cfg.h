#pragma once

#define XDR_XTAL_HZ             24000000u
#define XDR_PWM_HZ              20000u
#define XDR_SLOW_HZ             1000u
#define XDR_CAN_ARB_BPS         1000000u
#define XDR_CAN_DATA_BPS        5000000u
#define XDR_CELLS               6u
#define XDR_BUS_FULL_V          25.2f
#define XDR_BUS_NOMINAL_V       22.2f  /* 3.7 V/cell example */
#define XDR_PHASE_RMS_A         15.0f
#define XDR_PHASE_PEAK_A        30.0f
#define XDR_HW_OCP_A            34.58f /* magnitude, nominal, not a software trip */
#define XDR_SHUNT_OHM           0.0005f
#define XDR_INA241A3_GAIN       50.0f  /* TI table 4-1. 100 V/V belongs to A4. */
#define XDR_SENSE_V_PER_A       (XDR_SHUNT_OHM * XDR_INA241A3_GAIN)
#define XDR_SENSE_ZERO_V        1.65f  /* replace by measured per-channel offsets */
#define XDR_BUS_ADC_RATIO       (4700.0f / (100000.0f + 4700.0f))

/* Offline policy candidates only. Validate against BMS, regen and thermal data. */
#define XDR_UV_TRIP_V           18.0f
#define XDR_OV_TRIP_V           27.0f
#define XDR_OT_TRIP_C           85.0f
#define XDR_DEGRADED_TICKS      (XDR_PWM_HZ / 100u) /* 10 ms to latched stop */
_Static_assert(XDR_PWM_HZ % XDR_SLOW_HZ == 0, "nonintegral loop divider");
