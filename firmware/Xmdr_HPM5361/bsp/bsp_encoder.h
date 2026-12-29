#pragma once

#include <stdbool.h>
#include "control/observer_dual.h"

typedef enum { ENCODER_SPI, ENCODER_SINCOS } encoder_mode_t;
typedef struct { bool spi2, miso_pullup, analog_pb12_pb13; } encoder_pads_t;
bool bsp_encoder_plan(encoder_mode_t mode, encoder_pads_t *pads);
bool bsp_encoder_init(encoder_mode_t mode);
angle_sample_t bsp_encoder_read(void);
