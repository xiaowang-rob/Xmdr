#include "bsp/bsp_encoder.h"
#include "board/xdr_s_v2_pinmap.h"

bool bsp_encoder_plan(encoder_mode_t mode, encoder_pads_t *pads)
{
    if (!pads || (mode != ENCODER_SPI && mode != ENCODER_SINCOS)) return false;
    *pads = (encoder_pads_t){
        .spi2 = mode == ENCODER_SPI,
        .miso_pullup = mode == ENCODER_SPI,
        .analog_pb12_pb13 = mode == ENCODER_SINCOS
    };
    return true;
}

bool bsp_encoder_init(encoder_mode_t mode)
{
    encoder_pads_t pads;
    if (!bsp_encoder_plan(mode, &pads)) return false;
    /* TODO SDK, inhibited only: drive PA10/PB10 high before enabling outputs.
     * SPI2 ALT5: PB11 SCK, PB12 ENC_MISO internal pull-up, PB13 MOSI.
     * SinCos: stop SPI, disable pulls and digital outputs, PB12 ADC0_IN4,
     * PB13 ADC1_IN5. Coordinate with current conversion queues. */
    return false;
}

angle_sample_t bsp_encoder_read(void)
{
    /* TODO: validate transfer, timestamp, angle, speed and freeze detection. */
    return (angle_sample_t){0};
}
