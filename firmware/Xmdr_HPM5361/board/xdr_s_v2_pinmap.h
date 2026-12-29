#pragma once

/* U7 QFN48, top view. X(net, pad, package_pin, function, IOC_ALT).
 * -1 means analog/PHY. BOOT pads stay inputs after reset sampling.
 * PY00/01 require PIOC ALT3 handoff to IOC. PA08 is active low after TRST.
 * SPI2 and SinCos are mutually exclusive on PB12/13. */
#define XDR_PINMAP(X) \
    X(ISP_TX      , PA00, 12, UART0_TXD  ,  2) \
    X(ISP_RX      , PA01, 11, UART0_RXD  ,  2) \
    X(MCU_BOOT0   , PA02,  8, BOOT_MODE0 ,  0) \
    X(MCU_BOOT1   , PA03,  7, BOOT_MODE1 ,  0) \
    X(JTAG_TDO    , PA04,  1, JTAG_TDO   , 24) \
    X(JTAG_TDI    , PA05, 48, JTAG_TDI   , 24) \
    X(JTAG_TCK    , PA06, 47, JTAG_TCK   , 24) \
    X(JTAG_TMS    , PA07, 46, JTAG_TMS   , 24) \
    X(STATE_LED0  , PA08,  2, GPIO       ,  0) \
    X(LIN2        , PA09,  3, PWM0_P5    , 16) \
    X(ENC_CS      , PA10,  4, GPIO       ,  0) \
    X(MCU_USB_DP  , PA24, 44, USB_DP     , -1) \
    X(MCU_USB_DM  , PA25, 43, USB_DM     , -1) \
    X(HIN1        , PA26, 42, PWM0_P2    , 16) \
    X(LIN1        , PA27, 41, PWM0_P3    , 16) \
    X(HIN2        , PA28, 40, PWM0_P4    , 16) \
    X(OCP_FAULT_N , PA29, 39, TRGM0_P_05 , 18) \
    X(HIN3        , PA30, 38, PWM0_P6    , 16) \
    X(LIN3        , PA31, 37, PWM0_P7    , 16) \
    X(VBUS_ADC    , PB08, 27, ADC0_IN11  , -1) \
    X(NTC_ADC     , PB09, 26, ADC1_IN1   , -1) \
    X(EXT_CS      , PB10, 25, GPIO       ,  0) \
    X(ENC_SCK     , PB11, 24, SPI2_SCLK  ,  5) \
    X(ENC_MISO    , PB12, 23, SPI2_MISO  ,  5) \
    X(ENC_MOSI    , PB13, 22, SPI2_MOSI  ,  5) \
    X(I1AD        , PB14, 21, ADC0_IN6   , -1) \
    X(I2AD        , PB15, 20, ADC1_IN7   , -1) \
    X(MCU_FDCAN2TX, PY00, 19, MCAN2_TXD  ,  7) \
    X(MCU_FDCAN2RX, PY01, 18, MCAN2_RXD  ,  7)

#define XDR_DECLARE(net, pad, pin, func, alt) \
    XDR_PIN_##net = pin, XDR_PAD_##pad = pin, XDR_ALT_##net = alt,
enum { XDR_PINMAP(XDR_DECLARE) XDR_PIN_RESETN = 13, XDR_PIN_EP = 49 };
#undef XDR_DECLARE
#define XDR_COUNT(net, pad, pin, func, alt) + 1
enum { XDR_GPIO_COUNT = 0 XDR_PINMAP(XDR_COUNT) };
#undef XDR_COUNT
_Static_assert(XDR_GPIO_COUNT == 29, "QFN48 GPIO inventory changed");

/* Duplicate pads fail enum generation. Duplicate physical pins fail here. */
static inline int xdr_is_gpio_pin(unsigned number)
{
    switch (number) {
#define XDR_CASE(net, pad, pin, func, alt) case pin:
        XDR_PINMAP(XDR_CASE)
#undef XDR_CASE
        return 1;
    default:
        return 0;
    }
}
