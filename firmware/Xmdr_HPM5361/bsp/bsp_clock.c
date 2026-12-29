#include "bsp/bsp_clock.h"
#include "board/xdr_s_v2_board_cfg.h"

bool bsp_clock_init(void)
{
    /* TODO SDK: IRC24M -> X3 (XDR_XTAL_HZ) -> PLL. Bound lock waits.
     * Check actual PWM, ADC, MCAN and timebase clocks before reporting ready. */
    return false;
}
