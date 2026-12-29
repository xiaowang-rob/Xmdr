#include "bsp/bsp_fault_io.h"
#include "board/xdr_s_v2_pinmap.h"

bool bsp_fault_io_init(void)
{
    /* TODO: PA29 ALT18 TRGM0_P_05 -> PWM0_FAULTI0, one inversion,
     * level-sensitive, latch all six outputs low. Verify by fault injection.
     * No automatic clear on rising edge. ISR is for logging only. */
    return false;
}

bool bsp_fault_active(void)
{
    /* TODO: return active-low pad asserted OR peripheral latch set. */
    return true;
}
