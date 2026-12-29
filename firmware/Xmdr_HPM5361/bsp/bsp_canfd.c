#include "bsp/bsp_canfd.h"
#include "board/xdr_s_v2_board_cfg.h"
#include "board/xdr_s_v2_pinmap.h"

bool bsp_canfd_init(void)
{
    /* TODO: MCAN2 at XDR_CAN_ARB_BPS / XDR_CAN_DATA_BPS (1/5 Mbps).
     * Preload recessive TX before PY domain handoff, IOC ALT7, PIOC ALT3.
     * R28 holds STB low. Verify timing, TDC, bus-off and SOF timestamps. */
    return false;
}

bool bsp_canfd_receive(fd_frame_t *frame)
{
    /* TODO: reject IDE/RTR/classic/no-BRS and map DLC to byte length. */
    (void)frame;
    return false;
}

bool bsp_canfd_send(const fd_frame_t *frame)
{
    /* TODO: queue without blocking, convert byte length back to DLC. */
    (void)frame;
    return false;
}
