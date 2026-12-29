#include "bsp/bsp_uart_debug.h"
#include "board/xdr_s_v2_pinmap.h"

bool bsp_uart_debug_init(void)
{
    /* TODO: application UART0 PA00 TX / PA01 RX after ROM handoff.
     * Keep PA04..07 reserved for four-wire JTAG. */
    return false;
}

bool bsp_uart_debug_write(const char *data, size_t len)
{
    /* TODO: bounded non-blocking TX from background diagnostics only. */
    (void)data;
    (void)len;
    return false;
}
