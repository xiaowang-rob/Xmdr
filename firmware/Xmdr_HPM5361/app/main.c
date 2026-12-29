#include "app/app_control_loop.h"

int main(void)
{
    if (!app_init()) {
        /* Board bring-up requires verified external inhibit on reset. */
        for (;;) { }
    }
    /* SDK port must bind app_fast_isr to paired ADC completion. */
    for (;;) {
        app_comm_task();
        app_diagnostic_task();
    }
}
