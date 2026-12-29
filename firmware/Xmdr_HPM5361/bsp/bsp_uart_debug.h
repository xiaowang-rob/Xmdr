#pragma once

#include <stdbool.h>
#include <stddef.h>
bool bsp_uart_debug_init(void);
bool bsp_uart_debug_write(const char *data, size_t len);
