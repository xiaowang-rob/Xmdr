#pragma once

#include "protocol/xmdr_canfd_proto.h"

bool bsp_canfd_init(void);
bool bsp_canfd_receive(fd_frame_t *frame);
bool bsp_canfd_send(const fd_frame_t *frame);
