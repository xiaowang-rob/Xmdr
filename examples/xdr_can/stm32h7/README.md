# STM32H7 单节点示例

将上级目录 xdr_can.c、xdr_can.h 与本目录 xdr_h7_example.c、xdr_h7_example.h 加入工程并配置两个头文件路径。通用层的字段单位和报文见 [CAN 说明](../README.md)。

## CubeMX

示例独占一个 FDCAN 实例、标准滤波器 0 和 FIFO0。选择正常模式、经典 CAN、关闭自动重发，至少保留一个标准滤波器，建议 FIFO0 分配 16 个元素，TX FIFO 分配 8 个元素，每个元素 8 字节。示例自行设置过滤器、拒收其他节点并启动 FDCAN。共享外设时由应用统一分发收发帧，直接用上级目录的编解码接口。

按实际内核时钟和驱动波特率配置位时序。例如 80 MHz 内核时钟、Prescaler 4、Seg1 15、Seg2 4、SJW 2 得到 1 Mbit/s。检查收发器使能、终端和节点号。驱动参数 PARAM_CAN_MODE 设为 2。需要有效位置、速度及 Iq 反馈。

## 一个循环管理全部模式

~~~c
#include <stddef.h>
#include "xdr_h7_example.h"

static xdr_h7_demo_t demo;

// MX_FDCAN1_Init 完成后调用一次，检查返回值。行程以转子弧度给出。
bool axis_init(FDCAN_HandleTypeDef *can, float travel_rad) {
    return xdr_demo_init(&demo, can, 1, travel_rad);
}

// 每毫秒调用。start_edge 只在明确启动的那一拍为 true。
// fresh 只在收到上游新命令时提供，其他拍传 NULL。
void axis_tick(bool start_edge, bool stop, const xdr_command_t *fresh) {
    xdr_demo_tick(&demo, HAL_GetTick(), start_edge, stop, fresh);
}

void start_position(void) {
    const xdr_command_t cmd = {.node=1, .mode=XDR_MODE_POSITION};
    axis_tick(true, false, &cmd);
}

// 仅在 demo.state == H7_RUN 且 demo.confirmed 后由上游新指令触发
void request_speed(float speed_rad_s) {
    const xdr_command_t cmd = {.node=1, .mode=XDR_MODE_VELOCITY,
                               .velocity_rad_s=speed_rad_s};
    axis_tick(false, false, &cmd);
}
~~~

每拍只选择一个入口。例如启动拍调用 start_position()，无新指令时调用 axis_tick(false, false, NULL)，停止拍调用 axis_tick(false, true, NULL)。停止后继续调度以接收释放回执。上述函数在同一任务串行调用。

1. 启动时先查反馈模式和状态，要求无故障且转速绝对值不超过 0.5 rad/s。第一帧采用当前位置或零指令，忽略启动请求中的运动目标。
2. 当 demo.state 为 H7_RUN 且 demo.confirmed 为真，按 10～20 ms 周期提供新目标。位置模式使用 demo.origin_rad 加规划的相对位移。位置与 MIT 的目标相对首次起点不能超出 travel_rad，切换不会重置起点。应用自行限制速度、电流、力矩和实际行程。
3. 改变 mode 或 MIT 增益会进入 H7_SWITCH，暂停旧目标，确认使能成功后发送新目标。切换期间只接受同一新配置的更新。等新反馈确认再发起下一次切换。开环切换要先停止并确认释放。
4. 示例每 10 ms 发目标，等待配置或反馈达 50 ms、上游目标中断达 100 ms 时尝试释放。不要把缓存指令当新指令反复传入。释放期间每 10 ms 重试，最多等待 50 ms。demo.released 表示已收到释放确认。H7_TRIP 需要排查故障、确认驱动状态后重新初始化，禁止自动重启。

仅需要 HAL 收发时，单独使用 xdr_h7_init、xdr_h7_send、xdr_h7_receive。接收返回 1 表示有帧，0 表示空或已忽略，-1 表示错误。不要与 demo 重复初始化。
