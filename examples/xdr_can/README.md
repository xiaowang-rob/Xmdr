# XDr CAN · 统一控制报文

移植只需 [xdr_can.h](xdr_can.h) 和 [xdr_can.c](xdr_can.c)。标准 C99、32 位 IEEE 754 float，无 HAL、时钟或回调依赖。收发、调度、限位、减速比和故障策略由主控决定。[H7 示例](stm32h7/README.md) 演示如何在一个循环内管理全部模式。

## 一份命令，两种发送动作

应用为每个节点保存一份 xdr_command_t。使能或改变配置用 XDR_ENABLE，周期目标用 XDR_TARGET。只发送组帧成功的结果。len 表示 0～8 的字节数，底层发送标准 11 位经典 CAN 数据帧。

~~~c
#include "xdr_can.h"

extern bool can_send(uint16_t id, const uint8_t *data, uint8_t len);

bool send_command(const xdr_command_t *cmd, xdr_action_t action) {
    xdr_can_frame_t f;
    return xdr_can_pack(&f, cmd, action) && can_send(f.id, f.data, f.len);
}

// 独立示例，数值仅演示单位。切换时用新结构初始化，避免沿用上一模式目标。
xdr_command_t axis = {.node=1, .mode=XDR_MODE_POSITION};
xdr_command_t next = {.node=1, .mode=XDR_MODE_VELOCITY, .velocity_rad_s=0};
~~~

1. 将驱动设置为状态反馈模式 2。用 send_command(&axis, XDR_QUERY) 读取当前位置，核对位置、速度和故障。初次启动应在静止时进行。
2. 设 axis.position_rad 为测得的当前位置，发送 send_command(&axis, XDR_ENABLE)。收到匹配的 XDR_ACK 后开始周期发送 send_command(&axis, XDR_TARGET)。按需要更新位置。
3. 热切换时停止发送旧目标，清空旧发送队列，发送 send_command(&next, XDR_ENABLE)。仅在匹配的 ACK 到达后执行 axis = next，再按新模式发送目标。不要把使能与运动目标当成同一帧。不要从过期反馈推算新目标。
4. 切换拒绝时原模式可能仍在工作。超时、拒绝或故障时停止运动命令，发送 send_command(&axis, XDR_RELEASE) 并核对释放回执。目标为 0 仍是控制命令。总线失效时不能依赖释放帧送达。

## 字段和单位

| mode | XDR_ENABLE | XDR_TARGET 使用的字段 |
|---|---|---|
| XDR_MODE_POSITION | 05 00 | position_rad 转子多圈位置 rad |
| XDR_MODE_VELOCITY | 04 00 | velocity_rad_s 转子 rad/s |
| XDR_MODE_CURRENT | 03 00 | current_a 电流 A |
| XDR_MODE_TORQUE | 03 01 | torque_nm 力矩 N·m |
| XDR_MODE_MIT | 06 加增益配置 | position_rad、velocity_rad_s、torque_nm 前馈 |
| XDR_MODE_OPEN_ANGLE | 02 00 | duty_percent 和 position_rad 电角度 |
| XDR_MODE_OPEN_SPEED | 02 01 | duty_percent 和 velocity_rad_s 电角速度 |

- 仅编码该模式支持的字段。需要同时指定位置、速度和前馈力矩时用 MIT。kp、kd 在使能时编码，使用能容纳两项增益的最高共同精度，最高 Q16。MIT 目标用位置 i24 Q18、速度 i16 Q6 和力矩 i16 Q8。超出范围拒绝组帧。开环占空比用 0～100 的百分数。
- 指令使用驱动当前转子坐标，断电多圈与机械零点由应用处理。相对输出轴位移换算为转子目标时用起点加输出轴位移弧度乘有符号减速比。不要在库里硬编码电机参数。

## 接收

底层先过滤远程帧、扩展帧和 FD 帧。xdr_can_unpack 自动识别节点、命令码、应答、状态或读值。xdr_can_matches 将结果与发送时保存的命令和动作匹配。

~~~c
#include "xdr_can.h"
#include <string.h>

bool parse_reply(uint16_t id, const uint8_t *bytes, uint8_t len,
                 const xdr_command_t *sent, xdr_action_t action,
                 xdr_feedback_t *result) {
    if (!bytes || len > 8) return false;
    xdr_can_frame_t frame = {0};
    frame.id = id;
    frame.len = len;
    memcpy(frame.data, bytes, len);
    return xdr_can_unpack(result, &frame) &&
           xdr_can_matches(result, sent, action);
}
~~~

匹配成功后仍需检查 kind。XDR_ACK 表示执行成功，XDR_NACK 表示拒绝。XDR_STATUS 需先检查 fault、position_valid、velocity_valid、iq_valid。无效字段填 0，不可作为测量值使用。XDR_VALUE 的 size 和 value 为长度和小端原码，按 protocol/parameter.yaml 或 obsdata.yaml 解析。XDR_READ_PARAM 和 XDR_READ_DATA 使用 cmd.index。观测量回复不带索引，单字节 0x9E 与拒绝码可能冲突，解析器按原始值返回。按预期类型验证长度。

## 热切换约束

- 需要本次支持重复使能的驱动固件。旧固件可能回复 9E。成功热切换只限当前控制端口、PWM 已开启、无故障且反馈和目标配置有效的正常闭环。位置、速度、电流、力矩、MIT 可互切。相同配置重复使能保留轨迹，修改 MIT 增益或在电流和力矩间切换会重建外环。开环进出和开环子模式变更需先释放。校准、启动和停机过程不做热切换。
- 切换保持 PWM 和电流 PI 积分，清除旧待处理目标。位置与 MIT 从实际位置起步，速度从当前限幅速度起步，电流和力矩从 0 起步。切换未保证转矩连续。先规划安全交接点再切换，避免在重力负载上直接撤去保持力。
- CAN 端口不识别发送方，每个节点只允许一个主控下发运动命令。应答无序号，电流与力矩共用 ID，同一节点一次只处理一个配置请求。控制报文停发 250 ms 驱动释放，普通查询不续期。不要用周期使能代替更新目标。

## 抓包

请求 ID = (code << 5) | node，回复 ID = 请求 ID | 0x10。节点 0～15。节点 1 的 ID 如下，数据均为小端。

| 动作 | 请求 / 回复 ID（十六进制） | 请求载荷 |
|---|---|---|
| XDR_RELEASE | 021 / 031 | 0 字节 |
| XDR_ENABLE | 041 / 051 | 普通 2 字节，MIT 8 字节 |
| XDR_TARGET | MIT 061 / 071，电流或力矩 081 / 091，速度 0A1 / 0B1，位置 0C1 / 0D1，开环 0E1 / 0F1 | MIT 8 字节，开环 6 字节，其他为 float32 |
| XDR_READ_PARAM | 141 / 151 | 索引 1 字节，回复索引和值 |
| XDR_READ_DATA | 161 / 171 | 索引 1 字节，回复值 |
| XDR_QUERY | 1A1 / 1B1 | 0 字节，回复 8 字节 |

静默模式 0 没有正常运动回复，响应模式 1 回单字节，状态反馈模式 2 下使能回单字节，运动目标回 8 字节。单字节 91 成功、9E 拒绝。状态按顺序为 i24 位置 /1000 rad、i16 速度 /10 rad/s、i16 Iq /500 A、故障码 1 字节。最小负数表示字段无效。

## 在 Xmdr 根目录离线复验

~~~sh
D=examples/xdr_can
gcc -std=c99 -Wall -Wextra -Werror -I "$D" -I firmware/MOTOR_DRIVE/app -I firmware/MOTOR_DRIVE/protocol "$D/xdr_can.c" "$D/tests/test_can.c" -o test_can
./test_can
gcc -std=c99 -Wall -Wextra -Werror -DXDR_H7_MOCK -I "$D" -I "$D/stm32h7" "$D/xdr_can.c" "$D/stm32h7/xdr_h7_example.c" "$D/tests/test_switch.c" -o test_switch
./test_switch
~~~

