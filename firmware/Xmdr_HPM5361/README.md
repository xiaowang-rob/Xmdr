# Xmdr HPM5361 · XDr-S V2.0 True-6S

面向《机器人柔性伺服关节鲁棒驱动系统和可靠性研究》的独立 C11 工程。目标 U7 为 HPM5361IEG1 QFN48。**现在可以运行主机回放和协议测试。BSP 未写寄存器，初始化返回失败，无可用动力输出。** 不要把空的 `bsp_pwm_inhibit()` 当成实物封波。硬件调试、上电和电机启动需要分别确认。

## 分层与回归边界

```text
                app/main.c  初始化、通信轮询、诊断
                          │
                app/app_control_loop.c  时序与装配
                 ├── control/   数学、阻抗、角度选源、安全策略
                 ├── protocol/  FD v1 字节编解码、序号与有效期
                 └── bsp/       时钟、PWM/ADC、编码器、故障、MCAN2、UART0
                         └── board/  QFN48 引脚和电气常量
tests/ ── 主机调用纯函数、引脚策略和无外设的 app_control_step()
```

- 同级 `MOTOR_DRIVE/` 是 STM32G474 V19.0-rc1 冻结对照。沿用其算法、设备抽象、服务和应用分层的思路。本目录单独配置 CMake，无 HAL、旧 TinyUSB、旧库链接或根工程构建依赖。用相同时间戳、U/W 电流方向、电角和 SI 单位回放，比较首拍、饱和、故障位及生效拍。
- 旧 `protocol/` YAML 和生成头保持冻结。此处 FD v1 为隔离草案，禁止与旧节点混发。定版再纳入协议单源生成与 PySide6 互操作回归。
- 架构默认单写者。20 kHz 双 ADC 完成 ISR 先看硬件故障、样本有效性和角度质量，再执行状态机与 Clarke/Park。每 20 拍进入一次 1 kHz 慢环。后台每次至多收一帧，解码仅作预览，诊断非阻塞。后续用带时间戳的双缓冲传递命令和快照，禁止 ISR 等待总线或写 Flash。
- `foc_core` 提供 U/W 重构、Park/逆变换、带条件积分的 PI、dq 解耦和共模注入 SVPWM。占空比是数学结果，仍需母线矢量限幅、最小脉宽、自举刷新和死区校核。关节命令为 Kp(qd−q)+Kd(dqd−dq)+τff，单位 rad、rad/s、N·m。慢环保留关节标定、Kt、限斜率和 RMS 保护接入点。
- `observer_dual` 接收已判新鲜且锁定的编码器、低速 HFI、高速 SMO 电角。切换按最短角差对齐并逐拍消除偏差，超差或未锁定即拒绝。0.2 rad、0.005 rad/拍仅用于回放。尚无 HFI 注入、SMO 估算器或带载无扰接管验证。
- `safety_fsm` 零初始化进 IDLE。先观察健康的撤使能，再接受使能上升沿。失去编码器但备用角可信时进入 DEGRADED，立即撤扭矩，最多保留 10 ms 诊断后锁存。硬件 OCP、过欠压、过温、外部堵转判定、无可信角、坏采样或运行中失联直接锁存。故障消失并撤使能、编码器恢复、显式清除后才能重启。硬件锁存由独立流程复核解除，不能仅清软件位。

## U7 引脚

按 [6S 五页网表](../../docs/验证记录/XDr-S-V2-6S-20261227/pins.csv) 中 U7 的 29 个 GPIO 列出。以 [HPM5300 数据手册](https://www.hpmicro.com/Public/Uploads/uploadfile/files/20250205/HPM5300DSV011.pdf) QFN48 列和 [SDK 复用定义](https://github.com/hpmicro/hpm_sdk/blob/main/soc/HPM5300/HPM5361/hpm_iomux.h) 为复用依据。表中的脚号为物理编号，不能直接写入 IOC。板级宏表可展开产生白名单，负 ALT 表示模拟或 PHY。

|脚号|焊盘|原理图网络|应用功能|IOC ALT|
|---:|---|---|---|---|
|12|PA00|ISP_TX|UART0_TXD|2|
|11|PA01|ISP_RX|UART0_RXD|2|
|8|PA02|MCU_BOOT0|BOOT_MODE0|0|
|7|PA03|MCU_BOOT1|BOOT_MODE1|0|
|1|PA04|JTAG_TDO|JTAG_TDO|24|
|48|PA05|JTAG_TDI|JTAG_TDI|24|
|47|PA06|JTAG_TCK|JTAG_TCK|24|
|46|PA07|JTAG_TMS|JTAG_TMS|24|
|2|PA08|STATE_LED0|GPIO|0|
|3|PA09|LIN2|PWM0_P5|16|
|4|PA10|ENC_CS|GPIO|0|
|44|PA24|MCU_USB_DP|USB_DP|模拟|
|43|PA25|MCU_USB_DM|USB_DM|模拟|
|42|PA26|HIN1|PWM0_P2|16|
|41|PA27|LIN1|PWM0_P3|16|
|40|PA28|HIN2|PWM0_P4|16|
|39|PA29|OCP_FAULT_N|TRGM0_P_05|18|
|38|PA30|HIN3|PWM0_P6|16|
|37|PA31|LIN3|PWM0_P7|16|
|27|PB08|VBUS_ADC|ADC0_IN11|模拟|
|26|PB09|NTC_ADC|ADC1_IN1|模拟|
|25|PB10|EXT_CS|GPIO|0|
|24|PB11|ENC_SCK|SPI2_SCLK|5|
|23|PB12|ENC_MISO|SPI2_MISO|5|
|22|PB13|ENC_MOSI|SPI2_MOSI|5|
|21|PB14|I1AD|ADC0_IN6|模拟|
|20|PB15|I2AD|ADC1_IN7|模拟|
|19|PY00|MCU_FDCAN2TX|MCAN2_TXD|7|
|18|PY01|MCU_FDCAN2RX|MCAN2_RXD|7|

- X4 为 ROM UART0，PA02/03 由 R2/R54 下拉，启动后保留输入。U6 四线 JTAG 加 NRST（13）和 GND，无 VTref。PA08 复位为 TRST，应用切 GPIO 后低亮，EP49 接地。
- PY00/01 先准备隐性 TX 和 IOC，再经 PIOC ALT3 交给 IOC。R28 是 CAN_STB 10 kΩ 下拉，板上无独立待机 GPIO。禁止直接套用 EVK pinmux。
- PWM0 P2/3、4/5、6/7 分属 U、V、W，P5 为 **PA09**。PA29 低有效，经 TRGM0_P_05 到 PWM0_FAULTI0 反相一次并锁存。U/W 双 ADC 同步，母线、温度错峰采样。
- SPI2 先把两个 CS 拉高，PB12 ENC_MISO 开内部上拉。Sin/Cos 关 SPI 和内部拉偏，PB12/PB13 可用 ADC0_IN4/ADC1_IN5，需协调抢占队列。CN1 当前只有单端 SIN/COS，真差分需另配前端。两种模式仅定义引脚策略，禁止运行中热切换。

## 配置与物理量

`board/xdr_s_v2_board_cfg.h` 按 6S 满电 25.2 V 设计，3.7 V/节对应标称 22.2 V。18 V 欠压、27 V 过压、85 °C 板温为离线策略初值，须按 BMS、回生、NTC 标定与热试验重定。15 A RMS、30 A 峰值为目标，峰值时长及热限制尚未确定。

U1/U4 各 0.5 mΩ，[TI INA241 表 4-1](https://www.ti.com/lit/ds/symlink/ina241a.pdf#page=2) 确认 A3 增益 **50 V/V**，A4 才是 100 V/V。电流 A = (ADC 电压 − 各通道实测零点) / 0.025。R50/51/52 窗口折算约 ±34.57 A，验收等效仿真约 ±34.58 A。硬件门限只用于核对。R30/R29 分压系数 4.7/104.7，25.2 V 对应约 1.131 V。首电和功率放行见 [PCB 清单](../../docs/hardware/XDr-S_V2.0_6S_PCB布局布线清单.md)。

## CAN-FD v1 草案

标准 11 位、FD+BRS、仲裁 1 Mbps、数据 5 Mbps。轴号为 1/2。所有整数小端，i 为有符号补码，u 为无符号，数字为位数。下表按字节顺序排列，每帧最后另有 2 字节 CRC。

|ID|字节|字段（从偏移 0 开始）|
|---|---:|---|
|0x041/042|16|源 u16、故障位 u16、seq u16、本地 µs u32、快照索引 u32|
|0x080|16|版本 1 u8、会话 u8、seq u16、主时刻 µs u64、标志 u16|
|0x100|48|版本 1 u8、模式 u8、seq u16、apply_us u32、ttl_us u16、会话 u8、轴掩码 u8、两组 16 B 轴命令、保留零 u16|
|0x181/182|24|seq u16、状态 u16、实际生效 µs u32、q µrad i32、dq mrad/s i32、iq mA i16、母线 mV u16、温度 0.1 °C i16|

轴命令自偏移 12/28 起，依次为 q µrad i32、dq mrad/s i32、Kp ×100 u16、Kd ×1000 u16、前馈 mN·m i16、标志 u16。模式 0 停止、1 阻抗。轴掩码位 0/1 对应轴 1/2。状态按 IDLE、RUN、DEGRADED、LATCHED 编码 0–3，故障位见 `control/safety_fsm.h`。

CRC16/CCITT-FALSE 初值 0xFFFF、多项式 0x1021，无反射及末异或。覆盖 LE16 ID、单字节载荷长度和 CRC 前所有数据。Python 可用 `binascii.crc_hqx(struct.pack("<HB", can_id, len(data)) + data[:-2], 0xffff)`。测试中有独立 SYNC 字节向量。对时锁定后，在生效点调用 `fd_command_due` 检查会话、掩码、半域序号和有效期。尚须补硬件 SOF 对时、首帧会话建立、物理范围检查、双轴失配联停和 bus-off 恢复。

## 构建与验证

在本目录运行，主机需 C11 编译器、CMake ≥3.20 和 Ninja。Windows 先将 MinGW 的 bin 放在 PATH 前端。

```powershell
cmake -S . -B build/host -G Ninja -DXMDR_BUILD_HOST_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

测试覆盖引脚计数、上拉互斥、电流比例、限幅与变换、故障锁存/复位、角度跨界切换、20:1 调度、四类报文、CRC、时刻/序号回绕与过期拒收。`xmdr_skeleton` 仅用于检查应用链接，运行时会停在初始化失败分支。

目标入口参考 [SDK 样例](https://github.com/hpmicro/hpm_sdk/blob/main/samples/hello_world/CMakeLists.txt) 和 [自定义板搜索规则](https://github.com/hpmicro/hpm_sdk/blob/main/cmake/application.cmake)。准备 SDK 工具环境、`HPM_SDK_BASE` 与 `GNURISCV_TOOLCHAIN_PATH`。下面的 `XMDR_BOARD_ROOT` 指向外部板包的父目录，示例要求存在 `xdr_s_v2/xdr_s_v2.yaml` 及配套启动、链接和板级文件。本工程未附 SDK 板包。

```powershell
cmake -S . -B build/hpm -G Ninja -DXMDR_BUILD_HOST_TESTS=OFF -DHPM_SDK_BASE="$env:HPM_SDK_BASE" -DBOARD=xdr_s_v2 -DBOARD_SEARCH_PATH="$env:XMDR_BOARD_ROOT"
cmake --build build/hpm
```

移植顺序为外部禁驱与复位真值表 → 时钟和故障锁存 → 禁输出 PWM、ADC 校零及 DMA 配对 → 编码器、CAN 和 UART → 绑定快环中断、实测截止期与死区。必须先验证独立硬件封波和电源裕量。主机测试无法证明实板保护、时序、带载或总线速率。
