# 项目长期记忆：STM32 + FreeRTOS 智能油烟机闭环控制与在线升级系统

更新时间：2026-05-15

用途：本文件作为 Codex/开发协作的本地长期记忆。后续继续开发、排错、写论文/简历或接入新功能时，优先读取本文件，再结合源码确认最新状态。

## 1. 项目定位

本项目是基于 STM32F103RCT6 + FreeRTOS 的智能烟机/风机控制系统，面向嵌入式实时控制、风机调速、传感器融合和执行器控制场景。

主要能力：

- 自锁电源启动与长按关机。
- FreeRTOS 多任务调度。
- MQ2 烟雾/气体浓度 ADC 采样。
- SHT30 温湿度软件 I2C 采样。
- TB6612FNG 电机驱动，TIM2_CH1 PWM 输出。
- TIM4 编码器测速。
- 手动档位、自动调速、防回流状态机。
- LCD 状态显示、RGB 状态灯、蜂鸣器、照明灯。
- USART1 调试日志，USART2/Bootloader 在线升级预留。

## 2. 工程结构

- `User/`：系统入口、中断模板、标准外设库配置。
- `Application/`：FreeRTOS 任务层，只负责调度周期和任务入口。
- `Service/`：业务逻辑层，处理状态机、控制策略、数据融合、日志、UI 数据组织。
- `Driver/`：设备驱动抽象层，封装传感器、执行器、按键、电机 PWM、编码器、LCD、控制台。
- `BSP/`：板级外设层，封装 GPIO、ADC、软件 I2C、软件 SPI、TIM、USART、电源、SysTick 延时。
- `Common/`：全局状态、事件定义、引脚映射。
- `FreeRTOS/`：FreeRTOS V9.0.0 内核，Keil 工程实际使用 `heap_4.c`。
- `Library/`、`Start/`：STM32F10x 标准外设库与启动文件。
- `Bootloader/`：目录存在，当前业务代码只进入 `SYS_MODE_UPDATE`，未实现真正跳转/升级协议。

Keil 工程文件：`Project.uvprojx`。关键业务文件均已加入编译组，IncludePath 覆盖 `Start/User/Library/Application/Bootloader/BSP/Common/Driver/Service/FreeRTOS`。

## 3. 启动流程

入口：`User/main.c`

1. `BSP_Power_BootCheckAndHold()` 初始化电源键 PB9 和自锁脚 PB8。
2. 只有检测到电源键按下，才拉高 `PWR_HOLD` 保持系统供电。
3. 如果下载器已经通过 3.3V/5V 让 MCU 先启动，但启动瞬间没按电源键，程序会在早期继续等待电源键；按下后再拉高 `PWR_HOLD`，避免每次烧录后必须拔下载线才能自锁启动。
4. `Console_Init(115200)` 初始化 USART1，输出早期 `[BOOT]` 日志。
5. `BSP_Power_WaitKeyRelease(1500)` 最多等待 1.5s 松手，避免开机动作被马上识别为长按关机。
6. 调用 `freeRTOS_start()`。

`Application/app_main.c`

1. `delay_init()` 配置 SysTick 供 FreeRTOS tick 和延时函数使用。
2. 再次初始化 USART1 控制台。
3. 创建 `start_task`，然后 `vTaskStartScheduler()`。
4. `start_task` 创建：
   - `system_event_queue`，深度 10，元素 `SystemEvent_t`。
   - `log_queue`，深度 16，元素 `LogMessage_t`。
   - `uart_mutex`，保护串口 printf。
   - `sys_data_mutex`，保护 `g_system_state`。
5. `start_task` 创建全部业务任务后删除自身。

## 4. 全局状态与事件

全局状态：`Common/system_state.h` 中的 `SystemState_t g_system_state`，定义在 `Application/app_main.c`。

核心字段：

- `mode`：`SYS_MODE_OFF/MANUAL/AUTO/ALARM/UPDATE/ERROR`。
- `fan_level`：`STOP/LOW/MID/HIGH`。
- `sensor`：`gas_percent/temperature/humidity`。
- `motor`：`current_rpm/encoder_delta/target_rpm/auto_target_rpm/backflow_target_rpm/pwm_duty/auto_factor/enabled/direction/auto_state/backflow_state/backflow_active/encoder_a_level/encoder_b_level/speed_sample_count`。
- `output`：照明、蜂鸣器、RGB 状态。
- `alarm_flag`、`power_off_request`：字段已预留，当前主要逻辑尚未使用。

事件：`Common/message_def.h`

- 按键事件由 `task_key` 产生，经 `event_service` 投递到 `system_event_queue`。
- `control_task` 阻塞等待队列，调用 `Control_Service_ProcessEvent()` 处理。
- 传感器、测速、自动调速、防回流、电机控制等连续状态不通过队列高频传输，而是写入 `g_system_state`。

## 5. FreeRTOS 任务

任务创建位置：`Application/app_main.c`

- `power_task`：优先级 5，栈 128 words，10ms 扫描电源键，长按 2s 关机释放自锁。
- `key_task`：优先级 4，栈 192 words，10ms 扫描 MODE/SPEED/LIGHT/UPGRADE 按键。
- `speed_task`：优先级 4，栈 128 words，50ms 读取 TIM4 编码器计数并计算 RPM。
- `motor_task`：优先级 4，栈 256 words，50ms 合成目标转速并输出 PWM。
- `control_task`：优先级 3，栈 256 words，事件驱动处理模式、档位、照明、升级状态。
- `auto_control_task`：优先级 3，栈 192 words，100ms 执行自动调速状态机。
- `anti_backflow_task`：优先级 3，栈 192 words，100ms 执行防回流状态机。
- `sensor_task`：优先级 2，栈 256 words，2s 采样 MQ2/SHT30。
- `log_task`：优先级 1，栈 256 words，统一消费日志队列并 printf。
- `ui_task`：优先级 1，栈 512 words，500ms 刷新 128x128 LCD 状态页。

FreeRTOS 配置：

- `configTICK_RATE_HZ = 1000`，1ms tick。
- `configTOTAL_HEAP_SIZE = 20 * 1024`。
- 使用动态内存分配和 `heap_4.c`。
- `configCHECK_FOR_STACK_OVERFLOW = 2`，已实现 stack overflow hook。
- `INCLUDE_uxTaskGetStackHighWaterMark = 1`，当前 `TASK_STACK_DEBUG_ENABLE = 1`，会周期打印任务栈水位。

## 6. 任务与数据流

按键流：

`drv_key` 消抖/长短按识别 -> `task_key` 映射系统事件 -> `event_service` 入队 -> `control_task` -> `control_service` 修改模式/档位/照明/升级状态。

传感器流：

`sensor_task` -> `Sensor_Service_Process()` -> `drv_sensor` -> `bsp_adc`/`bsp_i2c` -> 更新 `g_system_state.sensor` -> 日志输出。

自动控制流：

`auto_control_task` 读取 `g_system_state.sensor` 和 `mode` -> 计算 `auto_factor` 和 `auto_target_rpm` -> 写入 `g_system_state.motor`。

防回流流：

`anti_backflow_task` 读取 AUTO 模式和 gas_percent -> 状态机输出 `backflow_active/backflow_target_rpm`。

电机输出流：

`motor_task` 读取模式、档位、自动目标、防回流目标、报警状态和当前转速 -> 选择最终 `target_rpm` -> PID 闭环或开环映射得到 `pwm_duty` -> `drv_motor_pwm` -> TIM2 PWM + TB6612。

测速流：

TIM4 编码器模式计数 PB6/PB7 -> `speed_task` 每 50ms `Encoder_GetDeltaAndReset()` -> `Encoder_CalcRpm()` -> 更新 current_rpm、原始 delta、A/B 电平和 sample_count。

UI/日志流：

`ui_task` 只读状态并刷新 LCD；`log_task` 是主要 printf 出口。早期 boot 日志和 fatal hook 保留直接 printf。

## 7. 关键硬件引脚

集中定义：`Common/board_pins.h`

- RGB：R=PC8，G=PC7，B=PC9，低电平有效。此处按实物灯色校准，保证 MANUAL 蓝、AUTO 绿。
- 照明灯：PA8，高电平有效。
- 蜂鸣器：PD2，高电平有效。
- TB6612：PWM PA15/TIM2_CH1 partial remap，IN1 PC11，IN2 PC10，STBY PC12。
- 编码器：PB7 = ENCODER_A/TIM4_CH2，PB6 = ENCODER_B/TIM4_CH1，`ENCODER_COUNTS_PER_REV = 2600`。
- LCD ST7735 软件 SPI：CS PA4，SCK PA5，DC PA6，MOSI PA7，RST PC4。
- 自锁电源：PWR_HOLD PB8，KEY_POWER PB9，电源键低电平有效。
- 面板按键：MODE PB10，SPEED PB11，LIGHT PB1，UPGRADE PB0，均低电平有效。
- SHT30 软件 I2C：SCL PC0，SDA PC1，地址 0x44。
- MQ2 ADC：PA1/ADC1_IN1，平均采样次数 10。
- USART1：PA9/PA10 调试日志。USART2：PA2/PA3 预留 ESP32/在线升级。

注意：`BSP/bsp_tim.h` 注释已修正为 TIM2_CH1 使用 PA15；`bsp_tim.c` 中会关闭 JTAG 保留 SWD，并启用 TIM2 partial remap。

## 8. 业务策略

模式切换：

- MODE 短按：`OFF -> MANUAL -> AUTO -> OFF`。
- OFF 会清空 `fan_level = STOP`。
- SPEED 短按仅在 MANUAL 有效：`STOP -> LOW -> MID -> HIGH -> STOP`。
- LIGHT 短按翻转照明灯。
- UPGRADE 长按进入 `SYS_MODE_UPDATE`，RGB 设紫色，仅等待后续 Bootloader 接入。

自动调速：

- 状态：`IDLE / MIN_RUN / ADJUST`。
- 每次进入 AUTO 先 `MIN_RUN`，目标 160 RPM，持续最多 10s。
- 归一化：温度 20~60、湿度 40~90、MQ2 50~100，均映射 0~1000。
- 融合：`F = 0.2*T + 0.2*H + 0.6*Gas`，整数放大为 0~1000。
- 进入阈值 `F >= 400`，退出阈值 `F <= 250` 并稳定 10s。
- 目标转速范围：160~280 RPM。
- ADJUST 超过 60s 会回到 MIN_RUN 重新判断。

防回流：

- 状态：`IDLE / MONITORING / ACTIVE / RECOVERY`。
- 仅 AUTO 模式工作。
- normal 阈值 40，active 阈值 55，release 阈值 30。
- ACTIVE 目标 260 RPM，RECOVERY 目标 180 RPM。
- release 阈值以下持续 10s 才认为风险解除。
- 防回流只给出兜底目标，最终由电机服务与自动目标取更大值。

烟雾报警：

- MQ2 报警逻辑位于 `sensor_service.c`，只在气体值有效时判断。
- 进入阈值：`gas_percent >= 75%`，立即设置 `SYS_MODE_ALARM`、`alarm_flag=1`、`fan_level=HIGH`。
- 报警未解除时会持续强制保持 `SYS_MODE_ALARM`，避免按键把安全状态切走。
- 恢复阈值：`gas_percent <= 55%` 且连续 3 次传感器采样稳定后退出报警。
- 进入报警前的模式会被保存；报警解除后恢复到原模式，若原模式不可恢复则回到 AUTO。
- `motor_control_service.c` 在 `SYS_MODE_ALARM` 下强制目标转速为 280 RPM。
- `control_service.c` 在 ALARM 下红灯闪烁，并以 150ms 鸣叫、350ms 静音的节奏驱动蜂鸣器。

电机控制：

- 当前 `MOTOR_ENCODER_PID_ENABLE = 1`，默认启用编码器 PID 闭环控制。
- 手动目标：LOW 190 RPM，MID 205 RPM，HIGH 220 RPM。
- 手动 PWM：LOW 450/1000，MID 650/1000，HIGH 700/1000。
- 自动开环映射：160 RPM -> 380/1000，280 RPM -> 850/1000。
- 启动助推：从停止进入运行时，500ms 内最低给 850/1000，避免低档原地启动失败。
- PID 使用位置式整数算法：KP=30，KI=2，KD=0，scale=10，积分限幅 3000，输出 0~1000。启动助推仍保留 500ms，帮助低速档越过启动死区。
- 当前实测闭环效果：手动 LOW 约 186 RPM、MID 约 195 RPM、HIGH 约 200 RPM；自动目标 160 RPM 时约 159 RPM。低速和自动 160 控制效果很好，高档若 PWM 接近上限仍只能到 200 RPM，应把 HIGH 目标视为当前风机/负载可达上限附近，或后续根据实测把档位目标重标定为 186/195/200 附近。
- 常规电机日志已去掉 `ea/eb` 接线电平，保留更有用的 `mode/fan/target/rpm/error/pwm/delta/F/auto_state/backflow/alarm/boost/pid`。`ea/eb` 仍保留在系统状态里，现场排查编码器接线时可临时加回打印。

## 9. 驱动与 BSP 摘要

`drv_sensor`

- 统一 `SensorDevice_t + SensorOps_t` 接口。
- MQ2：ADC 平均值线性映射为 0~100%。
- SHT30：0x2400 high repeatability，固定等待 20ms，读取 6 字节并校验 CRC8，多项式 0x31，整数换算温湿度。
- SHT30 读失败会置 ERROR，Service 层 deinit/init 后下轮重试。

`drv_actuator`

- 统一 `ActuatorDevice_t + ActuatorOps_t` 接口。
- LED/BEEP 通过 `GPIOActuator_Write()` 根据 active_level 转换逻辑开关。
- RGB 对外只暴露语义颜色，内部组合 R/G/B。

`drv_key`

- 10ms 扫描，30ms 消抖，1500ms 长按。
- 长按已上报后松手不会再补发短按。
1
`drv_motor_pwm`

- TIM2 period 3599，prescaler 0。72MHz 下 PWM 频率约 20kHz。
- 占空比使用 0~1000 permille。
- Stop 会 CCR=0，IN1/IN2=0，STBY=0。

`drv_lcd` + `bsp_spi`

- LCD 是 128x128 ST7735，软件 SPI 只写 SCK/MOSI。
- UI 只使用 5x7 ASCII 字库。
- `ui_service` 用固定宽度行缓存减少闪烁和重复刷屏。

`bsp_power`

- 上电早期用忙等延时，不依赖 FreeRTOS。
- 长按关机最终 `BSP_Power_HoldOff()`，然后关中断死循环，等待松手后硬件断电。

## 10. 已识别风险和待核查点

1. RGB 状态灯已按当前接线和显示需求修正。
   - `board_pins.h` 当前为 R=PC8、G=PC7、B=PC9，按实物灯色校准。
   - `RGB_COLOR_OFF` 表示真正灭灯，`RGB_COLOR_WHITE` 表示三路全亮白色。
   - `control_service` 已加入周期 RGB 刷新：OFF 白色、MANUAL 蓝、AUTO 绿、ALARM 红色闪烁、UPGRADE 紫色、ERROR 红色快闪。

2. 报警模式已接通。
   - `sensor_service` 根据 MQ2 进入/恢复阈值切换 `SYS_MODE_ALARM`。
   - `motor_control_service` 在报警模式强制高速目标。
   - `control_service` 在报警模式控制红灯闪烁和蜂鸣器间歇报警。

3. Bootloader/在线升级只预留。
   - UPGRADE 长按只进入 `SYS_MODE_UPDATE` 并打印日志，没有跳转 Bootloader、CRC32、Flash 写入或 USART2/ESP32 协议。

4. PID 已默认开启。
   - 需要继续现场观察 `ENCODER_COUNTS_PER_REV`、方向符号、启动助推、低速稳态和超调情况。

5. SHT30 温度类型是 `uint8_t`。
   - 业务层说明低温场景可能需要有符号类型；当前 `SHT30_ClampToU8(temp_c, 0, 100)` 会把负温钳位为 0。

6. 日志量偏多时可能影响实时性。
   - 日志走队列比直接 printf 好，但 motor 每 500ms、sensor 每 2s、stack 每 10s 都会输出；串口 115200 下通常可接受，调试结束可关 `TASK_STACK_DEBUG_ENABLE`。

7. `Log_Service_Write()` 在 `log_queue == NULL` 时返回 `errQUEUE_FULL`，语义不精确但不影响运行。

8. `BSP/bsp_tim.h` 注释已修正为 PA15，和实际重映射一致。

9. `git status` 目前因 safe.directory/dubious ownership 被 Git 拒绝。
   - 需要时可执行：`git config --global --add safe.directory 'D:/MCU/Project/基于STM32+FreeRTOS的智能油烟机闭环控制与在线升级系统'`。

10. 当前未在命令行完成 Keil 编译验证。
    - 项目是 Keil/ARMCC V5 工程；本次分析没有运行 MDK 编译。

## 11. 推荐后续工作顺序

1. 修正并实测 RGB OFF 分支，确保 OFF、MANUAL 蓝、AUTO 绿、UPDATE 紫、异常红符合硬件。
2. 记录实测 `gas_percent` 空气基线、烹饪油烟峰值，校准 `AUTO_GAS_BASE/MAX`、报警阈值和防回流阈值。
3. 长时间观察报警恢复后是否应回到原模式，或固定回到 AUTO/OFF。
5. 校准编码器：确认 `ENCODER_COUNTS_PER_REV = 2600` 是否匹配当前电机、减速箱和 TIM4 倍频。
6. 编码器稳定后启用 PID，先限幅/低 KP 调参，再增加 KI；观察启动助推与 PID 积分之间是否冲突。
7. 可选扩展 `SYS_EVT_GAS_ALARM/GAS_NOMAL` 事件统计，把报警进入/退出轨迹集中记录到事件服务。
8. 实现 Bootloader：升级按键进入升级态后，确认跳转地址、向量表、CRC32、Flash 分区和 USART2/ESP32 协议。
9. 长时间运行测试：堆、任务栈水位、传感器异常恢复、按键误触发、电机干扰、断电/重启。

## 12. 快速定位

- 主入口：`User/main.c`
- 任务创建：`Application/app_main.c`
- 全局状态：`Common/system_state.h`
- 事件定义：`Common/message_def.h`
- 引脚映射：`Common/board_pins.h`
- 按键任务：`Application/task_key.c`
- 模式/档位/照明：`Service/control_service.c`
- 传感器服务：`Service/sensor_service.c`
- 自动调速：`Service/auto_control_service.c`
- 防回流：`Service/anti_backflow_service.c`
- 电机控制：`Service/motor_control_service.c`
- PID：`Service/pid_service.c`
- 测速：`Service/speed_service.c`
- LCD UI：`Service/ui_service.c`
- 日志：`Service/log_service.c` + `Application/task_log.c`
- 电源：`Application/power_task.c` + `BSP/bsp_power.c`
- RGB/照明/蜂鸣器：`Driver/drv_actuator.c`
- 电机 PWM：`Driver/drv_motor_pwm.c` + `BSP/bsp_tim.c`
- 编码器：`Driver/drv_encoder.c` + `BSP/bsp_tim.c`
- MQ2/SHT30：`Driver/drv_sensor.c` + `BSP/bsp_adc.c` + `BSP/bsp_i2c.c`
- LCD：`Driver/drv_lcd.c` + `BSP/bsp_spi.c`
