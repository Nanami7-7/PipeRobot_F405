# PipeRobot_F405RGT6

基于 **STM32F405RGT6**（168 MHz，HSE 8 MHz）的管道机器人主控固件。

一条 RS485 总线带三台 Modbus 电机（变径 / 转台 / 磨角），两路独立 PWM 驱动打磨头和车体，外加辅助 IO、通信看门狗与 W25Q64 诊断历史存储。上位机通过 USB-TTL 以 115200 发命令，固件周期主动上报状态。

---

## 1. 硬件资源与接线

### 1.1 电源与调试

| 功能 | 引脚 | 说明 |
|---|---|---|
| 主供电 | 3.3 V / 5 V / GND | MCU 与逻辑侧；H 桥功率电源独立 |
| SWD | PA13 (SWDIO)、PA14 (SWCLK) | J-Link；长线时用 100 kHz 才稳定 |
| 复位 | NRST | J-Link 复位 |
| 晶振 | HSE 8 MHz | PLL: M=8, N=168, P=2 → **168 MHz** |

### 1.2 主机通信

| 链路 | 引脚 | 参数 | 用途 |
|---|---|---|---|
| **USART1** | PA9 (TX)、PA10 (RX) | 115200 8N1 | 主链路，接 USB-TTL；诊断流 `0x83` 仅从此口输出 |
| **USART2** | PA2 (TX)、PA3 (RX) | 115200 8N1 | 第二链路，命令/响应/状态与 USART1 对等 |

### 1.3 电机总线（RS485）

| 链路 | 引脚 | 参数 | 说明 |
|---|---|---|---|
| **UART5** | PC12 (TX)、PD2 (RX) | 19200 8N1 | 三台电机共用；自动收发 TTL-485 模块，MCU 不控 DE/RE |
| USART3 | PB10 (TX)、PB11 (RX) | 19200 8N1 | 预留，当前未接设备 |

> RS485 总线对终端电阻和偏置敏感，长线或分支多时容易丢帧。固件对读取做重试、对幂等写做 2~3 次重试，但不掩盖真实故障。

### 1.4 PWM 执行器

| 执行器 | PWM 引脚 | 方向引脚 A / B | 安装修正 |
|---|---|---|---|
| **打磨头**（轴 4） | PB0 = TIM3_CH3，20 kHz | PA4 / PA5 | — |
| **车体通道 0** | PB8 = TIM4_CH3，20 kHz | PC0 / PC1 | `BOARD_VEHICLE_INVERT_A = false` |
| **车体通道 1** | PB9 = TIM4_CH4，20 kHz | PC2 / PC3 | `BOARD_VEHICLE_INVERT_B = true`（镜像安装） |

方向真值表（A, B）：

```
1 0  → 正转
0 1  → 反转
0 0  → 停（刹车/滑行，取决于 H 桥型号）
1 1  → 禁止，会造成上下管直通
```

固件写方向时**先写 00 再写目标**，避免换向瞬间出现 11。

### 1.5 辅助 IO 与存储

| 功能 | 引脚 | 状态 |
|---|---|---|
| AUX Q0.0 | PA8 | 原“前进”继电器，车体改 PWM 后**已停用**（命令返回 `NOT_SUPPORTED`） |
| AUX Q0.1 | PC6 | 原“后退”继电器，同上停用 |
| AUX Q0.2 | PC7 | **补光灯**，由 `CAMERA_LIGHT_SET (0x73)` 控制 |
| W25Q64 CS | PB12 | 软件片选 |
| SPI2 | PB13 (SCK)、PB14 (MISO)、PB15 (MOSI) | 模式 3，诊断历史存储 |

### 1.6 接线速查表

| # | MCU 引脚 | 接到 | 备注 |
|---:|---|---|---|
| 1 | PA9 / PA10 | USB-TTL 的 RXD / TXD | 交叉接，共地 |
| 2 | PA2 / PA3 | 第二路 USB-TTL（可选） | 与 USART1 对等 |
| 3 | PC12 / PD2 | TTL-485 模块 DI / RO | 模块自动收发 |
| 4 | PB0 | 打磨 H 桥 PWM 输入 | 20 kHz |
| 5 | PA4 / PA5 | 打磨 H 桥 IN1 / IN2 | 方向 |
| 6 | PB8 / PB9 | 车体两路 H 桥 PWM 输入 | 20 kHz |
| 7 | PC0 / PC1 | 车体通道 0 的 IN1 / IN2 | 方向 |
| 8 | PC2 / PC3 | 车体通道 1 的 IN1 / IN2 | 方向，固件内部取反 |
| 9 | PC7 | 补光灯控制 | 高电平点亮 |
| 10 | PB13/14/15 + PB12 | W25Q64 SCK/MISO/MOSI/CS | 3.3 V 供电 |
| 11 | GND | 所有外设 GND | **必须共地**，否则 PWM 与串口都会异常 |

---

## 2. 执行器一览

| 轴 | 设备 | 用途 | 控制方式 | 反馈 | 减速比 | 限位 |
|---:|---|---|---|---|---|---|
| 1 | PUSI PMC006B6 步进 | 变径（撑开/收缩） | Modbus 开环 | 无 | 1:1 | `[25000, 100000]` 计数 |
| 2 | PUSI PMC006B6 步进 | 转台旋转 | Modbus 闭环 | 增量编码器 | 10:1 | — |
| 3 | 时代 YZ-AIM | 磨角调整 | Modbus 专用功能码 | 多圈绝对值 | 36:1 | ±90° |
| 4 | 直流电机 | 打磨头 | GPIO 方向 + PWM | 无 | — | — |
| — | 双直流电机 | 车体前进/后退 | GPIO 方向 + PWM ×2 | 无 | — | — |

**位置语义**：轴 1 数值越**小**越伸开（25000 = 最大撑开，100000 = 最收缩）。单次 `MOVE_ABSOLUTE` 位移超过 40000 计数会被驱动器拒绝（`0x000B`），需要分段。

**轴 3 单位**：819.2 计数/度（8192 脉冲/圈 × 36）。超出 ±90° 加 1024 计数容差的目标会被 `0x0008 RANGE` 拒绝。

---

## 3. 上位机通信

### 3.1 帧格式

```text
A5 5A | version:u8 | type:u8 | sequence:u16 LE |
command:u8 | axis:u8 | payload_length:u16 LE |
payload | CRC16:u16 LE
```

| 项 | 值 |
|---|---|
| 版本 | `0x01` |
| 类型 | `0x01` 请求 / `0x81` 响应 / `0x82` 状态上报 / `0x83` 诊断分片 |
| CRC | CRC-16/MODBUS，覆盖 `version` 到 `payload`，**不含** `A5 5A` |
| Payload | ≤ 64 字节，整帧 ≤ 76 字节 |

完整字段定义见 `Docs/上位机协议/主机控制与诊断协议.md`，机器可读定义见 `Docs/上位机协议/pipe_robot_protocol.json`（29 条命令 + 9 个被动帧）。

### 3.2 命令分组

| 分组 | 命令 |
|---|---|
| 设备与链路 | `GET_DEVICE_INFO (0x01)`、`HEARTBEAT (0x02)`、`CLEAR_WATCHDOG (0x03)` |
| 单轴使能 | `ENABLE (0x10)`、`DISABLE (0x11)`、`CLEAR_FAULT (0x12)` |
| 运动 | `MOVE_RELATIVE (0x20)`、`MOVE_ABSOLUTE (0x21)`、`SET_VELOCITY (0x22)`、`SET_POSITION (0x23)`、`MOVE_RELATIVE_DEGREES (0x24)`、`SET_ZERO (0x25)`、`MOVE_ABSOLUTE_DEGREES (0x26)` |
| 停止 | `STOP (0x30)`、`STOP_ALL (0x31)` |
| 状态与模式 | `GET_STATUS (0x40)`、`GET_MODE (0x50)`、`SET_MODE (0x51)` |
| 调试 | `READ_REGISTER (0x60)` |
| 打磨电机 | `SET_DC_OUTPUT (0x75)` |
| 车体 | `SET_VEHICLE (0x76)`、`STOP_VEHICLE (0x77)`、`GET_VEHICLE_STATUS (0x78)`、`CLEAR_VEHICLE_FAULT (0x79)` |
| 辅助 IO | `CAMERA_LIGHT_SET (0x73)`、`GET_AUX_STATUS (0x74)` |
| 诊断 | `GET_REBOOT_DIAGNOSTIC (0x80)`、`ACK_REBOOT_DIAGNOSTIC (0x81)`、`CLEAR_REBOOT_DIAGNOSTIC (0x82)` |

`AUX_FORWARD (0x70)` / `AUX_REVERSE (0x71)` / `AUX_STOP (0x72)` 保留命令码但**返回 `NOT_SUPPORTED`**——对应继电器已由 PWM 车体驱动取代。

### 3.3 状态上报

设备每 500 ms 为每个轴上报一帧 `type=0x82`：

| 轴 | payload | 内容 |
|---|---|---|
| 1~3 | 40 字节 | 结果码、有效掩码、状态位、报警、位置、编码器、速度、电流、温度 |
| 4 | 28 字节 | 结果码、有效掩码、状态位、电压、故障码、输出模式、实际占空比 |

轴号在帧头 `axis` 字段，上位机按轴号分发即可，不需要请求。

### 3.4 看门狗语义

上位机应每 **100 ms** 发一次 `HEARTBEAT`。连续 **500 ms** 无合法心跳后：

1. 停止已确认可停止的运动；
2. 清空未执行的运动 Job；
3. 拒绝新的使能、速度和运动命令；
4. 等待合法心跳 **和** `CLEAR_WATCHDOG`，**不会自动恢复**。

解锁后系统会自动跟进清除电机侧的锁存（打磨与车体），不需要额外的清故障命令。

`STOP_ALL` 是软件逐轴停止，**不是硬件急停**，现场必须另有独立安全回路。

---

## 4. 软件分层

```text
上位机
  │ USB-TTL / USART1·USART2 / 115200
  ▼
HostTask        DMA + IDLE 接收 → CRC 校验 → 心跳/看门狗 → Job 队列
  │
  ▼
MotorControlTask  安全命令优先 → 运动命令 → 状态采样 → Completion
  │
  ├── motor_base ──┬── motor_stepper   PMC006B6
  │                └── motor_era       YZ-AIM
  │        ▼
  │    共享 modbus_bus ── UART5 / RS485 / 19200 ── 三台电机
  │
  ├── dc_motor          打磨头（PWM + 方向，含自动换向状态机）
  └── vehicle_drive     车体（双通道 PWM，斜坡 + 换向 guard）
```

HostTask 不直接碰电机。命令走 Job 队列，MotorControlTask 串行执行 Modbus 事务——异步在任务级，同步在单笔事务级。

### 4.1 打磨电机（轴 4）

- **自动换向**：正转中直接发反转，固件先刹车、等 100 ms guard、再执行反向，一条命令完成，不会让 H 桥在电机还在转时反接。
- **刹车忽略占空比**：`BRAKE` / `COAST` 时传任何 duty 都被当作 0，不报参数错误。
- 挂起的反向目标在 `STOP` / `DISABLE` / 看门狗锁存时被清除，不会事后自己转起来。

### 4.2 车体

- 两通道强制同占空比、方向互补，**不支持差速转向**。
- 内部斜坡：1 秒从 0 线性升到目标占空比。
- 换向自动降速 → 刹车 → 100 ms guard → 反向。
- 看门狗锁存时整体置为安全态。

---

## 5. 工程目录

```text
Core/Src/            STM32 初始化、FreeRTOS 任务
Core/Board/          板级配置：电机表、PWM 通道、辅助 IO 绑定、演示序列
Core/BSP/Host/       主机协议、双路传输、看门狗、状态上报、Job 与执行器
Core/BSP/Motor/      motor_base、PMC006B6、YZ-AIM、dc_motor、vehicle_drive
Core/BSP/Modbus/     UART 设备适配与共享总线
Core/BSP/RS485/      RS485 初始化与串口参数校验
Core/BSP/AuxIO/      辅助 IO（补光灯等）
Core/BSP/Diagnostics/ 故障事件、诊断快照、重启诊断
Core/BSP/Storage/    W25Q64 NOR 与诊断历史存储
Core/BSP/Watchdog/   通信看门狗、IWDG、复位捕获
Middlewares/         FreeRTOS 与 libmodbus
tools/pipe_robot_serial_assistant/  上位机参考实现（PySide6 串口监视器）
tests/host/          35 套主机侧 C 单元测试
Docs/                协议、验收标准、执行蓝图、硬件资料
```

上位机目录说明：

| 文件 | 作用 |
|---|---|
| `app/serial_console.py` | 主界面：状态表、命令列表、通讯记录、状态灯 |
| `app/protocol_core.py` | 帧编解码、CRC、变量替换 |
| `app/pipe_robot_protocol.json` | 协议定义（与 `Docs/上位机协议/` 同一份内容） |
| `app/themes.py`、`app/i18n_extra.py` | 主题与中英文文案 |
| `launch.ps1` | 首次运行自动建 venv 并安装 PySide6 + pyserial |

这份代码是日常调试用同一套，可直接读取本工程协议、无需改动。

---

## 6. 构建与测试

### 6.1 环境要求

| 依赖 | 要求 | 自检 |
|---|---|---|
| CMake | ≥ 3.22（presets v3） | `cmake --version` |
| Ninja | 在 PATH 中 | `ninja --version` |
| `arm-none-eabi-gcc` | 在 PATH 中 | `arm-none-eabi-gcc --version` |
| SEGGER J-Link | 仅烧录需要，含 `JLink.exe` | — |

工具链由 `cmake/gcc-arm-none-eabi.cmake` 以 `arm-none-eabi-` **前缀**从 PATH 查找，不写死安装路径，也不需要在命令行额外传 `-DCMAKE_C_COMPILER`。实测 GCC 15.3 与 CMake 4.x 可正常编译。

### 6.2 构建固件

台架调试用 `Bench`（W25Q64 有坏块时也能正常跑运动）：

```powershell
cmake --preset Bench
cmake --build --preset Bench --parallel 8
```

产品位于 `build/Bench/PipeRobot_F405RGT6.elf`（同时生成 `.bin` / `.hex`）。

> **为什么不默认用 `Debug`**：`Debug` / `Release` / `Product` 都开启运动日志——运动命令会**先写 W25Q64 成功后才执行**，写入失败就返回 `0x0013 STORAGE`，运动不会发生。台架板 W25Q64 的 slot5 存在坏单元，用它时日志提交大概率失败，运动命令随之被拒。`Bench` 跳过日志，只验证运动本身。W25Q64 修好后再切回 `Product`。

### 6.3 预设选择

| 预设 | 编译 | 演示序列 | 运动日志 | 适用场景 |
|---|---|---|---|---|
| `Bench` | Debug | 关 | **跳过** | 台架调试，W25Q64 有坏块 |
| `Debug` | Debug | 关 | 开 | 台架调试，W25Q64 正常，需要符号 |
| `Release` | Release | 关 | 开 | 发布构建 |
| `Product` | Release | 关 | 开 | 现场部署 |
| `Demo` | Debug | **开** | 跳过 | 上电自动跑三轴序列 |

切换预设只需改命令里的名字，例如 `cmake --preset Product`。

烧录用 J-Link Commander 脚本（`flash.jlink`）：

```text
si SWD
speed 1000
device STM32F405RG
connect
h
loadfile build/Bench/PipeRobot_F405RGT6.elf
r
g
qc
```

```powershell
& "C:\Program Files\SEGGER\JLink\JLink.exe" -CommanderScript flash.jlink
```

`JLink.exe` 的路径按实际安装位置调整（J-Link 软件不同版本的目录名会带版本号）。

判断烧录成功看输出里的 `O.K.`，且没有 `Error occurred` / `Failed to`。

### 6.4 烧录前自检

三个开关都由预设固定，不需要手工传 `-D`：`DEMO_AXIS_SEQUENCE=ON` 把演示任务编进固件并上电自动运行；`BENCH_SKIP_MOTION_JOURNAL=ON` 跳过 W25Q64 运动日志。

**缓存不会污染**：`cmake --preset <名>` 会覆盖 `build/<名>/CMakeCache.txt` 里的历史值。实测把 `build/Debug` 手工改成 `ON` 后再 configure，会被纠正回 `OFF`，**不需要 `--fresh`**。每个预设使用独立的 `build/<预设名>/` 目录，切换模式互不影响。

configure 结束时会打印当前模式，这是最直接的确认：

```text
-- DEMO_AXIS_SEQUENCE=OFF -> 实际使用模式：上电静默，只执行上位机命令
```

烧录前确认两件事：

1. 最近一次 configure 的输出是 `DEMO_AXIS_SEQUENCE=OFF`（要跑演示才用 `Demo` 预设）；
2. elf 是刚编译的，不是上一次留下的：

```powershell
Get-Item build\Bench\PipeRobot_F405RGT6.elf | Select-Object LastWriteTime
```

可选：直接检查固件里有没有演示代码。

```powershell
arm-none-eabi-nm build\Demo\PipeRobot_F405RGT6.elf  | findstr /i demo   # 有输出
arm-none-eabi-nm build\Debug\PipeRobot_F405RGT6.elf | findstr /i demo   # 无输出
```

### 6.5 运行单元测试

```powershell
cmake -S tests/host -B tests/host/build -G Ninja
cmake --build tests/host/build --parallel 8
ctest --test-dir tests/host/build --output-on-failure
```

35 套用例覆盖：电机生命周期、Board 初始化回滚、Modbus 总线、PMC006B6 参数策略、YZ-AIM 协议与停止语义、主机协议帧与黄金帧、传输层、状态上报、看门狗、Job/Worker/Executor、Host Service、`dc_motor` 换向状态机、`vehicle_drive` 斜坡与 guard、`board_pwm_controls` 方向互锁、`aux_io`、诊断与存储。

### 6.6 协议一致性检查

```powershell
python Docs/tools/verify_host_protocol_golden_frames.py
python Docs/tools/verify_host_aux_diagnostic_protocol.py
python Docs/tools/verify_host_motor_protocol.py
```

---

## 7. 已知限制

以下内容不能仅凭软件测试认为已完成：

- 轴 2 的实际编码器类型与闭环行为；
- 三台电机的实际位置单位与反馈精度；
- YZ-AIM 写目标速度 0 后的真实停止效果；
- PMC006B6 各模式下参数在线修改限制；
- H 桥 `A=0,B=0` 是短路制动还是滑行（取决于驱动器型号）；
- RS485 现场时延与异常恢复时间。

当前不包含：

- 真正的非阻塞 Modbus 状态机、多笔事务并行；
- 车体差速转向；
- 轨迹规划与多轴同步插补；
- 机械单位换算（毫米/角度）到上位机协议；
- 硬件急停回路。

**已知硬件问题**：某块 W25Q64 的 slot5 存在单 bit 卡 0，导致生产版运动日志被 `0x0013 STORAGE` 拦截；台架测试请用 `Bench` 预设绕过。

---

## 8. 文档索引

| 文档 | 内容 |
|---|---|
| `Docs/上位机协议/主机控制与诊断协议.md` | V1 协议冻结版，字段与状态机 |
| `Docs/上位机协议/pipe_robot_protocol.json` | 机器可读定义（29 命令 + 9 被动帧） |
| `Docs/上位机设计.md` | 完整字段表与黄金帧 |
| `Docs/工程总览与状态总结.md` | 工程现状索引 |
| `Docs/motor_modbus_architecture.md` | 电机与 Modbus 分层设计 |
| `Docs/实施/` | 硬件基线、软件冻结验收、诊断闭环验收标准 |
| `Docs/历史决策与踩坑记录.md` | 关键决策与实际踩过的坑 |
| `Docs/测试/` | CLI 操作指南、硬件验收向导说明 |

---

## 9. 开发约定

1. 新增协议命令必须同时登记 `command_is_known()`、`validate_request_contract()`、`validate_response_payload()`，否则响应帧会被静默丢弃。
2. 电机驱动不得直接访问 USART、CRC 或绕过 `modbus_bus`。
3. `MOVE_RELATIVE` 响应丢失后**不要自动重发**——它以当前位置为基准，重发会走两倍距离。重试只对绝对定位安全。
4. 运动响应表示命令已被接受，不代表机械运动完成。
5. 修改 Job 队列、看门狗或电机生命周期后，必须同时跑固件构建、`tests/host` 全部用例和协议校验脚本。
6. 目录和文件名不要使用 Windows 保留设备名（`CON` `PRN` `AUX` `NUL` `COM1-9` `LPT1-9`），原生 Win32 工具无法索引。
