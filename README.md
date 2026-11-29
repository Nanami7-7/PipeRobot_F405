# PipeRobot_F405RGT6

基于 **STM32F405RGT6** 的管道小车三轴电机控制固件。

本工程的核心职责是：

- 接收上位机通过 USB-TTL 发送的电机控制命令；
- 通过内部 RS485/Modbus 总线控制三台电机；
- 读取位置、速度、报警和运行状态；
- 周期性向上位机主动上报电机状态；
- 通过心跳和通信看门狗避免上位机断开后设备继续执行运动；
- 使用统一的电机基类屏蔽不同电机协议差异。

> 当前工程的重点是“三轴电机控制器固件”，不是完整的整车导航、IMU 或轨迹规划系统。

---

## 1. 系统组成

```text
上位机
  │
  │ USB-TTL / USART1 / 115200 8N1
  ▼
HostTask
  ├── DMA + IDLE 接收
  ├── 协议解析和 CRC 校验
  ├── 心跳与通信看门狗
  ├── 命令准备和响应发送
  └── 电机 Job 队列
          │
          ▼
MotorControlTask
  ├── 安全命令优先处理
  ├── 普通电机命令处理
  ├── 状态采样
  └── Completion 结果发布
          │
          ▼
motor_base
  ├── motor_stepper   PMC006B6 步进电机
  └── motor_era       YZ-AIM 时代电机
          │
          ▼
共享 modbus_bus
          │
          │ UART5 / RS485 / 19200 8N1
          ▼
三台电机控制器
```

HostTask 和 MotorControlTask 已经分离，HostTask 不直接调用电机接口。当前仍然采用“任务级异步、单笔 Modbus 事务级同步”的设计：一笔底层 Modbus 事务执行期间，MotorControlTask 可能等待响应或超时。

---

## 2. 三台电机

| 轴号 | 设备 | 用途 | 控制方式 | 反馈类型 | 位置单位 | 速度单位 |
|---:|---|---|---|---|---|---|
| 1 | PMC006B6 步进电机 | 变径机构 | 开环 | 无反馈 | 控制器原生计数 | pps |
| 2 | PMC006B6 步进电机 | 转台旋转 | 闭环 | 增量式编码器 | 控制器原生计数 | pps |
| 3 | YZ-AIM 时代电机 | 磨角调整 | 设备专用协议 | 多圈绝对值 | 设备原生计数 | 整数 r/min |

当前 Board 层为三台设备创建一个共享的 `modbus_bus`，每台设备拥有独立的 Modbus Endpoint 和电机对象。

轴 2 的增量式闭环配置是当前项目的临时配置，仍需要结合实物和现场通信进一步确认，不是通过软件自动识别得到的结果。

控制方式、反馈类型和工作模式是三个不同概念：

```text
开环/闭环        = 控制方式
无反馈/增量/绝对  = 反馈器类型
位置/速度/PP/PV   = 电机工作模式
```

---

## 3. 上位机通信

### 3.1 物理链路

上位机链路：

```text
USART1 / USB-TTL
115200 8N1
```

电机内部链路：

```text
UART5 / RS485
19200 8N1
```

UART5 只用于 MCU 与电机控制器之间的通信，不直接暴露给上位机。RS485 使用自动收发方向控制，驱动层不手动切换 DE/RE。

### 3.2 帧格式

协议帧格式为：

```text
A5 5A | version:u8 | type:u8 | sequence:u16 LE |
command:u8 | axis:u8 | payload_length:u16 LE |
payload | CRC16:u16 LE
```

约定：

- 当前协议版本为 `0x01`；
- 请求帧类型为 `0x01`；
- 普通响应帧类型为 `0x81`；
- 状态上报帧类型为 `0x82`；
- CRC 使用 CRC-16/MODBUS；
- CRC 覆盖 `version` 至 `payload`，不覆盖帧头 `A5 5A`；
- Payload 最大 64 字节；
- 完整帧最大 76 字节。

完整的字段定义、响应格式和示例见：

```text
Docs/上位机设计.md
```

### 3.3 当前命令

| 命令 | 数值 | 功能 |
|---|---:|---|
| `GET_DEVICE_INFO` | `0x01` | 查询设备名称、类型和单位等信息 |
| `HEARTBEAT` | `0x02` | 刷新通信看门狗，不返回响应 |
| `CLEAR_WATCHDOG` | `0x03` | 清除看门狗锁存 |
| `ENABLE` | `0x10` | 使能指定电机 |
| `DISABLE` | `0x11` | 禁用指定电机 |
| `MOVE_RELATIVE` | `0x20` | 按有符号位移执行相对运动 |
| `MOVE_ABSOLUTE` | `0x21` | 运动到指定原生位置 |
| `SET_VELOCITY` | `0x22` | 设置速度大小 |
| `STOP` | `0x30` | 尝试停止指定轴 |
| `STOP_ALL` | `0x31` | 逐轴尝试停止全部电机 |
| `GET_STATUS` | `0x40` | 查询指定轴状态 |
| `GET_MODE` | `0x50` | 读取 PMC006B6 工作模式 |
| `SET_MODE` | `0x51` | 设置 PMC006B6 工作模式 |

相对位置统一使用有符号值：

```text
正数 = 正方向
负数 = 反方向
```

速度命令只表示速度大小，不单独表示方向。轴 3 使用整数 `r/min`，轴 1 和轴 2 使用 `pps`。

### 3.4 状态上报和看门狗

设备默认每 500 ms 主动上报每个轴一帧状态，上位机不需要配置上报周期。状态帧不参与普通命令响应匹配，应根据轴号更新对应电机状态。

上位机应每 100 ms 发送一次 `HEARTBEAT`。连续 500 ms 未收到合法心跳后，设备进入 `WATCHDOG_LATCHED` 状态：

1. 停止已确认可以停止的运动；
2. 清空尚未执行的运动命令；
3. 拒绝新的使能、速度和运动命令；
4. 等待合法心跳和 `CLEAR_WATCHDOG`；
5. 不自动恢复之前的使能状态和运动。

`STOP_ALL` 是软件逐轴停止，不是硬件急停，也不保证三轴同步停止。硬件急停仍需要独立的外部安全回路。

---

## 4. 电机软件架构

### 4.1 公共电机基类

文件：

```text
Core/BSP/Motor/motor_base.h
Core/BSP/Motor/motor_base.c
```

`motor_base` 提供设备无关的公共接口：

- 初始化和反初始化；
- 使能、禁用和停止；
- 相对位置运动和绝对位置运动；
- 设置速度、加速度和减速度；
- 读取位置、速度、状态、报警、温度和电流；
- 读取和设置工作模式；
- 能力位检查；
- 电机对象级互斥锁；
- 软件状态和缓存有效性管理；
- 统一错误码。

基类不保存具体 Modbus 从站地址，也不包含 PMC006B6 或 YZ-AIM 的专属寄存器定义。

### 4.2 电机能力和错误处理

初始化时检查：

- 必需的 `init` 回调是否存在；
- 能力位和对应回调是否匹配；
- 对象是否重复初始化；
- 设备配置是否有效。

底层错误会映射为统一的电机错误，例如：

```text
MOTOR_ERR_INVALID
MOTOR_ERR_NOT_INITIALIZED
MOTOR_ERR_NOT_IMPLEMENTED
MOTOR_ERR_TIMEOUT
MOTOR_ERR_IO
MOTOR_ERR_PROTOCOL
MOTOR_ERR_DEVICE
MOTOR_ERR_BUSY
MOTOR_ERR_RANGE
MOTOR_ERR_FAULT
```

读取接口没有实现时返回未实现错误，不修改输出参数，不发送无效 Modbus 帧。

### 4.3 Job、Worker 和 Completion

上位机命令不会直接执行电机事务，而是经过以下过程：

```text
协议帧
  ↓
命令准备
  ↓
host_motor_job
  ↓
安全队列或普通队列
  ↓
MotorControlTask
  ↓
motor_base
  ↓
host_motor_completion
  ↓
响应帧或状态帧
```

安全任务优先于普通运动任务。尚未执行的运动 Job 可以被 `STOP`、`STOP_ALL` 或看门狗动作取消；已经开始的 Modbus 事务必须等待真实结果，不能伪造为已取消。

---

## 5. PMC006B6 步进电机驱动

主要文件：

```text
Core/BSP/Motor/motor_stepper.h
Core/BSP/Motor/motor_stepper.c
Core/BSP/Motor/motor_stepper_extension.h
```

支持的公共运动功能包括：

- 使能和禁用；
- 停止；
- 相对位置运动；
- 绝对位置运动；
- 设置速度；
- 设置加速度和减速度；
- 读取位置、速度和状态；
- 读取报警；
- 读取和设置工作模式。

PMC006B6 工作模式由寄存器 `0x6007` 表示：

| 模式 | 数值 |
|---|---:|
| 位置模式 | `0x00` |
| 速度模式 | `0x01` |
| PP 模式 | `0x04` |
| PV 模式 | `0x05` |

不同模式采用不同的参数寄存器和 BUSY 写入策略，不能用一个统一的“必须空闲”条件限制所有参数。

驱动层还划分了以下 PMC006B6 扩展功能组：

- 系统和基础参数；
- 外部急停和限位；
- GPIO；
- 闭环参数；
- PP/PV 参数；
- 模拟量定位；
- 同步定位；
- 软限位；
- 回零；
- 离线编程。

这些扩展接口属于驱动层能力，当前上位机 V1 协议主要开放通用运动、状态和工作模式功能，并未把全部厂商寄存器直接暴露给上位机。

状态判断遵循以下规则：

- 非 BUSY 不等于目标到达；
- 基础位置模式没有明确到位位时，不设置目标到达；
- PP 模式只有状态字 bit10 可作为目标到达依据；
- 速度模式和 PV 模式不使用目标到达表示运行状态；
- 无反馈开环轴不提供闭环专属反馈数据。

---

## 6. YZ-AIM 时代电机驱动

主要文件：

```text
Core/BSP/Motor/motor_era.h
Core/BSP/Motor/motor_era.c
Core/BSP/Motor/motor_era_protocol.h
Core/BSP/Motor/motor_era_protocol.c
```

时代电机使用专用 Modbus 原始事务：

```text
0x78：相对位置
0x7B：绝对位置
```

驱动层负责：

- 组织专用请求帧；
- 处理响应字节重排；
- 校验地址、功能码、长度和 CRC；
- 区分目标速度与实际速度；
- 读取实际位置；
- 实现轴 3 停止。

当前约定：

```text
0x78 / 0x7B 响应：只作为事务确认
0x16 / 0x17：用于读取实际位置
```

轴 3 的 `STOP` 使用写目标速度 `0` 的方式。写入目标速度为 `0` 不会立即把实际速度缓存改成 `0`，也不会设置目标到达状态。

未经手册和实机确认的快速停止功能不会被伪造为已经支持。

---

## 7. RS485 和 Modbus

主要文件：

```text
Core/BSP/RS485/bsp_rs485.c
Core/BSP/Modbus/uart_device.c
Core/BSP/Modbus/uart_device_rs485.c
Core/BSP/Modbus/modbus_bus.c
Middlewares/libmodbus/
```

Modbus 层负责：

- 标准 Modbus 读写事务；
- 自定义功能码原始事务；
- 固定长度响应接收；
- CRC 生成和校验；
- 异常响应处理；
- 从站地址和功能码检查；
- 总线互斥；
- 广播写事务；
- 超时和通信错误映射。

电机驱动层不直接操作 UART、CRC 或总线锁。三台电机共享同一条 RS485 总线，任意时刻只允许一笔完整事务占用总线。

---

## 8. 工程目录

```text
Core/Src/
    STM32 启动、外设初始化和 FreeRTOS 任务

Core/Board/
    三台电机的 Board 配置、初始化、资源回滚和全局句柄

Core/BSP/Host/
    上位机协议、USART1 传输、Host Service、看门狗、状态上报和电机 Job

Core/BSP/Motor/
    电机公共基类、PMC006B6 驱动和 YZ-AIM 驱动

Core/BSP/Modbus/
    UART 设备适配和共享 Modbus 总线

Core/BSP/RS485/
    RS485 初始化、串口参数校验和自动收发配置

Middlewares/libmodbus/
    Modbus 协议库及固定长度自定义事务支持

tests/host/
    Host C 测试、驱动测试、总线测试和 Board 回滚测试

Docs/
    上位机协议、架构说明、手册资料和协议校验工具
```

---

## 9. 构建和验证

### 9.1 构建 STM32 固件

> 当前权威构建入口是仓库根目录的 CMake 配置，以及由 VSCode 任务/配置调用的这套 CMake 构建。VSCode 负责提供当前开发入口，实际编译和测试由 CMake 驱动。`MDK-ARM/PipeRobot_F405RGT6.uvprojx` 及同目录下的 Keil 配置、备份和调试文件仅保留作历史参考、现场临时检查或兼容维护使用，不是当前权威入口；不删除这些文件，也不要根据 Keil 工程是否能单独编译判断当前主工程状态。软件构建通过只说明构建链通过，不等于硬件功能已经验证。

在工程根目录执行：

```powershell
cmake --fresh --preset Debug
cmake --build --preset Debug --clean-first --parallel 4
```

Release 构建：

```powershell
cmake --fresh --preset Release
cmake --build --preset Release --clean-first --parallel 4
```

### 9.2 构建和运行 Host C 测试

```powershell
cmake -S .\tests\host -B .\build\host-tests -G Ninja
cmake --build .\build\host-tests --parallel 4
ctest --test-dir .\build\host-tests --output-on-failure
```

测试覆盖：

- 电机生命周期；
- Board 初始化回滚；
- Modbus 总线；
- PMC006B6 参数和运动策略；
- YZ-AIM 协议和停止语义；
- Host 协议帧；
- Host 传输层；
- 状态上报；
- 看门狗；
- Job、Worker、Executor 和异步端口；
- Host Service。

### 9.3 协议和架构检查

```powershell
python .\Docs\tools\verify_host_motor_protocol.py

powershell.exe -NoProfile -ExecutionPolicy Bypass `
    -File .\tests\verify_async_architecture_contract.ps1

powershell.exe -NoProfile -ExecutionPolicy Bypass `
    -File .\tests\verify_motor_modbus_protocol.ps1

git diff --check
git status --short --branch
```

---

## 10. 当前限制和待实机确认项

以下内容不能仅凭软件测试视为已经完成：

- 轴 2 的实际编码器类型和闭环行为；
- 三台电机的实际位置单位和反馈精度；
- YZ-AIM 写目标速度 `0` 后的真实停止效果；
- PMC006B6 各模式下参数在线修改限制；
- 外部急停、限位和闭环参数的真实设备行为；
- RS485 实际现场时延和异常恢复时间。

当前明确不包含：

- 真正的非阻塞 Modbus 状态机；
- 多笔 Modbus 事务并行执行；
- 完整轨迹规划和多轴同步运动规划；
- 机械单位换算，例如毫米或角度；
- 硬件急停回路实现；
- 全部厂商扩展参数的上位机协议开放。

---

## 11. 相关文档

- 上位机协议：`Docs/上位机设计.md`
- 电机与 Modbus 架构说明：`Docs/motor_modbus_architecture.md`
- PMC006B6 用户手册：`Docs/管道小车电气资料/电机资料/步进电机/`
- YZ-AIM 用户手册：`Docs/管道小车电气资料/电机资料/时代电机/`

---

## 12. 开发注意事项

1. 上位机只应使用 `Docs/上位机设计.md` 中定义的协议，不应直接构造内部 Modbus 帧。
2. 电机驱动不得直接访问 USART、CRC 或绕过 `modbus_bus`。
3. 运动响应表示命令已被接受，不表示机械运动已经完成。
4. 相对运动响应丢失后不要自动重发，应先查询状态和实际位置。
5. `STOP_ALL` 不是硬件急停，现场安全仍需要独立硬件保护。
6. 修改电机生命周期、Job 队列或看门狗逻辑后，应同时运行固件构建、Host C 测试、协议校验和异步架构检查。
