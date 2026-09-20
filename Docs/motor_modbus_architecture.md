# 电机与 Modbus RTU 架构说明

## 1. 硬件与通信配置

当前板级电机总线使用 **USART3** 连接自动收发的 TTL 转 RS485 模块。
自动收发电路根据 UART 的发送活动切换收发方向，因此软件不配置也不操作 DE/RE 引脚。

当前串口参数为：

- 波特率：19200 bit/s；
- 数据位：8；
- 校验：无校验（8N1）；
- 停止位：1；
- 总线设备：`BSP_RS485_DEVICE_NAME` 对应的 `rs485` UART 适配器。

三个设备挂在同一条 RS485 总线，通过不同 Modbus 从站地址区分：

| 设备 | Board 实例 | 从站地址 | 驱动 |
| --- | --- | ---: | --- |
| PMC006B6 步进电机 1 | `g_motor_stepper_1` | 1 | `motor_stepper` |
| PMC006B6 步进电机 2 | `g_motor_stepper_2` | 2 | `motor_stepper` |
| YZ-AIM 时代电机 | `g_motor_era` | 3 | `motor_era` |

地址配置集中在 `Core/Board/motors.c`，业务代码只获得 `struct motor_base *`，不直接依赖具体设备结构体。

## 2. 分层职责

```text
Board
  └─ motor_base
       ├─ motor_ops              生命周期和安全操作
       ├─ motor_motion_ops       运动意图
       ├─ motor_feedback_ops     设备反馈
       └─ motor_config_ops       模式和参数配置
            └─ motor_stepper / motor_era
                 └─ motor_modbus_endpoint
                      └─ modbus_bus
                           └─ libmodbus + UART3 RS485 适配层
```

### `motor_base`

`motor_base` 只保存所有电机都能理解的公共信息：名称、能力位、四组操作表、初始化状态、最近一次命令影子状态和最近一次错误码。

Modbus 从站地址不放在基类中，而放在 `motor_modbus_endpoint`：

```c
struct motor_modbus_endpoint {
    struct modbus_bus *bus;
    uint8_t slave_id;
};
```

这样以后增加 CAN、脉冲或其他总线驱动时，不需要让公共基类依赖 Modbus。

### 反馈有效性和状态

`motor_status.valid_fields` 表示本次读取成功得到哪些数据；`state_flags` 表示设备状态。
例如，速度真实读到 0 时，速度有效位仍然可以置位；没有读取速度时不能用 0 伪造数据。

驱动缓存也有独立的有效位。只有对应 Modbus 读写成功后，才更新缓存和有效位；事务失败不会更新软件状态。

`commanded_enabled` 和 `commanded_running` 仅表示最近一次成功发出的命令，不等价于设备实时反馈。
实时反馈应优先读取 `motor_status.state_flags`。

## 3. Modbus 总线与事务锁

所有标准和自定义 Modbus 操作都必须经过 `modbus_bus`：

- 标准操作：`modbus_bus_read_holding()`、`modbus_bus_write_register()`、`modbus_bus_write_registers()`；
- 自定义功能码：`modbus_bus_raw_transaction()`。

一个 `modbus_bus` 对象由两个步进电机和一个时代电机共享。总线层在“设置从站地址、发送请求、接收响应、校验响应”整个事务期间持有互斥锁，避免多个任务交叉发送和接收。

原始事务的约定如下：

- `request_data` 只包含功能码之后的数据；
- `request_data` 不包含从站地址、功能码和 CRC；
- 总线层负责拼接地址和功能码，并由 libmodbus RTU 后端生成/校验 CRC；
- `response_data` 保存完整响应帧；
- 总线层校验从站地址、功能码、异常功能码、响应长度和 CRC；
- 驱动层不直接调用 UART、`BSP_Rs485_Send()` 或 `UART_HandleTypeDef`。

## 4. 19200 波特率的超时

当前 `Core/BSP/RS485/bsp_rs485_conf.h` 中使用：

```c
#define BSP_RS485_MODBUS_RESPONSE_TIMEOUT_MS 500U
#define BSP_RS485_MODBUS_BYTE_TIMEOUT_MS       5U
```

19200、8N1 时一个字符约 0.52 ms，Modbus RTU 规定的 3.5 字符帧间隔约 1.82 ms。5 ms byte timeout 为中断、任务切换和 RS485 收发器延迟留出余量；500 ms response timeout 用于等待设备响应。

项目配置宏的单位是毫秒；传给 libmodbus `modbus_set_response_timeout()` 和 `modbus_set_byte_timeout()` 时转换为微秒。UART BSP 的 `HAL_UART_Receive()` 超时参数仍使用毫秒，不能直接传 FreeRTOS tick。

自动收发 RS485 不需要软件延时切换 DE/RE。每笔事务结束后由总线适配层清理接收残留，避免上一帧污染下一次请求。

## 5. 设备原生单位和已实现功能

### PMC006B6

- 位置：控制器原生位置计数；
- 普通速度：pps；
- 高速模式速度：使用手册定义的原生单位；
- 相对位置：公共接口的正负号转换为方向寄存器和无符号位移；
- 绝对位置：有符号 32 位控制器位置；
- 加速度/减速度：手册原生寄存器值；
- `0x6053` 作为普通终止步进指令；快速停止没有伪造实现；
- `0x6000` 写入 `0xFF` 清除全部错误位；
- 运动参数在控制器忙时返回 `MOTOR_ERR_BUSY`。

### YZ-AIM 多圈绝对值电机

- 目标速度和加速度使用手册原生值；
- 当前速度寄存器原始值按 0.1 r/min 解释；公共接口返回手册定义的 r/min；
- 多圈绝对位置通过 `0x16`（低字）和 `0x17`（高字）组合；
- 电流缓存保留寄存器原生值，手册给出的安培换算由上层决定；
- `0x19` 特殊功能只接受手册定义的固定值和自动角度范围；
- `0x78` 相对位置和 `0x7B` 绝对位置通过原始 RTU 事务发送；
- 手册没有确认独立的通用停止/快速停止寄存器，不能把“目标速度写 0”当作安全停止；
- 参数保存按手册要求在停止后连续写入两次 `1`。

底层驱动不进行毫米、角度、减速比等机械换算。将来增加机械轴层时，再在更高层实现 steps、r/min、编码器计数到机械单位的转换。

## 6. Board 初始化和失败回滚

`motors_board_init()` 按以下顺序执行：

1. 创建并连接共享 `modbus_bus`；
2. 创建并初始化 PMC006B6 步进电机 1；
3. 创建并初始化 PMC006B6 步进电机 2；
4. 创建并初始化 YZ-AIM 时代电机；
5. 全部成功后发布三个全局 `motor_base` 指针。

任一步失败时，Board 层先撤销全部全局指针，再按逆序释放已初始化设备和共享总线。这样上层不会看到半初始化对象，也不会拿到已经释放的对象地址。

## 7. 构建与回退

Debug 构建：

```powershell
cmake --fresh --preset Debug
cmake --build --preset Debug --clean-first --parallel 4
```

检查提交状态：

```powershell
git status --short --branch
git log --oneline --decorate --all
```

每个逻辑阶段单独提交。如果需要回退，优先查看目标提交后使用：

```powershell
git log --oneline
git checkout <commit-id>
```

不要在未确认的情况下使用 `git reset --hard`，避免误删工作区代码。
