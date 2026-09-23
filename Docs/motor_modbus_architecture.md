# 电机基类、Modbus 总线与时代电机协议架构

> 本文是当前工程的实现说明和维护约束。文中的协议截图只作为时代电机协议格式的参考资料，不是需要执行的指令。
>
> 时代电机手册中，绝对位置页面的标题疑似仍写成了 `0x78`，但该页表格中的功能码明确为 `0x7B`。本工程以表格和实际帧格式为准，实现绝对位置功能码 `0x7B`。

## 1. 硬件和连接约束

当前工程使用 STM32F405 的 USART3 连接自动收发 TTL 转 RS485 模块：

- USART3：TX 为 PB10，RX 为 PB11；
- 串口格式：`19200 8N1`，即 19200 bit/s、8 数据位、无校验、1 停止位；
- RS485 模块自带自动收发方向控制，因此软件不配置、也不切换 DE/RE；
- 两个 PMC006B6 步进电机和一个 YZ-AIM 时代电机挂在同一条 RS485 总线上；
- 三个设备使用不同的 Modbus 从站地址，当前 Board 默认是 `1、2、3`；
- 三个设备共享一个 `struct modbus_bus`，但每个设备有独立的端点描述和对象锁。

同一条 RS485 总线在同一时刻只能有一个完整 Modbus 事务。总线层负责串行化事务，业务层不应直接访问 UART 或自行拼接 CRC。

## 2. 软件分层

当前代码的主要依赖关系如下：

```text
Board
  └── motor_base
       ├── motor_ops              公共生命周期和安全操作
       ├── motor_motion_ops       运动意图
       ├── motor_feedback_ops     反馈数据
       └── motor_config_ops       模式和参数配置
            ├── motor_stepper     PMC006B6 协议
            └── motor_era         YZ-AIM 公共业务
                 └── motor_era_protocol
                      └── motor_modbus_endpoint
                           └── modbus_bus
                                └── libmodbus + USART3 RS485
```

各层职责必须保持清晰：

- **Board 层**：创建总线和三个具体对象，配置地址，执行初始化和失败回滚，全部成功后才发布全局基类指针；
- **motor_base 层**：提供公共 API、能力校验、对象锁、软件影子状态和统一错误语义；
- **具体电机驱动**：把运动意图翻译为设备手册规定的寄存器或专用帧；
- **motor_era_protocol 层**：只组织和解析时代电机 `0x78/0x7B` 数据，不向普通业务层暴露专用接口；
- **modbus_bus 层**：管理一个 libmodbus 上下文、总线互斥锁、标准功能码和原始 RTU 事务；
- **libmodbus/RS485 适配层**：负责 RTU 帧发送、接收、CRC 和底层 UART 调用。

驱动层不得调用 `BSP_Rs485_Send()`、`BSP_Rs485_Recv()`、`UART_HandleTypeDef`、`UART_TypeDef`，也不得自己计算或校验 CRC。

## 3. 公共电机基类

### 3.1 四组 ops

`motor_base` 通过四组操作表表达不同职责，避免把所有设备专用功能堆进一个巨大结构体。

`motor_ops` 只放公共生命周期和安全操作：

```c
struct motor_ops {
    int (*init)(struct motor_base *me);
    int (*deinit)(struct motor_base *me);

    int (*enable)(struct motor_base *me);
    int (*disable)(struct motor_base *me);

    int (*stop)(struct motor_base *me);
    int (*quick_stop)(struct motor_base *me);

    int (*reset)(struct motor_base *me);
    int (*clear_fault)(struct motor_base *me);
};
```

`init` 是必选回调。`disable`、`stop`、`quick_stop`、`clear_fault` 等安全操作只有在设备协议明确支持时才声明能力并提供实现，不能通过“写速度 0”伪装成快速停止。

运动操作只描述调用者的意图：

```c
struct motor_motion_ops {
    int (*move_relative)(struct motor_base *me, int64_t position);
    int (*move_absolute)(struct motor_base *me, int64_t position);
    int (*set_velocity)(struct motor_base *me, int32_t velocity);
    int (*set_acceleration)(struct motor_base *me, uint32_t acceleration);
    int (*set_deceleration)(struct motor_base *me, uint32_t deceleration);
    int (*home)(struct motor_base *me);
};
```

反馈操作只负责读取数据：

```c
struct motor_feedback_ops {
    int (*get_position)(struct motor_base *me, int64_t *position);
    int (*get_encoder_position)(struct motor_base *me, int64_t *position);
    int (*get_velocity)(struct motor_base *me, int32_t *velocity);
    int (*get_current)(struct motor_base *me, int32_t *current);
    int (*get_temperature)(struct motor_base *me, int32_t *temperature);
    int (*get_alarm)(struct motor_base *me, uint32_t *alarm);
    int (*get_status)(struct motor_base *me, struct motor_status *status);
};
```

配置操作处理模式和设备参数：

```c
struct motor_config_ops {
    int (*set_mode)(struct motor_base *me, uint32_t mode);
    int (*get_mode)(struct motor_base *me, uint32_t *mode);
    int (*save_parameters)(struct motor_base *me);
    int (*read_parameter)(struct motor_base *me, uint16_t address,
                          uint32_t *value);
    int (*write_parameter)(struct motor_base *me, uint16_t address,
                           uint32_t value);
};
```

### 3.2 能力位和回调契约

每组 ops 表通过自己的 `capability_mask` 声明本组实际支持的能力，基类在 `motor_base_init()` 中汇总四组掩码，并检查能力位和回调是否一致。例如：

```c
static const struct motor_motion_ops stepper_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_SET_VELOCITY,
    .move_relative = stepper_move_relative,
    .move_absolute = stepper_move_absolute,
    .set_velocity = stepper_set_velocity,
};
```

`MOTOR_CAP_CONTROL_MASK`、`MOTOR_CAP_MOTION_MASK` 等宏表示某组允许出现的能力范围，**不表示该组全部能力都已实现**。每个具体驱动仍只声明自己确实支持、并且有非空回调的能力。

例如：

```text
MOTOR_CAP_ENABLE        必须对应 ops->enable
MOTOR_CAP_MOVE_RELATIVE 必须对应 motion_ops->move_relative
MOTOR_CAP_GET_POSITION  必须对应 feedback_ops->get_position
MOTOR_CAP_HOME          必须对应 motion_ops->home
```

声明了能力但回调为空，提供回调却没有声明能力，或者把某个能力放入错误的 ops 分组，初始化都会返回 `MOTOR_ERR_INVALID`。这样可以在启动阶段发现配置错误，而不是运行到空指针后才故障。

时代电机的 `0x78`、`0x7B` 是 `move_relative()`、`move_absolute()` 的内部协议实现，不单独暴露一个没有类型约束的“通用自定义功能”能力位。

未声明能力的普通可选设置可以没有回调；没有输出参数且不涉及安全动作的可选配置，可以按项目约定静默返回 `MOTOR_OK`。所有读取接口如果没有实现，必须返回 `MOTOR_ERR_NOT_IMPLEMENTED`，不能写入伪造的零值，也不能发送 Modbus 帧。

### 3.3 基类状态的含义

基类保存的是软件影子状态，不是设备实时反馈：

```c
struct motor_base {
    const char *name;
    motor_capability_mask_t capabilities;

    const struct motor_ops *ops;
    const struct motor_motion_ops *motion_ops;
    const struct motor_feedback_ops *feedback_ops;
    const struct motor_config_ops *config_ops;

    bool is_initialized;
    bool commanded_enabled;
    bool motion_requested;
    int last_error;
    SemaphoreHandle_t mutex;
};
```

字段语义：

- `is_initialized`：驱动初始化回调已经成功完成；
- `commanded_enabled`：最近一次使能或禁用命令成功后的软件影子，不代表设备当前反馈；
- `motion_requested`：最近一次相对运动、绝对运动或回零请求已经成功提交，不代表已经到位；
- `last_error`：最近一次公共包装函数返回的错误；
- `mutex`：该电机对象自己的互斥锁。

`set_velocity()`、`set_acceleration()`、`set_deceleration()`、`get_status()`、`get_velocity()` 不得修改 `motion_requested`。只有运动请求成功提交时才更新该字段；失败时保留旧状态。

### 3.4 反馈有效性和设备状态分离

```c
struct motor_status {
    uint32_t valid_fields;
    uint32_t state_flags;
    uint32_t alarm_code;

    int64_t position;
    int32_t velocity;
    int32_t current;
    int32_t temperature;
};
```

`valid_fields` 表示某个数据字段是否真的读取成功，`state_flags` 表示设备状态。这样可以区分“真实速度为 0”和“速度没有读取或设备不支持”。驱动不能因为某个字段不支持，就把该字段填成 0 并标记为有效。

读取失败时，输出参数和驱动缓存都保持原值。调用者必须先检查 `valid_fields`，再使用对应字段。

## 4. 电机对象锁和总线锁

每个电机对象在 `motor_base` 中拥有一个 FreeRTOS mutex，默认等待时间为 `MOTOR_OBJECT_LOCK_TIMEOUT_MS = 100U`。所有公共包装函数都遵循以下顺序：

```text
检查参数和初始化状态
    -> 获取电机对象锁
        -> 驱动组装请求
        -> 调用 modbus_bus，完成整笔事务
        -> 解析响应并更新具体驱动缓存
        -> 根据返回值更新基类影子状态
    -> 释放电机对象锁
```

锁的嵌套顺序固定为：

```text
电机对象锁 -> Modbus 总线锁 -> UART/RS485 底层
```

不能反过来持有总线锁再等待电机对象锁，否则多个设备并发访问时可能形成死锁。驱动内部不得再次调用同一个公共包装函数，避免递归获取对象锁。对象锁获取超时返回 `MOTOR_ERR_BUSY`。

总线锁必须覆盖 `set_slave`、发送请求、等待完整响应、CRC/地址/功能码校验和响应复制。一次事务成功前，不能更新使能状态、运动状态、位置缓存或速度缓存。

安全操作 `disable`、`stop`、`quick_stop`、`reset`、`clear_fault` 没有明确设备协议时必须返回 `MOTOR_ERR_NOT_IMPLEMENTED`，不能静默成功。

## 5. Modbus 总线层

### 5.1 标准事务和原始事务

`modbus_bus` 是三个设备共享的传输对象，内部持有一个 libmodbus `modbus_t` 上下文和一个总线 mutex。标准寄存器访问使用：

```c
modbus_bus_read_holding()
modbus_bus_write_register()
modbus_bus_write_registers()
```

设备专用功能码使用统一的原始事务接口：

```c
struct modbus_raw_request {
    uint8_t slave_id;
    uint8_t function_code;

    const uint8_t *request_data;
    uint16_t request_length;

    uint8_t *response_data;
    uint16_t response_capacity;
    uint16_t expected_response_length;
    uint16_t response_length;
};
```

字段约定必须保持一致：

- `request_data` 只包含功能码之后的数据；
- `request_data` 不包含从站地址、功能码和 CRC；
- `response_data` 保存完整 RTU ADU，即地址、功能码、数据和 CRC；
- `expected_response_length` 是正常响应的完整 ADU 长度；
- 时代电机 `0x78` 和 `0x7B` 的正常响应长度为 8 字节；
- Modbus 异常响应按 RTU 的 5 字节完整帧处理；
- `response_length` 在事务开始时清零，只有完整成功后才写入实际响应长度。

`modbus_bus_raw_transaction()` 的职责是：

```text
获取总线锁
    -> 设置从站地址
    -> 发送地址、功能码、数据和 CRC
    -> 调用固定长度确认接口
    -> 校验正常/异常响应
    -> 复制完整响应帧
释放总线锁
```

驱动层只提供业务数据，不处理 UART、CRC、超时、总线锁和异常响应。

### 5.2 固定长度确认

标准 libmodbus 解析器通常按已知标准功能码解释响应，不能直接依赖它来接收未知的 `0x78`、`0x7B`。工程增加了通用接口：

```c
int modbus_receive_confirmation_fixed(
    modbus_t *ctx,
    uint8_t *response,
    int expected_adu_length,
    uint8_t expected_function);
```

该接口只用于 RTU backend，标准 `0x03`、`0x06`、`0x10` 的既有解析逻辑不变。其处理步骤为：

1. 先读取从站地址和功能码；
2. 校验响应地址与当前事务的从站地址一致；
3. 收到 `expected_function | 0x80` 时，按标准 5 字节异常帧继续接收；
4. 收到正常功能码时，继续读取到调用者指定的完整 ADU 长度；
5. 使用当前 RTU backend 的 CRC 校验函数检查完整帧；
6. 检查地址、功能码、长度和 CRC；
7. 成功时返回完整响应长度；
8. 超时、地址错误、功能码错误、长度错误或 CRC 错误时刷新接收残留并返回错误。

`expected_adu_length` 表示正常响应长度，不把 8 字节写死在 libmodbus 通用接口中。异常帧无论调用者的正常长度是多少，都按 5 字节 RTU ADU 处理。

### 5.3 CRC 和字节序

CRC 由 libmodbus 生成和校验，驱动不能硬编码协议截图中的 CRC 字节。截图中的“CRC 高位/低位”标注与 RTU 线上发送顺序可能造成误读，实际线帧必须交给 libmodbus 的 backend 处理。

同样，32 位数据不能依赖裸指针强制转换。驱动应明确写出每个字节的含义，避免 STM32 对齐、大小端和设备字节序差异导致错误。

## 6. 时代电机协议模块

### 6.1 模块边界

时代电机的专用帧组织和解析放在：

```text
Core/BSP/Motor/motor_era_protocol.h
Core/BSP/Motor/motor_era_protocol.c
```

模块只被 `motor_era.c` 使用，普通业务层仍然只调用：

```c
motor_move_relative(g_motor_era, position);
motor_move_absolute(g_motor_era, position);
```

协议模块内部接口包括：

```c
int motor_era_protocol_write_relative_position(struct motor_era *self,
                                                int32_t position);
int motor_era_protocol_write_absolute_position(struct motor_era *self,
                                               int32_t position);
int motor_era_protocol_parse_position_response(uint8_t expected_function,
                                               const uint8_t *response,
                                               uint16_t response_length,
                                               int32_t *position);
```

这些函数不应向 Board 层或普通应用头文件导出。它们只负责时代电机业务数据的编码和解码，底层事务仍统一通过 `modbus_bus_raw_transaction()` 完成。

### 6.2 0x78 增量位置

请求的业务数据是一个 32 位位置值，按普通大端顺序放在功能码之后：

```text
地址 功能码 位置[31:24] 位置[23:16] 位置[15:8] 位置[7:0] CRC...
01   78     P31          P23          P15         P7         ...
```

正常响应为 8 字节完整 RTU 帧，响应位置字节顺序按照手册格式重排：

```text
地址 功能码 P15:8 P7:0 P31:24 P23:16 CRC...
01   78     B1    B0   B3     B2      ...
```

### 6.3 0x7B 绝对位置

请求格式与增量位置类似，只是功能码为 `0x7B`：

```text
地址 功能码 位置[31:24] 位置[23:16] 位置[15:8] 位置[7:0] CRC...
01   7B     P31          P23          P15         P7         ...
```

响应同样使用手册规定的特殊顺序：

```text
地址 功能码 P15:8 P7:0 P31:24 P23:16 CRC...
01   7B     B1    B0   B3     B2      ...
```

当前解析逻辑等价于：

```c
uint32_t raw_position =
    ((uint32_t)response[4] << 24) |
    ((uint32_t)response[5] << 16) |
    ((uint32_t)response[2] << 8)  |
    ((uint32_t)response[3]);
```

之后按设备位置定义转换为 `int32_t`。响应长度、地址、功能码和 CRC 已经由总线层确认，协议模块只解析位置字段。

> 注意：绝对位置页面的截图标题疑似把功能码写成了 `0x78`，但表格数据行明确是 `0x7B`，因此代码严格使用 `0x7B`。

### 6.4 缓存更新规则

时代电机位置缓存只在以下条件全部满足后更新：

- 原始请求成功发送；
- 收到完整 8 字节正常响应；
- 地址和功能码正确；
- CRC 校验成功；
- 位置字节解析成功。

任意一步失败，都保留旧位置和旧的缓存有效位。不能因为命令已经发送，就把未确认的位置写入软件缓存。

时代电机标准寄存器映射集中在驱动中，当前已确认的典型用途为：

| 地址 | 用途 |
| --- | --- |
| `0x01` | 驱动器输出使能 |
| `0x02` | 目标速度 |
| `0x03` | 加速度 |
| `0x0A` | 设置多圈原点 |
| `0x0E` | 报警代码 |
| `0x0F` | 当前电流 |
| `0x10` | 当前速度 |
| `0x14` | 保存参数 |
| `0x16~0x17` | 多圈绝对位置 |
| `0x19` | 特殊功能 |

具体写入值仍必须以设备手册为准，不能仅凭寄存器地址推断未确认的控制语义。

## 7. PMC006B6 步进电机

PMC006B6 驱动同样只通过 `motor_modbus_endpoint` 和 `modbus_bus` 访问设备，不直接持有 UART 句柄。驱动接口保持设备原生单位：

- 位置使用控制器原生位置计数或 steps；
- 普通速度使用手册规定的 pps；
- 高速或力矩模式使用手册规定的原生单位；
- 加速度和减速度使用设备规定的原生档位或数值；
- 不在底层驱动中换算为毫米、角度、减速机输出轴速度。

PMC006B6 的 32 位位置或速度字段必须明确高低寄存器。例如一个 32 位量由高 16 位寄存器和低 16 位寄存器组成时，应分别读取并使用移位、按位或操作重新组合，不能把寄存器数组强制转换为 `int32_t *`。

PP/PV 等设备专用配置放在 `motor_stepper` 的私有实现中。设备忙时不能修改参数的操作返回 `MOTOR_ERR_BUSY`，不静默覆盖当前运动参数。停止操作只有在手册明确提供 Halt 或等效控制字语义时才实现；如果当前模式或协议没有明确停止动作，公共 `motor_stop()` 或 `motor_quick_stop()` 返回 `MOTOR_ERR_NOT_IMPLEMENTED`。

## 8. Board 初始化和资源所有权

`Core/Board/motors.c` 是 RS485、Modbus 和电机对象初始化链路的唯一入口。启动顺序为：

```text
FreeRTOS 内核对象可创建
    -> motors_board_init()
        -> BSP_Rs485_Init(19200, 'N', 8, 1)
        -> modbus_bus_init()
        -> 初始化两个 PMC006B6
        -> 初始化一个 YZ-AIM
        -> 全部成功后发布全局 motor_base 指针
```

三个对象共享同一个 `struct modbus_bus`，但各自拥有：

```text
struct motor_modbus_endpoint
    ├── bus
    └── slave_id

struct motor_base
    └── mutex
```

全局指针在所有设备成功前保持 `NULL`。任意一步失败时按逆序清理已经创建的设备、总线和 RS485 资源，且清理期间不发布半初始化对象。清理完成后再次调用 Board 初始化仍应从干净状态开始。

`freertos.c` 不再单独初始化 RS485，避免与 Board 层重复创建或重复连接同一个 UART3/Modbus 上下文。这样可以明确初始化所有权，也能保证初始化错误从底层向 Board 调用者传播。

## 9. 19200 8N1、超时和自动收发

### 9.1 串口格式

当前固定配置为：

```text
波特率：19200
数据位：8
校验：None
停止位：1
```

RS485 初始化会校验调用参数和当前 USART3 HAL 配置。参数不支持或 HAL 初始化失败时返回错误，不再静默忽略传入的校验位、数据位和停止位参数。

自动收发电路负责方向控制，因此：

- 不配置 DE；
- 不配置 RE；
- 不在驱动层切换收发方向；
- 发送完成、接收等待和帧间隔由 UART/RS485 适配层和 libmodbus 完成。

### 9.2 默认超时

当前工程配置：

```c
#define BSP_RS485_MODBUS_RESPONSE_TIMEOUT_MS 500U
#define BSP_RS485_MODBUS_BYTE_TIMEOUT_MS 5U
```

在 19200、8N1 下，一个字符大约需要 `10 / 19200 = 0.5208 ms`，Modbus RTU 的 3.5 字符帧间隔约为 `1.82 ms`。这里使用 5 ms byte timeout，是为了给中断、RTOS 调度和自动收发电路留出余量；500 ms response timeout 用于等待设备完成一次完整事务。

这些值不是所有设备都必须永久使用的最优值。若现场设备响应较慢，可以提高 response timeout；若线路噪声或任务调度造成分段接收，应先检查物理层、UART 中断和 byte timeout，再盲目放大超时。

libmodbus 的 timeout 使用秒和微秒表示，工程会把毫秒配置转换为对应的微秒参数。FreeRTOS 延时或锁等待必须使用 `pdMS_TO_TICKS()`，不能把毫秒数直接当作 tick 数。

### 9.3 事务失败后的处理

固定长度确认在超时、CRC 错误、地址错误、功能码错误或长度错误时刷新接收残留，避免下一笔事务读到上一帧尾部。`modbus_bus_raw_transaction()` 在失败时保持 `response_length` 为 0，并且不更新驱动缓存、使能状态和运动状态。

## 10. 错误语义和并发规则

公共错误码的使用原则如下：

| 情况 | 返回值 |
| --- | --- |
| 参数为空、对象未初始化、能力配置错误 | `MOTOR_ERR_INVALID` 或 `MOTOR_ERR_NOT_INITIALIZED` |
| 读取接口没有实现 | `MOTOR_ERR_NOT_IMPLEMENTED` |
| 对象锁或总线资源等待超时 | `MOTOR_ERR_BUSY` |
| UART/Modbus 传输失败 | `MOTOR_ERR_IO` 或 `MOTOR_ERR_TIMEOUT` |
| CRC、地址、功能码或帧格式错误 | `MOTOR_ERR_PROTOCOL` |
| 设备返回异常或报警 | `MOTOR_ERR_DEVICE` 或 `MOTOR_ERR_FAULT` |
| 参数超出设备范围 | `MOTOR_ERR_RANGE` |

以下规则必须同时满足：

1. 读取接口未实现时不修改输出参数；
2. 失败事务不修改缓存有效位；
3. 发送成功但未收到确认时，不把命令当成设备状态确认；
4. `set_velocity()` 等参数设置操作不改变 `motion_requested`；
5. 只有相对运动、绝对运动和回零请求成功提交后才更新 `motion_requested`；
6. 不支持的安全动作不允许静默成功；
7. 驱动不能绕过 `modbus_bus` 直接发送 UART 帧。

## 11. 构建、验证和回退

在修改后执行：

```powershell
cmake --fresh --preset Debug
cmake --build --preset Debug --clean-first --parallel 4
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tests\verify_motor_modbus_protocol.ps1
git diff --check
git status --short --branch
git log --oneline --decorate --all
```

`tests/verify_motor_modbus_protocol.ps1` 是确定性的协议向量和源代码契约检查，不会替代真实 UART、RS485 终端电阻、设备响应和 FreeRTOS 目标板测试。上板时应先只连接一个设备，确认 19200 8N1、地址、CRC 和响应字节顺序，再逐个加入同一总线上的其他设备。

需要回退时先查看提交历史：

```powershell
git log --oneline --decorate --all
git checkout <commit-id>
```

不要在没有明确确认的情况下使用 `git reset --hard`，以免丢失工作区代码。

## 12. 当前实现的边界

当前架构已经覆盖公共基类、共享 Modbus 总线、原始自定义功能码和三个 Board 设备实例，但仍有以下边界：

- 尚未进行真实电机接线后的硬件闭环测试；
- 时代电机和 PMC006B6 的所有专用寄存器语义仍须以完整手册和现场设备版本为准；
- 设备原生单位尚未转换为毫米、角度或输出轴速度；
- `0x78/0x7B` 协议的离线向量测试不能证明现场收发器、接地、终端电阻和电机响应一定正常；
- 任何新增设备协议都应先增加独立协议解析/编码测试，再接入公共基类。

维护新驱动时，优先遵循“公共基类表达意图、驱动解释协议、总线层保证事务”的边界，不要为了临时调试把 UART 或 CRC 逻辑泄漏到业务层。

## 13. PMC006B6 配置、寄存器语义与手册差异

本节记录 PMC006B6 本轮实现的设备 profile、模式策略、扩展接口及尚需实机确认的手册矛盾。接口已经接入工程不等于每个型号、每个固件版本上的寄存器行为都经过硬件验证；不确定的功能按保守策略禁用、只读或返回 `MOTOR_ERR_NOT_IMPLEMENTED`。

### 13.1 Board 实例与硬件 profile

| Board 实例 | 用途 | 地址 | 控制方式 | 反馈类型 | 配置状态 |
| --- | --- | ---: | --- | --- | --- |
| `stepper-1` | 变径 | 1 | `MOTOR_STEPPER_CONTROL_OPEN_LOOP` | `MOTOR_STEPPER_FEEDBACK_NONE` | 当前配置 |
| `stepper-2` | 转台旋转 | 2 | `MOTOR_STEPPER_CONTROL_CLOSED_LOOP` | `MOTOR_STEPPER_FEEDBACK_INCREMENTAL` | 暂定，待实机确认 |

控制方式和反馈器类型是两个独立配置维度。PMC006B6 手册列有增量式、单圈绝对值和多圈绝对值反馈类型，但 `0x6015` 没有可靠、完整的取值映射可供自动识别，因此驱动不根据该寄存器猜测实物类型。stepper-2 当前按增量式闭环配置只是待验证的 Board 配置，不代表软件自动检测结果。

“绝对位置运动”指令表示目标位置是绝对目标，与设备是否安装绝对值编码器无关。例如开环 stepper-1 仍可接受绝对位置目标；它不会因此获得编码器位置或闭环实时速度读取能力。当前开环 profile 不公开闭环反馈接口；闭环 profile 则按显式反馈类型配置分辨率规则和设备扩展能力。位置接口保留控制器原生单位，不在电机驱动中换算成毫米、角度或减速机输出轴单位。掉电后位置保持/回零语义应以实物反馈器类型、固件和手册要求为准，需逐型号实机确认。

两台步进电机和地址为 3 的时代电机共用一个 USART3/RS485 `modbus_bus`，串口格式为 `19200 8N1`。每台 PMC006B6 的 `control_mode`、`feedback_type` 与 `feature_mask` 在 Board 配置中单独声明。公共业务仍使用 `struct motor_base *`；需要 PMC006B6 专属功能时，通过 `motor_stepper_get_extension()` 取得受检扩展句柄。

扩展按系统、基本参数、安全输入、GPIO、闭环、PP/PV profile、模拟量、同步定位、软限位、回零和离线编程分组。未在实例 `feature_mask` 中启用的分组保持空指针；闭环扩展还要求配置为闭环控制并显式启用闭环能力位。各扩展调用仍经过该电机对象锁及共享总线锁，不应直接访问 UART 或绕过 `modbus_bus`。

### 13.2 寄存器宽度与模式相关参数

Modbus 保持寄存器的访问单位始终是 16 位。手册把参数标为 U8 时，驱动仍以一个完整 16 位寄存器访问，并在软件侧检查允许范围；不会自行将 Modbus 帧截成 8 位，也不会为了写低字节而改写相邻寄存器。

32 位参数由两个连续 16 位寄存器组成，驱动显式拆分/合并高低字，不使用裸指针类型转换。多寄存器写入使用标准功能码 `0x10`。

减速度按当前工作模式选寄存器：

| 当前模式 | 寄存器 | 宽度 | 忙状态策略 |
| --- | --- | --- | --- |
| 基础位置/速度模式 | `0x600B` | 单个 16 位寄存器 | 按模式策略要求空闲 |
| PP/PV profile 模式 | `0x6069~0x606A` | 32 位、两个寄存器 | 允许修改下一任务参数 |

同类 profile 参数使用手册指定的寄存器：加速度 `0x6067~0x6068`、启动速度 `0x606B~0x606C`、停止速度 `0x606D~0x606E`、运行速度 `0x6072~0x6073`、目标位置 `0x6074~0x6075`。基础减速度 `0x600B` 按 16 位访问；不能把 PP/PV 的 32 位减速度写入基础寄存器。

忙状态不是一个适用于所有设置的通用门槛：

- 工作模式切换要求设备空闲；
- 基础位置模式中受手册约束的参数要求空闲；
- 速度模式允许运行中更新运行速度；
- PP 模式允许运行中准备下一任务的 profile 参数；
- PV 模式允许运行中更新运行速度；其他参数按各自模式策略执行。

`motor_move_absolute(..., 0)` 在读取模式或发起 Modbus 请求前返回 `MOTOR_ERR_RANGE`，不发送帧，也不更新运动请求或位置缓存。

### 13.3 PMC006B6 扩展组边界

扩展接口的设计目标是按设备功能分组，同时保留清楚的类型和单位；它不是对所有硬件版本都无条件开放的承诺。

| 扩展组 | 覆盖内容 | 使用边界 |
| --- | --- | --- |
| `system` | 节点 ID、组 ID、波特率、名称、硬件/软件版本、对象字典保存、恢复出厂设置、进入 bootloader | 地址/波特率等通信配置只提供离线写入口；写后需按手册和实机流程重新连接，不在共享总线运行期间随意修改 |
| `basic` | 细分、相电流设定、位置、堵转停止/检测、电流衰减、终止运动 | 相电流设定是配置值，不等价于实时电流反馈 |
| `safety` | 外部停止输入使能、触发边沿、消抖、控制器状态读取/清除 | 软件配置接口不替代硬件急停回路；急停安全链路应独立验证 |
| `gpio` | GPIO 方向、配置、输入/输出值 | 32 位配置项按两个寄存器访问；输入引脚不能被报告为已成功写入 |
| `closed_loop` | 编码器分辨率、PID、滤波、堵转长度、转矩环、掉电保存、编码器位置和实时速度 | 仅在闭环控制 profile 且显式启用该扩展组时开放；开环实例不发送闭环专用寄存器请求，具体传感器能力按 feedback_type 配置 |
| `profile` | PP/PV 加减速度、起停速度、运行速度、目标位置、控制字、状态字、启动/Halt | 仅在兼容模式下支持对应操作；不适用的模式返回明确错误，不伪造成功 |
| `analog` | 模拟量定位使能、AD 启动值、周期、触发值、最小/最大位置、ADC 读取 | 参数宽度和运行时修改限制按驱动接口及手册执行 |
| `sync` | 预置同步速度/位置并按组触发 | 使用 Modbus 广播，无设备响应确认；详见 13.5 |
| `limit` | 软限位使能、上下限位置 | 位置为设备原生有符号计数；驱动检查边界关系及修改策略 |
| `home` | 回零速度、距离和状态读取 | 手册未明确软件启动触发寄存器；`start` 保守返回 `MOTOR_ERR_NOT_IMPLEMENTED` |
| `offline` | 离线指令数量/指针/内容、保存、测试运行和自动运行使能 | 指令参数受手册 16 位范围约束；离线编程与实时运动分离 |

读取失败不会写入调用者输出或缓存。关闭的扩展组、硬件类型不支持的闭环操作以及协议未确认的动作，不应通过伪造零值或静默成功来掩盖。

### 13.4 状态位和 PP/PV 反馈

通用 `motor_status` 通过 `valid_fields` 区分“设备真实读到 0”和“字段无效/未提供”。开环控制 profile 不提供编码器位置与闭环实时速度；闭环控制 profile 根据 Board 显式配置的反馈类型开放这些反馈。增量式编码器使用手册列出的 CPR 集合；单圈和多圈绝对值反馈按手册允许值配置。具体单位和掉电后位置语义不由软件自动猜测，须核对实际电机和反馈器。

`motor_get_status()` 是监控用途的尽力而为读取，不保证严格同一时刻快照。它会顺序读取多个寄存器；电机对象锁可阻止同一对象的并发调用，但每次 Modbus 事务结束后共享总线锁会释放，因此其他从站事务可能插入两次读取之间。`valid_fields` 只表示字段读取成功，不表示字段在同一采样时刻。该接口可用于状态显示和诊断，不应当作跨字段严格同步的安全判断输入。

不能把“控制器不忙”解释成“目标已经到达”：

- 基础位置、速度和 PV 模式不设置 `MOTOR_STATE_TARGET_REACHED`；
- PP 模式只有在读取 `0x6071` 且 bit10 置位时才报告目标到达；
- PP 状态字 bit12 作为目标确认信息，通过 PMC006B6 专属 profile 状态结构提供，不混入通用状态位；
- 故障、busy、使能等状态只在相应状态寄存器读取成功后更新。

手册关于 `0x6071` bit12 的文字说明与图示存在差异，当前代码按文字说明实现；bit12 的实机语义需在接入设备后核对。目标到达 bit10 也应通过设备状态和目标运动测试确认。

### 13.5 同步定位广播事务

同步触发由 `sync` 扩展执行，当前帧语义为：

```text
从站地址：0（广播）
功能码：  0x06
寄存器：  0x0000
写入值：  (group_id << 8) | 0x000A
响应：    不等待、不存在从站响应确认
```

触发前驱动要求设备处于位置模式；各节点的同步速度/位置先写入手册规定的预置寄存器。广播发送成功仅表示本机总线发送操作成功，不证明所有设备均收到、接受或执行了同步命令。因此该接口不是急停功能，也不能作为安全动作的确认依据。首次验证应在低风险台架条件下逐节点确认组 ID、预置参数和广播行为，再连接整条总线。

### 13.6 手册矛盾与保守实现

| 手册不一致/不确定项 | 当前实现 | 需要的设备验证 |
| --- | --- | --- |
| `0x6001` 表格标为 U8，但正文将回零状态定义到 bit8 | 读取完整 16 位；高位状态只按明确掩码使用 | 确认 PMC006B6 固件是否实际返回 bit8 |
| `0x600B` 标为 U8，但高速模式参数范围达到 `0xFFFF` | 按单个 16 位寄存器访问，并依当前模式检查范围 | 确认高速模式下高 8 位可读写且不会影响相邻参数 |
| `0x200F` 表格标为只读，正文又定义保存/恢复命令 | 仅作为明确控制命令使用，不当作普通只读参数；保存由显式 API 触发 | 验证命令值、持久化结果及重启后的参数状态 |
| `0x6089~0x608A` 表格与文字对读写权限描述不一致 | 驱动只提供读取，不提供写入 | 只有取得对应固件手册或实机验证后才考虑开放写入 |
| `0x6010` 电流衰减默认值描述冲突 | 初始化不自动写入默认值，以设备读值为准 | 读取多个实机样本并确认默认值及合法范围 |
| `0x6038` 章节提到 PMC006B3，未明确保证 PMC006B6 具备相同闭环实现 | 闭环功能按硬件 profile 隔离；stepper-1 不开放，stepper-2 需确认实机型号/固件 | 在 PMC006B6 增量闭环实机上逐项验证编码器、滤波和控制参数 |
| `0x6071` bit12 的文字说明与图示位号冲突 | 按手册文字的 bit12 实现目标确认反馈 | 读取原始状态字，分别验证 bit2/bit12 与设备动作的关系 |
| `0x609C` 访问权限标注不一致 | 仅提供只读访问 | 未确认前不新增写入口 |
| 回零配置/状态有定义，但没有明确的软件启动寄存器或触发动作 | 配置与状态读取可用；回零 `start` 返回 `MOTOR_ERR_NOT_IMPLEMENTED` | 等待厂商确认触发方式后再实现，并单独做运动安全评估 |

离线程序保存接口先写离线程序保存命令（`0x6040`），成功后再写对象字典保存命令（`0x200F = 2`）。任一步失败都返回错误；这两个命令的非易失性效果仍需在设备断电重启后验证。初始化过程不会自动保存 ROM 参数。

### 13.7 验证边界与上板顺序

`tests/verify_motor_modbus_protocol.ps1` 当前包含时代电机自定义帧向量，以及 PMC006B6 寄存器、模式和扩展接口的源代码契约检查；另有 `tests/host` 下的 C mock 测试覆盖生命周期、总线边界和步进电机 profile 能力矩阵。软件测试不能模拟电机固件或真实 RS485 波形，也不能证明全部参数在实机上读写正确。

建议上板验证顺序：

1. 仅连接一个从站，核对 `19200 8N1`、站号、CRC、响应长度和寄存器读值；
2. 分别确认开环、增量式闭环、单圈绝对值闭环和多圈绝对值闭环 profile；重点核对 stepper-2 的反馈器型号，验证开环实例不会访问闭环寄存器；
3. 在低速、可安全停止的条件下逐模式核对 busy 策略、PP 到位/确认位、软限位和停止输入；
4. 核对参数写入、显式保存和掉电保持行为；
5. 最后接入三台设备，检查共享总线轮询和同步广播；广播不能代替单节点响应诊断。

手册矛盾项应记录设备型号、固件版本、寄存器原始值和测试条件。实机验证前，不应把相应接口用于安全关键控制或自动化生产动作。
