# 电机 Modbus RTU 架构说明

## 硬件与通信

- RS485 使用 USART3，TX/RX 为 PB10/PB11。
- TTL 转 RS485 模块采用自动收发，不需要软件控制 DE/RE。
- 两个步进电机和一个时代电机共享同一条 RS485 总线。
- 三个从站地址默认配置为 1、2、3，配置位置为 `Core/Board/motors.c`。
- 当前串口参数由 `Core/BSP/RS485/bsp_rs485_conf.h` 集中配置，默认 9600、8N1。

## 软件分层

```text
Board -> motor_stepper / motor_era -> motor_base
      -> modbus_bus -> libmodbus -> UART_Device -> BSP_RS485 -> USART3
```

- `motor_base` 只保存身份、能力和运行状态，不保存统一的速度/位置字段。
- `modbus_bus` 持有共享的 libmodbus 上下文和 FreeRTOS 互斥锁。
- 每个 Modbus 操作都在总线层内完成“设置从站地址 + 完整请求/响应”事务，避免多个任务交叉访问。
- 电机驱动不得直接调用 UART 或 BSP RS485 发送接口。
- Board 层只有在总线和三个设备全部初始化成功后才发布全局基类指针。

## 寄存器映射

当前 `Core/BSP/Motor/motor_modbus.h` 提供通用寄存器映射结构，但所有寄存器默认保持未映射状态。接入具体型号前，需要根据电机手册补充：

- 复位、使能、禁用、启动、停止寄存器；
- 速度和模式寄存器；
- 寄存器值、数据宽度、符号和单位；
- 异常码和状态寄存器。

未映射功能不会发送 Modbus 帧，并返回 `MOTOR_ERR_NOT_IMPLEMENTED`。子类明确不支持且操作指针为空时，基类包装函数按约定静默返回 `MOTOR_OK`。

## 构建与回退

```powershell
cmake --fresh --preset Debug
cmake --build --preset Debug --clean-first --parallel 4
```

查看阶段提交：

```powershell
git log --oneline --decorate --all
git status --short --branch
```

每个阶段都应保持工作区干净。需要回退时先查看提交记录，再选择目标提交执行：

```powershell
git checkout <commit-id>
```

不要在未确认的情况下使用 `git reset --hard`。
