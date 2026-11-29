# 管道机器人串口协议助手测试资产（阶段 1-A）

本目录只包含给 `serial-protocol-tester-app` / `serial-protocol-assistant` 使用的测试资产，不是固件实现。生成时以当前仓内 `Core/BSP/Host/host_protocol.h`、`host_protocol.c`、`Docs/上位机设计.md`、`Docs/上位机协议/主机控制与诊断协议.md`、黄金帧工具和本地 App 用户指南为交叉来源。

## 文件

- `pipe_robot_protocol.json`：符合 `serial_protocol.v1` 的可加载协议文件，含 21 个普通命令、请求/代表性响应、`type=0x82` 状态帧和 `type=0x83` 诊断分片。
- `protocol_coverage.json`：逐命令覆盖表、axis 规则、请求/响应 payload 长度、结果码范围、主动/无响应行为，以及 App 能力边界。
- `README.md`：本说明和不确定点。

## 使用与验证

1. 在串口协议助手中加载 `pipe_robot_protocol.json`。
2. 无硬件时使用 App 的内部虚拟链路/设备模拟，先验证固定黄金请求、响应和字段解码。
3. 外层帧格式为 `A5 5A` + V1 头字段，CRC-16/MODBUS 覆盖 `version` 到 payload，CRC 小端追加；完整帧长度为 `12 + payload_length`，payload 最大 64 字节。
4. 建议同时运行仓内黄金帧工具：
   - `python Docs/tools/verify_host_protocol_golden_frames.py`
   - `python Docs/tools/verify_host_aux_diagnostic_protocol.py`
5. App JSON 校验通过不等于固件功能已验证；真实串口、GPIO、W25Q64、驱动器、IWDG 和 HIL 仍需要独立测试。

## TCP 虚拟链路（供 App 的 `socket://` URL 使用）

当前机器没有确认可用的 COM10/COM11 或 com0com 时，先使用仓内标准库三轴设备模拟器完成真实字节流测试：

```powershell
python -m tests.serial_protocol_assistant.virtual_link --port 19090
```

在 Serial Protocol Assistant v1.4.1 中选择 **Host → 串口或 URL**，填入：

```text
socket://127.0.0.1:19090
```

加载 `pipe_robot_protocol.json` 后，按以下顺序抽查：`HEARTBEAT`（应无普通响应）、三轴 `ENABLE/MOVE/GET_STATUS/STOP`、`AUX_FORWARD/AUX_REVERSE/AUX_STOP`、`CAMERA_LIGHT_SET/GET_AUX_STATUS`，以及 `GET_REBOOT_DIAGNOSTIC` → 逐片 `ACK_REBOOT_DIAGNOSTIC` → `CLEAR_REBOOT_DIAGNOSTIC`。

自动化命令：

```powershell
python -B -m unittest discover -s tests\serial_protocol_assistant -p "test_*.py" -v
```

这条链路验证的是 App/协议 JSON/原始 TCP 字节流/独立模拟器之间的兼容性，不等价于 UART 电平、GPIO、W25Q64、IWDG 或真实驱动器 HIL。

## App/JSON 无法完整表达的部分

### 动态 `int64`

App 当前字段类型没有 `int64`/`uint64`。因此 `MOVE_RELATIVE`、`MOVE_ABSOLUTE` 的 8 字节 i64 payload 只放置了固定代表性样例，并用 `hex` 解码原始字节；`0x82` 状态的 position/encoder_position 和诊断记录中的 i64 也采用原始 hex。要覆盖 `INT64_MIN`、`-1`、`0`、`INT64_MAX`、轴范围和负值规则，请使用独立 Python/CTest harness 生成小端补码后再送入 host_protocol parser。

### 诊断 ACK/重传/CLEAR

JSON 可以显示和发送 `GET_REBOOT_DIAGNOSTIC`、`ACK_REBOOT_DIAGNOSTIC`、`CLEAR_REBOOT_DIAGNOSTIC` 的固定模板，也可以模拟一片 `0x83`。但完整行为是跨帧状态机，不能只靠一个静态 command response 表达：

- `type=0x83` 固定 `command=0x00`、`axis=0x00`；按 `stream_id + fragment_index` 重组，校验 `data_length`、FIRST/LAST、分片总数和末尾 CRC-32/IEEE。
- 上位机收到片后发 `ACK_NEXT(n)`；坏片发 `ACK_NACK(index)`；完整重组后发 `ACK_COMPLETE(0xFFFF)`；放弃时发 `ACK_ABORT(0xFFFF)`。
- ACK 等待超时为 1000 ms，同一分片最多重传 3 次；重复 ACK 应幂等。
- `CLEAR_TRANSFER` 只清理当前传输，不删除历史；持久化记录清理需按协议做请求/确认两阶段。

这些流程应由外部 Python harness、CTest 或真实上位机自动化测试覆盖。App 的 `follow_up_replies` 只能表达简单定时流，不能替代 ACK 驱动的重传状态机。

### Watchdog 内部行为

App/JSON 只能观察心跳无响应、普通响应、状态帧和诊断帧，不能证明 MCU 内部调度细节，包括：RX budget 是否为 4、超出事件是否保留到下一轮、响应保留/预留是否阻止消费 response-required 请求、FIFO 顺序、STOP_ALL 逐轴失败重试、100 ms 延迟和最大尝试次数 2、IWDG 喂狗健康门，以及 W25Q64 的写入/掉电一致性。这些必须用 `tests/host`/CTest、故障注入和硬件联调验证。

## 安全边界

- 不自动恢复历史运动、不自动重放 MOVE；重启/断联后运动恢复必须由上位机显式发新命令。
- `STOP`/`STOP_ALL` 是软件尽力而为停止，不是物理急停。
- GPIO 未配置、存储未配置或存储失败时，结果码应保持 `NOT_CONFIGURED`/`STORAGE`，不能把固定模拟响应当成实机能力证明。

## 当前不确定点

1. `GET_MODE`/`SET_MODE`：当前 `host_protocol.c` 合法轴校验允许 1..3，而文档约束轴 3 返回 `NOT_SUPPORTED`；coverage 保留该差异。
2. `GET_DEVICE_INFO` 的轴记录字段不是本阶段 JSON 的动态 schema，资产只展示 count 和原始记录字节。
3. 辅助状态枚举和 GPIO 配置字节属于当前固件接口；JSON 只做字段解码，不据此确认真实板级引脚、有效电平或继电器方向。
4. 诊断原始记录长度/事件内容是动态的；资产只提供一片、20 字节的黄金样例。
5. 本阶段不修改文档正文，也不把计划/主机侧实现状态等同于实物可用能力。

## 验收自检标准

- JSON 解析成功，`schema_version` 为 `serial_protocol.v1`。
- Skill validator 报告 21 个 commands，无结构错误。
- coverage 中命令值集合正好覆盖 `0x01,0x02,0x03,0x10,0x11,0x20,0x21,0x22,0x30,0x31,0x40,0x50,0x51,0x70,0x71,0x72,0x73,0x74,0x80,0x81,0x82`。
- 固定请求/响应和三个 passive frame（电机状态、辅助轴状态、诊断分片）的 header、length、CRC16 可由独立脚本复算。
- 本阶段 JSON/App 资产只新增 `tests/serial_protocol_assistant/`；Host 三轴矩阵另见 `tests/host/test_host_dispatch.c`；不修改生产代码、不提交。


## 独立安全 CLI（Python 3.11）

不需要 Serial Protocol Assistant App；不是 GUI App 的串口代理。
默认禁止运动，不自动 CLEAR，看门狗通过每 100ms 的自动心跳维护。
真实串口需关闭其他占用程序，并逐次输入“确认”；模拟/回放无需 pyserial。

```powershell
Set-Location -LiteralPath "D:\cubemx project\PipeRobot_F405RGT6"
python -B -m tests.serial_protocol_assistant.cli sim --suite full
python -B -m tests.serial_protocol_assistant.cli --list-cases
python -B -m tests.serial_protocol_assistant.cli ports
python -B -m tests.serial_protocol_assistant.cli wizard --port COM5
python -B -m tests.serial_protocol_assistant.cli run --port COM5 --mode bench --suite protocol
python -B -m tests.serial_protocol_assistant.cli replay "已保存会话\raw.jsonl"
```

仅真实串口需要安装：
`python -m pip install -r tests/serial_protocol_assistant/requirements.txt`。
本机已将 pyserial 3.5 安装到 D 盘项目隔离环境：
`D:\cubemx project\PipeRobot_F405RGT6\.venv-serial`。
PowerShell 中文显示建议使用 UTF-8 输出：`$env:PYTHONUTF8 = "1"`；这只影响终端显示，不改变协议或文件编码。使用该环境运行真实串口命令：
```powershell
$venv = "D:\cubemx project\PipeRobot_F405RGT6\.venv-serial"
& "$venv\Scripts\python.exe" -B -m tests.serial_protocol_assistant.cli ports
```
不可使用空白安全模板做运动；每轴原生单位和限制必须由现场负责人填写。
中文指南：`D:\cubemx project\PipeRobot_F405RGT6\Docs\测试\CLI固件测试操作指南.md`。
安全模板：`D:\cubemx project\PipeRobot_F405RGT6\Docs\测试\hardware_test_profile.template.json`。

每次运行在 `build/cli-runs` 或 `--output-dir` 指定的基目录下建立独立子目录；
保存原始报文、单调时间戳、诊断二进制、中文 Markdown/JSON 报告和覆盖矩阵。
退出码 0/1/2/130 分别为选定必需项通过/断言失败/环境配置或证据不足/人工中止。
STOP 的 OK、模拟 PASS 都不能证明机械已停止或整机通过。

## 图形化硬件验收向导

不想手动使用命令行时，双击项目根目录的 `启动硬件验收向导.bat`。详细的现场顺序、断联/重启/轴 4 约束、日志和急停规则见：

`D:\cubemx project\PipeRobot_F405RGT6\Docs\测试\硬件验收向导使用说明.md`

GUI 永远是 `bench`，不加载运动 profile、不自动运动、不自动 CLEAR、不把模拟数据当成实物通过。需要真实运动时，改用 CLI 的 `wizard --mode motion --profile ...`，由 profile 和逐次人工确认门控。心跳由后台自动按约 100ms 调度，操作者不需要手工点击发送。

## 受限 MCP 服务

`tests/serial_protocol_assistant/mcp_server.py` 是给 AI 或 MCP 客户端使用的 stdio JSON-RPC 服务。它只开放串口枚举、bench 会话、有限观察、日志读取和软件安全停止，不开放任意原始帧、运动、自动看门狗触发或 CLEAR。启动辅助脚本：

`D:\cubemx project\PipeRobot_F405RGT6\tools\launch_pipe_robot_mcp.ps1`

MCP 配置应优先直接调用项目虚拟环境 Python：

```json
{
  "command": "D:\\cubemx project\\PipeRobot_F405RGT6\\.venv-serial\\Scripts\\python.exe",
  "args": ["-B", "-m", "tests.serial_protocol_assistant.mcp_server"],
  "cwd": "D:\\cubemx project\\PipeRobot_F405RGT6"
}
```

MCP 安全停止的结果仍不等于机械停车；失败时必须使用现场硬件急停。

