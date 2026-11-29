# CLI 固件测试操作指南

## 1. 适用范围与判定边界

这是仓库内的测试工具，不修改、烧写或代替生产固件。请在仓库根目录运行 `python -m tests.serial_protocol_assistant.cli`；建议 Python 3.11。以下命令面向 PowerShell，`COM5`、固件标识、会话路径均是示例，必须替换为现场实际值。**本文不是已经完成的实物验收记录。**

证据分为五个独立层级，报告禁止跨层计数：

| 层级 | 能证明什么 | 不能据此证明什么 |
|---|---|---|
| `sim` | 内存模拟、本地 TCP 虚拟链路、离线帧解析与路由 | MCU 实际执行、RS485 驱动器、机械运动、掉电持久化 |
| `protocol_hw` | 实机链路上匹配的响应、格式、结果码、诊断分片 | 机械动作真实发生或停车、编码器/位置有效 |
| `driver_feedback` | 有效位明确的驱动器反馈及配置内的停车观察 | 机械绝对安全、负载/打滑/惯性条件下物理已停 |
| `physical_hil` | 按现场/HIL规程保存的物理观察、仪器或人工证据 | 未测试条件下的安全保证 |
| `firmware_ctest` | 当前源码与编译配置下原生测试、故障注入的实际结果 | 上板、布线、实际 Flash 断电、实际 IWDG 或机械行为 |

`PASS` 只适用于该条用例声明的层级和证据。`SKIP`、`BLOCKED`、`MANUAL_REQUIRED`、`INCONCLUSIVE` 都不是 PASS。`--suite full` 表示完整选择，不表示硬件全覆盖或全部自动通过；`bench` 下运动/重启/破坏性用例可能阻塞或需要人工证据。`status` 的协议 PASS 也不意味着反馈字段全部有效。

## 2. 先离线检查，再决定是否连接

```powershell
python -B -m tests.serial_protocol_assistant.cli --help
python -B -m tests.serial_protocol_assistant.cli --list-cases
python -B -m tests.serial_protocol_assistant.cli run --suite protocol --list-cases
python -B -m tests.serial_protocol_assistant.cli sim --suite full --output-dir .\build\cli-runs
```

`--list-cases` 只输出用例、风险、前置条件、所需证据及命令，不打开连接。`sim` 不需要串口和 pyserial，不需要运动 profile；全量模拟仍只能提供 `sim` 证据。

套件支持：`protocol`、`motor`、`aux`、`diagnostic`、`watchdog`、`reboot`、`storage`、`full`。实际用例 ID、命令范围、缺口以当前 `--list-cases` 输出为准；不要按名称推断所有命令均已自动测试。

### 串口列举与依赖

```powershell
python -B -m tests.serial_protocol_assistant.cli ports
```

列举不打开端口、不发送帧。未发现端口不等于设备或固件故障。仅真实串口操作/列举需要 pyserial；缺少依赖时工具提示并退出，不自动安装。
本机已将 pyserial 3.5 安装到 D 盘项目隔离环境 `D:\cubemx project\PipeRobot_F405RGT6\.venv-serial`；推荐从项目根目录用该解释器运行真实串口操作：

```powershell
$venv = "D:\cubemx project\PipeRobot_F405RGT6\.venv-serial"
& "$venv\Scripts\python.exe" -B -m tests.serial_protocol_assistant.cli ports
```

如需在其他 D 盘环境重建，可执行 `python -m venv D:\path\to\venv` 后再安装 `tests/serial_protocol_assistant/requirements.txt`。
PowerShell 中文显示建议使用 UTF-8 输出：`$env:PYTHONUTF8 = "1"`；这只影响终端显示，不改变协议或文件编码。

模拟和回放无需这一步。请先关闭占用串口的上位机 App、串口监视器和其他 CLI；同一端口必须独占，工具不会替你结束进程或抢占端口。

## 3. 连接前必须现场预检

连接不是被动监听：客户端开始后自动发送心跳，并先请求 `AUX_STOP` / `STOP_ALL` 基线安全停止。

1. 核实设备标识、固件版本和正确端口；`--firmware-id` 是操作者记录，不能冒充设备自报或已核实版本。
2. 固定/架空设备、清空危险范围；按现场规程核实物理急停、隔离和供电切断途径，保持操作者在场。
3. 核实 USB-UART 的 **RTS/DTR 接法**。即使软件保持非活动状态，驱动/打开端口仍可能短暂翻转控制线，引发复位或使能。不能依赖软件保证“打开无瞬变”；危险接法必须先由现场整改。
4. 检查日志目录可写、剩余空间和会话保存位置。客户端日志失败不能继续测试。
5. 阅读中文预检提示，只有输入完整且精确的 **`确认`** 才继续。Enter、`y`、`yes`、带空格的文本均取消。没有全局 `--yes`，连接确认不等于运动授权或诊断 CLEAR 授权。

**STOP/返回 OK 只表示协议请求完成，绝不等于物理已停。** 通信断开、停车超时、反馈失效或不确定时立即使用物理急停；不要等待报告生成或再次软件请求。

## 4. bench 向导、批量运行与安全控制台

默认波特率 `115200`；`--response-timeout` 是有限正数，单位秒，默认 `2.0`，不是运动时限。`--output-dir` 指定输出**基目录**；主入口为每次会话创建时间戳加随机标识的独立子目录，默认基目录为 `build/cli-runs`。

### 中文逐步向导

```powershell
python -B -m tests.serial_protocol_assistant.cli wizard --port COM5 --baud 115200 --mode bench --suite full --response-timeout 2.0 --firmware-id "现场核实的固件标识" --output-dir .\build\cli-runs
```

`wizard` 默认 `full`，展示目的、用户动作/前置条件、预期证据和失败处理，再逐项确认。取消、缺少授权或证据不足应保留非 PASS 结果。Ctrl+C 不被 UI 吞掉，交给主入口 finally 撤销授权、尽力停止并关闭连接。

### 运行所选套件

```powershell
python -B -m tests.serial_protocol_assistant.cli run --port COM5 --mode bench --suite protocol --output-dir .\build\cli-runs
python -B -m tests.serial_protocol_assistant.cli run --port COM5 --mode bench --suite diagnostic --output-dir .\build\cli-runs
```

`run` 默认 **`protocol`**，不是 full。它仍有连接前预检和高风险逐项授权；不是无人值守或免确认入口。不要因查询成功就把尚未运行的 motor/aux/reboot/storage 项补成 PASS。

### 受限控制台

```powershell
python -B -m tests.serial_protocol_assistant.cli shell --port COM5 --mode bench --output-dir .\build\cli-runs
```

输入 `help` 查看中文说明，英文动词便于逐字操作：

```text
status all
status 1
info
mode 1
aux status
diag get
stop
quit
```

- `status [1|2|3|all]`、`info [0|1|2|3]`、`mode [1|2|3]` 是查询；无效反馈显示“未知 / 无有效反馈”，不能把无效零值当作停车证据。
- `aux status` 查询辅助状态；`aux stop`、`stop [1|2|3|all]` 都使用优先安全停止路径，实际是更保守的全局 `AUX_STOP` / `STOP_ALL`，不是可维持其他轴运动的单轴操作。STOP 撤销授权，后续运动必须重新授权。
- `diag get` 请求诊断、等待完整 blob 校验，不自动 CLEAR。空诊断摘要最多证明查询协议，不证明 Flash 或掉电持久化。
- `watchdog clear` 必须额外输入 `确认`；清锁存不会自动使能、运动或恢复历史状态。故障原因不明时不要清锁存。
- `diag clear 0` 只允许全局 `stream_id=0`，拒绝非零诊断传输 ID；要求先保存原始证据，再分别确认 `REQUEST_CLEAR` 与 `CONFIRM_CLEAR`。REQUEST 必须返回精确的 **CLEAR_PENDING（0x0019）**，不能把 OK 当作申请成功；CONFIRM/CANCEL 必须返回精确的 **OK（0x0000）**。第二次拒绝发送 `CANCEL_CLEAR`；第一次拒绝不发 CLEAR。REQUEST 后产生的新事件仍可能保持公告 pending，CONFIRM 的 OK **不表示所有诊断/新公告已清空**，也不证明真实掉电持久化或物理状态。
- `motion AXIS` 只允许 `1`、`2`、`3` 中的显式单轴，必须是 motion 模式、有效 profile、逐动作确认、新鲜反馈。当前 UI 传递 `run_hardware(..., suite="motor", axes=(AXIS,))`，只选择对应 `motor.axisN`，不会退回整套 motor；若场景接口没有显式轴选择参数则 BLOCKED。场景核验反馈、执行 profile 内的有界相对运动并 STOP；无效反馈/锁存/越限不得运动，结果不能代替物理验收。整套 motor 向导使用 `wizard --mode motion --profile ... --suite motor` 逐项确认，不能沿用 shell 的单轴授权。
- 不支持 `raw`、`send`、`hex`、任意帧、直接 `enable`、直接设置模式、广播运动或任意辅助启动。
- `quit`、EOF 返回主入口清理；Ctrl+C 退出码为 130。日志/文件 I/O 异常不继续提示下一条测试命令。

### 可选本地 TCP 虚拟链路

只有已经单独启动的本地虚拟服务才使用以下例子；它不启动服务：

```powershell
python -B -m tests.serial_protocol_assistant.cli run --tcp socket://127.0.0.1:8765 --mode bench --suite protocol --output-dir .\build\cli-runs
```

仅允许 `socket://127.0.0.1:端口`，不允许远端地址或 TCP motion。仍需阅读连接确认，因为连接后会发送心跳和停止。TCP 结果归入 `sim`；不是 MCU、驱动器或 HIL 证据。

## 5. 受限运动 profile：没有通用安全默认值

```powershell
Copy-Item -LiteralPath .\Docs\测试\hardware_test_profile.template.json -Destination .\build\hardware_test_profile.local.json
```

模板故意不可执行：设备/操作者为空、急停确认为 false、所有运行限制数字为 null。不要把模板改成“通用小速度”；必须由熟悉当前机械结构的现场人员根据设备、单位、行程、负载、供电及急停规程填写并审核。

| 字段 | 填写要求 |
|---|---|
| `schema_version` | 固定整数 1 |
| `device_id` / `operator` | 非空且与现场一致 |
| `emergency_stop_confirmed` | 现场实际核验后才设为 true |
| `axes.1/2/3.position_unit` | 原生 `counts`；不是未经换算的毫米 |
| 轴 1/2 `velocity_unit` | `pps`；轴 3 为 `rpm` |
| `test_velocity` | 正整数，上限由当前设备审核确定 |
| `max_relative_displacement` | 正整数，限制单次相对位移 |
| `absolute_min` / `absolute_max` | 明确绝对位置界限，必须严格递增；基线和预测目标均须在内 |
| `max_run_ms` / `stop_timeout_ms` | 正整数；分别为授权时限和停车验证期限 |
| `zero_velocity_tolerance` / `position_stability_tolerance` | 非负整数；停车容差不能替代有效位检查 |
| `stable_observation_ms` | 正整数且不大于 `stop_timeout_ms`；单个零速度样本不是稳定停车证据 |
| `required_feedback` | 至少包含 `position`、`velocity`、`running`；所列反馈必须有效，无法获取则不授权 |
| `aux.max_run_ms` / `aux.stop_timeout_ms` | 单独明确辅助行走时限；不借用电机轴默认值 |
| `aux.stop_verification` | 必须为 `manual_hil`；GPIO/继电器状态不是机械停车反馈 |
| `required_evidence` | 列出本次必需证据与记录安排；文本清单本身不是已获得的证据 |

### 当前自动化与外部附件的明确限制

当前 CLI 不自动导入、验签或裁决外部签名的物理/HIL/CTest 证据。profile 的 `required_evidence` 不会被静默忽略：主入口将其逐条追加为 `physical_hil / MANUAL_REQUIRED` 结果。因此即使 motion 的协议及驱动反馈自动用例全部成功，所需外部证据仍未被工具判定时，整体应真实退出 **2**，不能用手工改报告或覆盖退出码变成 PASS。

外部验收应单独保存到与本次会话关联的附件目录，保留：设备/固件标识、操作者/见证者、日期时间、profile 文件及哈希、对应 case ID、现场工况、仪器/视频/人工观察原始记录、CTest 构建及完整输出、结论与签名/审核记录。由独立验收流程审核附件；附件存在本身不是 PASS，也不会自动提高 CLI 覆盖率。报告中的人工待验条目仍保留，直到有明确的独立验收结论，不将软件 `sim` 或 CTest 证据冒充物理证据。

其余可选反馈名称以 SafetyGate 校验为准，例如 `enabled`、`busy`、`fault`、`watchdog_latched`、`target_reached`、`encoder_position`、`current_raw`、`temperature_raw`、`alarm_code`。不存在的有效反馈不能靠更改清单假装已测。

填写并核验后才可考虑以下命令；这不是要求执行运动：

```powershell
python -B -m tests.serial_protocol_assistant.cli wizard --port COM5 --mode motion --profile .\build\hardware_test_profile.local.json --suite motor --output-dir .\build\cli-runs
python -B -m tests.serial_protocol_assistant.cli shell --port COM5 --mode motion --profile .\build\hardware_test_profile.local.json --output-dir .\build\cli-runs
```

每次动作需明确单轴/辅助授权。只能有一个轴或辅助行走授权；不得同时运动。请求前刷新状态，轴反馈新鲜度不超过 **500 ms**；授权不会被后续命令延长。故障、看门狗锁存、越限、无效/过期反馈、日志异常、STOP 或动作结束撤销授权。失败时停止继续测试，不自动清看门狗、不从日志恢复历史运动。主机守护不是功能安全系统，时限和位移检查不能保证物理机械不越界。

## 6. 协议观察要点

- 主机心跳间隔 **100 ms**，固件租约 **500 ms**。HEARTBEAT 单向，无普通响应；不要用等待心跳 ACK 的方式判定掉线。
- `0x81` 是普通查询/命令响应，必须按 sequence、command、axis 关联；错响应、迟到响应、重复响应不能补成成功。
- `0x82` 是周期状态，单独路由，不发送诊断 ACK，不能拿它完成一个 `GET_STATUS` 查询。
- `0x83` 是诊断分片，首次心跳后可自动上送。ACK 调度、完整重组、schema/trailer/CRC32 和落盘是不同证据；接收分片或文件存在不等于校验通过。
- 默认只获取并保存诊断，**没有自动 CLEAR**；持久化确认不等于授权清理。诊断 CLEAR 改变状态，必须显式两阶段确认。
- 重启后灯光保持 **OFF**，不恢复持久化中的历史灯光/运动指令；历史诊断是取证，不是恢复命令源。灯光真实断开和复位时行为仍需现场核实。

## 7. 离线回放与报告

```powershell
python -B -m tests.serial_protocol_assistant.cli replay .\build\cli-runs\实际会话目录\raw.jsonl --output-dir .\build\cli-replay
```

回放严格离线：不打开串口/TCP，不发送记录中的 TX，不恢复运动、不 ACK/CLEAR 设备。使用原有 harness 解析真实帧、CRC/长度/同步、查询匹配、0x82 路由、诊断缺片及 blob schema/CRC32；不能代替设备重新测试。

输入支持 UTF-8 JSONL、JSON 数组或 `{ "records": [...], "manifest": {...} }`。字节记录使用 `kind`、`direction`、`data_hex`，也兼容 `raw_hex`。原生 `timestamp` 为单调时间秒；`monotonic_ms` 为毫秒。当前客户端的 `raw.jsonl` 记录如下：

| kind | 证据含义 |
| --- | --- |
| `tx_attempt` | 写入前的发送意图，含帧字节和 sequence/command/axis；**不是已发送** |
| `tx_raw` | 全量写入成功后的提交记录，含相同字节及请求键；需响应的请求带 `timeout_ms` |
| `tx_cancelled` | 写入前取消；不能进入已发送请求关联 |
| `tx_failed` | 写入失败或短写；可能传输不确定，不能算成功发送 |
| `rx_raw` | 实际收到的字节；可能在 TX 线程写入提交日志前先被 RX 线程记录 |

回放先按请求键及完整字节配对 `tx_attempt` 与成功 `tx_raw`，再按 **attempt 的时间/顺序**关联响应，因此 RX 先于 post-write 提交日志不应误报错响应。缺失提交保留 INCONCLUSIVE，取消保留 BLOCKED，写入失败为 FAIL；不会把意图当作实际发送。重复/矛盾提交或字节不一致为 FAIL。旧的纯字节日志可作为离线协议观察，但不能还原未记录的写入结果。

要判定普通响应未迟到，需 TX 的 `timeout_ms`，或 manifest 的标准字段 `request_timeout_ms`，以及收发时间证据；早期名称 `response_timeout_ms` 作为别名兼容，矛盾字段应失败。当前客户端记录实际有界请求时限；旧 raw 日志只有 timestamp 而没有请求时限时，回放应保留时限 **INCONCLUSIVE**，不是假定默认 2 秒。全局 REQUEST_CLEAR 的默认响应预期按发送 action 推导为 CLEAR_PENDING，CONFIRM/CANCEL 为 OK，不从收到的结果反推预期。其他没有 `expected_result` 的普通响应只验证冻结报文合同、sequence/command/axis 关联和时限；合法的非 OK（例如轴 3 `GET_MODE` 的 `NOT_SUPPORTED=0x0007`）不会假报 FAIL，但也不会宣称业务结果成功。若记录提供 `expected_result`，才对该业务结果作明确断言。只有周期状态、只有心跳、空文件、未应答请求或不完整诊断都不能给整体 PASS。路径不存在由主入口阻塞；坏 JSON、坏十六进制、坏帧、错误关联或迟到应失败。

每个会话目录包含 UTF-8：

- `report.json`：manifest、用例、证据、结论、退出码映射。
- `report.md`：中文用例与分层覆盖报告。
- `coverage.json`：五层独立命令覆盖；优先按 `evidence.executed_commands` 统计实际执行；若有 `asserted_commands`，只有已执行与已断言的交集才算 PASS 命令覆盖（显式空列表不补覆盖），不能用整套场景计划的 ENABLE/DISABLE/ABSOLUTE 等命令补出实机覆盖。UI 的实际查询证据可用 `evidence.commands`；实机阶段无执行证据时不从 CaseSpec 补覆盖。跳过/阻塞/人工待验/证据不足不算覆盖 PASS。
- 有连接的会话另有客户端原始/事件 JSONL，以及实际成功持久化的诊断 blob；以真实目录内容为准。

退出码：**0** 仅在所选非空必需用例全部 PASS；**1** 表示选中项 FAIL；**2** 表示缺失/跳过/阻塞/人工待验/证据不足或配置/环境未完成；**130** 表示 Ctrl+C，由主入口覆盖。明确标为可选的 SKIP 不计 PASS，也不代替必需项。报告保存失败不能宣称通过；部分文件存在不等于会话完整。

## 8. 必须补齐的硬件与故障证据

| 区域 | 需要额外证据/限制 |
|---|---|
| 电机使能、模式、运动、停止 | 自动有界轴场景不发送 DISABLE（0x11）、MOVE_ABSOLUTE（0x21）或 SET_MODE（0x51）；这些能力保持 MANUAL_REQUIRED，不能用计划命令补覆盖。核实实际响应、有效位置/速度/running 与停车稳定观察；机械距离、方向、惯性、负载须现场/HIL |
| 辅助行走 | GPIO/状态查询不能证明履带停止；人工/HIL 停车观察与急停证据必需 |
| 心跳/看门狗 | 软件模拟能测租约模型；真正断线后的物理停车、实际 MCU 看门狗复位必须现场受控验证 |
| reboot | 重启原因、首个心跳诊断、灯光 OFF、禁止恢复历史动作须实物记录；不能仅凭 sim 自报复位判实机通过 |
| storage | blob CRC 能验证读到的记录，不能证明 Flash 写入原子性或真实掉电耐久；读写/擦除失败注入、断电、恢复须对应 CTest/HIL 证据 |
| 协议负例/错响应 | 只在已知安全且被场景允许的范围内；不使用 shell raw 绕过白名单，不在实机无限 flood |

使用当前源码重新执行固件原生测试并保存命令、源码版本、构建配置和完整实际输出，例如：

```powershell
cmake -S tests/host -B build/host-cli-verify
cmake --build build/host-cli-verify
ctest --test-dir build/host-cli-verify --output-on-failure
```

不要预填通过数或复用旧输出。CTest 证据只计 `firmware_ctest`，不能把 CTest 或 sim 的 PASS 改成 `physical_hil`；CLI 不自动为未导入/未执行的 CTest 项生成通过记录。实际机械/IWDG/Flash 断电操作须单独遵循现场安全规程，本文不提供危险注入指令。

## 9. 中断、通信或日志/文件失败

1. 不确定是否停稳时**先物理急停/按现场规程切断驱动供电**，不是先修日志。
2. Ctrl+C 保留到主入口；finally 尽力撤销授权、AUX_STOP/STOP_ALL、关闭连接。通信或磁盘故障下这些软件动作可能失败，不能给安全保证。
3. 停止继续测试，不通过 `watchdog clear` 或 `diag clear` 掩盖故障；保留原始日志、blob、报告、profile 和现场观察记录。
4. 文件保存失败、缺片、无效反馈、停止未确认都应以非 PASS 留痕；条件恢复后新建会话重新预检、确认和授权，不能沿用旧授权。

### 日志收尾与持久化证据

日志使用独立有界 worker，callback 与协议安全路径隔离；慢/失败日志、队列溢出或 callback 超时会撤销运动授权并尽力停车，操作员不得继续测试，不确定停稳时须立即物理急停。`close` 使用 500 ms 收尾截止预算，不应因磁盘卡死无限等待；这是尽力而为的宿主机预算，不是 Windows 硬实时保证，也不保证磁盘操作或文件句柄一定完成关闭。

诊断 blob 的 schema/CRC 校验及文件持久化必须先于发送 `COMPLETE`；收到 `COMPLETE` 对应的成功终端响应后，还需异步 durability barrier 确认成功终端的审计记录已持久化。文件存在、已发送 COMPLETE 或收到 OK 都不能替代这道审计确认。收尾公开证据 `logging_complete=False` 时，主入口记录 `audit_incomplete` 为 INCONCLUSIVE、退出码 2；日志未完整保存不得宣称会话 PASS，迟到的后台写入不能把已判不完整的收尾升级为成功。
