# Python CLI 测试工具验收记录

- 验收日期：2026-10-07（Asia/Shanghai）。
- 范围：Python CLI、内存/离线模拟、中文操作指南、安全配置模板、自动化测试。
- 当前状态：**软件/协议/模拟验收通过**；独立复审发现的 6 项阻断已修复并完成定向复核。真实串口、实际 GPIO、W25Q64、IWDG、驱动器反馈和物理 HIL 仍未执行，不能据此宣称整机安全或实物验收通过。
- 本阶段未连接真实串口、未发送真实设备控制命令、未安装 pyserial、未修改生产固件或提交 commit；仅在 `tests/host/test_host_service.c` 补充了既有 Host service 回归覆盖。
- 工作区原有的生产源码、host 测试及文档修改属于此前工作；本阶段没有回退或覆盖它们，新增测试也未修改生产文件。

## 1. 交付与冻结范围

入口和模块位于 `D:\cubemx project\PipeRobot_F405RGT6\tests\serial_protocol_assistant`：

| 文件 | 职责 |
|---|---|
| `cli.py` | ports / sim / wizard / run / shell / replay、现场预检、独立运行目录、安全退出 |
| `cli_contract.py` | 用例/结论数据结构、协议响应与状态解码、诊断 V1 完整性检查 |
| `cli_client.py` | 单 RX、单 TX 调度、100ms 心跳、请求槽、优先停止、异步诊断保存、有界审计 worker |
| `cli_safety.py` | profile 校验、单轴/辅助授权、反馈新鲜度、范围/速度/时限检查和授权撤销 |
| `cli_simulator.py` | 可控时间、三轴和辅助 IO、诊断/看门狗/存储的行为模型 |
| `cli_scenarios.py` | 分领域用例、模拟/实机运行边界、覆盖证据 |
| `cli_ui.py` | 中文向导、受限控制台、逐项确认、两阶段诊断 CLEAR |
| `cli_report.py` | Markdown / JSON / 覆盖矩阵、严格离线回放、分层证据与退出码 |
| `requirements.txt` | 可选的真实串口依赖；模拟与回放只用标准库 |

操作者文档：

- `D:\cubemx project\PipeRobot_F405RGT6\Docs\测试\CLI固件测试操作指南.md`
- `D:\cubemx project\PipeRobot_F405RGT6\Docs\测试\hardware_test_profile.template.json`

模板没有预填可运动的速度/位移/时限，不能直接用于运动。依赖与入口说明也已补充到工具目录的 README。

17 个实现、测试及操作文档文件的冻结 SHA256 见：
`D:\cubemx project\PipeRobot_F405RGT6\build\cli-final-artifact-hashes.json`。
本验收记录在自动验证之后归档，不属于上述冻结清单。

## 2. 最终自动验证结果（2026-10-07）

### 2.1 Python 3.11 单元与集成测试

本次使用 Python **3.11.10**，在冻结源码上执行：

```powershell
Set-Location -LiteralPath "D:\cubemx project\PipeRobot_F405RGT6"
python -B -m unittest discover -s tests/serial_protocol_assistant -p "test_*.py" -v
```

结果：**273 / 273 PASS**。本次使用顺序执行的最终全量结果；测试包含客户端竞态、安全授权、诊断重组、三轴/辅助模拟、虚拟链路和入口行为。

| 测试范围 | 结果 |
|---|---:|
| CLI 客户端、请求槽、心跳、停止与日志竞态 | PASS |
| 安全配置、授权撤销与反馈门控 | PASS |
| 场景/模拟/报告/UI/入口 | PASS |
| 协议合同、诊断分片与虚拟链路 | PASS |
| 全量 `unittest discover` | **273 / 273 PASS** |

客户端 72 项与原生内存集成 4 项另连续执行 **3 轮，每轮 76 / 76 PASS**。这些集成使用真实客户端线程和内存 transport，不连接 COM，不把内存链路标成实机证据。

证据：

- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-python-final-acceptance.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-client-native-final-repeat.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-final-test-counts.json`

### 2.2 完整模拟与可重复性

```powershell
python -B -m tests.serial_protocol_assistant.cli sim --suite full
python -B -m tests.serial_protocol_assistant.cli --list-cases
```

最终完整模拟：**50 / 50 PASS，618 条实际断言，21 / 21 条命令的模拟覆盖，退出码 0**。
每条通过用例都有正数断言证据，全部为 `sim`，`hardware_connected=false`。

8 个套件各独立执行两次，逐项结果一致：

| 套件 | 用例数 | 两次结果 |
|---|---:|---|
| protocol | 16 | 相同、全部 PASS |
| motor | 7 | 相同、全部 PASS |
| aux | 6 | 相同、全部 PASS |
| diagnostic | 8 | 相同、全部 PASS |
| watchdog | 6 | 相同、全部 PASS |
| reboot | 2 | 相同、全部 PASS |
| storage | 5 | 相同、全部 PASS |
| full | 50 | 相同、全部 PASS |

套件间包含交叉领域用例，不能把各行相加当成 full 的独立用例数。

最终报告目录：
`D:\cubemx project\PipeRobot_F405RGT6\build\cli-final-acceptance-20261007\20261007-180529-d9d4096a`

其中包含 `report.md`、`report.json`、`coverage.json` 和 `simulation_cases.json`。
逐套件复现与覆盖核验：
`D:\cubemx project\PipeRobot_F405RGT6\build\cli-final-coverage-verification.json`。

**此处 21 条覆盖只属于模拟。** 自动实机动作场景不会发送 DISABLE、MOVE_ABSOLUTE、SET_MODE；它们以及 GPIO/机械/Flash/复位项目保持人工/HIL 待验，不能用计划命令列表补出实机覆盖。

### 2.2.1 原生客户端日志的独立离线回放

另保留一份真实 `ProtocolClient` 线程 + `MemoryTransport` 会话：轴 2 的设备信息查询采用固定手工载荷，正常退出执行 AUX_STOP / STOP_ALL，日志完整收尾 `logging_complete=true`。随后由实际 CLI `replay` 子命令读取保存的 `raw.jsonl`，结果 **3 / 3 PASS，退出码 0**；回放不打开端口、不发送帧，证据仍为 `sim`。

- 原始会话：`D:\cubemx project\PipeRobot_F405RGT6\build\cli-native-audit-acceptance-20261007`
- 回放报告：`D:\cubemx project\PipeRobot_F405RGT6\build\cli-replay-final-acceptance\20261007-181802-c7f8601b`
- CLI 输出：`D:\cubemx project\PipeRobot_F405RGT6\build\cli-replay-final-acceptance.log`

### 2.3 从当前源码新配置、编译并运行 host CTest

本次另创建全新构建目录，而非沿用旧测试二进制：

```powershell
cmake -S tests/host -B build/host-cli-acceptance-20261007-1808 -G Ninja -DCMAKE_C_COMPILER=D:/msys64/mingw64/bin/gcc.exe
cmake --build build/host-cli-acceptance-20261007-1808
ctest --test-dir build/host-cli-acceptance-20261007-1808 --output-on-failure
```

结果：**155 个编译/链接步骤完成；28 / 28 CTest PASS**。本轮复跑目录 `build/host-cli-final-review-tests` 亦为 **28 / 28 PASS**。
使用 MinGW GCC 与 Ninja；CTest 中的文档检查由 CMake 找到的 Python 3.13.14 执行，CLI 本身另已在 Python 3.11.10 验证。

日志：

- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-cmake-clean-acceptance.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-build-clean-acceptance.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-ctest-clean-acceptance.log`

RX budget、响应预留/FIFO、失败轴延迟 STOP 重试、Flash 故障注入等内部合同由原生 C 测试提供证据，不凭串口响应推断。这里是外部 CTest 验收记录，CLI 没有自动把这些结果导入自己的模拟/实机报告，更不会升级成物理 HIL。

本轮补齐独立 Validator 指出的 Host service P2 覆盖缺口：新增“首次 `submit_safety()` 直接失败”回归用例，验证该失败计入每轴第一次 STOP 尝试、仅在 `100 ms` 后按失败轴安排单轴重试、失败轴第二次提交失败后不产生第三次尝试，并确认成功轴不被重复提交。该用例只修改 `tests/host/test_host_service.c`，未修改生产代码；包含在上述重新构建的 **28 / 28 CTest PASS** 中。

### 2.4 协议文档与源码边界

```powershell
python -B Docs/tools/verify_host_protocol_golden_frames.py
python -B Docs/tools/verify_host_aux_diagnostic_protocol.py
```

- **11 / 11** 条黄金帧校验通过，包括 CRC-16/MODBUS。
- 辅助/诊断协议文档检查通过。
- 工具目录 **21** 个 Python 文件的 AST 解析通过。
- 与阶段开始的 SHA256 基线比较，**126** 个生产/现有 C 测试文件没有变化。

证据：

- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-golden-final-acceptance.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-docs-final-acceptance.log`
- `D:\cubemx project\PipeRobot_F405RGT6\build\cli-final-file-integrity.json`

## 3. 分工、逐阶段复审与修复要点

分离写入范围：主集成者负责公共合同、安全策略、入口和集成测试；Agent A 负责客户端；Agent B 负责场景/模拟；Agent C 负责 UI/报告/指南；独立 Validator 只读检查。阶段完成后重新核对协议、实现、断言和操作引导。

收尾复审发现并修复的关键问题：

1. **诊断 ACK 与普通请求竞争**：诊断正在及时处理的 ACK 不等于普通槽永久未释放；由客户端仲裁，真正超时/结果不确定的槽仍阻止新业务。
2. **慢日志妨碍心跳与停止**：磁盘 write/flush/fsync 与 callback 改为独立有界 worker，RX/TX/STOP 不等待它们。超时/溢出/失败撤销授权并尽力停止，不能只把错误藏在报告里。
3. **迟到心跳掩盖已有间隔**：发送前及成功写入时检查实际主机侧间隔，不得先重置 last-heartbeat 再把超过 200ms 的迟到抹掉；不连续补发。
4. **诊断错误确认**：合法 V1、长度/schema/CRC32、blob 同步成功及有效 generation 先于 COMPLETE；成功终端响应还需审计 durability barrier，保存失败或过期会话不发布成功诊断。
5. **收尾日志假通过**：`logging_complete=False` 新增 `audit_incomplete / INCONCLUSIVE`，阻止退出码 0；迟到 worker 不得升级已失败的收尾。
6. **反馈与授权**：无效字段显示未知，不补零；模式使用固件原生枚举；反馈过期/故障/看门狗/越限/超速撤销授权，单轴累计目标也要检查，不自动重发运动。
7. **回放与覆盖假证据**：发送意图与完整写入成功分开；响应匹配包含 sequence/command/axis 与时限；执行证据与断言证据取交集，不用计划列表补 PASS。
8. **取消与 CLEAR**：全局诊断清理使用 stream 0，REQUEST_CLEAR 必须匹配 CLEAR_PENDING，CONFIRM/CANCEL 必须匹配 OK；新事件竞态保留，默认不 CLEAR。

独立 Validator 第一轮结论：异步日志隔离、durability barrier、generation 失效和 fail-closed 收尾专项通过；随后 2 项 P1、4 项 P2 已全部修复，并由定向测试和最终全量测试关闭。初始问题清单如下（用于追溯，不代表当前仍未关闭）：

| 编号 | 已确认阻断 | 修复责任与验收 |
|---|---|---|
| V1 / P1 | 最终授权检查到运动写入之间存在竞态 | Client + SafetyGate：原子提交、撤销竞态回归、STOP 不等待 transport |
| V2 / P1 | 辅助授权绕过待处理故障停车 | SafetyGate：拒绝辅助授权及待处理状态下运动发送 |
| V3 / P2 | 容差覆盖测试位移时不移动仍 PASS | 场景：可分辨的非零位移/方向证据，不能只检查 target tolerance |
| V4 / P2 | 停车状态查询返回超过期限仍 PASS | 场景：剩余期限约束请求、响应后和稳定观察再次检查时间 |
| V5 / P2 | STOP_ALL 合法短终结被拒、非法短终结被接受 | Client + Replay：只接受 C 合同的 2 字节取消/看门狗锁存或 8 字节聚合 |
| V6 / P2 | 原生轴 3 GET_MODE 的 NOT_SUPPORTED 被回放误判失败 | Replay：区分协议合法性和场景预期，不从响应反推预期 |

以上 6 项已关闭，证据包括：

- `273 / 273` Python 测试通过；
- `50 / 50` 完整模拟通过；
- `28 / 28` 从当前源码重新构建的 Host CTest 通过；其中包含首次 `submit_safety()` 失败、仅失败轴重试和无第三次尝试的新增回归；
- `11 / 11` 黄金帧和辅助/诊断文档一致性检查通过；
- 竞态定向测试覆盖原子发送、待处理撤销、短写/失败写、迟到响应、停止非阻塞、诊断保存失败和 CLEAR 竞态。

本轮最终代码审查结论：

- `_send_guard` 在生产式 `SafetyGate` 下包住最终检查、一次有界完整写入和成功后的 `record_sent`；STOP 路径明确绕过普通授权锁；
- `emergency_stop()` 只入队并触发非阻塞撤销，不等待普通 ACK 或阻塞的串口写；
- 短写/失败写/日志失败不会伪造完整发送或 PASS；不确定的普通请求保留占用，迟到响应按序号、命令和轴号匹配；
- 诊断只有在分片、schema/长度/CRC32、持久化、审计 durability barrier 和有效 generation 均满足后才发送 COMPLETE；默认不 CLEAR；
- 运动请求不自动重发，任何未授权、越限、反馈过期或停止未完成状态均 fail-closed。

## 4. 冻结规则与剩余现场验收

- 通信断联：辅助行走停止，补光灯保持故障前请求状态。
- MCU 重启：运动不恢复，补光灯 OFF，需主机显式恢复；不采用早期“重启自动恢复补光灯”的旧计划。
- 不关闭固件看门狗；自动 100ms 心跳是主机调度，不是 Windows 硬实时，也不能当成设备接收时间。
- 有界收尾仍是尽力而为；磁盘卡死、驱动阻塞或通信故障时不能保证句柄关闭或软件停止完成。
- STOP 返回 OK 只证明对应协议/事务结果，不能证明机械已停。
- 实际串口需要操作者安装 pyserial 并确认 RTS/DTR 接法、端口独占和现场急停；本次没有安装或操作硬件。

尚未验收，必须单独留痕：

| 现场项目 | 所需证据 |
|---|---|
| 三轴实际方向、位移、速度、停止 | 协议原始日志 + 有效驱动器反馈 + 物理/HIL 停车和机械观察 |
| Q0.0/Q0.1 互锁与 100ms 换向死区 | 真实板级映射、有效电平、逻辑分析仪/示波器及继电器动作 |
| 补光灯断联保持、重启关闭 | 实际电气输出和上电/复位观察 |
| W25Q64 实际持久化与故障恢复 | 总线/器件证据、按安全规程进行的写入/复位/恢复验证 |
| IWDG 与主动诊断 | 人工触发的真实复位、复位原因、首心跳前后无 GET 的完整报文 |
| 整机通信断联停车 | 有负载/惯性条件的现场安全规程、物理急停及车体停止证据 |

**结论边界：Python CLI、离线/内存模拟、协议一致性和 Host CTest 的软件验收已通过；真实串口、固件上板、驱动器反馈、GPIO 电平、W25Q64 实写、IWDG 复位、机械停车和断联实物行为仍待现场验收，因此不能宣称整机安全通过。**
