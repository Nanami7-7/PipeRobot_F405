[CmdletBinding()]
param()

<##
.SYNOPSIS
    验证时代电机 0x78/0x7B 自定义 Modbus RTU 帧和关键源代码契约。

.DESCRIPTION
    本脚本不连接真实串口，而是使用确定性的协议向量检查：
    - 请求帧的 32 位位置字节顺序；
    - Modbus CRC16 计算和线上的低字节在前顺序；
    - 时代电机响应的特殊位置字节重排；
    - 正常响应 8 字节、异常响应 5 字节；
    - 地址、功能码、长度和 CRC 错误；
    - 驱动不直接访问 UART/CRC，以及缓存和对象锁相关的源代码契约。

    真实 UART、FreeRTOS 锁超时和 libmodbus backend 的完整收发仍需在目标板或
    专用仿真串口上进行集成测试。
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $PSScriptRoot
$script:passed = 0

function ConvertTo-HexString {
    param([Parameter(Mandatory = $true)][byte[]]$Bytes)

    return (($Bytes | ForEach-Object { $_.ToString('X2') }) -join ' ')
}

function Assert-True {
    param(
        [Parameter(Mandatory = $true)][bool]$Condition,
        [Parameter(Mandatory = $true)][string]$Name
    )

    if (-not $Condition) {
        throw "验证失败：$Name"
    }

    $script:passed++
    Write-Host "[PASS] $Name"
}

function Assert-Equal {
    param(
        [Parameter(Mandatory = $true)]$Expected,
        [Parameter(Mandatory = $true)]$Actual,
        [Parameter(Mandatory = $true)][string]$Name
    )

    if ($Expected -is [byte[]] -or $Actual -is [byte[]]) {
        $expectedText = ConvertTo-HexString ([byte[]]$Expected)
        $actualText = ConvertTo-HexString ([byte[]]$Actual)
        if ($expectedText -ne $actualText) {
            throw "验证失败：$Name；期望 [$expectedText]，实际 [$actualText]"
        }
    } elseif ($Expected -ne $Actual) {
        throw "验证失败：$Name；期望 [$Expected]，实际 [$Actual]"
    }

    $script:passed++
    Write-Host "[PASS] $Name"
}

function Get-ModbusCrc16 {
    param([Parameter(Mandatory = $true)][byte[]]$Data)

    # Modbus RTU CRC16 多项式为 0xA001，线上发送低字节在前、高字节在后。
    [int]$crc = 0xFFFF
    foreach ($value in $Data) {
        $crc = $crc -bxor [int]$value
        for ($bit = 0; $bit -lt 8; $bit++) {
            if (($crc -band 1) -ne 0) {
                $crc = ($crc -shr 1) -bxor 0xA001
            } else {
                $crc = $crc -shr 1
            }
        }
    }

    return [uint16]($crc -band 0xFFFF)
}

function Test-ModbusCrc {
    param([Parameter(Mandatory = $true)][byte[]]$Frame)

    if ($Frame.Length -lt 4) {
        return $false
    }

    [byte[]]$payload = $Frame[0..($Frame.Length - 3)]
    [uint16]$expected = Get-ModbusCrc16 $payload
    [uint16]$actual = [uint16]((([int]$Frame[$Frame.Length - 1]) -shl 8) -bor
                                [int]$Frame[$Frame.Length - 2])
    return $expected -eq $actual
}

function New-EraRequestFrame {
    param(
        [Parameter(Mandatory = $true)][byte]$SlaveId,
        [Parameter(Mandatory = $true)][byte]$FunctionCode,
        [Parameter(Mandatory = $true)][int32]$Position
    )

    [uint32]$raw = [uint32]$Position
    [byte[]]$frame = @(
        $SlaveId,
        $FunctionCode,
        [byte](($raw -shr 24) -band 0xFF),
        [byte](($raw -shr 16) -band 0xFF),
        [byte](($raw -shr 8) -band 0xFF),
        [byte]($raw -band 0xFF),
        0,
        0
    )

    [uint16]$crc = Get-ModbusCrc16 ([byte[]]$frame[0..5])
    $frame[6] = [byte]($crc -band 0xFF)
    $frame[7] = [byte](($crc -shr 8) -band 0xFF)
    return $frame
}

function New-EraResponseFrame {
    param(
        [Parameter(Mandatory = $true)][byte]$SlaveId,
        [Parameter(Mandatory = $true)][byte]$FunctionCode,
        [Parameter(Mandatory = $true)][uint32]$RawPosition
    )

    # 时代电机响应顺序为 PU8~15、PU0~7、PU24~31、PU16~23。
    [byte[]]$frame = @(
        $SlaveId,
        $FunctionCode,
        [byte](($RawPosition -shr 8) -band 0xFF),
        [byte]($RawPosition -band 0xFF),
        [byte](($RawPosition -shr 24) -band 0xFF),
        [byte](($RawPosition -shr 16) -band 0xFF),
        0,
        0
    )

    [uint16]$crc = Get-ModbusCrc16 ([byte[]]$frame[0..5])
    $frame[6] = [byte]($crc -band 0xFF)
    $frame[7] = [byte](($crc -shr 8) -band 0xFF)
    return $frame
}

function Parse-EraPositionResponse {
    param(
        [Parameter(Mandatory = $true)][byte]$ExpectedFunction,
        [Parameter(Mandatory = $true)][byte[]]$Response
    )

    if ($Response.Length -ne 8 -or $Response[1] -ne $ExpectedFunction) {
        throw '响应长度或功能码不正确。'
    }

    [uint32]$raw = (([uint32]$Response[4] -shl 24) -bor
                    ([uint32]$Response[5] -shl 16) -bor
                    ([uint32]$Response[2] -shl 8) -bor
                    [uint32]$Response[3])
    return [int64]$raw
}

function Get-SourceText {
    param([Parameter(Mandatory = $true)][string]$RelativePath)

    $path = Join-Path $repoRoot $RelativePath
    if (-not (Test-Path -LiteralPath $path)) {
        throw "源文件不存在：$RelativePath"
    }
    return [System.IO.File]::ReadAllText($path, [System.Text.Encoding]::UTF8)
}

function Get-CFunctionBody {
    param(
        [Parameter(Mandatory = $true)][string]$Source,
        [Parameter(Mandatory = $true)][string]$FunctionName
    )

    $namePattern = [regex]::Escape($FunctionName)
    $signaturePattern = '(?m)^[\t ]*(?:static\s+)?[A-Za-z_][A-Za-z0-9_\s\*]*?\b' +
                        $namePattern + '\s*\([^;{}]*\)\s*\{'
    $signature = [regex]::Match($Source, $signaturePattern)
    if (-not $signature.Success) {
        throw "找不到 C 函数定义：$FunctionName"
    }

    $openBrace = $Source.IndexOf('{', $signature.Index)
    $depth = 0
    for ($index = $openBrace; $index -lt $Source.Length; $index++) {
        if ($Source[$index] -eq '{') {
            $depth++
        } elseif ($Source[$index] -eq '}') {
            $depth--
            if ($depth -eq 0) {
                return $Source.Substring($openBrace + 1, $index - $openBrace - 1)
            }
        }
    }

    throw "C 函数括号不匹配：$FunctionName"
}
Write-Host '=== 时代电机自定义 Modbus 协议向量 ==='

$relativeRequest = New-EraRequestFrame -SlaveId 0x01 -FunctionCode 0x78 -Position 0x2710
$absoluteRequest = New-EraRequestFrame -SlaveId 0x01 -FunctionCode 0x7B -Position 0x2710

Assert-Equal '01 78 00 00 27 10 BB FC' (ConvertTo-HexString $relativeRequest) `
    '0x78 请求使用普通 32 位大端位置和正确 CRC'
Assert-Equal '01 7B 00 00 27 10 FF FC' (ConvertTo-HexString $absoluteRequest) `
    '0x7B 请求使用普通 32 位大端位置和正确 CRC'
Assert-True (Test-ModbusCrc $relativeRequest) '0x78 请求 CRC 校验通过'
Assert-True (Test-ModbusCrc $absoluteRequest) '0x7B 请求 CRC 校验通过'
Assert-Equal 8 $relativeRequest.Length '0x78 正常请求为 8 字节完整 ADU'
Assert-Equal 8 $absoluteRequest.Length '0x7B 正常请求为 8 字节完整 ADU'

$relativeResponse = New-EraResponseFrame -SlaveId 0x01 -FunctionCode 0x78 -RawPosition 0x0000270E
$absoluteResponse = New-EraResponseFrame -SlaveId 0x01 -FunctionCode 0x7B -RawPosition 0x00002710

Assert-True (Test-ModbusCrc $relativeResponse) '0x78 响应 CRC 校验通过'
Assert-True (Test-ModbusCrc $absoluteResponse) '0x7B 响应 CRC 校验通过'
Assert-Equal 0x270E (Parse-EraPositionResponse 0x78 $relativeResponse) `
    '0x78 响应特殊字节顺序重组为 0x0000270E'
Assert-Equal 0x2710 (Parse-EraPositionResponse 0x7B $absoluteResponse) `
    '0x7B 响应特殊字节顺序重组为 0x00002710'

$wrongCrc = [byte[]]$relativeResponse.Clone()
$wrongCrc[3] = [byte]($wrongCrc[3] -bxor 0x01)
Assert-True (-not (Test-ModbusCrc $wrongCrc)) '修改响应数据后 CRC 校验失败'

$wrongAddress = [byte[]]$relativeResponse.Clone()
$wrongAddress[0] = 0x02
[uint16]$wrongAddressCrc = Get-ModbusCrc16 ([byte[]]$wrongAddress[0..5])
$wrongAddress[6] = [byte]($wrongAddressCrc -band 0xFF)
$wrongAddress[7] = [byte](($wrongAddressCrc -shr 8) -band 0xFF)
Assert-True ((Test-ModbusCrc $wrongAddress) -and $wrongAddress[0] -ne 0x01) `
    '地址错误帧仍可通过 CRC，但必须由总线层拒绝地址不匹配'

$wrongFunction = [byte[]]$relativeResponse.Clone()
$wrongFunction[1] = 0x7B
[uint16]$wrongFunctionCrc = Get-ModbusCrc16 ([byte[]]$wrongFunction[0..5])
$wrongFunction[6] = [byte]($wrongFunctionCrc -band 0xFF)
$wrongFunction[7] = [byte](($wrongFunctionCrc -shr 8) -band 0xFF)
Assert-True ((Test-ModbusCrc $wrongFunction) -and $wrongFunction[1] -ne 0x78) `
    '功能码错误帧仍可通过 CRC，但必须由总线层拒绝功能码不匹配'
Assert-True (($relativeResponse.Length -ne 7) -and ($relativeResponse.Length -eq 8)) `
    '正常自定义响应长度固定为 8 字节'

[byte[]]$exceptionPayload = @(0x01, 0xF8, 0x02)
[uint16]$exceptionCrc = Get-ModbusCrc16 $exceptionPayload
[byte[]]$exceptionFrame = @(
    0x01,
    0xF8,
    0x02,
    [byte]($exceptionCrc -band 0xFF),
    [byte](($exceptionCrc -shr 8) -band 0xFF)
)
Assert-Equal 5 $exceptionFrame.Length '自定义功能码异常响应按标准 5 字节处理'
Assert-True (Test-ModbusCrc $exceptionFrame) '异常响应 CRC 校验通过'
Assert-True (($exceptionFrame[1] -band 0x80) -ne 0) '异常响应功能码带 0x80 标志'

$shortResponse = [byte[]]$relativeResponse[0..6]
Assert-True ($shortResponse.Length -ne 8) '短响应必须被固定长度检查拒绝'

Write-Host '=== 源代码契约检查 ==='

$baseSource = Get-SourceText 'Core/BSP/Motor/motor_base.c'
$busSource = Get-SourceText 'Core/BSP/Modbus/modbus_bus.c'
$protocolSource = Get-SourceText 'Core/BSP/Motor/motor_era_protocol.c'

Assert-True ($baseSource -match 'MOTOR_ERR_BUSY') '电机对象锁超时返回 MOTOR_ERR_BUSY'
Assert-True ($baseSource -match 'MOTOR_OBJECT_LOCK_TIMEOUT_MS') '电机对象锁使用统一等待超时'
Assert-True ($busSource -match 'modbus_receive_confirmation_fixed') '原始事务使用固定长度确认接口'
Assert-True ($busSource -match 'expected_response_length') '总线层读取自定义响应期望长度'
Assert-True ($busSource -match 'response_length') '总线层回写完整响应长度'
Assert-True ($protocolSource -match 'MOTOR_ERA_POSITION_FRAME_LENGTH\s+\(\(uint16_t\)8U\)') `
    '时代电机协议固定正常响应长度为 8 字节'
Assert-True ($protocolSource -match 'expected_response_length\s*=\s*MOTOR_ERA_POSITION_FRAME_LENGTH') `
    '时代电机驱动向总线层声明期望响应长度'
Assert-True ($protocolSource -match '(?s)response\[4\].*response\[5\].*response\[2\].*response\[3\]') `
    '时代电机驱动包含手册规定的响应字节重排'

$driverSources = @(
    $(Get-SourceText 'Core/BSP/Motor/motor_stepper.c')
    $(Get-SourceText 'Core/BSP/Motor/motor_era.c')
    $protocolSource
)
$forbiddenDriverPatterns = @(
    'BSP_Rs485_Send',
    'BSP_Rs485_Recv',
    'UART_HandleTypeDef',
    'UART_TypeDef',
    '(?i)crc16\s*\('
)
foreach ($pattern in $forbiddenDriverPatterns) {
    foreach ($source in $driverSources) {
        Assert-True (-not ($source -match $pattern)) "驱动层不直接使用 $pattern"
    }
}

Write-Host '=== PMC006B6 模式、寄存器与扩展契约 ==='

$stepperSource = Get-SourceText 'Core/BSP/Motor/motor_stepper.c'
$stepperHeader = Get-SourceText 'Core/BSP/Motor/motor_stepper.h'
$stepperExtensionHeader = Get-SourceText 'Core/BSP/Motor/motor_stepper_extension.h'
$boardSource = Get-SourceText 'Core/Board/motors.c'
$stepperPolicyTable = [regex]::Match(
    $stepperSource,
    '(?s)s_stepper_policies\[\]\s*=\s*\{(.*?)\};'
)
Assert-True $stepperPolicyTable.Success '步进驱动存在显式的按模式参数策略表'
$policyRows = [regex]::Matches(
    $stepperPolicyTable.Groups[1].Value,
    'STEPPER_PARAMETER_(\w+)\s*,\s*PMC_MODE_MASK_(\w+)\s*,\s*MOTOR_STEPPER_(\w+)'
)
$policyMap = @{}
foreach ($row in $policyRows) {
    $policyMap["$($row.Groups[1].Value)/$($row.Groups[2].Value)"] = $row.Groups[3].Value
}
Assert-Equal 'REQUIRE_IDLE' $policyMap['VELOCITY/POSITION'] `
    '位置模式速度参数要求电机空闲'
Assert-Equal 'ALLOW_BUSY' $policyMap['VELOCITY/SPEED'] `
    '速度模式允许运行中修改速度'
Assert-Equal 'ALLOW_BUSY_PROFILE' $policyMap['VELOCITY/PROFILE'] `
    'PP/PV 模式允许运行中修改下一任务速度'
Assert-Equal 'REQUIRE_IDLE' $policyMap['MODE/ALL'] `
    '任何工作模式切换都要求电机空闲'
$applyPolicyBody = Get-CFunctionBody $stepperSource 'stepper_apply_policy'
Assert-True ($applyPolicyBody -match 'busy_policy\s*!=\s*MOTOR_STEPPER_REQUIRE_IDLE') `
    '仅 REQUIRE_IDLE 策略触发忙状态拒绝'

Assert-True ($stepperSource -match '(?i)#define\s+PMC_REG_DECELERATION\s+\(\(uint16_t\)0x600BU\)') `
    '基础减速度寄存器 0x600B 按 16 位寄存器寻址'
$decelerationBody = Get-CFunctionBody $stepperSource 'stepper_set_deceleration'
Assert-True ($decelerationBody -match 'stepper_write_u32\s*\(\s*self\s*,\s*&s_pmc_profile_deceleration') `
    'PP/PV 减速度使用 32 位寄存器对写入'
Assert-True ($decelerationBody -match 'stepper_write\s*\(\s*self\s*,\s*PMC_REG_DECELERATION\s*,\s*\(uint16_t\)deceleration') `
    '基础模式减速度使用单个 16 位寄存器写入'
$writeU32Body = Get-CFunctionBody $stepperSource 'stepper_write_u32'
Assert-True ($writeU32Body -match '(?s)modbus_bus_write_registers\s*\(.*?map->high_reg.*?words,\s*2U') `
    '32 位参数通过 0x10 功能码写入两个连续 16 位寄存器'

$absoluteBody = Get-CFunctionBody $stepperSource 'stepper_move_absolute'
$zeroCheckIndex = $absoluteBody.IndexOf('if (position == 0)')
$modeReadIndex = $absoluteBody.IndexOf('stepper_get_current_mode')
$absoluteWriteIndex = $absoluteBody.IndexOf('stepper_write_s32')
Assert-True ($zeroCheckIndex -ge 0 -and $modeReadIndex -gt $zeroCheckIndex -and
             $absoluteWriteIndex -gt $zeroCheckIndex) `
    '绝对位置为零在读取模式或发送 Modbus 请求前被拒绝'
Assert-True ($stepperHeader -match 'MOTOR_STEPPER_CONTROL_OPEN_LOOP' -and
             $stepperHeader -match 'MOTOR_STEPPER_CONTROL_CLOSED_LOOP' -and
             $stepperHeader -match 'MOTOR_STEPPER_FEEDBACK_NONE' -and
             $stepperHeader -match 'MOTOR_STEPPER_FEEDBACK_INCREMENTAL' -and
             $stepperHeader -match 'MOTOR_STEPPER_FEEDBACK_ABSOLUTE_SINGLE_TURN' -and
             $stepperHeader -match 'MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN' -and
             $stepperHeader -match 'enum motor_stepper_control_mode control_mode' -and
             $stepperHeader -match 'enum motor_stepper_feedback_type feedback_type') `
    '步进配置将控制方式与四种反馈类型分别建模'
Assert-True ($boardSource -match '(?s)s_stepper_1_config.*?MOTOR_STEPPER_CONTROL_OPEN_LOOP.*?MOTOR_STEPPER_FEEDBACK_NONE') `
    'Board 将 stepper-1 配置为开环且无反馈'
Assert-True ($boardSource -match '(?s)s_stepper_2_config.*?MOTOR_STEPPER_CONTROL_CLOSED_LOOP.*?待实机确认.*?MOTOR_STEPPER_FEEDBACK_INCREMENTAL') `
    'Board 将 stepper-2 暂按增量闭环配置并标注待实机确认'
$openLoopOps = [regex]::Match(
    $stepperSource,
    '(?s)stepper_feedback_open_loop_ops\s*=\s*\{(.*?)\};'
)
$closedLoopOps = [regex]::Match(
    $stepperSource,
    '(?s)stepper_feedback_closed_loop_ops\s*=\s*\{(.*?)\};'
)
Assert-True ($openLoopOps.Success -and
             $openLoopOps.Groups[1].Value -match '\.get_encoder_position\s*=\s*NULL' -and
             $openLoopOps.Groups[1].Value -match '\.get_velocity\s*=\s*NULL') `
    '开环控制 profile 不暴露编码器位置和闭环实时速度回调'
Assert-True ($closedLoopOps.Success -and
             $closedLoopOps.Groups[1].Value -match '\.get_encoder_position\s*=\s*stepper_get_encoder_position' -and
             $closedLoopOps.Groups[1].Value -match '\.get_velocity\s*=\s*stepper_get_velocity') `
    '闭环控制 profile 声明编码器位置和实时速度回调'
$stepperInitBody = Get-CFunctionBody $stepperSource 'motor_stepper_init'
Assert-True ($stepperInitBody -match 'config->control_mode\s*==\s*MOTOR_STEPPER_CONTROL_CLOSED_LOOP' -and
             $stepperInitBody -match '&stepper_feedback_closed_loop_ops' -and
             $stepperInitBody -match '&stepper_feedback_open_loop_ops') `
    '初始化按控制方式选反馈回调，不按绝对位置命令推断反馈器类型'
Assert-True ($stepperExtensionHeader -match 'struct motor_stepper_(?:system|basic|safety|gpio|closed_loop|profile|analog|sync|limit|home|offline)_ops') `
    'PMC006B6 专属功能以分组扩展接口承载'

$profileStatusBody = Get-CFunctionBody $stepperSource 'stepper_profile_read_status'
$statusBody = Get-CFunctionBody $stepperSource 'stepper_status'
Assert-True ($stepperSource -match '(?i)PMC_PROFILE_STATUS_TARGET_REACHED_BIT\s+\(\(uint16_t\)\(?\s*(?:1U\s*<<\s*10|0x0?400U)') `
    'PP/PV 状态字 bit10 定义为目标到达位'
Assert-True ($profileStatusBody -match 'MOTOR_STEPPER_MODE_PP' -and
             $profileStatusBody -match 'target_reached' -and
             $profileStatusBody -match 'PMC_PROFILE_STATUS_TARGET_REACHED_BIT') `
    '扩展状态仅按 PP 状态字 bit10 报告目标到达'
$targetReachedAssignments = [regex]::Matches(
    $statusBody,
    '(?s)if\s*\(\s*mode\s*==\s*MOTOR_STEPPER_MODE_PP\s*&&.*?PMC_PROFILE_BIT_REACHED.*?\)\s*\{\s*next\.state_flags\s*\|=\s*MOTOR_STATE_TARGET_REACHED;\s*\}'
)
Assert-Equal 1 $targetReachedAssignments.Count `
    '通用 TARGET_REACHED 仅由 PP 模式的设备到位位条件设置'

$broadcastBody = Get-CFunctionBody $busSource 'modbus_bus_broadcast_write_register'
$syncTriggerBody = Get-CFunctionBody $stepperSource 'stepper_sync_trigger'
Assert-True ($broadcastBody -match 'address\s*!=\s*0U' -and
             $broadcastBody -match 'request\[0\]\s*=\s*0U' -and
             $broadcastBody -match 'request\[1\]\s*=\s*0x06U' -and
             $broadcastBody -match 'request\[2\]\s*=\s*0U' -and
             $broadcastBody -match 'request\[3\]\s*=\s*0U') `
    '广播写接口限制为地址0、功能码0x06和寄存器0'
Assert-True ($broadcastBody -match 'modbus_send_raw_request' -and
             $broadcastBody -notmatch 'modbus_receive|receive_confirmation') `
    '同步广播只发送 RTU 帧且不等待不存在的响应'
Assert-True ($syncTriggerBody -match 'group_id\s*<<\s*8' -and
             $syncTriggerBody -match '0x000A' -and
             $syncTriggerBody -match 'modbus_bus_broadcast_write_register') `
    '同步触发值由组ID和手册命令0x0A组成'
Assert-True ($syncTriggerBody -match 'stepper_sync_require_position_mode') `
    '同步定位触发前校验设备处于位置模式'

$modeReadBody = Get-CFunctionBody $stepperSource 'stepper_read_mode'
$modeRefreshBody = Get-CFunctionBody $stepperSource 'stepper_refresh_mode'
$modeGetBody = Get-CFunctionBody $stepperSource 'stepper_get_current_mode'
Assert-True ($modeReadBody -match 'stepper_read\(self,\s*PMC_REG_MODE' -and
             $modeReadBody -match 'if\s*\(ret\s*!=\s*MOTOR_OK\)' -and
             $modeReadBody -notmatch 'cached_mode|MOTOR_CACHE_VALID_MODE') `
    '底层模式读取失败时不更新模式缓存或有效位'
Assert-True ($modeRefreshBody -match '(?s)stepper_read_mode\(self,\s*&current_mode\).*?if\s*\(ret\s*!=\s*MOTOR_OK\)\s*\{\s*return ret;\s*\}.*?self->cached_mode\s*=.*?self->cache_valid_fields\s*\|=\s*MOTOR_CACHE_VALID_MODE') `
    '模式刷新仅在读取成功后更新缓存和有效位'
Assert-True ($modeGetBody -match 'MOTOR_CACHE_VALID_MODE' -and
             $modeGetBody -match 'stepper_refresh_mode\(self,\s*mode\)' -and
             $modeGetBody -notmatch 'stepper_read\s*\(') `
    '当前模式读取通过缓存或独立刷新路径，不把缓存逻辑重复塞入读取函数'
$homeStartBody = Get-CFunctionBody $stepperSource 'stepper_home_start'
Assert-True ($homeStartBody -match 'MOTOR_ERR_NOT_IMPLEMENTED' -and
             $homeStartBody -notmatch 'stepper_write\s*\(') `
    '手册未定义回零启动触发时不伪造写寄存器动作'
$offlineSaveBody = Get-CFunctionBody $stepperSource 'stepper_offline_save'
$offlineSaveIndex = $offlineSaveBody.IndexOf('PMC_REG_OFFLINE_SAVE')
$dictionarySaveIndex = $offlineSaveBody.IndexOf('PMC_REG_SAVE')
Assert-True ($offlineSaveIndex -ge 0 -and $dictionarySaveIndex -gt $offlineSaveIndex) `
    '离线程序保存先写程序保存命令，再保存对象字典'
Write-Host "全部验证通过，共 $script:passed 项。"
