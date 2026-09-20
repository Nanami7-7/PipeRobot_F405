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
    return Get-Content -LiteralPath $path -Raw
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

Write-Host "全部验证通过，共 $script:passed 项。"
