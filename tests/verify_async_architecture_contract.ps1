[CmdletBinding()]
param()

<##
.SYNOPSIS
    检查 Host Service 异步化的调用边界契约。

.DESCRIPTION
    本脚本只做静态检查，不连接硬件，也不修改协议定义。当前基线仍是同步
    host_dispatch -> motor_* 调用链，因此在检测到 MotorControlTask/HostTask 或
    host_motor_job 等异步化标志前，检查会明确跳过而不是误报失败。

    异步化标志出现后，脚本要求：
    - HostTask、host_dispatch、host_service、host_runtime、host_transport 等边界
      文件不得直接调用 motor_*；
    - 至少存在 MotorControlTask；
    - MotorControlTask 及其受控执行核心文件可以出现 motor_* 调用；
    - Host/DMA/中断传输文件不得调用 motor_*。

    这份检查故意不要求尚未冻结的文件名、队列类型或具体 RTOS API，避免把
    实现细节错误地固化为协议或架构硬约束。
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $PSScriptRoot
$script:passed = 0
$script:skipped = 0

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

function Write-Skip {
    param([Parameter(Mandatory = $true)][string]$Name)

    $script:skipped++
    Write-Host "[SKIP] $Name"
}

function Get-SourceFiles {
    param([Parameter(Mandatory = $true)][string[]]$RelativeRoots)

    $files = @()
    foreach ($relativeRoot in $RelativeRoots) {
        $root = Join-Path $repoRoot $relativeRoot
        if (-not (Test-Path -LiteralPath $root -PathType Container)) {
            continue
        }

        $files += @(
            Get-ChildItem -LiteralPath $root -Recurse -File |
                Where-Object { $_.Extension -in @('.c', '.h') }
        )
    }

    return $files
}

function Get-CleanSourceText {
    param([Parameter(Mandatory = $true)][System.IO.FileInfo]$File)

    $source = [System.IO.File]::ReadAllText($File.FullName, [System.Text.Encoding]::UTF8)
    # 去除注释，避免注释中的设计说明被误识别为实际调用。
    $source = [regex]::Replace($source, '(?s)/\*.*?\*/', ' ')
    $source = [regex]::Replace($source, '(?m)//.*$', ' ')
    return $source
}

function Get-MotorCallLines {
    param(
        [Parameter(Mandatory = $true)][System.IO.FileInfo]$File,
        [Parameter(Mandatory = $true)][string]$Source
    )

    $callPattern = '\bmotor_[A-Za-z0-9_]+\s*\('
    $lines = $Source -split "`r?`n"
    $matches = @()
    for ($index = 0; $index -lt $lines.Count; $index++) {
        if ($lines[$index] -match $callPattern) {
            $matches += ('{0}:{1}: {2}' -f $File.FullName, ($index + 1), $lines[$index].Trim())
        }
    }

    return $matches
}

Write-Host '=== Host Service 异步架构调用边界检查 ==='

$hostFiles = @(Get-SourceFiles @('Core/BSP/Host'))
$coreSourceFiles = @(Get-SourceFiles @('Core/Src'))
$candidateFiles = @($hostFiles + $coreSourceFiles)

$markerPatterns = @(
    '\bHostTask\s*\(',
    '\bMotorControlTask\s*\(',
    '\bstruct\s+host_motor_job\b',
    '\bhost_motor_job\b',
    '\bmotor_job_queue\b'
)

$asyncDetected = $false
foreach ($file in $candidateFiles) {
    $cleanSource = Get-CleanSourceText $file
    foreach ($markerPattern in $markerPatterns) {
        if ($cleanSource -match $markerPattern) {
            $asyncDetected = $true
            break
        }
    }
    if ($asyncDetected) {
        break
    }
}

if (-not $asyncDetected) {
    Write-Skip '当前基线未检测到 HostTask/MotorControlTask/host_motor_job；保留同步架构，不把未来异步约束误报为失败'
    Write-Host '异步架构静态检查未启用，等待 MotorControlTask 或等价异步入口落地后自动启用。'
    Write-Host "静态检查完成：$script:passed 项通过，$script:skipped 项跳过。"
    exit 0
}

$motorCallPattern = '\bmotor_[A-Za-z0-9_]+\s*\('
$workerFiles = @(
    $candidateFiles | Where-Object {
        $clean = Get-CleanSourceText $_
        ($clean -match '\bMotorControlTask\s*\(') -or
        ($_.Name -match '(?i)(motor[_-]?worker|motor[_-]?control[_-]?task)')
    }
)

# 电机调用的最终执行核心位于 host_motor_job.c：它由
# MotorControlTask -> async port -> worker 间接调用。这里把它和任务/worker
# 一起视为受控执行边界，而不是要求 MotorControlTask 源文件本身直接出现
# motor_* 调用，避免静态检查迫使业务执行代码违反分层。
$executionCoreFiles = @(
    $candidateFiles | Where-Object {
        $_.FullName -match '(?i)[\\/]Core[\\/]BSP[\\/]Host[\\/]host_motor_job\.c$'
    }
)

Assert-True (($workerFiles.Count -gt 0) -and ($executionCoreFiles.Count -gt 0)) `
    '检测到异步架构标志后必须存在 MotorControlTask/worker 及受控电机执行核心'

$executionBoundaryFiles = @($workerFiles + $executionCoreFiles | Sort-Object -Property FullName -Unique)
$executionBoundaryPaths = @{}
foreach ($executionFile in $executionBoundaryFiles) {
    $executionBoundaryPaths[$executionFile.FullName] = $true
}

$executionCallFiles = @(
    $executionBoundaryFiles | Where-Object {
        (Get-CleanSourceText $_) -match $motorCallPattern
    }
)
Assert-True ($executionCallFiles.Count -gt 0) `
    '受控 MotorControlTask 执行边界必须包含唯一电机调用核心'

$boundaryFiles = @(
    $candidateFiles | Where-Object {
        $clean = Get-CleanSourceText $_
        $isExecutionBoundary = $executionBoundaryPaths.ContainsKey($_.FullName)
        $isHostBoundaryName = $_.Name -match '(?i)host_(dispatch|service|runtime|task|transport)' -or
                              $_.Name -match '(?i)usart1|dma|stm32f4xx_it'
        $hasHostTask = $clean -match '\bHostTask\s*\('
        (-not $isExecutionBoundary) -and ($isHostBoundaryName -or $hasHostTask)
    }
)

foreach ($boundaryFile in $boundaryFiles) {
    $boundarySource = Get-CleanSourceText $boundaryFile
    $callLines = @(Get-MotorCallLines $boundaryFile $boundarySource)
    $message = "Host/传输边界不得直接调用 motor_*：$($boundaryFile.FullName)"
    Assert-True -Condition ($callLines.Count -eq 0) -Name $message
}

$nonExecutionHostFiles = @(
    $hostFiles | Where-Object { -not $executionBoundaryPaths.ContainsKey($_.FullName) }
)
foreach ($hostFile in $nonExecutionHostFiles) {
    $hostSource = Get-CleanSourceText $hostFile
    $callLines = @(Get-MotorCallLines $hostFile $hostSource)
    $message = "受控执行边界之外的 Host 文件不得调用 motor_*：$($hostFile.FullName)"
    Assert-True -Condition ($callLines.Count -eq 0) -Name $message
}

Write-Host "异步架构静态检查通过：$script:passed 项通过，$script:skipped 项跳过。"
