# Build + flash PipeRobot firmware in one shot (configure -> build -> flash).
#
# 两套构建（详见 CMakeLists.txt 顶部注释）：
#   Demo    演示模式：上电自动跑动作序列（轴3 ±30° -> 轴2 ±360° -> 轴1 往返）
#   Product 实际使用模式：上电静默，只执行上位机命令
#
# Usage:
#   .\build_flash.ps1              -> Bench（台架调试，上电静默）
#   .\build_flash.ps1 Demo         -> 演示模式，烧完上电就会自己动
#   .\build_flash.ps1 Product      -> 实际使用模式（交付）
#   .\build_flash.ps1 Debug        -> 调试构建，上电静默，journal 开启
#   .\build_flash.ps1 Release      -> 同上，优化编译
param(
    [ValidateSet("Demo", "Product", "Bench", "Debug", "Release")]
    [string]$Config = "Bench",
    # 100 kHz 是实测可稳定擦除/写入的值：1000 kHz 下 J-Link 的 Flash 算法
    # 会出现 "Failed to erase sectors" / "Verification of RAMCode failed"。
    # 该失败与固件无关（与本工程 IWDG 是否启用也无关），降速即可恢复。
    [int]$Speed = 100
)

# 不用 "Stop"：PowerShell 5.1 会把 cmake 写到 stderr 的进度行当成
# NativeCommandError 直接中断，导致编译被误判为失败。失败一律靠 $LASTEXITCODE 判。
$ErrorActionPreference = "Continue"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $Root "build\$Config"
$Elf = Join-Path $BuildDir "PipeRobot_F405RGT6.elf"
$JLink = "D:\Program Files\SEGGER\JLink_V932\JLink.exe"
$Toolchain = Join-Path $Root "cmake\gcc-arm-none-eabi.cmake"

if (-not (Test-Path $JLink)) {
    Write-Host "JLink.exe not found: $JLink" -ForegroundColor Red
    exit 1
}
if (-not (Test-Path $Toolchain)) {
    Write-Host "Toolchain file not found: $Toolchain" -ForegroundColor Red
    exit 1
}

# ---- 0. Configure (每次都跑，保证 -D 开关与本次选择一致) ----
# 必须每次都 configure：build/ 里可能留着上一次的 CMakeCache.txt，
# 例如旧的 Debug 缓存里 DEMO_AXIS_SEQUENCE=ON，跳过 configure 会继续烧出演示固件。
Write-Host "== [0/3] Configuring $Config ==" -ForegroundColor Cyan
$cmakeArgs = @("-B", $BuildDir, "-G", "Ninja", "-DCMAKE_TOOLCHAIN_FILE=$Toolchain")
switch ($Config) {
    "Demo"    { $cmakeArgs += @("-DCMAKE_BUILD_TYPE=Debug",   "-DDEMO_AXIS_SEQUENCE=ON",  "-DBENCH_SKIP_MOTION_JOURNAL=ON") }
    "Product" { $cmakeArgs += @("-DCMAKE_BUILD_TYPE=Release", "-DDEMO_AXIS_SEQUENCE=OFF", "-DBENCH_SKIP_MOTION_JOURNAL=OFF") }
    "Bench"   { $cmakeArgs += @("-DCMAKE_BUILD_TYPE=Debug",   "-DDEMO_AXIS_SEQUENCE=OFF", "-DBENCH_SKIP_MOTION_JOURNAL=ON") }
    "Debug"   { $cmakeArgs += @("-DCMAKE_BUILD_TYPE=Debug",   "-DDEMO_AXIS_SEQUENCE=OFF", "-DBENCH_SKIP_MOTION_JOURNAL=OFF") }
    "Release" { $cmakeArgs += @("-DCMAKE_BUILD_TYPE=Release", "-DDEMO_AXIS_SEQUENCE=OFF", "-DBENCH_SKIP_MOTION_JOURNAL=OFF") }
}
cmake @cmakeArgs
if ($LASTEXITCODE -ne 0) {
    Write-Host "CONFIGURE FAILED" -ForegroundColor Red
    exit 1
}

# ---- 1. Build ----
Write-Host "== [1/3] Building $Config ==" -ForegroundColor Cyan
cmake --build $BuildDir -j 8
if ($LASTEXITCODE -ne 0) {
    Write-Host "BUILD FAILED" -ForegroundColor Red
    exit 1
}
if (-not (Test-Path $Elf)) {
    Write-Host "ELF missing after build: $Elf" -ForegroundColor Red
    exit 1
}

# ---- 2. Flash ----
Write-Host "== [2/3] Flashing $Elf ==" -ForegroundColor Cyan
$JLinkScript = Join-Path $env:TEMP "piperobot_flash.jlink"
@"
si SWD
speed $Speed
device STM32F405RG
connect
h
loadfile "$Elf"
r
g
qc
"@ | Set-Content -Path $JLinkScript -Encoding Ascii

$out = & $JLink -CommanderScript $JLinkScript 2>&1
$out | ForEach-Object { Write-Host $_ }

$joined = $out -join "`n"
if ($joined -match "O\.K\." -and $joined -notmatch "Error occurred|Failed to") {
    Write-Host "`nFLASH OK ($Config)" -ForegroundColor Green
    if ($Config -eq "Demo") {
        Write-Host "演示模式：复位后三轴就绪即自动动作。上电前确认机械行程内无人、无障碍。" -ForegroundColor Yellow
    } else {
        Write-Host "实际使用模式：上电静默，等上位机命令。" -ForegroundColor Gray
    }
    exit 0
} else {
    Write-Host "`nFLASH CHECK FAILED - review output above" -ForegroundColor Red
    exit 1
}
