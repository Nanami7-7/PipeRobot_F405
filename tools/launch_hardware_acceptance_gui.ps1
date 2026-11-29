param([switch]$Check)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $root

<#
  断链的 venv（创建它的 Python 已被升级或卸载，例如 QClaw）仍能通过
  Test-Path 检查，但运行时才报 "No Python at ..."，且 pythonw.exe 的
  报错是一个会阻塞脚本的 Windows 消息框。因此只允许用 python.exe 做
  运行探测（错误走 stderr，可用退出码判断），绝不用 pythonw.exe 探测。
#>
function Test-PythonUsable {
    param([string]$Path)
    $prev = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $null = & $Path -V 2>$null
        return $LASTEXITCODE -eq 0
    } catch {
        return $false
    } finally {
        $ErrorActionPreference = $prev
    }
}

$venvDir = Join-Path $root ".venv-serial"
$venvPython = Join-Path $venvDir "Scripts\python.exe"
$venvPythonw = Join-Path $venvDir "Scripts\pythonw.exe"

if ((Test-Path -LiteralPath $venvPython) -and (Test-PythonUsable $venvPython)) {
    $python = $venvPython
    $useWindow = Test-Path -LiteralPath $venvPythonw
    $windowExe = if ($useWindow) { $venvPythonw } else { $venvPython }
} else {
    if (Test-Path -LiteralPath $venvPython) {
        Write-Warning (".venv-serial 存在但不可用（创建它的 Python 已被升级或卸载）。" +
                       "已回退到系统 Python；可用以下命令重建 venv：" +
                       "python -m venv --clear .venv-serial")
    }
    $pythonw = Get-Command pythonw.exe -ErrorAction SilentlyContinue
    $command = Get-Command python.exe -ErrorAction SilentlyContinue
    if (-not $pythonw -and -not $command) {
        throw "找不到可用的 Python。请安装 Python 3.11+，或重建 .venv-serial。"
    }
    $python = if ($command) { $command.Source } else { $pythonw.Source }
    $useWindow = [bool]$pythonw
    $windowExe = if ($pythonw) { $pythonw.Source } else { $python }
}

$module = 'tests.serial_protocol_assistant.hardware_acceptance_gui'
if ($Check) {
    Write-Host "python    = $python"
    Write-Host "windowExe = $windowExe"
    Write-Host "useWindow = $useWindow"
    & $python -c "import importlib; importlib.import_module('$module'); print('module import OK: $module')"
    exit $LASTEXITCODE
}

$argumentList = @('-m', $module) + $args
if ($useWindow) {
    Start-Process -FilePath $windowExe -ArgumentList $argumentList -WorkingDirectory $root
} else {
    & $python @argumentList
    exit $LASTEXITCODE
}
