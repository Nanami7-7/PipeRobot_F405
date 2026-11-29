$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $root

<#
  断链的 venv（创建它的 Python 已被升级或卸载，例如 QClaw）仍能通过
  Test-Path 检查，必须实际运行一次才能发现；python.exe 的失败走
  stderr，可用退出码判断，不会像 pythonw.exe 那样弹出阻塞的消息框。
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

$venvPython = Join-Path $root ".venv-serial\Scripts\python.exe"
if ((Test-Path -LiteralPath $venvPython) -and (Test-PythonUsable $venvPython)) {
    $python = $venvPython
} else {
    if (Test-Path -LiteralPath $venvPython) {
        Write-Warning (".venv-serial 存在但不可用（创建它的 Python 已被升级或卸载）。" +
                       "已回退到系统 Python；可用以下命令重建 venv：" +
                       "python -m venv --clear .venv-serial")
    }
    $command = Get-Command python.exe -ErrorAction SilentlyContinue
    if (-not $command) {
        throw "找不到可用的 Python。请安装 Python 3.11+，或重建 .venv-serial。"
    }
    $python = $command.Source
}
& $python -B -m tests.serial_protocol_assistant.mcp_server
exit $LASTEXITCODE
