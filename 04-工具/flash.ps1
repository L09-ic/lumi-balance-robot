#Requires -Version 5.1
<#
.SYNOPSIS
    用 STM32CubeProgrammer 命令行，通过 ST-Link 烧写 hex 到 DM-MC02。

.DESCRIPTION
    不打开 STM32CubeProgrammer 图形界面，直接在终端烧录。
    默认 SWD 4 MHz，烧完校验并复位运行。

.PARAMETER Hex
    要烧写的 .hex / .bin 路径；也可以给工程关键字（can / bat / sbus），
    自动挑该工程目录下最新的 .hex。

.PARAMETER Probe
    先列出检测到的调试器（-c port=SWD 的探针信息）然后退出。

.PARAMETER Freq
    SWD 时钟频率 kHz，默认 4000。线长/干扰大时降到 1000 或 500。

.PARAMETER NoReset
    烧完不复位（默认烧完自动复位运行）。

.EXAMPLE
    pwsh 04-工具/flash.ps1 -Probe
    pwsh 04-工具/flash.ps1 can
    pwsh 04-工具/flash.ps1 03-固件工程\battery-ws2812-demo\MDK-ARM\BatteryWS2812Demo\BatteryWS2812Demo.hex
#>
[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [string]$Hex,

    [switch]$Probe,

    [int]$Freq = 4000,

    [switch]$NoReset
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

$cliCandidates = @(
    'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe',
    'C:\Program Files (x86)\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
)
$cli = $cliCandidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (-not $cli) {
    Write-Error "找不到 STM32_Programmer_CLI.exe。请安装 STM32CubeProgrammer，或把路径填到脚本顶部的 `$cliCandidates。"
    exit 3
}

if ($Probe) {
    Write-Host "探测 ST-Link ..."
    & $cli -c port=SWD freq=$Freq
    exit $LASTEXITCODE
}

if ([string]::IsNullOrWhiteSpace($Hex)) {
    Write-Host "用法: flash.ps1 <hex路径|工程关键字> [-Freq 4000] [-NoReset]"
    Write-Host ""
    Write-Host "当前工作区可烧写的 hex："
    Get-ChildItem -LiteralPath (Join-Path $root '03-固件工程') -Recurse -File -Filter '*.hex' |
        Sort-Object LastWriteTime -Descending |
        ForEach-Object {
            Write-Host ("  {0}  ({1}, {2:N0} KB)" -f $_.FullName.Replace($root + '\', ''), $_.LastWriteTime.ToString('yyyy-MM-dd HH:mm'), ($_.Length / 1KB))
        }
    exit 0
}

# 解析 hex
$hexPath = $null
if (Test-Path -LiteralPath $Hex) {
    $hexPath = (Resolve-Path -LiteralPath $Hex).Path
} else {
    $found = Get-ChildItem -LiteralPath (Join-Path $root '03-固件工程') -Recurse -File -Filter '*.hex' |
        Where-Object { $_.FullName -like "*$Hex*" } |
        Sort-Object LastWriteTime -Descending
    if (-not $found) { Write-Error "找不到匹配 '$Hex' 的 hex 文件。"; exit 11 }
    if (@($found).Count -gt 1) {
        Write-Host "匹配到多个 hex，取最新的一个：" -ForegroundColor Yellow
        $found | ForEach-Object { Write-Host ("  " + $_.FullName.Replace($root + '\', '')) }
    }
    $hexPath = @($found)[0].FullName
}

Write-Host "烧写: $($hexPath.Replace($root + '\', ''))"
Write-Host "调试器: ST-Link / SWD @ ${Freq}kHz"
Write-Host ""

$uvArgs = @('-c', "port=SWD freq=$Freq", '-w', "`"$hexPath`"", '-v')
if (-not $NoReset) { $uvArgs += '--start' }

& $cli @uvArgs
$code = $LASTEXITCODE
Write-Host ""
if ($code -eq 0) {
    Write-Host "烧写完成。如果程序没跑起来，按一下板子复位键，或检查 24V/USB 供电。" -ForegroundColor Green
} else {
    Write-Host "烧写失败（exit=$code）。常见原因：" -ForegroundColor Red
    Write-Host "  - 没接 ST-Link / SWD 线序（PA13=SWDIO, PA14=SWCLK, GND）"
    Write-Host "  - 目标板没供电（J-Link 的 3.3V 带不动整机，请接 USB 或 24V）"
    Write-Host "  - 芯片被读保护 / 程序把 SWD 关掉了（需用 cube 的 connect under reset）"
    Write-Host "  - 降低频率再试： -Freq 1000"
}
exit $code
