#Requires -Version 5.1
<#
.SYNOPSIS
    用 Keil MDK 命令行（UV4.exe）编译本工作区的固件工程。

.DESCRIPTION
    不需要打开 Keil 图形界面。会自动找到 UV4.exe、执行编译、解析日志，
    并把错误/警告摘出来。编译成功后 hex 在原工程目录下。

    已知 UV4 退出码：
      0  无错误无警告      1  有警告
      2  有错误            3  致命错误
      11 打不开工程        12 器件错误
      13 写文件错误        15 读文件错误
      20 授权错误

.PARAMETER Project
    工程名或 .uvprojx 路径。可用简写：can / bat（在 03-固件工程 下按关键字匹配）。

.PARAMETER Target
    Keil 工程里的 Target 名称（多数工程只有一个 target，可省略）。

.PARAMETER Clean
    先删除编译中间产物（.o/.crf/.d/.dep/.lnp），相当于 Clean。

.PARAMETER Rebuild
    全量重编（UV4 -r），不加默认是增量编译（UV4 -b）。

.EXAMPLE
    pwsh 04-工具/build.ps1 can
    pwsh 04-工具/build.ps1 -Project 03-固件工程\battery-ws2812-demo\MDK-ARM\BatteryWS2812Demo.uvprojx -Rebuild
#>
[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [string]$Project,

    [string]$Target,

    [switch]$Clean,

    [switch]$Rebuild
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$logDir = Join-Path $PSScriptRoot 'build_logs'
New-Item -ItemType Directory -Path $logDir -Force | Out-Null

function Find-Uv4 {
    $candidates = @()
    foreach ($hk in @(
            'HKLM:\SOFTWARE\WOW6432Node\Keil\Products\MDK',
            'HKLM:\SOFTWARE\Keil\Products\MDK',
            'HKCU:\SOFTWARE\Keil\Products\MDK')) {
        $p = (Get-ItemProperty -Path $hk -ErrorAction SilentlyContinue).Path
        if ($p) { $candidates += (Join-Path $p 'UV4\UV4.exe') }
    }
    $candidates += 'E:\app\keil5\UV4\UV4.exe'
    $candidates += 'C:\Keil_v5\UV4\UV4.exe'
    $candidates += 'D:\Keil_v5\UV4\UV4.exe'
    foreach ($c in $candidates) { if (Test-Path -LiteralPath $c) { return $c } }
    return $null
}

function Resolve-ProjectPath([string]$hint) {
    if ([string]::IsNullOrWhiteSpace($hint)) { return $null }
    if (Test-Path -LiteralPath $hint) { return (Resolve-Path -LiteralPath $hint).Path }

    $fwDir = Join-Path $root '03-固件工程'
    $all = Get-ChildItem -LiteralPath $fwDir -Recurse -File -Filter '*.uvprojx' -ErrorAction SilentlyContinue
    $byName = $all | Where-Object { $_.BaseName -like "*$hint*" -or $_.Directory.Parent.Name -like "*$hint*" }
    if (-not $byName) {
        Write-Host "找不到匹配 '$hint' 的工程。可用工程：" -ForegroundColor Yellow
        $all | ForEach-Object { Write-Host ("  - " + $_.FullName.Replace($root + '\', '')) }
        return $null
    }
    if (@($byName).Count -gt 1) {
        Write-Host "'$hint' 匹配到多个工程，请写更具体：" -ForegroundColor Yellow
        $byName | ForEach-Object { Write-Host ("  - " + $_.FullName.Replace($root + '\', '')) }
        return $null
    }
    return $byName[0].FullName
}

$uv4 = Find-Uv4
if (-not $uv4) {
    Write-Error "找不到 UV4.exe（Keil MDK）。请确认已安装 Keil MDK 5，或用 -Project 指向其他编译器方案。"
    exit 3
}

$proj = Resolve-ProjectPath $Project
if (-not $proj) {
    if ($Project) { exit 11 }
    # 没给参数时列出所有工程
    Write-Host "用法: build.ps1 <工程关键字|uvprojx路径> [-Target 名称] [-Clean] [-Rebuild]"
    Write-Host ""
    Write-Host "可用工程："
    Get-ChildItem -LiteralPath (Join-Path $root '03-固件工程') -Recurse -File -Filter '*.uvprojx' |
        ForEach-Object { Write-Host ("  - " + $_.FullName.Replace($root + '\', '')) }
    exit 0
}

# 有 GUI 版 UV4 在跑时会锁文件，导致 "Permission denied"
$running = Get-Process UV4 -ErrorAction SilentlyContinue
if ($running) {
    Write-Host "检测到正在运行的 UV4（可能是 Keil 图形界面），会锁住编译产物。" -ForegroundColor Yellow
    Write-Host "请先在 Keil 里关掉工程，或执行： Get-Process UV4 | Stop-Process -Force" -ForegroundColor Yellow
    exit 13
}

$cleanScript = Join-Path $PSScriptRoot 'clean_build.ps1'
if ($Clean -and (Test-Path -LiteralPath $cleanScript)) {
    & $cleanScript -Project $proj
}

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$baseName = [IO.Path]::GetFileNameWithoutExtension($proj)
$log = Join-Path $logDir "$baseName-$stamp.log"

$mode = if ($Rebuild) { '-r' } else { '-b' }
$uvArgs = @($mode, "`"$proj`"")
if ($Target) { $uvArgs += @('-t', "`"$Target`"") }
$uvArgs += @('-j0', '-o', "`"$log`"")

Write-Host "Keil    : $uv4"
Write-Host "工程    : $($proj.Replace($root + '\', ''))"
Write-Host "模式    : $(if ($Rebuild) { 'Rebuild 全量' } else { 'Build 增量' })"
Write-Host "日志    : $($log.Replace($root + '\', ''))"
Write-Host ""

$sw = [Diagnostics.Stopwatch]::StartNew()
$proc = Start-Process -FilePath $uv4 -ArgumentList $uvArgs -Wait -PassThru -NoNewWindow
$sw.Stop()

$codeText = switch ($proc.ExitCode) {
    0 { '无错误无警告' }
    1 { '有警告' }
    2 { '有错误' }
    3 { '致命错误' }
    11 { '打不开工程' }
    12 { '器件错误' }
    13 { '写文件错误（多半是文件被占用）' }
    15 { '读文件错误' }
    20 { '授权错误' }
    default { '未知' }
}

$lines = @()
if (Test-Path -LiteralPath $log) { $lines = Get-Content -LiteralPath $log -Encoding Default }

$errLine = $lines | Where-Object { $_ -match '- \d+ Error\(s\), \d+ Warning\(s\)' } | Select-Object -Last 1
$problems = $lines | Where-Object { $_ -match '(Error|Warning):' -and $_ -notmatch '0 Warning' }

Write-Host ("结果: exit={0} ({1})  用时 {2:N1}s" -f $proc.ExitCode, $codeText, $sw.Elapsed.TotalSeconds) `
    -ForegroundColor $(if ($proc.ExitCode -in 0, 1) { 'Green' } else { 'Red' })
if ($errLine) { Write-Host $errLine.Trim() }

if ($problems) {
    Write-Host ""
    Write-Host "--- 错误/警告摘要 ---" -ForegroundColor Yellow
    $problems | Select-Object -First 30 | ForEach-Object { Write-Host ("  " + $_.Trim()) }
}

# 报告产物位置
$hex = Get-ChildItem -LiteralPath (Split-Path -Parent $proj) -Recurse -File -Filter '*.hex' -ErrorAction SilentlyContinue |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
if ($hex -and $proc.ExitCode -in 0, 1) {
    Write-Host ""
    Write-Host ("HEX: {0}  ({1:N0} KB, {2})" -f $hex.FullName.Replace($root + '\', ''), ($hex.Length / 1KB), $hex.LastWriteTime.ToString('yyyy-MM-dd HH:mm'))
}

exit $proc.ExitCode
