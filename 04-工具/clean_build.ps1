#Requires -Version 5.1
<#
.SYNOPSIS
    清理 Keil MDK 编译中间产物，保留 hex/axf/map 等结果文件。

.DESCRIPTION
    删除 .o .crf .d .dep .lnp .lst —— 这些都是可再生的编译中间文件，
    重新编译一次就会生成。源码、工程文件、.hex/.axf/.map 一律不动。

.PARAMETER Project
    只清理某个工程（.uvprojx 路径或其所在目录）。省略则清理整个工作区。

.PARAMETER DryRun
    只统计、不删除。

.EXAMPLE
    pwsh 04-工具/clean_build.ps1 -DryRun
    pwsh 04-工具/clean_build.ps1
    pwsh 04-工具/clean_build.ps1 -Project 03-固件工程\CAN_Motor_Test
#>
[CmdletBinding()]
param(
    [string]$Project,
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

# 只删这些扩展名：全部由编译器/链接器生成
$artifactExts = @('.o', '.crf', '.d', '.dep', '.lnp', '.lst')

# 永远不碰的目录
$skipDirs = @('.git', 'pylibs', 'node_modules', '构建记录')

$scanRoot = $root
if ($Project) {
    if (-not (Test-Path -LiteralPath $Project)) { throw "路径不存在: $Project" }
    $item = Get-Item -LiteralPath $Project
    $scanRoot = if ($item.PSIsContainer) { $item.FullName } else { $item.DirectoryName }
}

Write-Host "扫描: $($scanRoot.Replace($root + '\', ''))"

$files = Get-ChildItem -LiteralPath $scanRoot -Recurse -File -Force |
    Where-Object {
        $artifactExts -contains $_.Extension.ToLower() -and
        -not ($_.FullName.Split([IO.Path]::DirectorySeparatorChar) | Where-Object { $skipDirs -contains $_ })
    }

if (-not $files) {
    Write-Host "没有需要清理的中间文件。" -ForegroundColor Green
    exit 0
}

$sum = ($files | Measure-Object -Property Length -Sum).Sum
Write-Host ("中间文件: {0} 个, {1:N1} MB" -f $files.Count, ($sum / 1MB))
$files | Group-Object Extension | Sort-Object { ($_.Group | Measure-Object Length -Sum).Sum } -Descending |
    ForEach-Object { Write-Host ("  {0,-6} {1,5} 个  {2,8:N1} MB" -f $_.Name, $_.Count, ((($_.Group | Measure-Object Length -Sum).Sum) / 1MB)) }

if ($DryRun) {
    Write-Host ""
    Write-Host "DryRun：未删除任何文件。" -ForegroundColor Yellow
    exit 0
}

$files | Remove-Item -Force
Write-Host ""
Write-Host ("已清理 {0} 个文件，释放 {1:N0} MB" -f $files.Count, ($sum / 1MB)) -ForegroundColor Green
Write-Host "提示：下次编译会自动重新生成，首次编译会慢一些。"
