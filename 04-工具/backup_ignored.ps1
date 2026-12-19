# 统计被 .gitignore 排除、没有进入 Gitee 仓库的文件（这些需要另行备份）
# 用法：.\04-工具\backup_ignored.ps1          汇总
#       .\04-工具\backup_ignored.ps1 -Top 40  再列出最大的 40 个文件
[CmdletBinding()]
param([int]$Top = 20)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if (-not (Test-Path (Join-Path $root '.git'))) {
        throw '当前目录不是 git 仓库，请先在工程根目录执行 git init。'
    }

    $gitExe = $null
    $cmd = Get-Command git -ErrorAction SilentlyContinue
    if ($cmd) {
        $gitExe = $cmd.Source
    } else {
        $portable = Join-Path $env:LOCALAPPDATA 'Programs\PortableGit\cmd\git.exe'
        if (Test-Path $portable) { $gitExe = $portable }
    }
    if (-not $gitExe) { throw '找不到 git，请安装 Git 或把它加入 PATH。' }

    $list = & $gitExe -c core.quotepath=false ls-files --others --ignored --exclude-standard
    $items = @(
        foreach ($rel in $list) {
            $full = Join-Path $root $rel
            $item = Get-Item -LiteralPath $full -Force -ErrorAction SilentlyContinue
            if ($item -and -not $item.PSIsContainer -and $item.Length) {
                [pscustomobject]@{ Path = $rel; MB = [math]::Round($item.Length / 1MB, 2) }
            }
        }
    )

    $totalMB = ($items | Measure-Object MB -Sum).Sum
    if (-not $totalMB) { $totalMB = 0 }
    "未进库文件：{0} 个，共 {1:N2} GB" -f $items.Count, ($totalMB / 1024)
    ''
    '按顶层目录汇总：'
    $items | Group-Object { ($_.Path -split '[\\/]')[0] } |
        Sort-Object { ($_.Group | Measure-Object MB -Sum).Sum } -Descending |
        ForEach-Object {
            '  {0,-16} {1,5} 个  {2,9:N1} MB' -f $_.Name, $_.Count, (($_.Group | Measure-Object MB -Sum).Sum)
        }
    ''
    "最大的 $Top 个文件："
    $items | Sort-Object MB -Descending | Select-Object -First $Top |
        ForEach-Object { '  {0,9:N2} MB  {1}' -f $_.MB, $_.Path }
} finally {
    Pop-Location
}