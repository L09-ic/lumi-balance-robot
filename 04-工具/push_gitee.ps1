# 把当前仓库推送到 Gitee（首次会自动添加 origin）
# 用法：.\04-工具\push_gitee.ps1 你的Gitee用户名
#       .\04-工具\push_gitee.ps1 你的Gitee用户名 -Repo wheel-legged-bot
#       .\04-工具\push_gitee.ps1 你的Gitee用户名 -NoPush     只配置 origin，不推送
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$User,

    [string]$Repo = 'wheel-legged-bot',

    [switch]$NoPush
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if (-not (Test-Path (Join-Path $root '.git'))) {
        throw '当前目录不是 git 仓库。'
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

    $url = "git@gitee.com:$User/$Repo.git"
    $remotes = @(& $gitExe remote)
    if ($remotes -contains 'origin') {
        & $gitExe remote set-url origin $url
    } else {
        & $gitExe remote add origin $url
    }
    "origin -> $url"

    if ($NoPush) {
        '已配置 origin，未推送（-NoPush）。'
    } else {
        & $gitExe push -u origin master
        '推送完成。'
    }
} finally {
    Pop-Location
}