# 把当前仓库推送到 GitHub（首次会自动添加远端）
# 用法：.\04-工具\push_github.ps1 你的GitHub用户名
#       .\04-工具\push_github.ps1 你的GitHub用户名 -Repo lumi-balance-robot
#       .\04-工具\push_github.ps1 你的GitHub用户名 -NoPush     只配置远端，不推送
#       .\04-工具\push_github.ps1 你的GitHub用户名 -RemoteName github   origin 已被 Gitee 占用时使用
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$User,

    [string]$Repo = 'lumi-balance-robot',

    [string]$RemoteName = 'origin',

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

    $url = "git@github.com:$User/$Repo.git"
    $remotes = @(& $gitExe remote)
    if ($remotes -contains $RemoteName) {
        & $gitExe remote set-url $RemoteName $url
    } else {
        & $gitExe remote add $RemoteName $url
    }
    "$RemoteName -> $url"

    if ($NoPush) {
        "已配置远端，未推送（-NoPush）。"
    } else {
        & $gitExe push -u $RemoteName master
        '推送完成。'
    }
} finally {
    Pop-Location
}