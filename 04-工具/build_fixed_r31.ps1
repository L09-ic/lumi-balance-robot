#Requires -Version 5.1
param([string]$UV4='E:\app\keil5\UV4\UV4.exe')
& (Join-Path $PSScriptRoot 'build_fixed_release.ps1') -Revision 31 -UV4 $UV4
