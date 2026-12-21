#Requires -Version 5.1
# Build only. Use the main project's defines with an isolated output directory.
param([ValidateSet('31','32','33','34','35','36','37','38','39','40','41','42')][string]$Revision='42',[string]$UV4='E:\app\keil5\UV4\UV4.exe')
$ErrorActionPreference='Stop'
$base=Join-Path (Split-Path -Parent $PSScriptRoot) '03-固件工程\Fixed_Balance'
$src=Join-Path $base 'MDK-ARM'
$dest=Join-Path $base "R${Revision}_Build"
$log=Join-Path $dest "R$Revision.log"
$project=Join-Path $dest 'Fixed_Balance.uvprojx'
$xml=[IO.File]::ReadAllText((Join-Path $src 'Fixed_Balance.uvprojx'))
if ($xml -notmatch ',FIXED_R30,FIXED_R31,FIXED_R32,FIXED_R33,FIXED_R35,FIXED_R36,FIXED_R37,FIXED_R38,FIXED_R39,FIXED_R40,FIXED_R41,FIXED_R42</Define>' -or $xml -match '<RunUserProg[12]>1') {
    throw 'Expected the R42 project with external build hooks disabled.'
}
[void][IO.Directory]::CreateDirectory($dest)
$copies=@()
try {
    foreach ($name in 'stand.sct','startup_stm32h723xx.s','Fixed_Balance.uvprojx') {
        $path=Join-Path $dest $name
        [IO.File]::Copy((Join-Path $src $name),$path,$false)
        $copies+=$path
    }
    if ($Revision -ne '42') {
        # R34 is a standalone variant of R33, excluded from R35 and later.
        foreach ($rev in 42,41,40,39,38,37,36,35,33,32) {
            if ($rev -gt [int]$Revision) {
                $xml=$xml.Replace(",FIXED_R$rev</Define>",'</Define>')
            }
        }
        if ($Revision -eq '34') {
            $xml=$xml.Replace(',FIXED_R33</Define>',',FIXED_R33,FIXED_R34</Define>')
        }
        [IO.File]::WriteAllText($project,$xml)
    }
    $proc=Start-Process -FilePath $UV4 -ArgumentList @('-r',('"{0}"' -f $project),'-j0','-o',('"{0}"' -f $log)) -WorkingDirectory $dest -WindowStyle Hidden -PassThru -Wait
    Get-Content -LiteralPath $log -Tail 8
    if ($proc.ExitCode -ne 0 -or !(Select-String -LiteralPath $log -SimpleMatch '0 Error(s), 0 Warning(s)')) {
        throw "R$Revision build failed or produced warnings. See $log"
    }
    $axf=Join-Path $dest 'Fixed_Balance\Fixed_Balance.axf'
    $strings=[Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($axf))
    foreach ($marker in @("CH6 FAST R$Revision |","R$Revision,%u","T$Revision,%u")) {
        if (!$strings.Contains($marker)) { throw "Missing R$Revision marker in $axf" }
    }
    if ([int]$Revision -ge 35 -and !$strings.Contains("Q$Revision,%u")) { throw 'Missing torque trace' }
    if ([int]$Revision -ge 39 -and !$strings.Contains("S$Revision,%u")) { throw 'Missing startup trace' }
    if ([int]$Revision -ge 40 -and !$strings.Contains("Y$Revision,%u")) { throw 'Missing yaw diagnostics' }
    if ([int]$Revision -ge 41 -and (!$strings.Contains("E$Revision,%u") -or !$strings.Contains("D$Revision,%u"))) { throw 'Missing event trace' }
    Get-FileHash -LiteralPath (Join-Path $dest 'Fixed_Balance\Fixed_Balance.hex') | Format-List
} finally {
    foreach ($file in $copies) { Remove-Item -LiteralPath $file }
}
