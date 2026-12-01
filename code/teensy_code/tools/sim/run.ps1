# Baut einen Sketch aus test/ gegen die Simulation und laesst ihn laufen.
#   .\run.ps1 claudeTactic_Standard_Dribbler.cpp std_d.exe all
#   .\run.ps1 claudeTactic_Complex_Dribbler.cpp cpx_d.exe -NoBuild shots id0
param([string]$Tactic, [string]$Exe, [switch]$NoBuild, [Parameter(ValueFromRemainingArguments = $true)][string[]]$Rest)
Set-Location $PSScriptRoot
if (-not $NoBuild) {
    $src = Join-Path $PSScriptRoot "..\..\test\$Tactic"
    $out = cmd /c ".\build.bat `"$src`" $Exe" 2>&1
    $bad = $out | Select-String -Pattern ' error |fatal error'
    if ($bad) { $bad | Select-Object -First 25; exit 1 }
}
& ".\$Exe" @Rest
