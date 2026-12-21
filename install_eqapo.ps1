# Installs ClearXTC.vst3 into C:\Program Files\Common Files\VST3, for the regular Equalizer APO
# installed under Program Files (Equalizer APO-XT per-user installs use deploy_eqapo.ps1 instead).
# Equalizer APO runs the plugin inside the Windows audio engine, which keeps the file locked, so
# Windows Audio is stopped for a moment while the files are replaced (sound stops for ~2 seconds).
# Defaults to the build output; it asks for administrator rights.
param([string]$Source = (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\ClearXTC.vst3'))

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin) {
    Start-Process powershell -Verb RunAs -Wait -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-Source', "`"$Source`""
    exit
}

function Wait-AndExit([int]$code) { Read-Host 'Press Enter to close'; exit $code }

if (-not (Test-Path (Join-Path $Source 'Contents\x86_64-win\ClearXTC.vst3'))) { Write-Host "ClearXTC.vst3 not found at $Source" -ForegroundColor Red; Wait-AndExit 1 }
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { $_.Path -like '*EqualizerAPO*' }) {
    Write-Host 'Close the Equalizer APO configuration editor first, then run this again.' -ForegroundColor Yellow
    Wait-AndExit 1
}

$dst = Join-Path $env:CommonProgramFiles 'VST3'
Write-Host 'Stopping Windows Audio...'
Stop-Service Audiosrv -Force
Start-Sleep -Seconds 1
try {
    New-Item -ItemType Directory -Force $dst | Out-Null
    Copy-Item -Recurse -Force $Source $dst -ErrorAction Stop
    Write-Host "Installed ClearXTC.vst3 -> $dst" -ForegroundColor Green
} catch {
    Write-Host "Copy failed: $($_.Exception.Message)" -ForegroundColor Red
} finally {
    Start-Service Audiosrv
    Write-Host 'Windows Audio started again.'
}
Wait-AndExit 0
