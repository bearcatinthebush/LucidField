# Installs LucidField.vst3 into C:\Program Files\Common Files\VST3 for regular Equalizer APO
# installed under Program Files (Equalizer APO-XT per-user installs use deploy_eqapo.ps1 instead).
# Equalizer APO runs the plugin inside the Windows audio engine (audiodg.exe), which keeps the file locked,
# so Windows Audio is stopped briefly while the files are replaced (sound stops for ~2 seconds).
# Works from both an extracted GitHub Release ZIP and a local build directory; asks for administrator rights.
param([string]$Source = '')

if ([string]::IsNullOrWhiteSpace($Source)) {
    $candidates = @(
        (Join-Path $PSScriptRoot 'LucidField.vst3'),
        (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\LucidField.vst3')
    )
    $Source = $candidates | Where-Object { Test-Path (Join-Path $_ 'Contents\x86_64-win\LucidField.vst3') } | Select-Object -First 1
    if (-not $Source) { $Source = $candidates[1] }
}

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin) {
    Start-Process powershell -Verb RunAs -Wait -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-Source', "`"$Source`""
    exit
}

function Wait-AndExit([int]$code) { Read-Host 'Press Enter to close'; exit $code }

if (-not (Test-Path (Join-Path $Source 'Contents\x86_64-win\LucidField.vst3'))) {
    Write-Host "LucidField.vst3 not found at $Source" -ForegroundColor Red
    Wait-AndExit 1
}
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { $_.Path -like '*EqualizerAPO*' }) {
    Write-Host 'Close the Equalizer APO configuration editor first, then run this again.' -ForegroundColor Yellow
    Wait-AndExit 1
}

@('LucidFieldTracker', 'ClearXtcTracker') | ForEach-Object {
    Get-Process $_ -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
}

$dst = Join-Path $env:CommonProgramFiles 'VST3'
Write-Host 'Stopping Windows Audio...'
Stop-Service Audiosrv -Force
Start-Sleep -Seconds 1
try {
    New-Item -ItemType Directory -Force $dst | Out-Null
    Copy-Item -Recurse -Force $Source $dst -ErrorAction Stop
    Write-Host "Installed LucidField.vst3 -> $dst" -ForegroundColor Green
} catch {
    Write-Host "Copy failed: $($_.Exception.Message)" -ForegroundColor Red
} finally {
    Start-Service Audiosrv
    Write-Host 'Windows Audio started again.'
}
Wait-AndExit 0
