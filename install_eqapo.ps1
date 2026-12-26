# Installs LucidField.vst3 into C:\Program Files\Common Files\VST3 for regular Equalizer APO
# installed under Program Files (Equalizer APO-XT per-user installs use deploy_eqapo.ps1 instead).
# Equalizer APO runs the plugin inside the Windows audio engine (audiodg.exe), which keeps the file locked,
# so Windows Audio is stopped briefly while the files are replaced (sound stops for ~2 seconds).
# Works from both an extracted GitHub Release ZIP and a local build directory; asks for administrator rights.
param([string]$Source = '', [switch]$FromUser)

if ([string]::IsNullOrWhiteSpace($Source)) {
    $candidates = @(
        (Join-Path $PSScriptRoot 'LucidField.vst3'),
        (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\LucidField.vst3')
    )
    $Source = $candidates | Where-Object { Test-Path (Join-Path $_ 'Contents\x86_64-win\LucidField.vst3') } | Select-Object -First 1
    if (-not $Source) { $Source = $candidates[1] }
}

function Sync-LucidFieldTracker([string]$BundleDir) {
    $trackerExe = Join-Path $BundleDir 'Contents\x86_64-win\LucidFieldTracker.exe'
    $htEnabled = $false
    foreach ($htCfgPath in @(
        (Join-Path $env:ProgramData 'LucidField\LucidField-headtrack.cfg'),
        (Join-Path $env:ProgramData 'LucidField\ClearXTC-headtrack.cfg'),
        (Join-Path $env:ProgramData 'ClearXTC\ClearXTC-headtrack.cfg')
    )) {
        if (Test-Path $htCfgPath) {
            $htText = [IO.File]::ReadAllText($htCfgPath)
            if ($htText -match '(?m)^enabled=1\r?$') { $htEnabled = $true }
            break
        }
    }

    $run = 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Run'
    if ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'ClearXTC Tracker') {
        Remove-ItemProperty $run -Name 'ClearXTC Tracker' -ErrorAction SilentlyContinue
    }
    if ($htEnabled -and (Test-Path $trackerExe)) {
        Set-ItemProperty -Path $run -Name 'LucidField Tracker' -Value "`"$trackerExe`" --background"
        if (-not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
            Start-Process -FilePath $trackerExe -ArgumentList '--background' -WindowStyle Hidden
            Write-Host "Started LucidFieldTracker: $trackerExe"
        }
    } elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'LucidField Tracker') {
        Remove-ItemProperty $run -Name 'LucidField Tracker' -ErrorAction SilentlyContinue
    }
}

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin) {
    $p = Start-Process powershell -Verb RunAs -Wait -PassThru -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-Source', "`"$Source`"", '-FromUser'
    $code = if ($p) { $p.ExitCode } else { 1 }
    if ($code -eq 0) {
        Sync-LucidFieldTracker (Join-Path (Join-Path $env:CommonProgramFiles 'VST3') 'LucidField.vst3')
    }
    exit $code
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
$copied = $false
Write-Host 'Stopping Windows Audio...'
Stop-Service Audiosrv -Force
Start-Sleep -Seconds 1
try {
    New-Item -ItemType Directory -Force $dst | Out-Null
    Copy-Item -Recurse -Force $Source $dst -ErrorAction Stop
    $copied = $true
    Write-Host "Installed LucidField.vst3 -> $dst" -ForegroundColor Green
} catch {
    Write-Host "Copy failed: $($_.Exception.Message)" -ForegroundColor Red
} finally {
    Start-Service Audiosrv
    Write-Host 'Windows Audio started again.'
}

if ($copied -and -not $FromUser) {
    Sync-LucidFieldTracker (Join-Path $dst 'LucidField.vst3')
}
Wait-AndExit $(if ($copied) { 0 } else { 1 })
