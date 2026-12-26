# Installs / updates LucidField for Equalizer APO-XT (per-user install), no administrator rights needed.
# - Copies the built LucidField.vst3 bundle into the VST3 subfolder of Equalizer APO's config folder.
#   The Windows audio engine (LOCAL SERVICE) is allowed to read that folder, and Equalizer APO-XT updates keep it.
# - Uses a new timestamped folder name each time so audiodg.exe loads the fresh DLL cleanly.
# - Seamlessly migrates existing ClearXTC or LucidField lines in config.txt (preserving output gain & state).
param([string]$Build = '', [string]$BuildDir = '', [switch]$SkipBuild)

$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Build)) {
    $candidates = @()
    if (-not [string]::IsNullOrWhiteSpace($BuildDir)) {
        $candidates += (Join-Path $BuildDir 'ClearXTC_artefacts\Release\VST3\LucidField.vst3')
    }
    $candidates += (Join-Path $PSScriptRoot 'LucidField.vst3')
    $candidates += (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\LucidField.vst3')
    $Build = $candidates | Where-Object { Test-Path (Join-Path $_ 'Contents\x86_64-win\LucidField.vst3') } | Select-Object -First 1
    if (-not $Build) { $Build = $candidates[-1] }
}
$eq = Get-ItemProperty 'HKLM:\SOFTWARE\EqualizerAPO'
$vstDir = Join-Path $eq.ConfigPath 'VST3'
$oldVstDirs = @($vstDir, (Join-Path $eq.InstallPath 'VST3'))
$cfg = Join-Path $eq.ConfigPath 'config.txt'
if (-not (Test-Path (Join-Path $Build 'Contents\x86_64-win\LucidField.vst3'))) { throw "Build not found: $Build" }
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { $_.Path -like '*EqualizerAPO*' }) {
    throw 'Close the Equalizer APO editor first, then run this again.'
}

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$dst = Join-Path $vstDir "LucidField-$stamp.vst3"
New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item -Recurse -Force (Join-Path $Build '*') $dst
$dll = Join-Path $dst 'Contents\x86_64-win\LucidField.vst3'
Write-Host "Installed: $dst"

$text = [IO.File]::ReadAllText($cfg)
$pattern = '(?im)^([ \t]*#?[ \t]*VSTPlugin:[ \t]*Library[ \t]+)("[^"\r\n]*(?:LucidField|ClearXTC)[^"\r\n]*"|[^\s"]*(?:LucidField|ClearXTC)[^\s"]*)'
$lib = if ($dll -match '\s') { '"' + $dll + '"' } else { $dll }
$n = ([regex]::Matches($text, $pattern)).Count
if ($n -gt 0) {
    Copy-Item $cfg "$cfg.bak-$stamp" -Force
    $text = [regex]::Replace($text, $pattern, [Text.RegularExpressions.MatchEvaluator] { param($m) $m.Groups[1].Value + $lib })
    [IO.File]::WriteAllText($cfg, $text, (New-Object Text.UTF8Encoding($false)))
    Write-Host "config.txt: $n LucidField line(s) now use the new file (backup: config.txt.bak-$stamp)"
} else {
    Write-Host 'config.txt has no LucidField line yet: add the plugin in the Equalizer APO editor from:' -ForegroundColor Yellow
    Write-Host "  $dll"
}

# Stop any older tracker companion daemon and update HKCU Run entry if head tracking is enabled
$wasTrackerRunning = $false
@('LucidFieldTracker', 'ClearXtcTracker', 'LucidField Tracker', 'ClearXTC Tracker') | ForEach-Object {
    Get-Process $_ -ErrorAction SilentlyContinue | ForEach-Object {
        $wasTrackerRunning = $true
        Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue
    }
}

$newTrackerExe = Join-Path $dst 'Contents\x86_64-win\LucidFieldTracker.exe'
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
if ($htEnabled -and (Test-Path $newTrackerExe)) {
    Set-ItemProperty -Path $run -Name 'LucidField Tracker' -Value "`"$newTrackerExe`" --background"
    if ($wasTrackerRunning -or $htEnabled) {
        Start-Process -FilePath $newTrackerExe -ArgumentList '--background' -WindowStyle Hidden
        Write-Host "Started LucidFieldTracker from new bundle: $newTrackerExe"
    }
} elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'LucidField Tracker') {
    Remove-ItemProperty $run -Name 'LucidField Tracker' -ErrorAction SilentlyContinue
}

Start-Sleep -Seconds 3
$cfgNow = [IO.File]::ReadAllText($cfg)
$oldVstDirs | Where-Object { Test-Path $_ } | ForEach-Object { Get-ChildItem $_ -Directory } |
    Where-Object { ($_.Name -like 'LucidField*.vst3' -or $_.Name -like 'ClearXTC*.vst3') -and $_.FullName -ne $dst } | ForEach-Object {
    $old = $_
    if ($cfgNow.IndexOf($old.Name, [StringComparison]::OrdinalIgnoreCase) -ge 0) {
        Write-Host "Kept $($old.Name) (config.txt still uses it)"
        return
    }
    try {
        Get-ChildItem $old.FullName -Recurse -File -Filter '*.vst3' | Remove-Item -Force -ErrorAction Stop
        Remove-Item -Recurse -Force $old.FullName -ErrorAction Stop
        Write-Host "Removed old $($old.Name)"
    }
    catch { Write-Host "Kept $($old.Name) (still loaded; removed on a later update)" }
}
