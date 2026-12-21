# Installs / updates ClearXTC for Equalizer APO-XT (per-user install), no administrator rights needed.
# - Copies the built ClearXTC.vst3 into the VST3 subfolder of Equalizer APO's config folder. The
#   Windows audio engine (LOCAL SERVICE) is allowed to read that folder, and Equalizer APO-XT updates
#   keep it. (Equalizer APO's own install folder is replaced as a whole on every Equalizer APO-XT
#   update: the 2.97.5 update on 2026-12-09 deleted the ClearXTC that used to be installed there.)
# - Uses a new folder name each time: the audio engine keeps the previous dll loaded and locked,
#   and would keep using an already-loaded file of the same path.
# - Points the ClearXTC line(s) in config.txt to the new file (settings and on/off state are kept;
#   a backup of config.txt is written next to it) and deletes older ClearXTC folders that are no
#   longer in use.
param([string]$Build = (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\ClearXTC.vst3'))

$ErrorActionPreference = 'Stop'
$eq = Get-ItemProperty 'HKLM:\SOFTWARE\EqualizerAPO'
$vstDir = Join-Path $eq.ConfigPath 'VST3'
$oldVstDirs = @($vstDir, (Join-Path $eq.InstallPath 'VST3'))   # the second one: installs before 2026-12-10
$cfg = Join-Path $eq.ConfigPath 'config.txt'
if (-not (Test-Path (Join-Path $Build 'Contents\x86_64-win\ClearXTC.vst3'))) { throw "Build not found: $Build" }
# an open editor keeps its own copy of config.txt and writes it back, undoing the path change below
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { $_.Path -like '*EqualizerAPO*' }) {
    throw 'Close the Equalizer APO editor first, then run this again.'
}

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$dst = Join-Path $vstDir "ClearXTC-$stamp.vst3"
New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item -Recurse -Force (Join-Path $Build '*') $dst
$dll = Join-Path $dst 'Contents\x86_64-win\ClearXTC.vst3'
Write-Host "Installed: $dst"

# config.txt: give every ClearXTC line (also switched-off "# VSTPlugin" ones) the full path of the new
# file. The whole path is replaced, so lines that still point into the old install folder, at a
# bundle folder instead of the dll inside it, or at a folder that no longer exists are all fixed.
$text = [IO.File]::ReadAllText($cfg)
$pattern = '(?im)^([ \t]*#?[ \t]*VSTPlugin:[ \t]*Library[ \t]+)("[^"\r\n]*ClearXTC[^"\r\n]*"|[^\s"]*ClearXTC[^\s"]*)'
$lib = if ($dll -match '\s') { '"' + $dll + '"' } else { $dll }
$n = ([regex]::Matches($text, $pattern)).Count
if ($n -gt 0) {
    Copy-Item $cfg "$cfg.bak-$stamp" -Force
    $text = [regex]::Replace($text, $pattern, [Text.RegularExpressions.MatchEvaluator] { param($m) $m.Groups[1].Value + $lib })
    [IO.File]::WriteAllText($cfg, $text, (New-Object Text.UTF8Encoding($false)))
    Write-Host "config.txt: $n ClearXTC line(s) now use the new file (backup: config.txt.bak-$stamp)"
} else {
    Write-Host 'config.txt has no ClearXTC line yet: add the plugin in the Equalizer APO editor from:' -ForegroundColor Yellow
    Write-Host "  $dll"
}

# If the 120 Hz ClearXtcTracker companion daemon is running from an older bundle folder, stop it cleanly
# and update any active HKCU Run entry (or re-launch it from the new bundle if head tracking is enabled).
$wasTrackerRunning = $false
Get-Process 'ClearXtcTracker' -ErrorAction SilentlyContinue | ForEach-Object {
    $wasTrackerRunning = $true
    Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue
}
Get-Process 'ClearXTC Tracker' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue

$newTrackerExe = Join-Path $dst 'Contents\x86_64-win\ClearXtcTracker.exe'
$htCfgPath = Join-Path $env:ProgramData 'ClearXTC\ClearXTC-headtrack.cfg'
$htEnabled = $false
if (Test-Path $htCfgPath) {
    $htText = [IO.File]::ReadAllText($htCfgPath)
    if ($htText -match '(?m)^enabled=1\r?$') { $htEnabled = $true }
}
$run = 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Run'
if ($htEnabled -and (Test-Path $newTrackerExe)) {
    Set-ItemProperty -Path $run -Name 'ClearXTC Tracker' -Value "`"$newTrackerExe`" --background"
    if ($wasTrackerRunning -or $htEnabled) {
        Start-Process -FilePath $newTrackerExe -ArgumentList '--background' -WindowStyle Hidden
        Write-Host "Started ClearXtcTracker from new bundle: $newTrackerExe"
    }
} elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'ClearXTC Tracker') {
    Remove-ItemProperty $run -Name 'ClearXTC Tracker'
}

# remove older ClearXTC folders that nothing has loaded any more (in-use ones are kept for next time).
# Never touch a folder config.txt still names, and delete the dll first: if the audio engine still
# has it loaded that fails and the folder is left complete (Remove-Item -Recurse would have deleted
# the other files first and left a half-deleted bundle behind).
Start-Sleep -Seconds 3
$cfgNow = [IO.File]::ReadAllText($cfg)
$oldVstDirs | Where-Object { Test-Path $_ } | ForEach-Object { Get-ChildItem $_ -Directory } |
    Where-Object { $_.Name -like 'ClearXTC*.vst3' -and $_.FullName -ne $dst } | ForEach-Object {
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
