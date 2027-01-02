# Installs / updates LucidField for Equalizer APO-XT (per-user install), no administrator rights needed.
# - Copies the built LucidField.vst3 bundle into the VST3 subfolder of Equalizer APO's config folder.
#   The Windows audio engine (LOCAL SERVICE) is allowed to read that folder, and Equalizer APO-XT updates keep it.
# - Uses a new timestamped folder name each time so audiodg.exe loads the fresh DLL cleanly.
# - Seamlessly migrates existing ClearXTC or LucidField lines in config.txt (preserving output gain & state).
param([string]$Build = '', [string]$BuildDir = '')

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
$eq = Get-ItemProperty 'HKLM:\SOFTWARE\EqualizerAPO' -ErrorAction SilentlyContinue
$configDir = if ($eq -and -not [string]::IsNullOrWhiteSpace($eq.ConfigPath)) { $eq.ConfigPath } else { Join-Path $env:LOCALAPPDATA 'EqualizerAPO-XT\config' }
if (-not (Test-Path $configDir)) { throw "Equalizer APO config folder not found: $configDir" }
$vstDir = Join-Path $configDir 'VST3'
$oldVstDirs = @($vstDir)
if ($eq -and -not [string]::IsNullOrWhiteSpace($eq.InstallPath)) { $oldVstDirs += (Join-Path $eq.InstallPath 'VST3') }
$cfg = Join-Path $configDir 'config.txt'
if (-not (Test-Path (Join-Path $Build 'Contents\x86_64-win\LucidField.vst3'))) { throw "Build not found: $Build" }
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { [string]::IsNullOrEmpty($_.Path) -or $_.Path -like '*EqualizerAPO*' }) {
    throw 'Close the Equalizer APO editor first, then run this again.'
}

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$dst = Join-Path $vstDir "LucidField-$stamp.vst3"
New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item -Recurse -Force (Join-Path $Build '*') $dst
$dll = Join-Path $dst 'Contents\x86_64-win\LucidField.vst3'
Write-Host "Installed: $dst"

# Equalizer APO takes a line for UTF-8 and, when it is none, for the code page of Windows (CP949 in Korea). With $bytewise every byte is
# one character: a file that is changed that way keeps all its other bytes, in whatever way it was saved
$bytewise = [Text.Encoding]::GetEncoding(28591)
function Read-EqApoLines([string]$Path) {
    $utf8 = New-Object Text.UTF8Encoding($false, $true)
    foreach ($raw in ($bytewise.GetString([IO.File]::ReadAllBytes($Path)) -split '\r?\n')) {
        $b = $bytewise.GetBytes($raw)
        try { $utf8.GetString($b) } catch { [Text.Encoding]::GetEncoding(0).GetString($b) }
    }
}

function Get-EqApoConfigFiles([string]$RootDir, [string]$EntryPath) {
    $rootFull = [IO.Path]::GetFullPath($RootDir).TrimEnd('\') + '\'
    $seen = New-Object 'System.Collections.Generic.HashSet[string]' ([StringComparer]::OrdinalIgnoreCase)
    $list = New-Object 'System.Collections.Generic.List[string]'
    $stack = New-Object 'System.Collections.Generic.Stack[object]'
    $stack.Push(@($EntryPath, 0))
    while ($stack.Count -gt 0) {
        $item = $stack.Pop()
        $p = [string]$item[0]; $depth = [int]$item[1]
        if ($depth -gt 3 -or -not (Test-Path -LiteralPath $p -PathType Leaf)) { continue }
        $full = [IO.Path]::GetFullPath($p)
        if (-not $full.StartsWith($rootFull, [StringComparison]::OrdinalIgnoreCase)) { continue }
        if (-not $seen.Add($full)) { continue }
        $list.Add($full)
        try {
            foreach ($ln in @(Read-EqApoLines $full)) {
                $t = $ln.TrimStart([char]0xFEFF, ' ', "`t")
                if ($t -match '(?i)^Include:\s*(.+)$') {
                    $inc = $Matches[1].Trim().Trim('"')
                    if (-not [string]::IsNullOrWhiteSpace($inc)) {
                        $incPath = if ([IO.Path]::IsPathRooted($inc)) { $inc } else { Join-Path (Split-Path -Parent $full) $inc }
                        $stack.Push(@($incPath, ($depth + 1)))
                    }
                }
            }
        } catch {}
    }
    return ,$list
}

$cfgFiles = Get-EqApoConfigFiles $configDir $cfg
if ($cfgFiles.Count -gt 0) {
    $pattern = '(?im)^([ \t]*#?[ \t]*VSTPlugin:[ \t]*Library[ \t]+)("[^"\r\n]*(?:LucidField|ClearXTC)[^"\r\n]*"|[^\s"]*(?:LucidField|ClearXTC)[^\s"]*)'
    $lib = $bytewise.GetString([Text.Encoding]::UTF8.GetBytes($(if ($dll -match '\s') { '"' + $dll + '"' } else { $dll })))
    $totalRep = 0
    foreach ($fPath in $cfgFiles) {
        $text = $bytewise.GetString([IO.File]::ReadAllBytes($fPath)) -replace '^\xEF\xBB\xBF', ''
        $n = ([regex]::Matches($text, $pattern)).Count
        if ($n -gt 0) {
            Copy-Item -LiteralPath $fPath -Destination "$fPath.bak-$stamp" -Force
            $text = [regex]::Replace($text, $pattern, [Text.RegularExpressions.MatchEvaluator] { param($m) $m.Groups[1].Value + $lib })
            $tmpCfg = "$fPath.tmp-$stamp"
            $bytes = $bytewise.GetBytes($text)
            [IO.File]::WriteAllBytes($tmpCfg, $bytes)
            try { [IO.File]::Replace($tmpCfg, $fPath, $null) } catch {
                [IO.File]::WriteAllBytes($fPath, $bytes)
                Remove-Item -LiteralPath $tmpCfg -Force -ErrorAction SilentlyContinue
            }
            $fDir = Split-Path -Parent $fPath
            $fLeaf = Split-Path -Leaf $fPath
            Get-ChildItem -LiteralPath $fDir -File -Filter "$fLeaf.bak-*" -ErrorAction SilentlyContinue |
                Sort-Object LastWriteTime -Descending | Select-Object -Skip 3 | Remove-Item -Force -ErrorAction SilentlyContinue
            Write-Host "$fLeaf`: $n LucidField line(s) now use the new file (backup: $fLeaf.bak-$stamp)"
            $totalRep += $n
        }
    }
    if ($totalRep -eq 0) {
        Write-Host 'config.txt has no LucidField line yet: add the plugin in the Equalizer APO editor from:' -ForegroundColor Yellow
        Write-Host "  $dll"
    }
}

# Ensure cross-session ProgramData\LucidField grants Modify/Replace to both LOCAL SERVICE (audiodg.exe) and Users (Editor/Tracker)
$progLucid = Join-Path $env:ProgramData 'LucidField'
New-Item -ItemType Directory -Force $progLucid -ErrorAction SilentlyContinue | Out-Null
try { & icacls.exe $progLucid /grant '*S-1-5-19:(OI)(CI)(M)' '*S-1-5-32-545:(OI)(CI)(M)' /T /C /Q 2>$null | Out-Null } catch {}

# Deletes a stage folder that an update has left, if it is one: a real folder (no link) named LucidField-stage-*, directly in %TEMP%
# or in the updater's own folder. Whatever else a state file may name stays
function Remove-StageFolder([string]$Dir) {
    try {
        if ([string]::IsNullOrWhiteSpace($Dir) -or -not [IO.Path]::IsPathRooted($Dir) -or ($Dir -split '[\\/]') -contains '..') { return }
        $fso = $null
        try { $fso = New-Object -ComObject Scripting.FileSystemObject } catch {}
        $norm = { param([string]$p)
            $r = [IO.Path]::GetFullPath($p).TrimEnd('\')
            if ($fso -and [IO.Directory]::Exists($r)) { try { $r = $fso.GetFolder($r).Path.TrimEnd('\') } catch {} }
            return $r
        }
        $full = & $norm $Dir
        if (-not [IO.Path]::GetFileName($full).StartsWith('LucidField-stage-', [StringComparison]::OrdinalIgnoreCase)) { return }
        $homes = @([IO.Path]::GetTempPath(), (Join-Path $env:LOCALAPPDATA 'LucidField\updater')) | ForEach-Object { & $norm $_ }
        if ($homes -notcontains [IO.Path]::GetDirectoryName($full) -or -not [IO.Directory]::Exists($full)) { return }
        if (([IO.File]::GetAttributes($full) -band [IO.FileAttributes]::ReparsePoint) -ne 0) { return }
        # Links inside are removed, not followed; .NET Framework stops after each link, so retry in a bounded loop
        for ($i = 0; $i -lt 16 -and [IO.Directory]::Exists($full); $i++) {
            try { [IO.Directory]::Delete($full, $true); break } catch { if ($i -eq 15) { throw } }
        }
    } catch {}
}

# Ends the tracker and waits, up to 3 s, until it is gone: only then its files are free. Says whether one was running
function Stop-Tracker {
    $running = @(Get-Process LucidFieldTracker, ClearXtcTracker, 'LucidField Tracker', 'ClearXTC Tracker' -ErrorAction SilentlyContinue)
    $running | Stop-Process -Force -ErrorAction SilentlyContinue
    $until = (Get-Date).AddSeconds(3)
    while ($running.Count -gt 0 -and (Get-Date) -lt $until -and (Get-Process -Id $running.Id -ErrorAction SilentlyContinue)) { Start-Sleep -Milliseconds 100 }
    return $running.Count -gt 0
}

# The tracker first: it holds the files of its bundle and may be at work on an update
$wasTrackerRunning = Stop-Tracker

foreach ($flag in 'LucidField-roomeq.flag', 'LucidField-allpass.flag') {       # of features that are gone
    Remove-Item -LiteralPath (Join-Path $progLucid $flag) -Force -ErrorAction SilentlyContinue
}
# The updater's state: up to 1.18 it lay in ProgramData, where every account can write; that file goes. The new one starts afresh
foreach ($state in (Join-Path $progLucid 'LucidField-update-state.txt'), (Join-Path $env:LOCALAPPDATA 'LucidField\updater\LucidField-update-state.txt')) {
    if (-not (Test-Path -LiteralPath $state)) { continue }
    try {
        $lines = [IO.File]::ReadAllLines($state)
        $lines | Where-Object { $_ -like 'staged_dir=*' } | ForEach-Object { Remove-StageFolder $_.Substring('staged_dir='.Length).Trim() }
        if ($state.StartsWith($progLucid)) { Remove-Item -LiteralPath $state -Force; continue }
        $lines = $lines | ForEach-Object {
            if ($_ -match '^(staged_dir|staged_sha256|just_updated_to|error_msg)=') { $Matches[1] + '=' }
            elseif ($_ -like 'status=*') { 'status=up_to_date' }
            elseif ($_ -match '^(progress_pct|applying_since_ms)=') { $Matches[1] + '=0' }
            else { $_ }
        }
        [IO.File]::WriteAllText($state, ($lines -join "`n") + "`n", (New-Object Text.UTF8Encoding($false)))
    } catch {}
}

# The new tracker, and its entry at login, if head tracking or automatic updates are on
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

$autoUpdateEnabled = $true
$autoUpdateCfg = Join-Path $env:ProgramData 'LucidField\LucidField-autoupdate.txt'
if (Test-Path $autoUpdateCfg) {
    $auText = ([IO.File]::ReadAllText($autoUpdateCfg)).Trim()
    if ($auText.StartsWith('0')) { $autoUpdateEnabled = $false }
}

$run = 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Run'
if ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'ClearXTC Tracker') {
    Remove-ItemProperty $run -Name 'ClearXTC Tracker' -ErrorAction SilentlyContinue
}
function Start-DetachedViaExplorer([string]$FilePath, [string]$Arguments) {
    $workDir = Split-Path -Parent $FilePath
    try {
        if (-not ('LucidFieldExplorerLauncher' -as [type])) {
            Add-Type -TypeDefinition @'
using System;
using System.Reflection;
using System.Runtime.InteropServices;
public static class LucidFieldExplorerLauncher {
    [ComImport, Guid("85CB6900-4D95-11CF-960C-0080C7F4EE85"), InterfaceType(ComInterfaceType.InterfaceIsIDispatch)]
    interface IShellWindows {
        [return: MarshalAs(UnmanagedType.IDispatch)]
        object FindWindowSW(ref object pvarLoc, ref object pvarLocRoot, int swClass, out int pHWND, int swfwOptions);
    }
    [ComImport, Guid("6D5140C1-7436-11CE-8034-00AA006009FA"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    interface IServiceProvider {
        void QueryService(ref Guid guidService, ref Guid riid, [MarshalAs(UnmanagedType.IUnknown)] out object ppvObject);
    }
    [ComImport, Guid("000214E2-0000-0000-C000-000000000046"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    interface IShellBrowser {
        void _1(); void _2(); void _3(); void _4(); void _5(); void _6(); void _7(); void _8(); void _9(); void _10(); void _11(); void _12();
        void QueryActiveShellView([MarshalAs(UnmanagedType.IUnknown)] out object ppshv);
    }
    [ComImport, Guid("000214E3-0000-0000-C000-000000000046"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    interface IShellView {
        void _1(); void _2(); void _3(); void _4(); void _5(); void _6(); void _7(); void _8(); void _9(); void _10(); void _11(); void _12();
        [return: MarshalAs(UnmanagedType.IUnknown)]
        object GetItemObject(uint uItem, ref Guid riid);
    }
    public static void Launch(string file, string args, string dir) {
        var sw = (IShellWindows)Activator.CreateInstance(Type.GetTypeFromCLSID(new Guid("9BA05972-F6A8-11CF-A442-00A0C90A8F39")));
        object loc = 0, root = 0; int hwnd;
        object disp = sw.FindWindowSW(ref loc, ref root, 8 /* SWC_DESKTOP */, out hwnd, 1 /* SWFO_NEEDDISPATCH */);
        object sbObj;
        Guid sidTop = new Guid("4C96BE40-915C-11CF-99D3-00AA004AE837");
        Guid iidSb  = new Guid("000214E2-0000-0000-C000-000000000046");
        ((IServiceProvider)disp).QueryService(ref sidTop, ref iidSb, out sbObj);
        object svObj;
        ((IShellBrowser)sbObj).QueryActiveShellView(out svObj);
        Guid iidDisp = new Guid("00020400-0000-0000-C000-000000000046");
        object viewDisp = ((IShellView)svObj).GetItemObject(0 /* SVGIO_BACKGROUND */, ref iidDisp);
        object app = viewDisp.GetType().InvokeMember("Application", BindingFlags.GetProperty, null, viewDisp, null);
        app.GetType().InvokeMember("ShellExecute", BindingFlags.InvokeMethod, null, app, new object[] { file, args, dir, "open", 0 });
    }
}
'@ -ErrorAction Stop
        }
        [LucidFieldExplorerLauncher]::Launch($FilePath, $Arguments, $workDir)
        Start-Sleep -Milliseconds 500
    } catch {}
    if (-not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
        # Never with administrator rights: it would keep them
        if (([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
            Write-Host 'LucidFieldTracker starts at your next login (it is not started with administrator rights).' -ForegroundColor Yellow
        } else {
            Start-Process -FilePath $FilePath -ArgumentList $Arguments -WindowStyle Hidden
        }
    }
}

if (($htEnabled -or $autoUpdateEnabled) -and (Test-Path $newTrackerExe)) {
    Set-ItemProperty -Path $run -Name 'LucidField Tracker' -Value "`"$newTrackerExe`" --background"
    if ($wasTrackerRunning -or $htEnabled -or $autoUpdateEnabled) {
        Start-DetachedViaExplorer $newTrackerExe '--background'
        Write-Host "Started LucidFieldTracker from new bundle: $newTrackerExe"
    }
} elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'LucidField Tracker') {
    Remove-ItemProperty $run -Name 'LucidField Tracker' -ErrorAction SilentlyContinue
}

Start-Sleep -Seconds 3
$cfgNowParts = @()
foreach ($fPath in $cfgFiles) {
    if (Test-Path -LiteralPath $fPath) { $cfgNowParts += Read-EqApoLines $fPath }
}
$cfgNow = $cfgNowParts -join "`n"
# What the configuration names stays (the name as a whole part of a path), and so do the newest of the others, to go back to, and what
# is still loaded. Each goes in one move, out of Equalizer APO's folder, and is deleted there: every file that goes below that folder
# makes Equalizer APO load everything again
$old = @($oldVstDirs | Where-Object { Test-Path $_ } | ForEach-Object { Get-ChildItem $_ -Directory } |
    Where-Object { ($_.Name -like 'LucidField*.vst3' -or $_.Name -like 'ClearXTC*.vst3') -and $_.FullName -ne $dst } | ForEach-Object {
        if ($cfgNow -match ('(?im)(^|[\\/"\s])' + [regex]::Escape($_.Name) + '($|[\\/"\s])')) {
            Write-Host "Kept $($_.Name) (Equalizer APO config still uses it)"
        } else {
            $made = if ($_.Name -match '-(\d{8}-\d{6})\.vst3$') { $Matches[1] } else { $_.LastWriteTime.ToString('yyyyMMdd-HHmmss') }
            [pscustomobject]@{ Made = $made; Name = $_.Name; FullName = $_.FullName }
        }
    } | Sort-Object Made -Descending)
if ($old.Count -gt 0) { Write-Host "Kept $($old[0].Name) (the version before, to go back to)" }
$moved = @()
foreach ($o in ($old | Select-Object -Skip 1)) {
    $away = Join-Path ([IO.Path]::GetTempPath()) ('LucidField-stage-old-' + [IO.Path]::GetFileNameWithoutExtension($o.Name) + "-$PID")
    try { [IO.Directory]::Move($o.FullName, $away); $moved += $away; Write-Host "Removed old $($o.Name)" }
    catch {
        try {
            Get-ChildItem $o.FullName -Recurse -File -Filter '*.vst3' | Remove-Item -Force -ErrorAction Stop
            Remove-Item -Recurse -Force $o.FullName -ErrorAction Stop
            Write-Host "Removed old $($o.Name)"
        }
        catch { Write-Host "Kept $($o.Name) (still loaded; the tracker removes it after a restart of Windows)" }
    }
}
$moved | ForEach-Object { Remove-StageFolder $_ }
# And what an earlier run had to leave there, because the audio engine or a DAW still had the plugin file open
Get-ChildItem -LiteralPath ([IO.Path]::GetTempPath()) -Directory -Filter 'LucidField-stage-old-*' -ErrorAction SilentlyContinue | ForEach-Object { Remove-StageFolder $_.FullName }
