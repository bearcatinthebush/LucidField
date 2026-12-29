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

if (Test-Path $cfg) {
    $text = [IO.File]::ReadAllText($cfg)
    $pattern = '(?im)^(?:\uFEFF)?([ \t]*#?[ \t]*VSTPlugin:[ \t]*Library[ \t]+)("[^"\r\n]*(?:LucidField|ClearXTC)[^"\r\n]*"|[^\s"]*(?:LucidField|ClearXTC)[^\s"]*)'
    $lib = if ($dll -match '\s') { '"' + $dll + '"' } else { $dll }
    $n = ([regex]::Matches($text, $pattern)).Count
    if ($n -gt 0) {
        Copy-Item $cfg "$cfg.bak-$stamp" -Force
        $text = [regex]::Replace($text, $pattern, [Text.RegularExpressions.MatchEvaluator] { param($m) $m.Groups[1].Value + $lib })
        $tmpCfg = "$cfg.tmp-$stamp"
        [IO.File]::WriteAllText($tmpCfg, $text, (New-Object Text.UTF8Encoding($false)))
        try { [IO.File]::Replace($tmpCfg, $cfg, $null) } catch {
            [IO.File]::WriteAllText($cfg, $text, (New-Object Text.UTF8Encoding($false)))
            Remove-Item $tmpCfg -Force -ErrorAction SilentlyContinue
        }
        Get-ChildItem $configDir -File -Filter 'config.txt.bak-*' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -Skip 3 | Remove-Item -Force -ErrorAction SilentlyContinue
        Write-Host "config.txt: $n LucidField line(s) now use the new file (backup: config.txt.bak-$stamp)"
    } else {
        Write-Host 'config.txt has no LucidField line yet: add the plugin in the Equalizer APO editor from:' -ForegroundColor Yellow
        Write-Host "  $dll"
    }
}

# Ensure cross-session ProgramData\LucidField grants Modify/Replace to both LOCAL SERVICE (audiodg.exe) and Users (Editor/Tracker)
$progLucid = Join-Path $env:ProgramData 'LucidField'
New-Item -ItemType Directory -Force $progLucid -ErrorAction SilentlyContinue | Out-Null
try { & icacls.exe $progLucid /grant '*S-1-5-19:(OI)(CI)(M)' '*S-1-5-32-545:(OI)(CI)(M)' /T /C /Q 2>$null | Out-Null } catch {}

# Reconcile any stale updater state left from an older background check/stage
$updStateFile = Join-Path $env:ProgramData 'LucidField\LucidField-update-state.txt'
if (Test-Path $updStateFile) {
    try {
        $uLines = [IO.File]::ReadAllLines($updStateFile) | ForEach-Object {
            if ($_ -like 'staged_dir=*') { 'staged_dir=' }
            elseif ($_ -like 'status=*') { 'status=up_to_date' }
            elseif ($_ -like 'progress_pct=*') { 'progress_pct=0' }
            elseif ($_ -like 'just_updated_to=*') { 'just_updated_to=' }
            elseif ($_ -like 'error_msg=*') { 'error_msg=' }
            else { $_ }
        }
        [IO.File]::WriteAllText($updStateFile, ($uLines -join "`n") + "`n", (New-Object Text.UTF8Encoding($false)))
    } catch {}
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
        Start-Process -FilePath $FilePath -ArgumentList $Arguments -WindowStyle Hidden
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
$cfgNow = if (Test-Path $cfg) { [IO.File]::ReadAllText($cfg) } else { '' }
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
