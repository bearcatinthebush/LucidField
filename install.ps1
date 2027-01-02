# LucidField VST3 installer (DAW / general VST3 hosts)
#   powershell -ExecutionPolicy Bypass -File install.ps1            -> per-user VST3 folder (no admin)
#   powershell -ExecutionPolicy Bypass -File install.ps1 -System    -> C:\Program Files\Common Files\VST3 (asks for admin)
param([switch]$System, [string]$Source = '', [switch]$FromUser)

$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Source)) {
    $candidates = @(
        (Join-Path $PSScriptRoot 'LucidField.vst3'),
        (Join-Path $PSScriptRoot 'build\ClearXTC_artefacts\Release\VST3\LucidField.vst3')
    )
    $Source = $candidates | Where-Object { Test-Path (Join-Path $_ 'Contents\x86_64-win\LucidField.vst3') } | Select-Object -First 1
    if (-not $Source) { $Source = $candidates[1] }
}

if (-not (Test-Path (Join-Path $Source 'Contents\x86_64-win\LucidField.vst3'))) {
    Write-Error "LucidField.vst3 not found: $Source"
    exit 1
}
$Source = (Resolve-Path -LiteralPath $Source).Path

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

function Reset-StaleUpdateState {
    $progLucid = Join-Path $env:ProgramData 'LucidField'
    New-Item -ItemType Directory -Force $progLucid -ErrorAction SilentlyContinue | Out-Null
    try { & icacls.exe $progLucid /grant '*S-1-5-19:(OI)(CI)(M)' '*S-1-5-32-545:(OI)(CI)(M)' /T /C /Q 2>$null | Out-Null } catch {}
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
}

function Sync-LucidFieldTracker([string]$BundleDir, [bool]$ForceRestart) {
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
    if (($htEnabled -or $autoUpdateEnabled) -and (Test-Path $trackerExe)) {
        Set-ItemProperty -Path $run -Name 'LucidField Tracker' -Value "`"$trackerExe`" --background"
        if ($ForceRestart -or -not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
            $workDir = Split-Path -Parent $trackerExe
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
                [LucidFieldExplorerLauncher]::Launch($trackerExe, '--background', $workDir)
                Start-Sleep -Milliseconds 500
            } catch {}
            if (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue) {
                Write-Host "Started LucidFieldTracker: $trackerExe"
            } elseif (([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
                # Never with administrator rights: it would keep them
                Write-Host 'LucidFieldTracker starts at your next login (it is not started with administrator rights).' -ForegroundColor Yellow
            } else {
                Start-Process -FilePath $trackerExe -ArgumentList '--background' -WindowStyle Hidden
                Write-Host "Started LucidFieldTracker: $trackerExe"
            }
        }
    } elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'LucidField Tracker') {
        Remove-ItemProperty $run -Name 'LucidField Tracker' -ErrorAction SilentlyContinue
    }
}

if ($System) {
    $Source = (Resolve-Path -LiteralPath $Source).Path.TrimEnd('\', '/')
    $dst = "$env:CommonProgramFiles\VST3"
    $isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
    if (-not $isAdmin) {
        $targetBundle = Join-Path $dst 'LucidField.vst3'
        $hadTracker = [bool](@('LucidFieldTracker', 'ClearXtcTracker') | ForEach-Object { Get-Process $_ -ErrorAction SilentlyContinue })
        try {
            $p = Start-Process powershell -Verb RunAs -Wait -PassThru -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-System', '-Source', "`"$Source`"", '-FromUser'
        } catch {
            Write-Host 'Administrator approval was cancelled.' -ForegroundColor Yellow
            exit 1
        }
        $code = if ($p) { $p.ExitCode } else { 1 }
        if ($code -eq 0) {
            Reset-StaleUpdateState
            Sync-LucidFieldTracker $targetBundle $hadTracker
        }
        exit $code
    }
} else {
    $dst = "$env:LOCALAPPDATA\Programs\Common\VST3"
}

$targetBundle = Join-Path $dst 'LucidField.vst3'
$stoppedTracker = Stop-Tracker

New-Item -ItemType Directory -Force $targetBundle | Out-Null
Copy-Item -Recurse -Force (Join-Path $Source '*') $targetBundle -ErrorAction Stop
Write-Host "Installed LucidField.vst3 -> $targetBundle"

if (-not $FromUser) {
    Reset-StaleUpdateState
    Sync-LucidFieldTracker $targetBundle $stoppedTracker
}

if (-not $System) {
    Write-Host "If your DAW does not find it, add this folder to its VST3 search paths, or run: install.ps1 -System"
}
