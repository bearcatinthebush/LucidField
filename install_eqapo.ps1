# Installs LucidField.vst3 into C:\Program Files\Common Files\VST3 for regular Equalizer APO
# installed under Program Files (Equalizer APO-XT per-user installs use deploy_eqapo.ps1 instead).
# Equalizer APO runs the plugin inside the Windows audio engine (audiodg.exe), which keeps the file locked,
# so Windows Audio is stopped briefly while the files are replaced (sound stops for ~2 seconds).
# Works from both an extracted GitHub Release ZIP and a local build directory; asks for administrator rights.
param([string]$Source = '', [switch]$FromUser)

$ErrorActionPreference = 'Stop'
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
        if (-not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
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
            if (-not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
                Start-Process -FilePath $trackerExe -ArgumentList '--background' -WindowStyle Hidden
            }
            Write-Host "Started LucidFieldTracker: $trackerExe"
        }
    } elseif ((Get-ItemProperty $run -ErrorAction SilentlyContinue).'LucidField Tracker') {
        Remove-ItemProperty $run -Name 'LucidField Tracker' -ErrorAction SilentlyContinue
    }
}

function Reset-StaleUpdateState {
    $progLucid = Join-Path $env:ProgramData 'LucidField'
    New-Item -ItemType Directory -Force $progLucid -ErrorAction SilentlyContinue | Out-Null
    try { & icacls.exe $progLucid /grant '*S-1-5-19:(OI)(CI)(M)' '*S-1-5-32-545:(OI)(CI)(M)' /T /C /Q 2>$null | Out-Null } catch {}
    Remove-Item -LiteralPath (Join-Path $progLucid 'LucidField-roomeq.flag') -Force -ErrorAction SilentlyContinue
    $updStateFile = Join-Path $env:ProgramData 'LucidField\LucidField-update-state.txt'
    if (Test-Path $updStateFile) {
        try {
            $origLines = [IO.File]::ReadAllLines($updStateFile)
            foreach ($ol in $origLines) {
                if ($ol -like 'staged_dir=*') {
                    $sd = $ol.Substring('staged_dir='.Length).Trim()
                    if (-not [string]::IsNullOrWhiteSpace($sd) -and ($sd -match 'LucidField-stage-|LucidFieldUpdate') -and (Test-Path -LiteralPath $sd)) {
                        Remove-Item -LiteralPath $sd -Recurse -Force -ErrorAction SilentlyContinue
                    }
                }
            }
            $uLines = $origLines | ForEach-Object {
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
}

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin) {
    if (-not (Test-Path (Join-Path $Source 'Contents\x86_64-win\LucidField.vst3'))) {
        Write-Host "LucidField.vst3 not found at $Source" -ForegroundColor Red
        exit 1
    }
    $Source = (Resolve-Path -LiteralPath $Source).Path
    if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { [string]::IsNullOrEmpty($_.Path) -or $_.Path -like '*EqualizerAPO*' }) {
        Write-Host 'Close the Equalizer APO configuration editor first, then run this again.' -ForegroundColor Yellow
        exit 1
    }
    try {
        $p = Start-Process powershell -Verb RunAs -Wait -PassThru -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-Source', "`"$Source`"", '-FromUser'
    } catch {
        Write-Host 'Administrator approval was cancelled.' -ForegroundColor Yellow
        exit 1
    }
    $code = if ($p) { $p.ExitCode } else { 1 }
    if ($code -eq 0) {
        Reset-StaleUpdateState
        Sync-LucidFieldTracker (Join-Path (Join-Path $env:CommonProgramFiles 'VST3') 'LucidField.vst3')
    }
    exit $code
}

function Wait-AndExit([int]$code) { Read-Host 'Press Enter to close'; exit $code }

if (-not (Test-Path (Join-Path $Source 'Contents\x86_64-win\LucidField.vst3'))) {
    Write-Host "LucidField.vst3 not found at $Source" -ForegroundColor Red
    Wait-AndExit 1
}
if (Get-Process Editor -ErrorAction SilentlyContinue | Where-Object { [string]::IsNullOrEmpty($_.Path) -or $_.Path -like '*EqualizerAPO*' }) {
    Write-Host 'Close the Equalizer APO configuration editor first, then run this again.' -ForegroundColor Yellow
    Wait-AndExit 1
}

@('LucidFieldTracker', 'ClearXtcTracker') | ForEach-Object {
    Get-Process $_ -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
}

$dst = Join-Path $env:CommonProgramFiles 'VST3'
$targetBundle = Join-Path $dst 'LucidField.vst3'
$copied = $false
$stoppedAudio = $false
try {
    Write-Host 'Stopping Windows Audio...'
    Stop-Service Audiosrv -Force -ErrorAction Stop
    $stoppedAudio = $true
    for ($i = 0; $i -lt 25; $i++) {
        if ((Get-Service Audiosrv -ErrorAction SilentlyContinue).Status -eq 'Stopped') { break }
        Start-Sleep -Milliseconds 200
    }
    New-Item -ItemType Directory -Force $targetBundle | Out-Null
    Copy-Item -Recurse -Force (Join-Path $Source '*') $targetBundle -ErrorAction Stop
    $copied = $true
    Write-Host "Installed LucidField.vst3 -> $targetBundle" -ForegroundColor Green
} catch {
    Write-Host "Install failed: $($_.Exception.Message)" -ForegroundColor Red
} finally {
    if ($stoppedAudio -or (Get-Service Audiosrv -ErrorAction SilentlyContinue).Status -ne 'Running') {
        try { Start-Service Audiosrv -ErrorAction Stop } catch {}
        Write-Host 'Windows Audio started again.'
    }
}

if ($copied -and -not $FromUser) {
    Reset-StaleUpdateState
    Sync-LucidFieldTracker $targetBundle
}
Wait-AndExit $(if ($copied) { 0 } else { 1 })
