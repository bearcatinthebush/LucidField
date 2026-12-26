# LucidField VST3 installer (DAW / general VST3 hosts)
#   powershell -ExecutionPolicy Bypass -File install.ps1            -> per-user VST3 folder (no admin)
#   powershell -ExecutionPolicy Bypass -File install.ps1 -System    -> C:\Program Files\Common Files\VST3 (asks for admin)
param([switch]$System, [string]$Source = '', [switch]$FromUser)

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

if ($System) {
    $dst = "$env:CommonProgramFiles\VST3"
    $isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
    if (-not $isAdmin) {
        $targetBundle = Join-Path $dst 'LucidField.vst3'
        $hadTrackerHere = [bool](@('LucidFieldTracker', 'ClearXtcTracker') | ForEach-Object {
            Get-Process $_ -ErrorAction SilentlyContinue | Where-Object {
                $_.Path -and $_.Path.StartsWith($targetBundle, [StringComparison]::OrdinalIgnoreCase)
            }
        })
        $p = Start-Process powershell -Verb RunAs -Wait -PassThru -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$PSCommandPath`"", '-System', '-Source', "`"$Source`"", '-FromUser'
        $code = if ($p) { $p.ExitCode } else { 1 }
        if ($code -eq 0 -and $hadTrackerHere) {
            $newTracker = Join-Path $targetBundle 'Contents\x86_64-win\LucidFieldTracker.exe'
            if ((Test-Path $newTracker) -and -not (Get-Process LucidFieldTracker -ErrorAction SilentlyContinue)) {
                Start-Process -FilePath $newTracker -ArgumentList '--background' -WindowStyle Hidden
                Write-Host "Restarted LucidFieldTracker: $newTracker"
            }
        }
        exit $code
    }
} else {
    $dst = "$env:LOCALAPPDATA\Programs\Common\VST3"
}

$targetBundle = Join-Path $dst 'LucidField.vst3'
$stoppedLocalTracker = $false
@('LucidFieldTracker', 'ClearXtcTracker') | ForEach-Object {
    Get-Process $_ -ErrorAction SilentlyContinue | Where-Object {
        $_.Path -and $_.Path.StartsWith($targetBundle, [StringComparison]::OrdinalIgnoreCase)
    } | ForEach-Object {
        $stoppedLocalTracker = $true
        Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue
    }
}

New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item -Recurse -Force $Source $dst -ErrorAction Stop
Write-Host "Installed LucidField.vst3 -> $dst"

if ($stoppedLocalTracker -and -not $FromUser) {
    $newTracker = Join-Path $targetBundle 'Contents\x86_64-win\LucidFieldTracker.exe'
    if (Test-Path $newTracker) {
        Start-Process -FilePath $newTracker -ArgumentList '--background' -WindowStyle Hidden
        Write-Host "Restarted LucidFieldTracker: $newTracker"
    }
}

if (-not $System) {
    Write-Host "If your DAW does not find it, add this folder to its VST3 search paths, or run: install.ps1 -System"
}
