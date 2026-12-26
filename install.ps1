# LucidField VST3 installer (DAW / general VST3 hosts)
#   powershell -ExecutionPolicy Bypass -File install.ps1            -> per-user VST3 folder (no admin)
#   powershell -ExecutionPolicy Bypass -File install.ps1 -System    -> C:\Program Files\Common Files\VST3 (asks for admin)
param([switch]$System, [string]$Source = '')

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
        Start-Process powershell -Verb RunAs -Wait -ArgumentList "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", "`"$PSCommandPath`"", "-System", "-Source", "`"$Source`""
        exit $LASTEXITCODE
    }
} else {
    $dst = "$env:LOCALAPPDATA\Programs\Common\VST3"
}

New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item -Recurse -Force $Source $dst
Write-Host "Installed LucidField.vst3 -> $dst"
if (-not $System) {
    Write-Host "If your DAW does not find it, add this folder to its VST3 search paths, or run: install.ps1 -System"
}
