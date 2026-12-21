# ClearXTC installer
#   powershell -ExecutionPolicy Bypass -File install.ps1            -> per-user VST3 folder (no admin)
#   powershell -ExecutionPolicy Bypass -File install.ps1 -System    -> C:\Program Files\Common Files\VST3 (asks for admin)
param([switch]$System, [string]$Source = "$PSScriptRoot\build\ClearXTC_artefacts\Release\VST3\ClearXTC.vst3")

if (-not (Test-Path $Source)) { Write-Error "Build output not found: $Source"; exit 1 }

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
Write-Host "Installed ClearXTC.vst3 -> $dst"
if (-not $System) {
    Write-Host "If your DAW does not find it, add this folder to its VST3 search paths, or run: install.ps1 -System"
}
