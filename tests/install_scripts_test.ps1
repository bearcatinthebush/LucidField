# Runs deploy_eqapo.ps1, and the parts the three installers share, against folders made up for this: nothing of this PC is touched.
# Registry, processes and special folders are replaced by ones of the test. Exit code = number of checks that failed
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$box  = Join-Path ([IO.Path]::GetTempPath()) "lucidfield_scripts_test_$PID"
$global:TestBox = $box
$global:TestRun = @{}
$failed = 0
function Check([bool]$Ok, [string]$What) { if ($Ok) { Write-Host "ok   $What" } else { Write-Host "FAIL $What"; $script:failed++ } }
function Put([string]$Path, [string]$Text) { New-Item -ItemType Directory -Force (Split-Path -Parent $Path) | Out-Null; [IO.File]::WriteAllText($Path, $Text) }
$bytes = [Text.Encoding]::GetEncoding(28591)      # every byte one character

# What the scripts see instead of this PC
function global:Get-ItemProperty {
    param([Parameter(Position = 0)]$Path, $Name)
    if ("$Path" -like '*EqualizerAPO*') { return [pscustomobject]@{ ConfigPath = "$global:TestBox\eq\config"; InstallPath = "$global:TestBox\eq" } }
    return [pscustomobject]$global:TestRun
}
function global:Set-ItemProperty { param($Path, $Name, $Value) $global:TestRun[$Name] = $Value }
function global:Remove-ItemProperty { param([Parameter(Position = 0)]$Path, $Name) $global:TestRun.Remove($Name) }
function global:Get-Process {
    [CmdletBinding()] param([Parameter(Position = 0)][string[]]$Name, [int[]]$Id)
    Microsoft.PowerShell.Management\Get-Process | Where-Object { $_.Path -and $_.Path.StartsWith($global:TestBox) -and ($Name -contains $_.ProcessName -or $Id -contains $_.Id) }
}

$saved = @{}
foreach ($v in 'ProgramData', 'LOCALAPPDATA', 'TEMP', 'TMP') { $saved[$v] = [Environment]::GetEnvironmentVariable($v) }
$tracker = $null
try {
    New-Item -ItemType Directory -Force "$box\tmp", "$box\la", "$box\pd\LucidField" | Out-Null
    $box = (Get-Item -LiteralPath $box).FullName; $box = [IO.Path]::GetFullPath($box); $global:TestBox = $box
    $env:ProgramData = "$box\pd"; $env:LOCALAPPDATA = "$box\la"; $env:TEMP = "$box\tmp"; $env:TMP = "$box\tmp"

    # Every one of the three deletes a stage folder only if it is one
    $precious = "$box\precious"
    foreach ($name in 'deploy_eqapo.ps1', 'install.ps1', 'install_eqapo.ps1') {
        $errors = $null
        $ast = [Management.Automation.Language.Parser]::ParseFile("$repo\$name", [ref]$null, [ref]$errors)
        Check ($errors.Count -eq 0) "$name can be read by Windows PowerShell"
        foreach ($f in $ast.FindAll({ param($a) $a -is [Management.Automation.Language.FunctionDefinitionAst] -and $a.Name -in 'Remove-StageFolder', 'Stop-Tracker', 'Wait-AndExit' }, $true)) { . ([scriptblock]::Create($f.Extent.Text)) }
        Put "$precious\keep.txt" 'keep'
        Put "$precious\LucidField-stage-mine\keep.txt" 'keep'
        $own = "$box\tmp\LucidField-stage-v1.0.0-5", "$box\la\LucidField\updater\LucidField-stage-v1.0.0-6"
        foreach ($o in $own) { Put "$o\a\b.txt" 'x' }
        & cmd /c mklink /J "$($own[0])\inside" $precious | Out-Null
        & cmd /c mklink /J "$($own[0])\inside2" $precious | Out-Null
        & cmd /c mklink /J "$box\tmp\LucidField-stage-link" $precious | Out-Null
        Put "$box\tmp\other\a.txt" 'x'
        Put "$box\tmp\other-LucidField-stage-1\a.txt" 'x'
        foreach ($d in ($own + "$box\tmp\LucidField-stage-link", "$box\tmp\LucidField-stage-x\..\..\precious", "$precious\LucidField-stage-mine", "$box\tmp\other",
                        "$box\tmp\other-LucidField-stage-1", "$box\tmp", 'LucidField-stage-relative', '', '..\precious')) { Remove-StageFolder $d }
        $gone = @($own | Where-Object { Test-Path -LiteralPath $_ }).Count -eq 0
        $kept = ([IO.File]::ReadAllText("$precious\keep.txt") -eq 'keep') -and ([IO.File]::ReadAllText("$precious\LucidField-stage-mine\keep.txt") -eq 'keep') -and (Test-Path "$box\tmp\other\a.txt") -and (Test-Path "$box\tmp\other-LucidField-stage-1\a.txt")
        Check ($gone -and $kept) "$name deletes its own stage folders and nothing else, whatever the state names"
        [IO.Directory]::Delete("$box\tmp\LucidField-stage-link")
    }
    $FromUser = $true
    $wait = (Get-Command Wait-AndExit).ScriptBlock.ToString()
    Check ($wait -match 'if \(-not \$FromUser\) \{ Read-Host') 'install_eqapo.ps1 asks for a key only where somebody can press one'
    $ieText = [IO.File]::ReadAllText("$repo\install_eqapo.ps1")
    Check ($ieText -match 'AddSeconds\(30\)' -and $ieText -match "Status -eq 'Stopped'" -and $ieText -match 'Start-Service Audiosrv -ErrorAction Stop') 'install_eqapo.ps1 retries Audiosrv start up to 30 s until Running'

    # A complete run of deploy_eqapo.ps1
    $vst = "$box\eq\config\VST3"
    function Bundle([string]$Name, [string]$Text = 'OLD') { Put "$vst\$Name\Contents\x86_64-win\LucidField.vst3" $Text; Put "$vst\$Name\Contents\x86_64-win\LucidFieldTracker.exe" $Text }
    foreach ($n in 'LucidField-20261201-010101.vst3', 'LucidField-20261230-010101.vst3', 'LucidField-v1.17.0-20261231-010101.vst3', 'LucidField-20261202-010101.vst3', 'LucidField-20261203-010101.vst3',
                   'LucidField-20261204-010101.vst3', 'Other-20261201-010101.vst3') { Bundle $n }
    # A remark in Korean as UTF-8, one in the old way (CP949), and a file whose name is written in the old way
    $was = "$vst\LucidField-20261230-010101.vst3\Contents\x86_64-win\LucidField.vst3"
    $oldName = [Text.Encoding]::GetEncoding(0).GetString([byte[]](0xB0, 0xA1)) + '.txt'
    $cfgWas = "Preamp: -3 dB`r`n# $([char]0xB0)$([char]0xC5)$([char]0xBD)$([char]0xC7)`r`n# $([char]0xEA)$([char]0xB0)$([char]0x80)`r`nInclude: more.txt`r`nInclude: $([char]0xB0)$([char]0xA1).txt`r`nVSTPlugin: Library $was ChunkData `"KEEP`"`r`n"
    Put "$box\eq\config\config.txt" ''
    [IO.File]::WriteAllBytes("$box\eq\config\config.txt", $bytes.GetBytes($cfgWas))
    Put "$box\eq\config\$oldName" "VSTPlugin: Library $was`n"
    Put "$box\eq\config\more.txt" "# $vst\LucidField-20261202-010101.vst3\Contents and MyLucidField-20261201-010101.vst3`r`n"
    Put "$box\build\Contents\x86_64-win\LucidField.vst3" 'NEW'
    Put "$box\build\Contents\x86_64-win\LucidFieldTracker.exe" 'NEW'
    $pd = "$box\pd\LucidField"
    Put "$pd\LucidField-autoupdate.txt" '0'
    Put "$pd\LucidField-headtrack.cfg" "enabled=0`n"
    foreach ($f in 'LucidField-roomeq.flag', 'LucidField-allpass.flag', 'LucidField-guard.txt') { Put "$pd\$f" '1' }
    Put "$box\tmp\LucidField-stage-v9.9.9-7\a.txt" 'x'
    Put "$pd\LucidField-update-state.txt" "latest_version=9.9.9`nstaged_dir=$box\tmp\LucidField-stage-v9.9.9-7`nstatus=waiting_editor_close`n"
    Put "$box\la\LucidField\updater\LucidField-update-state.txt" "last_check_ms=5`nlatest_version=9.9.9`nstaged_dir=$precious`nstaged_sha256=ab`nstatus=applying`napplying_since_ms=7`n"
    Copy-Item "$env:SystemRoot\System32\PING.EXE" "$box\LucidFieldTracker.exe"
    $tracker = Start-Process "$box\LucidFieldTracker.exe" -ArgumentList '-n 60 127.0.0.1' -WindowStyle Hidden -PassThru
    $open = [IO.File]::Open("$vst\LucidField-20261203-010101.vst3\Contents\x86_64-win\LucidField.vst3", 'Open', 'Read', 'Read')
    # Left in %TEMP% by earlier runs: one that is free now, one that is still open, and a link of that name to somebody's folder
    foreach ($n in 'LucidField-stage-old-LucidField-20261101-010101-11', 'LucidField-stage-old-LucidField-20261102-010101-12') { Put "$box\tmp\$n\Contents\x86_64-win\LucidField.vst3" 'OLD' }
    $held = [IO.File]::Open("$box\tmp\LucidField-stage-old-LucidField-20261102-010101-12\Contents\x86_64-win\LucidField.vst3", 'Open', 'Read', 'Read')
    & cmd /c mklink /J "$box\tmp\LucidField-stage-old-link" $precious | Out-Null
    try { & "$repo\deploy_eqapo.ps1" -Build "$box\build" *>&1 | ForEach-Object { Write-Host "       $_" } } finally { $open.Close(); $held.Close() }

    $cfg = $bytes.GetString([IO.File]::ReadAllBytes("$box\eq\config\config.txt"))
    $now = if ($cfg -match 'VSTPlugin: Library (\S+)') { $Matches[1] } else { '' }
    Check ($now -ne $was -and $cfg.Replace($now, $was) -ceq $cfgWas) 'deploy: no other byte of config.txt changes, also where it was saved in the old Korean way'
    Check ([IO.File]::ReadAllText("$box\eq\config\$oldName") -ceq "VSTPlugin: Library $now`n") 'deploy: a file whose name is written in the old way is found and points to the new version'
    Check ($cfg -match 'Library \S+\\LucidField-\d{8}-\d{6}\.vst3\\Contents\\x86_64-win\\LucidField\.vst3 ChunkData "KEEP"' -and $cfg -notmatch '20261230' -and $cfg.StartsWith('Preamp: -3 dB')) 'deploy: config.txt points to the new version, the rest of it stays'
    $has = { param($n) (Test-Path "$vst\$n\Contents\x86_64-win\LucidField.vst3") -and (Test-Path "$vst\$n\Contents\x86_64-win\LucidFieldTracker.exe") }
    Check ((& $has 'LucidField-v1.17.0-20261231-010101.vst3') -and (& $has 'LucidField-20261202-010101.vst3') -and (& $has 'LucidField-20261203-010101.vst3') -and (& $has 'Other-20261201-010101.vst3')) 'deploy: the version before, one the configuration names and one in use stay whole'
    Check (-not (Test-Path "$vst\LucidField-20261201-010101.vst3") -and -not (Test-Path "$vst\LucidField-20261230-010101.vst3") -and -not (Test-Path "$vst\LucidField-20261204-010101.vst3")) 'deploy: older ones go, also one whose name is only the end of another'
    Check ($tracker.HasExited) 'deploy: the tracker has ended before anything goes on'
    Check (-not (Test-Path "$pd\LucidField-roomeq.flag") -and -not (Test-Path "$pd\LucidField-allpass.flag") -and (Test-Path "$pd\LucidField-guard.txt")) 'deploy: flags of features that are gone are cleared, others are not'
    $new = [IO.File]::ReadAllText("$box\la\LucidField\updater\LucidField-update-state.txt")
    Check (-not (Test-Path "$pd\LucidField-update-state.txt") -and -not (Test-Path "$box\tmp\LucidField-stage-v9.9.9-7") -and (Test-Path "$precious\keep.txt") -and
           $new -eq "last_check_ms=5`nlatest_version=9.9.9`nstaged_dir=`nstaged_sha256=`nstatus=up_to_date`napplying_since_ms=0`n") 'deploy: the state everybody could write to goes, the new one starts afresh'
    $left = @(Get-ChildItem "$box\tmp" -Filter 'LucidField-stage-*' | ForEach-Object { $_.Name })
    Check ($left.Count -eq 2 -and $left -contains 'LucidField-stage-old-link' -and $left -contains 'LucidField-stage-old-LucidField-20261102-010101-12' -and (Test-Path "$precious\keep.txt")) 'deploy: nothing is left in %TEMP%, also of earlier runs, but what is still open'
    [IO.Directory]::Delete("$box\tmp\LucidField-stage-old-link")
    Check ($global:TestRun.Count -eq 0) 'deploy: no tracker at login when head tracking and automatic updates are off'
}
finally {
    if ($tracker -and -not $tracker.HasExited) { $tracker.Kill() }
    foreach ($v in $saved.Keys) { [Environment]::SetEnvironmentVariable($v, $saved[$v]) }
    foreach ($f in 'Get-ItemProperty', 'Set-ItemProperty', 'Remove-ItemProperty', 'Get-Process') { Remove-Item "function:global:$f" -ErrorAction SilentlyContinue }
    if (Test-Path -LiteralPath $box) { & cmd /c rd /s /q $box }
}
Write-Host $(if ($failed) { "$failed FAILED" } else { 'ALL SCRIPT TESTS PASSED' })
exit $failed
