# Запускать из kinetica-x. Один каталог соответствует одной серии с неизменными exe.
param([string]$Out, [string[]]$Modes = @('base','box'), [int]$Rounds = 25,
      [ValidateSet('time','profile','poses','audit')] [string]$Phase = 'time', [string]$Shift = '0')
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
[Console]::OutputEncoding = [Text.Encoding]::UTF8
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
$env:KP_THREADS = '1'
$env:FRAMES = '600'
$env:B3_SPLIT = '1'
$env:SHIFT_M = $Shift
foreach ($v in 'B3_SLEEP','KP_OVERLAP','POSES_OUT','B3_PROFILE','B3_TOUCH','B3_FRAMES_OUT','KP_FRAME_STAGES','KP_STEP_DETAIL','TRACE','KP_TAIL_PROBE','KP_WITNESS_AUDIT') {
    [Environment]::SetEnvironmentVariable($v,$null,'Process')
}
$scenes = @('editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64')
New-Item -ItemType Directory -Force $Out | Out-Null
foreach ($round in 1..$Rounds) {
    for ($si = 0; $si -lt 7; $si++) {
        $scene = $scenes[($si + $round - 1) % 7]
        $env:EDITOR_SCENE = "..\kp-scenes\$scene.txt"
        for ($mi = 0; $mi -lt $Modes.Count; $mi++) {
            $mode = $Modes[($mi + $round - 1 + [Array]::IndexOf($scenes,$scene)) % $Modes.Count]
            $stem = "$Out/$round-$scene-$mode"
            if (Test-Path "$stem.ok") { continue }
            $exe = ".\raw\round3\$mode.exe"
            $argsForStep = @('realtime','8','--updates=1','--recycle=0.05','--spec=0.02')
            if ($mode -eq 'box') { $argsForStep = @('32','240','480') }
            $env:FRAME_TIMES_OUT = "$stem.times"
            if ($Phase -eq 'profile') {
                $exe=".\raw\round3\$mode-diag.exe"
                $env:KP_TAIL_PROBE="$stem.probe"
                if ($mode -eq 'box') { $env:B3_PROFILE='1'; $env:B3_TOUCH='1'; $env:B3_FRAMES_OUT="$stem.box" }
                else { $env:KP_FRAME_STAGES="$stem.stages" }
            }
            if ($Phase -eq 'audit') {
                if ($mode -eq 'box') { $env:B3_PROFILE='1'; $env:B3_TOUCH='1'; $env:B3_FRAMES_OUT="$stem.box" }
                else { $env:KP_WITNESS_AUDIT="$stem.audit" }
            }
            if ($Phase -eq 'poses') { $env:POSES_OUT="$stem.poses" }
            $load = Wait-EditorCore 25 -BothSnapshots
            "$script:FirstCoreSample $load" | Set-Content -Encoding utf8 "$stem.loads"
            & $exe @argsForStep | Out-File -Encoding utf8 "$stem.log"
            if ($LASTEXITCODE -ne 0) { throw "$exe exit $LASTEXITCODE" }
            if (@([IO.File]::ReadLines((Resolve-Path "$stem.times"))).Count -ne 600) { throw "$stem missing frames" }
            if ($Phase -eq 'profile') {
                if ($mode -eq 'box' -and @([IO.File]::ReadLines((Resolve-Path "$stem.box"))).Count -ne 601) { throw "$stem box profile" }
                if (@([IO.File]::ReadLines((Resolve-Path "$stem.probe"))).Count -ne 601) { throw "$stem probe" }
            }
            if ($Phase -eq 'audit') {
                $auditFile = if ($mode -eq 'box') { "$stem.box" } else { "$stem.audit" }
                if (@([IO.File]::ReadLines((Resolve-Path $auditFile))).Count -ne 601) { throw "$stem audit" }
            }
            if ($Phase -eq 'poses') {
                if (@([IO.File]::ReadLines((Resolve-Path "$stem.poses"))).Count -ne 600) { throw "$stem poses" }
                $oracleLoad=Wait-EditorCore 25 -BothSnapshots
                & ..\kinetica-gpu\build\overlap.exe $env:EDITOR_SCENE "$stem.poses" | Out-File -Encoding utf8 "$stem.overlap"
                if ($LASTEXITCODE) { throw "$stem overlap" }
                "$script:FirstCoreSample $oracleLoad" | Out-File -Encoding utf8 "$stem.oracle-load"
            }
            "$round $scene $mode $load" | Out-File -Encoding utf8 "$stem.ok"
            foreach($v in 'B3_PROFILE','B3_TOUCH','B3_FRAMES_OUT','KP_FRAME_STAGES','KP_TAIL_PROBE','KP_WITNESS_AUDIT','POSES_OUT') {
                [Environment]::SetEnvironmentVariable($v,$null,'Process')
            }
        }
    }
    Write-Output "$Phase round=$round"
}
'DONE' | Out-File -Encoding utf8 "$Out/done.txt"
