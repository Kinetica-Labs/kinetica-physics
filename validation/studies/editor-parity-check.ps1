# Запуск из каталога сборки kinetica-x, после серии времени. Физика и таймер записаны в разных процессах.
param([string]$Out = 'raw\round2\checks', [string]$BuildDir = '.\build')
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
New-Item -Type Directory -Force $Out | Out-Null
[Console]::OutputEncoding = [Text.Encoding]::UTF8
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
$env:KP_THREADS = '1'
$env:FRAMES = '600'
function Record([string]$line) {
    $line | Out-File -Encoding utf8 -Append "$Out/results.txt"
    Write-Output $line
}
$load = Wait-EditorCore
& "$BuildDir/tests/unit-tests.exe" | Out-File -Encoding utf8 "$Out/unit.txt"
Record "unit exit=$LASTEXITCODE load=$load"
$reference = @(Get-Content -Encoding utf8 docs\reports\data\state-hash.txt)
foreach ($memory in 'default','check') {
    if ($memory -eq 'check') { $env:KP_STEP_MEMORY = 'check' }
    else { Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue }
    foreach ($threads in 1,4,12) {
        $env:KP_THREADS = "$threads"
        $load = Wait-EditorCore
        $file = "$Out/hash-$memory-$threads.txt"
        & "$BuildDir/validation/studies/study-state-hash.exe" 60 | Out-File -Encoding utf8 $file
        $exit = $LASTEXITCODE
        $actual = @(Get-Content -Encoding utf8 $file)
        $diff = @(Compare-Object $reference $actual -SyncWindow 0 -CaseSensitive).Count
        Record "hash $memory threads=$threads rows=$($actual.Count) differing=$diff exit=$exit load=$load"
    }
}
Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue
$env:KP_THREADS = '1'
foreach ($scene in 'editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64') {
    $env:EDITOR_SCENE = "..\kp-scenes\$scene.txt"
    foreach ($mode in 'base','newbase') {
        $bin = if ($mode -eq 'base') {'..\kinetica-c\build\validation\engines\compare-ours.exe'} else {"$BuildDir/validation/engines/compare-ours.exe"}
        $env:POSES_OUT = "$Out/$scene-$mode.poses"
        $load = Wait-EditorCore
        & $bin realtime 32 | Out-File -Encoding utf8 "$Out/$scene-$mode.log"
        if ($LASTEXITCODE) { throw "$mode $scene failed" }
        $count = @([IO.File]::ReadLines((Resolve-Path $env:POSES_OUT))).Count
        $sha = (Get-FileHash $env:POSES_OUT -Algorithm SHA256).Hash
        Record "ordinary $scene $mode frames=$count sha=$sha load=$load"
    }
}
'DONE' | Out-File -Encoding utf8 "$Out/done.txt"
