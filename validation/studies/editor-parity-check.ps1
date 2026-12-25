# Запуск из каталога сборки kinetica-x, после серии времени. Физика и таймер записаны в разных процессах.
param([string]$Out = 'raw\round2\checks', [string]$BuildDir = '.\build')
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
New-Item -Type Directory -Force $Out | Out-Null
[Console]::OutputEncoding = [Text.Encoding]::UTF8
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
$env:KP_THREADS = '1'
$env:FRAMES = '600'
$failed = 0
function Record([string]$line) {
    $line | Out-File -Encoding utf8 -Append "$Out/results.txt"
    Write-Output $line
}
$load = Wait-EditorCore
& "$BuildDir/tests/unit-tests.exe" | Out-File -Encoding utf8 "$Out/unit.txt"
$unitExit = $LASTEXITCODE
Record "unit exit=$unitExit load=$load"
if ($unitExit) { ++$failed }
$reference = @(Get-Content -Encoding utf8 docs\reports\data\state-hash.txt)
foreach ($memory in 'default','check') {
    if ($memory -eq 'check') { $env:KP_STEP_MEMORY = 'check' }
    else { Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue }
    foreach ($threads in 1,4,12) {
        $env:KP_THREADS = "$threads"
        # Здесь сверяются биты. Для 4 и 12 потоков открыты 10,12–14 и 16–23.
        (Get-Process -Id $PID).ProcessorAffinity = if ($threads -eq 1) { 0x2000 } else { 0xff7400 }
        $load = Wait-EditorCore
        $file = "$Out/hash-$memory-$threads.txt"
        & "$BuildDir/validation/studies/study-state-hash.exe" 60 | Out-File -Encoding utf8 $file
        $exit = $LASTEXITCODE
        $actual = @(Get-Content -Encoding utf8 $file)
        $diff = @(Compare-Object $reference $actual -SyncWindow 0 -CaseSensitive).Count
        Record "hash $memory threads=$threads rows=$($actual.Count) differing=$diff exit=$exit load=$load"
        if ($exit -or $actual.Count -ne 52 -or $diff) { ++$failed }
    }
}
Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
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
        if ($count -ne 600) { ++$failed }
        if ($mode -eq 'base') { $baseSha = $sha } elseif ($baseSha -ne $sha) { ++$failed }
    }
}
Remove-Item Env:POSES_OUT -ErrorAction SilentlyContinue
$load = Wait-EditorCore
$env:EDITOR_CASE_EXE = (Resolve-Path "$BuildDir/validation/studies/study-case-table.exe").Path
try {
    # Прибор пишет ход перебора в stderr. Код завершения проверяется отдельно.
    $ErrorActionPreference = 'Continue'
    & python -X utf8 -c "import sys; from pathlib import Path; sys.path.insert(0,'validation'); import case_table as c; import os; c.STUDY=Path(os.environ['EDITOR_CASE_EXE']); sys.argv.append('--check'); c.main()" 2> "$Out/case-progress.txt" | Out-File -Encoding utf8 "$Out/case-table.txt"
    $caseExit = $LASTEXITCODE
} finally {
    $ErrorActionPreference = 'Stop'
}
Record "case-table exit=$caseExit load=$load"
if ($caseExit) { ++$failed }
Record "failures=$failed"
"DONE failures=$failed" | Out-File -Encoding utf8 "$Out/done.txt"
if ($failed) { throw "$failed failed checks" }
