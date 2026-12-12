# Совпадение поз редакторского пути с упреждающими контактами на всех 600 кадрах.
# Все варианты исполняются на ядре 13. Это проверка порядка при разном числе рабочих потоков.
param([string]$Binary = '.\raw\round2\chosen.exe', [string]$Out = '.\raw\round2\checks\editor-replay')
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
New-Item -Type Directory -Force $Out | Out-Null
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
$env:FRAMES = '600'
$options = @('realtime','8','--updates=1','--recycle=0.05','--spec=0.02')
$rows = @()
foreach ($scene in 'editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64') {
    $env:EDITOR_SCENE = "..\kp-scenes\$scene.txt"
    foreach ($threads in 1,4,12) {
        $env:KP_THREADS = "$threads"
        if ($threads -gt 1) { $env:KP_STEP_MEMORY = 'check' }
        else { Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue }
        $env:POSES_OUT = "$Out\$scene-$threads.poses"
        $load = Wait-EditorCore
        & $Binary @options | Out-Null
        if ($LASTEXITCODE -ne 0) { throw "$scene $threads exit $LASTEXITCODE" }
        $count = @([IO.File]::ReadLines((Resolve-Path $env:POSES_OUT))).Count
        $sha = (Get-FileHash -Algorithm SHA256 $env:POSES_OUT).Hash
        if ($threads -eq 1) { $reference = $sha }
        $rows += [pscustomobject]@{scene=$scene; threads=$threads; load=$load; frames=$count; sha256=$sha}
        $rows | Export-Csv "$Out\hashes.csv" -Encoding utf8 -NoTypeInformation
        if ($count -ne 600 -or $sha -ne $reference) { throw "Different editor replay on $scene with $threads threads" }
    }
}
'DONE' | Out-File -Encoding utf8 "$Out\done.txt"
