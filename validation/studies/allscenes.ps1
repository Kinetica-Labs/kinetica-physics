# Запуск из каталога kinetica-x. Позы, диагностика и таймер снимаются разными прогонами.
param([ValidateSet('time','depth','detail','box-depth')] [string]$Study = 'time',
      [string[]]$Scenes = @('editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64'),
      [string[]]$Engines = @('base','before','after','box'), [int]$Rounds = 3, [string]$OutputDir = 'raw')
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
$env:KP_THREADS = '1'
$env:FRAMES = '600'
$env:B3_SPLIT = '1'
[Console]::OutputEncoding = [Text.Encoding]::UTF8
$PSDefaultParameterValues['Out-File:Encoding'] = 'utf8'
New-Item -Type Directory -Force $OutputDir | Out-Null
$binary = @{
    base = '..\kinetica-c\build\validation\engines\compare-ours.exe'
    before = '..\kinetica-p3\build\validation\engines\compare-ours.exe'
    after = '.\build\validation\engines\compare-ours.exe'
    newbase = '.\build\validation\engines\compare-ours.exe'
    previous = '.\raw\round2\before.exe'
    noact = '.\raw\round2\noact.exe'
    prepared = '.\raw\round2\prepared.exe'
    witness = '.\raw\round2\witness.exe'
    finalist = '.\raw\round2\finalist.exe'
    swept = '.\raw\round2\swept.exe'
    chosen = '.\raw\round2\chosen.exe'
    box = '..\kinetica-gpu\build-box3d-mt\compare-box3d-split.exe'
}
$normal = @('realtime','32')
$editor = @('realtime','8','--updates=1','--recycle=0.05','--spec=0.02')
$options = @{base=$normal; before=$editor; after=$editor; box=@('32','240','480')}
$options.newbase = $normal
$options.previous = $editor
$options.noact = $editor
$options.prepared = $editor
$options.witness = $editor
$options.finalist = $editor
$options.swept = $editor
$options.chosen = $editor
foreach ($steps in 1,2,4) {
    $name = "sub$steps"
    $binary[$name] = $binary.after
    $options[$name] = @('realtime',"$steps") + $editor[2..4]
}
$binary.local = $binary.after
$options.local = $editor + @('--direct-rows=0')
if ($Study -eq 'detail') {
    # Снимок программы с наблюдателем на исходной физике при тех же настройках.
    $binary.base = $binary.before = '.\raw\observer-before.exe'
}
if ($Study -eq 'box-depth') { $Engines = @('box') }
# Сценарий можно вызвать из серии VTune. Иначе последний путь KP_FRAME_STAGES
# включает геометрический наблюдатель в следующем процессе и перезаписывает его файл.
$diagnostics = @('POSES_OUT','KP_OVERLAP','KP_FRAME_STAGES','KP_STEP_DETAIL','KP_WATCH_PAIR','KP_PAIR_LOG','B3_PROFILE','TRACE','B3_SLEEP')
$saved = @{}
foreach ($name in $diagnostics) {
    $saved[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
    [Environment]::SetEnvironmentVariable($name, $null, 'Process')
}
try {
    $roundCount = if ($Study -eq 'time') { $Rounds } else { 1 }
    foreach ($round in 1..$roundCount) {
        foreach ($scene in $Scenes) {
            $env:EDITOR_SCENE = "..\kp-scenes\$scene.txt"
            if (!(Test-Path $env:EDITOR_SCENE)) { throw "Missing $scene" }
            for ($i = 0; $i -lt $Engines.Count; ++$i) {
                $engine = $Engines[($i + $round - 1) % $Engines.Count]
                if ($Study -ne 'time' -and $Study -ne 'box-depth' -and $engine -eq 'box') { continue }
                $stem = "$OutputDir\$Study-$round-$scene-$engine"
                if ($Study -eq 'depth') { $env:KP_OVERLAP = '1' }
                if ($Study -eq 'detail') { $env:KP_FRAME_STAGES = "$stem.stages"; $env:KP_STEP_DETAIL = "$stem.detail" }
                if ($Study -eq 'box-depth') { $env:POSES_OUT = "$stem.poses"; $env:B3_PROFILE = '1' }
                $load = Wait-EditorCore
                $arguments = $options[$engine]
                & $binary[$engine] @arguments > "$stem.log"
                if ($LASTEXITCODE -ne 0) { throw "$engine $scene exit $LASTEXITCODE" }
                if ($Study -eq 'box-depth') {
                    if (@(Get-Content $env:POSES_OUT).Count -ne 600) { throw "Incomplete poses $scene" }
                    $oracleLoad = Wait-EditorCore
                    Add-Content -Encoding utf8 "$OutputDir\$Study-load.txt" "$round $scene oracle $oracleLoad"
                    & ..\kinetica-gpu\build\overlap.exe $env:EDITOR_SCENE $env:POSES_OUT > "$stem.overlap"
                    if ($LASTEXITCODE -ne 0) { throw "overlap $scene exit $LASTEXITCODE" }
                }
                if ($Study -eq 'detail' -and @(Get-Content "$stem.detail").Count -ne 600) { throw "Incomplete detail $stem" }
                Add-Content -Encoding utf8 "$OutputDir\$Study-load.txt" "$round $scene $engine $load"
                $metric = (Select-String -Path "$stem.log" -Pattern "медиана" | Select-Object -First 1).Line
                Write-Output "$round $scene $engine load=$load | $metric"
            }
        }
    }
} finally {
    foreach ($name in $diagnostics) {
        [Environment]::SetEnvironmentVariable($name, $saved[$name], 'Process')
    }
}
