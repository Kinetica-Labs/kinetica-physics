# Те же диагностические exe и аргументы, что у cc94431. Добавляется только наблюдатель стадий.
param([Parameter(Mandatory)][string]$Control,[Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
$base=(Resolve-Path $Control).Path
$dir=(New-Item -ItemType Directory -Force $Out).FullName
$cores=12,13
(Get-Process -Id $PID).ProcessorAffinity=0x2000
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"
$images=Get-Content "$base/images.json" -Raw -Encoding utf8 | ConvertFrom-Json
$scenes=@('editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64','stack-pyr140',
          'stack-pyr285','stack-pyr385','stack-towers200','column100','column400','stack-pyr385-j','stack-towers200-j','column400-j')
function Measure-Peak($scene,$name){
    $stem="$dir/$scene-$name"
    $old=Get-Content "$base/$scene-$name.json" -Raw -Encoding utf8 | ConvertFrom-Json
    $exe=if($name -eq 'flush'){"$base/ours.exe"}else{"$base/box.exe"}
    $env:EDITOR_SCENE=(Resolve-Path "../kp-scenes/$scene.txt").Path
    if ((Get-FileHash $exe).Hash -ne $old.sha -or (Get-FileHash $env:EDITOR_SCENE).Hash -ne $old.scene_sha){throw "image or scene changed: $scene $name"}
    foreach($key in 'KP_FRAME_STAGES','KP_PROBE_FLUSH','B3_TOUCH','B3_PROFILE','B3_FRAMES_OUT'){[Environment]::SetEnvironmentVariable($key,$null,'Process')}
    if($name -eq 'flush'){$env:KP_FRAME_STAGES="$stem.stages";$env:KP_PROBE_FLUSH='1'}
    else{$env:B3_TOUCH='1';$env:B3_PROFILE='1';$env:B3_FRAMES_OUT="$stem.stages"}
    $env:KP_CONTACT_PROBE="$stem.csv"
    if(Test-Path "$stem.json"){
        $saved=Get-Content "$stem.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($old.sha -ne $saved.sha -or $saved.csv_sha -ne (Get-FileHash "$stem.csv").Hash -or $saved.stages_sha -ne (Get-FileHash "$stem.stages").Hash -or $saved.log_sha -ne (Get-FileHash "$stem.log").Hash){throw "completed result changed: $stem"}
        return
    }
    $header=@{sha=$old.sha;scene_sha=$old.scene_sha;arguments=@($old.arguments);affinity=8192;loads=Ready-Samples}
    $p=Start-Process -FilePath $exe -ArgumentList @($old.arguments) -PassThru -Wait -NoNewWindow -RedirectStandardOutput "$stem.log" -RedirectStandardError "$stem.err"
    if($p.ExitCode){throw "probe $stem exit $($p.ExitCode)"}
    $newTrace=@(Get-Content "$stem.log" -Encoding utf8 | Where-Object {$_.StartsWith('{"frame":')})
    $oldTrace=@(Get-Content "$base/$scene-$name.log" -Encoding utf8 | Where-Object {$_.StartsWith('{"frame":')})
    if($newTrace.Count -ne 600 -or ($newTrace -join "`n") -cne ($oldTrace -join "`n")){throw "changed physics: $stem"}
    $header.log_sha=(Get-FileHash "$stem.log").Hash
    $header.csv_sha=(Get-FileHash "$stem.csv").Hash
    $header.stages_sha=(Get-FileHash "$stem.stages").Hash
    $header|ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.json"
}
$lease=Acquire-TestCore
try{
    $env:KP_THREADS='1';$env:FRAMES='600';$env:TRACE='1';$env:B3_SPLIT='1';$env:KP_PROBE_BODY='4';$env:KP_PROBE_LAST='45'
    $order=@('flush','box')
    for($i=0;$i -lt $scenes.Count;$i++){
        for($j=0;$j -lt 2;$j++){Measure-Peak $scenes[$i] $order[($i+$j)%2]}
    }
    'DONE'|Set-Content -Encoding ascii "$dir/done.txt"
}finally{$lease.Dispose()}
