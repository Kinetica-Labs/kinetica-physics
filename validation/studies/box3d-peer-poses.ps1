# Независимая проверка следа и 17-значных поз 0..1199 кадров обычного шага.
param([Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
$root=(Resolve-Path raw/box9).Path
$outDir=(New-Item -ItemType Directory -Force $Out).FullName
$cores=12,13
(Get-Process -Id $PID).ProcessorAffinity=0x2000
. "$PSScriptRoot/formal-load.ps1"
$programs=@{H=(Resolve-Path '../kinetica-fable-h/build/validation/engines/compare-ours.exe').Path;
            U5=(Resolve-Path '../kinetica-fable/run/bin/U5/compare-ours.exe').Path}
$expected=@{H='C83AFB93C0802E2809F8976061CAB5E01A942104';U5='13E10E230777D75163A8B69C02E684D9371D313F'}
$scenes='editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64','stack-pyr140',
        'stack-pyr285','stack-pyr385','stack-towers200','column100','column400','stack-pyr385-j','stack-towers200-j','column400-j'
function Measure-Poses($scene,$name){
    $exe=$programs[$name]
    if((Get-FileHash $exe -Algorithm SHA1).Hash -ne $expected[$name]){throw "peer image changed: $name"}
    $stem="$outDir/$scene-$name"
    $env:EDITOR_SCENE=(Resolve-Path "../kp-scenes/$scene.txt").Path
    $meta=@{scene=$scene;program=$name;exe_sha=(Get-FileHash $exe).Hash;scene_sha=(Get-FileHash $env:EDITOR_SCENE).Hash}
    if(Test-Path "$stem.json"){
        $old=Get-Content "$stem.json" -Raw -Encoding utf8 | ConvertFrom-Json
        if($old.exe_sha -ne $meta.exe_sha -or $old.scene_sha -ne $meta.scene_sha -or
           (Get-FileHash "$stem.log").Hash -ne $old.log_sha -or (Get-FileHash "$stem.csv").Hash -ne $old.ledger_sha){throw "changed receipt $stem"}
        return
    }
    while((Get-PSDrive C).Free -lt 610MB){Start-Sleep -Seconds 10}
    $env:POSES_OUT="$outDir/poses.tmp"
    $meta.loads=Ready-Samples
    $p=Start-Process -FilePath $exe -ArgumentList 'realtime','8' -PassThru -NoNewWindow -Wait -RedirectStandardOutput "$stem.log" -RedirectStandardError "$stem.err"
    if($p.ExitCode){throw "$stem exit $($p.ExitCode)"}
    $digest=& python "$PSScriptRoot/box3d_peer_poses.py" $env:POSES_OUT "$stem.log" "$stem.csv" 1200
    if($LASTEXITCODE -or $digest -cnotmatch '^[0-9A-F]{64}$'){throw "invalid pose digest $stem"}
    $meta.poses_sha=$digest
    $meta.log_sha=(Get-FileHash "$stem.log").Hash
    $meta.ledger_sha=(Get-FileHash "$stem.csv").Hash
    $meta.affinity=8192; $meta.threads=1; $meta.arguments=@('realtime','8'); $meta.frames=1200
    $meta | ConvertTo-Json -Depth 5 | Set-Content -Encoding utf8 "$stem.json"
    Remove-Item -LiteralPath $env:POSES_OUT
}
$guard=$null
try{
    while(!$guard){try{$guard=[IO.File]::Open("$root/solver-core13.lock",'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{if(($_.Exception.HResult -band 65535) -notin 32,33){throw};Start-Sleep -Seconds 4}}
    foreach($v in @(Get-ChildItem Env:|Where-Object {$_.Name -match '^(KP_|B3_|SHIFT_|POSES_OUT|SCENE$|GRAVITY)' })){
        if($v.Name -ne 'KP_REMOTE_DIR'){[Environment]::SetEnvironmentVariable($v.Name,$null,'Process')}
    }
    $env:TRACE='1'; $env:FRAMES='1200'; $env:KP_THREADS='1'
    $order='U5','H'
    for($i=0;$i -lt $scenes.Count;++$i){for($j=0;$j -lt 2;++$j){Measure-Poses $scenes[$i] $order[($i+$j)%2]}}
    'DONE' | Set-Content -Encoding ascii "$outDir/done.txt"
    & tar -czf "$root/peer-u5-1200.partial" -C $outDir .
    if($LASTEXITCODE){throw 'archive peer poses'}
    Move-Item -Force "$root/peer-u5-1200.partial" "$root/peer-u5-1200.tar.gz"
}finally{if($guard){$guard.Dispose()}}
