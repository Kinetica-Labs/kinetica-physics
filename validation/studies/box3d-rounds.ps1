# Приборы находятся в каталоге стенда kinetica-x, сцены и Box3D читаются из соседних каталогов.
param([Parameter(Mandatory)][string]$Candidate, [Parameter(Mandatory)][string]$Out,
      [ValidateSet('time','long','overlap','stages','poses')][string]$Phase='time')
$ErrorActionPreference='Stop'
$scenes=@('editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64',
          'stack-pyr140','stack-pyr285','stack-pyr385','stack-towers200','column100','column400',
          'stack-pyr385-j','stack-towers200-j','column400-j')
$ids=@('ours','box')
$programs=@{ours=(Resolve-Path $Candidate).Path;
            box=(Resolve-Path '../kinetica-gpu/build-box3d-mt/compare-box3d-split.exe').Path}
$sha=@{}
foreach($id in $ids){$sha[$id]=(Get-FileHash $programs[$id]).Hash}
if($sha.box -ne '470C64FB368408F46D74145A231F431D382AA8F8026A8242B3EB7148712545C9'){throw 'Box3D image changed'}
$Threads=1
$mask=0x2000
$cores=12,13
(Get-Process -Id $PID).ProcessorAffinity=$mask
$base=(New-Item -ItemType Directory -Force $Out).FullName
$lock=[IO.File]::Open("$base/runner.lock",'OpenOrCreate','ReadWrite','None')
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"
function Invoke-Measurement($scene,$id,$circle,$position,$sceneHash) {
    $stem="$base/$circle-$scene-$id"
    $arguments=if($id -eq 'box'){@('32','240','480')}else{@('realtime','32','--box3d')}
    Remove-Item Env:B3_SLEEP -ErrorAction SilentlyContinue
    if($Phase -eq 'stages'){
        if($id -eq 'ours'){$env:KP_FRAME_STAGES="$stem.stages";$env:KP_BOX_COUNTS="$stem.packing"}else{$env:B3_PROFILE='1';$env:B3_TOUCH='1';$env:B3_FRAMES_OUT="$stem.stages"}
    }
    if($Phase -eq 'overlap'){$env:POSES_OUT="$stem.poses"; if($id -eq 'ours'){$env:KP_OVERLAP='1'}else{Remove-Item Env:KP_OVERLAP -ErrorAction SilentlyContinue}}
    if($Phase -eq 'poses'){$env:POSES_OUT="$stem.poses"}
    if(Test-Path "$stem.ok"){
        $old=Get-Content "$stem.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($old.exe_sha -ne $sha[$id] -or $old.scene_sha -ne $sceneHash -or $old.mask -ne $mask -or
           $old.threads -ne $Threads -or $old.phase -ne $Phase -or $old.position -ne $position -or
           $old.frames -ne [int]$env:FRAMES -or ($old.arguments -join ' ') -ne ($arguments -join ' ') -or
           (Get-FileHash "$stem.log").Hash -ne (Get-Content "$stem.ok" -Raw).Trim()){throw "stale result: $stem"}
        return
    }
    $meta=@{protocol=9;scene=$scene;scene_sha=$sceneHash;program=$id;exe=$programs[$id];exe_sha=$sha[$id];
            phase=$Phase;threads=$Threads;mask=$mask;round=$circle;position=$position;arguments=$arguments;
            frames=[int]$env:FRAMES;scene_file=$env:EDITOR_SCENE}
    $meta.loads=Ready-Samples
    $meta.start_utc=[DateTime]::UtcNow.ToString('o')
    $p=Start-Process -FilePath $programs[$id] -ArgumentList $arguments -Wait -PassThru -NoNewWindow -RedirectStandardOutput "$stem.log" -RedirectStandardError "$stem.err"
    $meta.exit=$p.ExitCode
    $meta.end_utc=[DateTime]::UtcNow.ToString('o')
    $meta|ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.json"
    if($p.ExitCode -ne 0){throw "$stem exited $($p.ExitCode)"}
    $lines=@(Get-Content -Encoding utf8 "$stem.log")
    $trace=@($lines|Where-Object {$_ -match '^\{"frame":'})
    if($trace.Count -ne $meta.frames -or $trace[-1] -notmatch ('^\{"frame":'+($meta.frames-1)+',')){throw "$stem incomplete TRACE"}
    if(@($lines|Where-Object {$_ -match '95 % .+99 % '}).Count -ne 1){throw "$stem missing frame summary"}
    if($Phase -eq 'overlap'){
        $oracle=Join-Path (Split-Path $programs.ours) 'compare-pose-overlap.exe'
        $oracleLoads=Ready-Samples
        & $oracle "$env:EDITOR_SCENE" "$stem.poses" $meta.frames > "$stem.depth"
        if($LASTEXITCODE -ne 0){throw "invalid poses $stem"}
        @{sha=(Get-FileHash $oracle).Hash;poses_sha=(Get-FileHash "$stem.poses").Hash;loads=$oracleLoads}|
            ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.oracle.json"
        Remove-Item Env:POSES_OUT -ErrorAction SilentlyContinue
    }
    if($Phase -eq 'stages'){
        foreach($key in 'B3_PROFILE','B3_TOUCH','B3_FRAMES_OUT','KP_FRAME_STAGES','KP_BOX_COUNTS'){[Environment]::SetEnvironmentVariable($key,$null,'Process')}
    }
    if($Phase -eq 'poses'){
        (Get-FileHash "$stem.poses").Hash | Set-Content -Encoding ascii "$stem.poses.sha256"
        Remove-Item Env:POSES_OUT -ErrorAction SilentlyContinue
    }
    (Get-FileHash "$stem.log").Hash|Set-Content -Encoding ascii "$stem.ok"
}
$lease=Acquire-TestCore
try {
    foreach($v in @(Get-ChildItem Env: | Where-Object {$_.Name -match '^(KP_|B3_|STRESS|SHIFT_|POSES_OUT|FRAME_TIMES_OUT|BENCH$|SCENE$|GRAVITY|LEDGE$)'})){
        if($v.Name -ne 'KP_REMOTE_DIR'){[Environment]::SetEnvironmentVariable($v.Name,$null,'Process')}
    }
    $env:KP_THREADS="$Threads";$env:TRACE='1';$env:B3_SPLIT='1';$env:FRAMES='600'
    $rounds=5
    if($Phase -eq 'long'){$scenes=$scenes[7..15];$env:FRAMES='1200';$rounds=1}
    if($Phase -eq 'overlap'){$scenes=$scenes[0..6];$rounds=1}
    if($Phase -eq 'poses'){$scenes=$scenes[7..15];$rounds=1}
    if($Phase -eq 'stages'){$rounds=1}
    for($r=1;$r -le $rounds;$r++){
        for($i=0;$i -lt $scenes.Count;$i++){
            $n=($i+$r-1)%$scenes.Count;$scene=$scenes[$n]
            $env:EDITOR_SCENE=(Resolve-Path "../kp-scenes/$scene.txt").Path
            $inputHash=(Get-FileHash $env:EDITOR_SCENE).Hash
            for($j=0;$j -lt $ids.Count;$j++){
                Invoke-Measurement $scene $ids[($j+$n+$r-1)%$ids.Count] $r $j $inputHash
            }
        }
    }
    'DONE'|Set-Content -Encoding ascii "$base/done.txt"
}finally{$lease.Dispose();$lock.Dispose()}
