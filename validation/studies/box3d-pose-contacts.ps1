param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Build,
      [Parameter(Mandatory)][string]$Control,[Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
(Get-Process -Id $PID).ProcessorAffinity=0x2000
$src=(Resolve-Path $Source).Path
$control=(Resolve-Path $Control).Path
$library=(Resolve-Path "$Build/src/libkinetica-physics.a").Path
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$box=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$dir=(New-Item -Force -ItemType Directory $Out).FullName
$exe="$dir/compare-pose-contacts.exe"
$studies="$src/validation/studies"
$cores=12,13
. "$studies/formal-load.ps1"
$manifest=Get-Content "$control/bin-clang/images.json" -Raw -Encoding utf8 | ConvertFrom-Json
$candidate="$control/bin-clang/compare-ours.exe"
if((Get-FileHash $candidate).Hash -ne $manifest.'validation/engines/compare-ours.exe'){throw 'trajectory image changed'}
$process=Get-Process -Id $PID
$buildMask=0xC00
$ErrorActionPreference='Continue'
try{
    $process.ProcessorAffinity=$buildMask
    & clang++ -O3 -DNDEBUG -ffp-contract=off -std=c++17 "-I$src/include" "-I$ref/include" "$src/validation/engines/pose_contacts.cpp" $library $box -lpthread -o $exe > "$dir/build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/build.log" -Tail 35;exit 1}
}finally{$process.ProcessorAffinity=0x2000}
$ErrorActionPreference='Stop'
@{build_affinity=$buildMask;timing_affinity=0x2000;library=(Get-FileHash $library).Hash;box_library=(Get-FileHash $box).Hash;probe=(Get-FileHash $exe).Hash;
    trajectory=(Get-FileHash $candidate).Hash;physics=$manifest.physics_revision;compiler=(& clang++ --version|Select-Object -First 1)
} | ConvertTo-Json | Set-Content -Encoding utf8 "$dir/images.json"
& "$studies/box3d-rounds.ps1" -Candidate $candidate -Out "$dir/poses" -Phase poses
if(!(Test-Path "$dir/poses/done.txt")){throw 'incomplete stack poses'}
$env:KP_THREADS='1'
foreach($category in 'overlap','poses'){
    $sourceDir=if($category -eq 'overlap'){"$control/overlap"}else{"$dir/poses"}
    foreach($poses in Get-ChildItem "$sourceDir/1-*.poses" | Sort-Object Name){
        $stem=$poses.FullName -replace '\.poses$',''
        $meta=Get-Content "$stem.json" -Raw -Encoding utf8 | ConvertFrom-Json
        $expected=if($category -eq 'overlap'){(Get-Content "$stem.oracle.json" -Raw -Encoding utf8|ConvertFrom-Json).poses_sha}else{(Get-Content "$stem.poses.sha256" -Raw).Trim()}
        if((Get-FileHash $poses.FullName).Hash -ne $expected -or (Get-FileHash $meta.scene_file).Hash -ne $meta.scene_sha){throw "pose/scene changed: $stem"}
        $dest="$dir/$($meta.scene)-$($meta.program)"
        $run=@{scene=$meta.scene;program=$meta.program;pose_sha=$expected;scene_sha=$meta.scene_sha;exe_sha=$meta.exe_sha;loads=Ready-Samples}
        & $exe $meta.scene_file $poses.FullName "$dest.csv" 600
        if($LASTEXITCODE){throw "replay $dest exited $LASTEXITCODE"}
        $run.result_sha=(Get-FileHash "$dest.csv").Hash
        $run | ConvertTo-Json -Depth 5 | Set-Content -Encoding utf8 "$dest.json"
    }
}
& python "$studies/box3d_replay_results.py" $control $dir
if($LASTEXITCODE){throw 'incomplete same-pose comparison'}
'DONE' | Set-Content -Encoding ascii "$dir/done.txt"
