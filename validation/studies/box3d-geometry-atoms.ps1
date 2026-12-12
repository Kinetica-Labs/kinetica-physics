# Стенд, корень kinetica-x. Три входа — git archive --format=tar.gz соответствующей ревизии.
# WitnessArchive достаточно собрать по путям validation/engines/pose_contacts.cpp и PoseContactWitness.h.
# States — каталог законченного box3d-atom-run.ps1. Выходной архив публикуется после проверки всех 40 замеров.
param([Parameter(Mandatory)][string]$A378Archive,[Parameter(Mandatory)][string]$BfArchive,
      [Parameter(Mandatory)][string]$WitnessArchive,[Parameter(Mandatory)][string]$States,
      [Parameter(Mandatory)][string]$Out,[ValidateSet('Build','Run','All')][string]$Phase='All')
$ErrorActionPreference='Stop'
$base=(Resolve-Path raw/box9).Path
$stateDir=(Resolve-Path $States).Path
$archives=@{a378c2e=(Resolve-Path $A378Archive).Path;bf24ca6=(Resolve-Path $BfArchive).Path;'0ff5a03'=(Resolve-Path $WitnessArchive).Path}
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$boxlib=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$nativeExe=(Resolve-Path '../kinetica-gpu/build-box3d-mt/compare-box3d-split.exe').Path
$dir=(New-Item -Force -ItemType Directory $Out).FullName
$engineDir=(Resolve-Path "$PSScriptRoot/../engines").Path
$tool=(Resolve-Path "$PSScriptRoot/box3d_geometry_atoms.py").Path
$runArchive="$base/atom-geometry-a378-bf24.tar.gz"
$parentArchive="$base/atom-step-a378.tar.gz"
$scenes=@('heap-64','heapb-64');$sources=@('ours','box');$versions=@('a378c2e','bf24ca6')
$cores=12,13
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"

function Hex($path){return (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash}
function Read-Json($path){return Get-Content -Raw -Encoding utf8 -LiteralPath $path | ConvertFrom-Json}
function Write-Json($path,$value){
    $value|ConvertTo-Json -Depth 10|Set-Content -Encoding utf8 "$path.partial"
    Move-Item -Force "$path.partial" $path
}
function Python-Check([string[]]$options){
    & python $tool @options
    if($LASTEXITCODE){throw "geometry evidence failed: $($options -join ' ')"}
}
function Extract($name,$into){
    $null=New-Item -Force -ItemType Directory $into
    Python-Check @('archive',$archives[$name],$name)
    & tar -xzmf $archives[$name] -C $into
    if($LASTEXITCODE){throw "extract $name"}
}
function Build-Revision($name){
    $build="$dir/work/$name";$src="$build/source";$bin="$build/cmake";$staged="$build/adapter"
    Extract $name $src
    $null=New-Item -Force -ItemType Directory "$staged/probe","$staged/witness"
    Python-Check @('prepare',$engineDir,"$dir/work/frozen/validation/engines",$staged)
    $cc=(Get-Command clang++.exe).Source
    $ErrorActionPreference='Continue'
    & cmake -S $src -B $bin -G 'MinGW Makefiles' '-DCMAKE_BUILD_TYPE=Release' "-DCMAKE_CXX_COMPILER=$cc" '-DKP_GPU=OFF' > "$dir/$name-configure.log" 2>&1
    if($LASTEXITCODE){throw "configure $name"}
    & cmake --build $bin -j 2 --target kinetica-physics > "$dir/$name-build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/$name-build.log" -Tail 20;throw "library $name"}
    $kin=(Resolve-Path "$bin/src/libkinetica-physics.a").Path
    $receipts=@{}
    foreach($which in 'probe','witness'){
        $overlay="$staged/$which"
        $flags=@('-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',"-I$src/include","-I$src/validation/engines","-I$ref/include")
        $target="$build/$which.exe"
        & $cc @flags "$overlay/driver.cpp" $kin $boxlib -lpthread -o $target > "$dir/$name-$which-build.log" 2>&1
        if($LASTEXITCODE){Get-Content "$dir/$name-$which-build.log" -Tail 30;throw "$which link for $name"}
        $files=@{};foreach($f in Get-ChildItem -File $overlay){$files[$f.Name]=Hex $f.FullName}
        $receipts[$which]=@{sha=Hex $target;files=$files;arguments=$flags}
    }
    if($receipts.probe.sha -eq $receipts.witness.sha){throw 'external witness must be a different executable'}
    $headers=@{}
    foreach($f in 'include/dynamics/box_step/ShapePairs.h','include/collision/narrowphase/HullVsHullAlgorithm.h','src/collision/narrowphase/HullVsHullAlgorithm.cpp','validation/engines/ReferenceHulls.h','validation/engines/bodies.h','validation/engines/common.h'){
        $headers[$f]=Hex "$src/$f"
    }
    Write-Json "$dir/images-$name.json" @{revision=$name;archive_sha=Hex $archives[$name];witness_archive_sha=Hex $archives['0ff5a03'];
        geometry_library=Hex $kin;geometry_headers=$headers;native_library=Hex $boxlib;native_exe=Hex $nativeExe;executables=$receipts;
        runner_sha=Hex $PSCommandPath;processor_sha=Hex $tool;build_mask=3072;compiler=(& $cc --version|Select-Object -First 1)}
}
function Verify-Images($name){
    $x=Read-Json "$dir/images-$name.json";$build="$dir/work/$name"
    if($x.revision -ne $name -or $x.archive_sha -ne (Hex $archives[$name]) -or $x.witness_archive_sha -ne (Hex $archives['0ff5a03']) -or
       $x.runner_sha -ne (Hex $PSCommandPath) -or $x.processor_sha -ne (Hex $tool) -or $x.geometry_library -ne (Hex "$build/cmake/src/libkinetica-physics.a") -or
       $x.native_library -ne (Hex $boxlib) -or $x.native_exe -ne (Hex $nativeExe) -or $x.executables.probe.sha -eq $x.executables.witness.sha){throw "changed inputs $name"}
    foreach($v in 'probe','witness'){
        $item=$x.executables.$v
        if($item.sha -ne (Hex "$build/$v.exe")){throw "changed $name/$v"}
        foreach($f in $item.files.PSObject.Properties){
            if($f.Value -ne (Hex "$build/adapter/$v/$($f.Name)")){throw "changed staged $name/$v/$($f.Name)"}
            if($v -eq 'probe' -and $f.Name -ne 'driver.cpp' -and $f.Value -ne (Hex "$engineDir/$($f.Name)")){throw "different harness $($f.Name)"}
        }
    }
    return $x
}
function Seal-Input($scene,$source){
    $stem="$scene-$source";$state="$stateDir/$stem.kpstate";$capture=Read-Json "$stateDir/capture-$stem.json"
    $file=(Resolve-Path "../kp-scenes/$scene.txt").Path
    if($capture.exe_sha -ne $parents.$source -or $capture.pose_sha -ne (Hex $state) -or $capture.scene_sha -ne (Hex $file) -or
       $capture.round -ne 0 -or $capture.scene -ne $scene -or $capture.source -ne $source -or $capture.program -ne $source -or
       $capture.frames -ne 600 -or $capture.mask -ne 8192 -or $capture.threads -ne 1){throw "changed parent capture $stem"}
    Copy-Item -Force "$stateDir/capture-$stem.json" "$dir/parent-$stem.json"
    $poses="$dir/work/$stem.poses";$receipt="$dir/poses-$stem.json"
    Python-Check @('poses',$state,"$poses.partial","$receipt.partial")
    Move-Item -Force "$poses.partial" $poses;Move-Item -Force "$receipt.partial" $receipt
    $meta=Read-Json $receipt
    if($meta.state_sha -ne $capture.pose_sha -or $meta.pose_sha -ne (Hex $poses)){throw "conversion mismatch: $stem"}
}

function Run-One($name,$scene,$source,$round,$position,$mode,$first){
    $stem="$scene-$source";$prefix=if($mode -eq 'atoms'){"timing-$round"}else{$mode}
    $slug="$prefix-$name-$stem";$target="$dir/$slug";$which=if($mode -eq 'witness'){'witness'}else{'probe'}
    $image=$images[$name].executables.$which.sha;$exe="$dir/work/$name/$which.exe"
    $poses="$dir/work/$stem.poses";$pose=Read-Json "$dir/poses-$stem.json";$src=Read-Json "$dir/parent-$stem.json"
    $scenePath=(Resolve-Path "../kp-scenes/$scene.txt").Path
    $files=@('csv','log');if($mode -eq 'witness'){$files+='jsonl'}
    $aux=if($mode -eq 'atoms'){$first}elseif($mode -eq 'witness'){"$target.jsonl.partial"}else{"$dir/plan-$name-$stem.txt"}
    $plan=if($mode -eq 'keys'){Hex $aux}else{''}
    if($src.scene_sha -ne (Hex $scenePath) -or $pose.pose_sha -ne (Hex $poses) -or $image -ne (Hex $exe)){throw "inputs changed before $slug"}
    if(Test-Path "$target.json"){
        $old=Read-Json "$target.json"
        if($old.exe_sha -ne $image -or $old.first_at_even_frame -ne $first -or $old.position -ne $position -or $old.round -ne $round -or
           $old.revision -ne $name -or $old.scene_sha -ne $src.scene_sha -or $old.state_sha -ne $src.pose_sha -or $old.pose_sha -ne $pose.pose_sha -or
           $old.proof_sha -ne $pose.proof_sha -or $old.plan_sha -ne $plan -or $old.parent_archive_sha -ne $parentDone.archive_sha){throw "receipt changed $slug"}
        foreach($f in $files){if($old.sha256.$f -ne (Hex "$target.$f")){throw "changed $target.$f"}}
        return
    }
    $loads=Ready-Samples;$start=[DateTime]::UtcNow.ToString('o')
    & $exe $mode $scenePath $poses "$target.csv.partial" "$target.proof.partial" $aux > "$target.log.partial" 2>&1
    if($LASTEXITCODE){throw "geometry probe failed $slug, see $target.log.partial"}
    $stop=[DateTime]::UtcNow.ToString('o');$proof=Hex "$target.proof.partial"
    if($proof -ne $pose.proof_sha){throw "frame sequence or pre-step pose differs in $slug"}
    $keeper="$dir/proof-$stem.bin"
    if(Test-Path $keeper){
        if((Hex $keeper) -ne $proof){throw "different readback $keeper"}
        Remove-Item -LiteralPath "$target.proof.partial"
    }else{Move-Item "$target.proof.partial" $keeper}
    $hashes=@{};foreach($f in $files){Move-Item -Force "$target.$f.partial" "$target.$f";$hashes[$f]=Hex "$target.$f"}
    Write-Json "$target.json" @{revision=$name;scene=$scene;source=$source;mode=$mode;round=$round;position=$position;
        first_at_even_frame=$first;exe_sha=$image;scene_sha=$src.scene_sha;pose_sha=$pose.pose_sha;state_sha=$src.pose_sha;proof_sha=$proof;
        plan_sha=$plan;parent_archive_sha=$parentDone.archive_sha;threads=1;mask=8192;loads=$loads;start_utc=$start;end_utc=$stop;sha256=$hashes}
}

$worker=Get-Process -Id $PID;$previous=$worker.ProcessorAffinity
if((Hex $boxlib) -ne '7C532E75113D7290451D80BA4A8A77361A4646F24C59295AE82CC3B46ECBF340' -or
   (Hex $nativeExe) -ne '470C64FB368408F46D74145A231F431D382AA8F8026A8242B3EB7148712545C9'){throw 'native reference changed'}
$images=@{};$lock=$null;$testLock=$null
try{
    $worker.ProcessorAffinity=0xc00
    foreach($v in $versions){
        if(!(Test-Path "$dir/images-$v.json")){
            if($Phase -eq 'Run'){throw "missing build receipt for $v"}
            Extract '0ff5a03' "$dir/work/frozen"
            Build-Revision $v
        }
        $images[$v]=Verify-Images $v
    }
    if($Phase -eq 'Build'){return}
    $parentDone=Read-Json "$stateDir/done.txt";$parents=Read-Json "$stateDir/images.json"
    if($parentDone.status -ne 'DONE' -or $parentDone.archive_sha -ne (Hex $parentArchive) -or
       $parents.source_sha -ne 'E225C99E109BE1BE3D507477B9C3E3A4808CE9D2A942C0C7C72AB4A15FCD424D' -or
       $parents.native -ne (Hex $nativeExe) -or $parents.box_library -ne (Hex $boxlib)){throw 'unverified parent captures'}
    Python-Check @('parent',$parentArchive,$stateDir)
    if(Test-Path "$dir/done.txt"){
        $sealed=Read-Json "$dir/done.txt"
        if($sealed.status -ne 'DONE' -or $sealed.parent_sha -ne $parentDone.archive_sha -or
           $sealed.archive_sha -ne (Hex $runArchive) -or $sealed.timing_runs -ne 40){throw 'invalid completed geometry archive'}
        return
    }
    Copy-Item -Force "$stateDir/images.json" "$dir/parent-images.json"
    Copy-Item -Force "$stateDir/done.txt" "$dir/parent-archive.json"
    foreach($s in $scenes){foreach($p in $sources){Seal-Input $s $p}}
    while(!$lock){
        try{$lock=[IO.File]::Open("$base/solver-core13.lock",'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{if(($_.Exception.HResult -band 65535) -notin 32,33){throw};Start-Sleep -Seconds 5}
    }
    $testLock=Acquire-TestCore
    $worker.ProcessorAffinity=0x2000
    foreach($k in @(Get-ChildItem Env: | Where-Object {$_.Name -match '^(KP_|B3_)'})){
        [Environment]::SetEnvironmentVariable($k.Name,$null,'Process')
    }
    $env:KP_THREADS='1'
    foreach($s in $scenes){foreach($p in $sources){foreach($v in $versions){
        $witness="$dir/witness-$v-$s-$p"
        Run-One $v $s $p 0 0 'witness' ''
        Python-Check @('plan',$witness,"$dir/plan-$v-$s-$p.txt")
        Run-One $v $s $p 0 1 'keys' ''
        Python-Check @('check',$witness,"$dir/keys-$v-$s-$p.csv")
    }}}
    for($r=1;$r -le 5;$r++){for($i=0;$i -lt 2;$i++){for($j=0;$j -lt 2;$j++){
        $s=($i+$r-1)%2;$p=($j+$r-1)%2;$first=$sources[($s+$p+$r-1)%2]
        for($slot=0;$slot -lt 2;$slot++){
            $v=$versions[($s+$p+$r-1+$slot)%2]
            Run-One $v $scenes[$s] $sources[$p] $r $slot 'atoms' $first
        }
    }}}
    Python-Check @('results',$dir)
    $files=@(Get-ChildItem -File $dir | Where-Object {$_.Extension -ne '.partial' -and $_.Name -ne 'done.txt'} | ForEach-Object Name)
    foreach($v in $versions){$files+="work/$v/adapter"}
    & tar -czf "$runArchive.partial" -C $dir @files
    if($LASTEXITCODE){throw 'failed to close fresh geometry archive'}
    Move-Item -Force "$runArchive.partial" $runArchive
    Write-Json "$dir/done.txt" @{status='DONE';archive_sha=Hex $runArchive;parent_sha=$parentDone.archive_sha;rounds=5;frames=600;timing_runs=40}
}finally{if($testLock){$testLock.Dispose()};if($lock){$lock.Dispose()};$worker.ProcessorAffinity=$previous}
