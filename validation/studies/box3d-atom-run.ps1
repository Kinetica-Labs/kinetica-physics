# Две естественные траектории и 5 пар на каждом одинаковом потоке состояния.
param([Parameter(Mandatory)][string]$SourceArchive,[Parameter(Mandatory)][string]$SourceSha,
      [Parameter(Mandatory)][string]$Harness,[Parameter(Mandatory)][string]$Control,
      [Parameter(Mandatory)][string]$Out,[ValidateSet('Build','Run','All')][string]$Phase='All')
$ErrorActionPreference='Stop'
$base=(Resolve-Path raw/box9).Path
$archive=(Resolve-Path $SourceArchive).Path
$h=(Resolve-Path $Harness).Path
$control=(Resolve-Path $Control).Path
$dir=(New-Item -Force -ItemType Directory $Out).FullName
$src="$dir/source"; $bin="$dir/build"; $tools="$h/validation/studies"; $adapter="$h/validation/engines"
$nativeSource=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$nativeLib=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$nativeExe=(Resolve-Path '../kinetica-gpu/build-box3d-mt/compare-box3d-split.exe').Path
$cores=12,13
. "$tools/formal-load.ps1"
. "$tools/box3d-test-core.ps1"
function Free-Space {while((Get-PSDrive C).Free -lt 650MB){Start-Sleep -Seconds 10}}
function Write-Json($path,$value) {
    $value|ConvertTo-Json -Depth 7|Set-Content -Encoding utf8 "$path.partial"
    Move-Item -Force "$path.partial" $path
}
function Hex($path){return (Get-FileHash -LiteralPath $path).Hash}
function Build-Atoms {
    (Get-Process -Id $PID).ProcessorAffinity=0xc00
    Free-Space
    $null=New-Item -Force -ItemType Directory $src
    & tar -xzmf $archive -C $src
    if($LASTEXITCODE){throw 'extract physics sources'}
    & python "$tools/box3d_atom_source.py" "$src/validation/engines" "$dir/adapter"
    if($LASTEXITCODE){throw 'attach observer to original comparators'}
    foreach($name in 'AtomStateStream.h','AtomKinetica.h','AtomBox3D.h'){
        Copy-Item -Force "$adapter/$name" "$dir/adapter/$name"
    }
    $cc=(Get-Command clang++.exe).Source
    # MinGW CMake and the compiler print warnings on stderr even on success.
    $ErrorActionPreference='Continue'
    & cmake -S $src -B $bin -G 'MinGW Makefiles' '-DCMAKE_BUILD_TYPE=Release' "-DCMAKE_CXX_COMPILER=$cc" '-DKP_GPU=OFF' > "$dir/configure.log" 2>&1
    if($LASTEXITCODE){throw 'configure atom control'}
    & cmake --build $bin -j 2 --target kinetica-physics > "$dir/build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/build.log" -Tail 25;throw 'build original physics'}
    $kin="$bin/src/libkinetica-physics.a"
    $flags=@('-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',"-I$src/validation/engines")
    & $cc @flags "-I$dir/adapter" "$tools/box3d_atom_wire_check.cpp" -o "$dir/wire-check.exe" > "$dir/wire.build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/wire.build.log" -Tail 25;throw 'build common-state checks'}
    & $cc @flags "-I$src/include" "-I$src/src/dynamics/box_step" "$dir/adapter/ours.cpp" $kin -lpthread -o "$dir/ours.exe" > "$dir/ours.build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/ours.build.log" -Tail 25;throw 'build K comparator'}
    & $cc @flags "-I$nativeSource/include" "$dir/adapter/box3d.cpp" $nativeLib -lpthread -o "$dir/box.exe" > "$dir/box.build.log" 2>&1
    if($LASTEXITCODE){Get-Content "$dir/box.build.log" -Tail 25;throw 'build native comparator'}
    $ErrorActionPreference='Stop'
    $manifest=@{source_sha=$SourceSha;ours=Hex "$dir/ours.exe";box=Hex "$dir/box.exe";library=Hex $kin;box_library=Hex $nativeLib;
        native=Hex $nativeExe;control=Hex "$control/bin-clang/compare-ours.exe";adapter=Hex "$dir/adapter/sources.json";
        compiler=(& $cc --version|Select-Object -First 1);wire_check=Hex "$dir/wire-check.exe";build_mask=3072;state_format='KPSTATE1';headers=@{}}
    foreach($name in 'AtomStateStream.h','AtomKinetica.h','AtomBox3D.h'){$manifest.headers[$name]=Hex "$dir/adapter/$name"}
    Write-Json "$dir/images.json" $manifest
}
function Reset-Settings {
    foreach($v in @(Get-ChildItem Env:|Where-Object {$_.Name -match '^(KP_|B3_|FRAME_TIMES_OUT$|SHIFT_|POSES_OUT$|BENCH$|GRAVITY$)'})){
        [Environment]::SetEnvironmentVariable($v.Name,$null,'Process')
    }
    $env:FRAMES='600';$env:TRACE='1';$env:KP_THREADS='1';$env:B3_SPLIT='1'
}
function Run-Atom($scene,$source,$program,$round,$pos) {
    Free-Space
    $capture=$round -eq 0
    $stem=if($capture){"$dir/capture-$scene-$source"}else{"$dir/$round-$scene-$source-$program"}
    $state="$dir/$scene-$source.kpstate"
    Reset-Settings
    $env:EDITOR_SCENE=(Resolve-Path "../kp-scenes/$scene.txt").Path
    $argsRun=if($program -eq 'ours'){@('realtime','32','--box3d')}else{@('32','240','480')}
    $exe="$dir/$program.exe"
    $meta=@{scene=$scene;scene_sha=Hex $env:EDITOR_SCENE;source=$source;program=$program;exe_sha=Hex $exe;round=$round;
        position=$pos;mask=8192;threads=1;frames=600;arguments=@($argsRun);sha256=@{}}
    $ext=@('log','clock','bodies');$env:KP_ATOM_CLOCK="$stem.clock";$env:KP_ATOM_BODIES="$stem.bodies"
    if($meta.exe_sha -ne $images.$program){throw "changed image $program"}
    if($capture){$env:KP_ATOM_CAPTURE="$state.partial"}else{
        $captureInfo=Get-Content "$dir/capture-$scene-$source.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($captureInfo.pose_sha -ne (Hex $state) -or $captureInfo.scene_sha -ne $meta.scene_sha){throw "changed capture $state"}
        $env:KP_ATOM_REPLAY=$state;$env:KP_ATOM_READBACK="$stem.readback";$ext+=@('stages','readback')
        if($program -eq 'ours'){$env:KP_FRAME_STAGES="$stem.stages";$env:KP_ATOM_PACKING="$stem.packing";$ext+='packing'}
        else{$env:B3_PROFILE='1';$env:B3_TOUCH='1';$env:B3_FRAMES_OUT="$stem.stages"}
    }
    if(Test-Path "$stem.json"){
        $old=Get-Content "$stem.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($old.exe_sha -ne $meta.exe_sha -or $old.scene_sha -ne $meta.scene_sha -or $old.pose_sha -ne (Hex $state) -or
           $old.round -ne $round -or $old.position -ne $pos){throw "invalid receipt $stem"}
        foreach($k in $ext){if((Hex "$stem.$k") -ne $old.sha256.$k){throw "changed $stem.$k"}}
        return
    }
    $meta.loads=Ready-Samples
    $meta.start_utc=[DateTime]::UtcNow.ToString('o')
    $p=Start-Process -FilePath $exe -ArgumentList $argsRun -Wait -PassThru -NoNewWindow -RedirectStandardOutput "$stem.log" -RedirectStandardError "$stem.err"
    $meta.end_utc=[DateTime]::UtcNow.ToString('o')
    $meta.exit=$p.ExitCode
    if($p.ExitCode){Get-Content "$stem.err" -Tail 12;throw "run $stem exit $($p.ExitCode)"}
    if($capture){
        $original=@(Get-Content "$control/time/1-$scene-$program.log" -Encoding utf8 | Where-Object {$_.StartsWith('{"frame":')})
        $observed=@(Get-Content "$stem.log" -Encoding utf8 | Where-Object {$_.StartsWith('{"frame":')})
        if($original.Count -ne 600 -or ($observed -join "`n") -cne ($original -join "`n")){throw "capture changed natural trajectory $scene $program"}
        Move-Item -Force "$state.partial" $state
    }
    $meta.pose_sha=Hex $state;$meta.bodies_moving=[int](Get-Content "$stem.bodies" -Raw)
    foreach($k in $ext){$meta.sha256[$k]=Hex "$stem.$k"}
    Write-Json "$stem.json" $meta
}
if((Hex $archive) -ne $SourceSha -or $SourceSha -ne 'E225C99E109BE1BE3D507477B9C3E3A4808CE9D2A942C0C7C72AB4A15FCD424D'){throw 'wrong frozen a378c2e source archive'}
if(!(Test-Path "$dir/images.json")){
    if($Phase -eq 'Run'){throw 'missing build receipt'}
    Build-Atoms
}
$images=Get-Content "$dir/images.json" -Raw -Encoding utf8|ConvertFrom-Json
if($images.source_sha -ne $SourceSha -or $images.box_library -ne (Hex $nativeLib) -or
   $images.control -ne 'DEB2874812D8D1E113EBAD6DE66C7E38B1B1FD7BED071FB7D5C3AE3F40C4D34B' -or
   $images.control -ne (Hex "$control/bin-clang/compare-ours.exe") -or $images.native -ne (Hex $nativeExe) -or
   $images.native -ne '470C64FB368408F46D74145A231F431D382AA8F8026A8242B3EB7148712545C9'){throw 'wrong frozen reference'}
foreach($name in 'ours','box'){if((Hex "$dir/$name.exe") -ne $images.$name){throw "changed executable $name"}}
if($Phase -eq 'Build'){return}
$lock=$null;$testCore=$null
try{
    while(!$lock){try{$lock=[IO.File]::Open("$base/solver-core13.lock",'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{if(($_.Exception.HResult -band 65535) -notin 32,33){throw};Start-Sleep -Seconds 5}}
    $testCore=Acquire-TestCore
    (Get-Process -Id $PID).ProcessorAffinity=0x2000
    if((Hex "$dir/wire-check.exe") -ne $images.wire_check){throw 'changed common-state checks'}
    $admitted=Ready-Samples
    & "$dir/wire-check.exe" "$dir/wire-example.kpstate"
    if($LASTEXITCODE){throw 'nonfinite, signed-zero or KPSTATE1 round trip failed'}
    Write-Json "$dir/wire-check.json" @{sha=$images.wire_check;loads=$admitted;exit=0;example_sha=Hex "$dir/wire-example.kpstate"}
    $scenes=@('heap-64','heapb-64');$programs=@('ours','box')
    foreach($scene in $scenes){foreach($source in $programs){Run-Atom $scene $source $source 0 0}}
    for($round=1;$round -le 5;$round++){for($i=0;$i -lt 2;$i++){for($j=0;$j -lt 2;$j++){
        $s=($i+$round-1)%2;$w=($j+$round-1)%2
        for($pos=0;$pos -lt 2;$pos++){Run-Atom $scenes[$s] $programs[$w] $programs[($s+$w+$round-1+$pos)%2] $round $pos}
    }}}
    $null=New-Item -Force -ItemType Directory "$dir/tables"
    '44 RECEIPTS'|Set-Content -Encoding ascii "$dir/records-complete.txt"
    & python "$tools/box3d_atom_results.py" replay $dir "$dir/tables/atoms-common.md" --control $control --source-sha $SourceSha
    if($LASTEXITCODE){throw 'common input receipts, intervals or attribution failed'}
    $files=@(Get-ChildItem $dir -File | Where-Object {$_.Name -notlike '*.exe' -and $_.Extension -ne '.partial' -and $_.Name -ne 'done.txt'} | ForEach-Object Name)
    & tar -czf "$base/atom-step-a378.partial" -C $dir @files adapter tables
    if($LASTEXITCODE){throw 'cannot archive atom study'}
    Move-Item -Force "$base/atom-step-a378.partial" "$base/atom-step-a378.tar.gz"
    Write-Json "$dir/done.txt" @{status='DONE';archive_sha=Hex "$base/atom-step-a378.tar.gz"}
}finally{if($testCore){$testCore.Dispose()};if($lock){$lock.Dispose()}}
