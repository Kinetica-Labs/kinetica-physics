param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Build,[Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
(Get-Process -Id $PID).ProcessorAffinity=0x2000
$src=(Resolve-Path $Source).Path
$lib=(Resolve-Path "$Build/src/libkinetica-physics.a").Path
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$box=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$out=(New-Item -Force -ItemType Directory $Out).FullName
$eng="$src/validation/engines"
$opts=@('-O3','-DNDEBUG','-ffp-contract=off','-DKP_BOX_CONTACT_PROBE')
$ErrorActionPreference='Continue'
& clang @opts '-DBOX3D_VALIDATE' '-std=gnu17' "-I$ref/src" "-I$ref/include" -c "$eng/box_probe_state.c" -o "$out/state.obj" > "$out/build-c.log" 2>&1
if($LASTEXITCODE -ne 0){Get-Content "$out/build-c.log" -Tail 25;exit 1}
& clang++ @opts '-std=c++17' "-I$ref/include" "$eng/box3d.cpp" "$out/state.obj" $box -lpthread -o "$out/box.exe" > "$out/build-box.log" 2>&1
if($LASTEXITCODE -ne 0){Get-Content "$out/build-box.log" -Tail 25;exit 1}
& clang++ @opts '-std=c++17' "-I$src/include" "$eng/ours.cpp" $lib -lpthread -o "$out/ours.exe" > "$out/build-ours.log" 2>&1
if($LASTEXITCODE -ne 0){Get-Content "$out/build-ours.log" -Tail 25;exit 1}
$ErrorActionPreference='Stop'
$sources=@{}
foreach($file in 'box3d.cpp','ours.cpp','BoxContactProbe.h','KineticaContactProbe.h','FrameFpProbe.h','box_probe_state.c'){
    $sources[$file]=(Get-FileHash "$eng/$file").Hash
}
@{sources=$sources;library=(Get-FileHash $lib).Hash;box_library=(Get-FileHash $box).Hash;ours=(Get-FileHash "$out/ours.exe").Hash;box=(Get-FileHash "$out/box.exe").Hash} | ConvertTo-Json | Set-Content -Encoding utf8 "$out/images.json"
$cores=12,13
. "$PSScriptRoot/formal-load.ps1"
$env:KP_THREADS='1';$env:TRACE='1';$env:FRAMES='600';$env:B3_SPLIT='1';$env:KP_PROBE_BODY='4';$env:KP_PROBE_LAST='45'
$scenes=@('editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64','stack-pyr140','stack-pyr285','stack-pyr385','stack-towers200','column100','column400','stack-pyr385-j','stack-towers200-j','column400-j')
for($i=0;$i -lt $scenes.Count;$i++){
    $scene=$scenes[$i]
    $env:EDITOR_SCENE=(Resolve-Path "../kp-scenes/$scene.txt").Path
    $order=@('box','ours','flush')
    for($j=0;$j -lt $order.Count;$j++){
        $id=$order[($i+$j)%3]
        $stem="$out/$scene-$id"
        $env:KP_CONTACT_PROBE="$stem.csv"
        if($id -eq 'flush'){$env:KP_PROBE_FLUSH='1'}else{Remove-Item Env:KP_PROBE_FLUSH -ErrorAction SilentlyContinue}
        if($id -eq 'box'){$exe="$out/box.exe";$argsRun=@('32','240','480');$env:B3_TOUCH='1'}else{$exe="$out/ours.exe";$argsRun=@('realtime','32','--box3d');Remove-Item Env:B3_TOUCH -ErrorAction SilentlyContinue}
        $meta=@{sha=(Get-FileHash $exe).Hash;scene_sha=(Get-FileHash $env:EDITOR_SCENE).Hash;loads=Ready-Samples;arguments=$argsRun;affinity=8192}
        $p=Start-Process -FilePath $exe -ArgumentList $argsRun -PassThru -Wait -NoNewWindow -RedirectStandardOutput "$stem.log" -RedirectStandardError "$stem.err"
        if($p.ExitCode -ne 0){throw "$scene $id exit $($p.ExitCode)"}
        $meta.log_sha=(Get-FileHash "$stem.log").Hash;$meta.csv_sha=(Get-FileHash "$stem.csv").Hash
        $meta|ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.json"
    }
}
'DONE'|Set-Content -Encoding ascii "$out/done.txt"
