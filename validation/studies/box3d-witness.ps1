# Сохраняются оба бинарных оракула и траектории прежнего опыта. Меняется только исполняемый файл прибора.
param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Library,
      [Parameter(Mandatory)][string]$Control,[Parameter(Mandatory)][string]$Frozen,[Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
$src=(Resolve-Path $Source).Path
$library=(Resolve-Path $Library).Path
$control=(Resolve-Path $Control).Path
$base=(Resolve-Path raw/box9).Path
$dir=(New-Item -Force -ItemType Directory $Out).FullName
$box=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$studies="$src/validation/studies"
$cores=12,13
. "$studies/formal-load.ps1"
$exe="$dir/compare-pose-witness.exe"
$worker=Get-Process -Id $PID
$worker.ProcessorAffinity=0xc00
$ErrorActionPreference='Continue'
& clang++ -O3 -DNDEBUG -std=c++17 -ffp-contract=off "-I$src/include" "-I$ref/include" "$src/validation/engines/pose_contacts.cpp" $library $box -lpthread -o $exe > "$dir/build.log" 2>&1
if($LASTEXITCODE){Get-Content "$dir/build.log" -Tail 35;exit 1}
$ErrorActionPreference='Stop'
$worker.ProcessorAffinity=0x2000
while(!(Test-Path "$Frozen/done.txt")){ Start-Sleep -Seconds 10 }
$frozen=(Resolve-Path $Frozen).Path
$before=Get-Content "$frozen/images.json" -Raw -Encoding utf8 | ConvertFrom-Json
$images=@{library=(Get-FileHash $library).Hash;box_library=(Get-FileHash $box).Hash;probe=(Get-FileHash $exe).Hash;
          reference_probe=$before.probe;trajectory=$before.trajectory;build_mask=3072;affinity=8192;compiler=(& clang++ --version|Select-Object -First 1)}
if($images.library -ne $before.library -or $images.box_library -ne $before.box_library){throw 'one of the query libraries differs from the previous replay'}
$images|ConvertTo-Json|Set-Content -Encoding utf8 "$dir/images.json"
function Replay-PoseFile($file){
    $poseStem=$file.FullName -replace '\.poses$',''
    $p=Get-Content "$poseStem.json" -Raw -Encoding utf8|ConvertFrom-Json
    $stem="$dir/$($p.scene)-$($p.program)"
    $saved=Get-Content "$frozen/$($p.scene)-$($p.program).json" -Raw -Encoding utf8|ConvertFrom-Json
    $poseSha=(Get-FileHash $file.FullName).Hash
    if($poseSha -ne $saved.pose_sha -or (Get-FileHash $p.scene_file).Hash -ne $saved.scene_sha){throw "pose/scene changed $stem"}
    if((Test-Path "$stem.json")){
        $old=Get-Content "$stem.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($old.probe -ne $images.probe -or $old.pose_sha -ne $poseSha -or (Get-FileHash "$stem.jsonl").Hash -ne $old.witness_sha -or (Get-FileHash "$stem.csv").Hash -ne $saved.result_sha){throw "changed evidence $stem"}
        return
    }
    $meta=@{scene=$p.scene;program=$p.program;probe=$images.probe;pose_sha=$poseSha;scene_sha=$saved.scene_sha;loads=Ready-Samples}
    & $exe $p.scene_file $file.FullName "$stem.csv" 600 "$stem.jsonl"
    if($LASTEXITCODE -or (Get-FileHash "$stem.csv").Hash -ne $saved.result_sha){throw "fresh keys changed $stem"}
    $meta.witness_sha=(Get-FileHash "$stem.jsonl").Hash
    $meta.counts_sha=$saved.result_sha
    $meta|ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.json"
}
$lock=$null
try{
    while(!$lock){try{$lock=[IO.File]::Open("$base/solver-core13.lock",'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{if(($_.Exception.HResult -band 65535) -notin 32,33){throw};Start-Sleep -Seconds 5}}
    $env:KP_THREADS='1'
    foreach($folder in "$control/overlap","$frozen/poses"){
        foreach($file in Get-ChildItem "$folder/1-*.poses"|Sort-Object Name){Replay-PoseFile $file}
    }
    & python "$studies/box3d_witness_results.py" $frozen $dir
    if($LASTEXITCODE){throw 'witness consistency check'}
    'DONE'|Set-Content -Encoding ascii "$dir/done.txt"
    $archive=Split-Path -Leaf $dir
    & tar --exclude=compare-pose-witness.exe -czf "$base/$archive.partial" -C $dir .
    if($LASTEXITCODE){throw 'archive witness data'}
    Move-Item -Force "$base/$archive.partial" "$base/$archive.tar.gz"
}finally{if($lock){$lock.Dispose()}}
