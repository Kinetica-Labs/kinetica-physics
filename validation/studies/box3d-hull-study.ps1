param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Build,
      [Parameter(Mandatory)][string]$Control,[Parameter(Mandatory)][string]$Out)
$ErrorActionPreference='Stop'
(Get-Process -Id $PID).ProcessorAffinity=0x2000
$src=(Resolve-Path $Source).Path
$bin=(Resolve-Path $Build).Path
$control=(Resolve-Path $Control).Path
$dir=(New-Item -Force -ItemType Directory $Out).FullName
$exe="$dir/compare-matched-hulls.exe"
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$box=(Resolve-Path '../kinetica-gpu/build-box3d-mt/src/libbox3d.a').Path
$library="$bin/src/libkinetica-physics.a"
$ErrorActionPreference='Continue'
& clang++ -O3 -DNDEBUG -ffp-contract=off -std=c++17 -DKP_MATCH_REFERENCE_HULLS "-I$src/include" "-I$ref/include" "$src/validation/engines/ours.cpp" $library $box -lpthread -o $exe > "$dir/build.log" 2>&1
if($LASTEXITCODE){Get-Content "$dir/build.log" -Tail 25;exit 1}
$ErrorActionPreference='Stop'
Copy-Item "$control/bin-clang/compare-pose-overlap.exe" $dir -Force
@{library=(Get-FileHash $library).Hash;box_library=(Get-FileHash $box).Hash;matched=(Get-FileHash $exe).Hash;
    control=(Get-FileHash "$control/bin-clang/compare-ours.exe").Hash;compiler=(& clang++ --version|Select-Object -First 1)
} | ConvertTo-Json | Set-Content -Encoding utf8 "$dir/images.json"
foreach($phase in 'overlap','long'){
    & "$src/validation/studies/box3d-rounds.ps1" -Candidate $exe -Out "$dir/$phase" -Phase $phase
    if(!(Test-Path "$dir/$phase/done.txt")){throw "incomplete hull study $phase"}
}
& python "$src/validation/studies/box3d_hull_results.py" $control $dir
exit $LASTEXITCODE
