param([Parameter(Mandatory)][string]$Revision,[string]$Physics=$Revision,[switch]$Gcc,[string]$BuildDirectory,[string]$SourceDirectory)
$ErrorActionPreference='Stop'
$base=(Resolve-Path raw/box9).Path
$src=if($SourceDirectory){(Resolve-Path $SourceDirectory).Path}else{Join-Path $base 'src'}
$compiler='clang'
if($Gcc){$compiler='gcc';$env:Path=(Resolve-Path '../kinetica-physics/tools/gcc/mingw64/bin').Path+';'+$env:Path}
$bin=if($BuildDirectory){$BuildDirectory}else{Join-Path $base $compiler}
$out=(New-Item -Force -ItemType Directory "$base/$Physics/bin-$compiler").FullName
$cxx=if($Gcc){(Get-Command g++.exe).Source}else{(Get-Command clang++.exe).Source}
$argsCmake=@('-S',$src,'-B',$bin,'-G','MinGW Makefiles','-DCMAKE_BUILD_TYPE=Release',"-DCMAKE_CXX_COMPILER=$cxx",'-DKP_GPU=OFF')
# PowerShell 5 записывает предупреждения компилятора в поток stderr.
$process=Get-Process -Id $PID
$previousMask=$process.ProcessorAffinity
$buildMask=0xC00
try{
    $process.ProcessorAffinity=$buildMask
    $ErrorActionPreference='Continue'
    & cmake @argsCmake > "$out/configure.log" 2>&1
    if($LASTEXITCODE -ne 0){Get-Content "$out/configure.log" -Tail 12;exit 1}
    $targets=@()
    if(!$Gcc){$targets=@('--target','compare-ours','compare-pose-overlap','study-state-hash','unit-tests','study-case-table')}
    & cmake --build $bin -j 2 @targets > "$out/build.log" 2>&1
    if($LASTEXITCODE -ne 0){Get-Content "$out/build.log" -Tail 20;exit 1}
}finally{$process.ProcessorAffinity=$previousMask}
$ErrorActionPreference='Stop'
$hashes=[ordered]@{revision=$Revision;physics_revision=$Physics;compiler=$cxx;compiler_version=(& $cxx --version | Select-Object -First 1);build_affinity=$buildMask}
foreach($file in 'validation/engines/compare-ours.exe','validation/engines/compare-pose-overlap.exe','validation/studies/study-state-hash.exe','tests/unit-tests.exe','validation/studies/study-case-table.exe'){
    Copy-Item "$bin/$file" $out -Force
    $hashes[$file]=(Get-FileHash "$bin/$file").Hash
}
$hashes | ConvertTo-Json | Set-Content -Encoding utf8 "$out/images.json"
Write-Output "$Revision $compiler BUILD_OK"
exit 0
