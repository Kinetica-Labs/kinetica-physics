# Одна блокировка на стенде охватывает сборку, оба двигателя, оракул поз и проверки.
param([Parameter(Mandatory)][ValidatePattern('^[a-f0-9]{7,40}$')][string]$Revision,
      [Parameter(Mandatory)][string]$SourceArchive,[switch]$IsolatedSource)
$ErrorActionPreference='Stop'
(Get-Process -Id $PID).ProcessorAffinity=0x2000
$base=(Resolve-Path raw/box9).Path
$archive=(Resolve-Path $SourceArchive).Path
$out=Join-Path $base $Revision
$src=if($IsolatedSource){Join-Path $out 'src'}else{Join-Path $base 'src'}
$clangBuild=if($IsolatedSource){Join-Path $out 'build-clang'}else{Join-Path $base 'clang'}
$studies=Join-Path $src 'validation/studies'

function Acquire-Core {
    $file=Join-Path $base 'solver-core13.lock'
    while($true){
        try{return [IO.File]::Open($file,'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException] {
            if(($_.Exception.HResult -band 65535) -notin 32,33){throw}
            Start-Sleep -Seconds 5
        }
    }
}
function Run-Phase($name){
    & "$studies/box3d-rounds.ps1" -Candidate "$out/bin-clang/compare-ours.exe" -Out "$out/$name" -Phase $name
    if(!(Test-Path "$out/$name/done.txt")){throw "incomplete $name"}
}
function Freeze-Programs($name){
    $gcc=$name -eq 'gcc'
    $build=if($gcc){"$out/build-gcc"}else{$clangBuild}
    if(!(Test-Path "$out/bin-$name/images.json")){
        & "$studies/box3d-build.ps1" -Revision $Revision -Gcc:$gcc -BuildDirectory $build -SourceDirectory $src
        if($LASTEXITCODE){throw "build $name"}
    }
    $dir="$out/bin-$name"
    $manifest=Get-Content "$dir/images.json" -Raw -Encoding utf8 | ConvertFrom-Json
    if($manifest.revision -ne $Revision){throw "wrong $name build"}
    foreach($program in $manifest.PSObject.Properties | Where-Object Name -like '*.exe'){
        $path=Join-Path $dir (Split-Path $program.Name -Leaf)
        if((Get-FileHash $path).Hash -ne $program.Value){throw "frozen image changed: $path"}
    }
}
function Save-Result($name,[string[]]$files){
    & tar -czf "$base/$Revision-$name.partial" -C $out @files
    if($LASTEXITCODE){throw "archive $name"}
    Move-Item -Force "$base/$Revision-$name.partial" "$base/$Revision-$name.tar.gz"
    Write-Output "$Revision $name archived"
}
function Checks($name){
    $build=if($name -eq 'gcc'){"$out/build-gcc"}else{$clangBuild}
    & "$studies/box3d-checks.ps1" -Source $src -Build $build -Out "$out/checks-$name" -Gcc:($name -eq 'gcc')
    $exitCode=$LASTEXITCODE
    Save-Result "checks-$name" @("checks-$name","bin-$name/images.json","bin-$name/build.log","bin-$name/configure.log")
    return $exitCode
}

$lock=$null
if(!$IsolatedSource){$lock=Acquire-Core}
try{
    $null=New-Item -ItemType Directory -Force $out
    $null=New-Item -ItemType Directory -Force $src
    $digest=(Get-FileHash $archive).Hash
    $receipt=Join-Path $out 'archive.sha256'
    if((Test-Path $receipt) -and (Get-Content $receipt -Raw).Trim() -ne $digest){throw 'source archive changed'}
    & tar -xzmf $archive -C $src
    if($LASTEXITCODE){throw 'extract source'}
    $digest | Set-Content -Encoding ascii $receipt
    Freeze-Programs 'clang'
    if(!$lock){$lock=Acquire-Core}
    Run-Phase 'stages'
    & python "$studies/box3d_phase_results.py" $out
    if($LASTEXITCODE){throw 'invalid stages'}
    Save-Result 'stages' @('stages','tables/phases.md','tables/packing.md','archive.sha256')
    foreach($name in 'time','overlap','long'){Run-Phase $name}
    & python "$studies/box3d_results.py" $out
    if($LASTEXITCODE){throw 'invalid timing or quality data'}
    Save-Result 'raw' @('time','overlap','long','tables','archive.sha256')
    $clang=Checks 'clang' | Select-Object -Last 1
    Freeze-Programs 'gcc'
    $gcc=Checks 'gcc' | Select-Object -Last 1
    if($clang -ne 0 -or $gcc -ne 0){throw "correctness gates clang=$clang gcc=$gcc"}
}finally{if($lock){$lock.Dispose()}}
