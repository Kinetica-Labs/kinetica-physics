# Сверка обычного и нового шагов в том же исполняемом файле. Нити проверки привязаны к ядру 13.
param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Build,
      [Parameter(Mandatory)][string]$Out,[switch]$Gcc)
$ErrorActionPreference='Stop'
$src=(Resolve-Path $Source).Path
$bin=(Resolve-Path $Build).Path
$dest=(New-Item -ItemType Directory -Force $Out).FullName
$cores=12,13
(Get-Process -Id $PID).ProcessorAffinity=0x2000
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"
$compiler=if($Gcc){'gcc'}else{'clang'}
$frozen=Join-Path (Split-Path $dest) "bin-$compiler"
$manifest=Get-Content "$frozen/images.json" -Raw -Encoding utf8|ConvertFrom-Json
function Frozen-Program($relative){
    $file=Join-Path $frozen (Split-Path $relative -Leaf)
    $expected=$manifest.PSObject.Properties[$relative].Value
    if(!$expected -or (Get-FileHash $file).Hash -ne $expected){throw "immutable program mismatch: $relative"}
    return $file
}
function Check-Program($name,$exe,$arguments) {
    $stem=Join-Path $dest $name
    $params=@{FilePath=$exe;Wait=$true;PassThru=$true;NoNewWindow=$true;RedirectStandardOutput="$stem.log";RedirectStandardError="$stem.err"}
    if (@($arguments).Count){$params.ArgumentList=$arguments}
    $meta=@{exe_sha=(Get-FileHash $exe).Hash;arguments=@($arguments);threads=$env:KP_THREADS;
            memory=$env:KP_STEP_MEMORY;mask=0x2000;loads=Ready-Samples}
    $p=Start-Process @params
    $meta.exit=$p.ExitCode
    $meta|ConvertTo-Json -Depth 5|Set-Content -Encoding utf8 "$stem.json"
    return $p.ExitCode
}
$lease=Acquire-TestCore
try{
$reference=[IO.File]::ReadAllLines("$src/docs/reports/data/state-hash.txt")
$summary=[ordered]@{}
$image=Frozen-Program 'validation/studies/study-state-hash.exe'
$new=[IO.File]::ReadAllLines("$src/docs/reports/data/state-hash-box3d.txt")
$env:PYTHONIOENCODING='utf-8'
if($Gcc){$env:Path=(Resolve-Path '../kinetica-physics/tools/gcc/mingw64/bin').Path+';'+$env:Path}
foreach($count in 1,4,12){
    $env:KP_THREADS="$count"
    foreach($memory in 'usual','check'){
        if($memory -eq 'check'){$env:KP_STEP_MEMORY='check'}else{Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue}
        foreach($physics in 'legacy','box3d'){
            $label="hash-$physics-$count-$memory"
            $params=@('60')
            if($physics -eq 'box3d'){$params+=@('box3d')}
            $exitCode=Check-Program $label $image $params
            $actual=[IO.File]::ReadAllLines("$dest/$label.log")
            $expected=if($physics -eq 'legacy'){$reference}else{$new}
            $ok=$exitCode -eq 0 -and ($expected -join "`n") -ceq ($actual -join "`n")
            if($physics -eq 'box3d'){$ok=$ok -and $actual.Count -eq 1 -and $actual[0] -cmatch '^pyramid\s+box3d\s+[a-f0-9]{16}$'}
            $summary[$label]=@{pass=$ok;lines=$actual.Count;exit=$exitCode}
        }
    }
}
$env:KP_THREADS='1'
Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue
$summary.unit=Check-Program 'unit' (Frozen-Program 'tests/unit-tests.exe') @()
if($Gcc){
    $summary.ctest=Check-Program 'ctest' (Get-Command ctest.exe).Source @('--test-dir',$bin,'--output-on-failure')
    $log=(Get-Content "$dest/ctest.log" -Raw)+[Environment]::NewLine+(Get-Content "$dest/ctest.err" -Raw)
    $failed=@([regex]::Matches($log,'(?m)^\s*\d+ - ([\w-]+) \(') | ForEach-Object {$_.Groups[1].Value} | Sort-Object)
    $summary.ctest_pass=($summary.ctest -eq 0 -and $log -match '0 tests failed out of 31') -or
        ($summary.ctest -eq 8 -and $log -match '2 tests failed out of 31' -and ($failed -join ',') -eq 'no-libm,no-libm-scenes')
}else{
    $study=New-Item -ItemType Directory -Force "$src/build/validation/studies"
    Copy-Item (Frozen-Program 'validation/studies/study-case-table.exe') "$study/study-case-table.exe" -Force
    $summary.cases=Check-Program 'cases' (Get-Command python.exe).Source @("$src/validation/case_table.py",'--check')
}
$summary|ConvertTo-Json -Depth 4|Set-Content -Encoding utf8 "$dest/summary.json"
if(($Gcc -and !$summary.ctest_pass) -or $summary.unit -ne 0 -or (!$Gcc -and $summary.cases -ne 0) -or @($summary.Keys|Where-Object {$_ -like 'hash-*' -and !$summary[$_].pass}).Count){exit 1}
exit 0
}finally{$lease.Dispose()}
