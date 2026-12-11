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
$reference=[IO.File]::ReadAllLines("$src/docs/reports/data/state-hash.txt")
$summary=[ordered]@{}
$image="$bin/validation/studies/study-state-hash.exe"
$new=$null
$env:PYTHONIOENCODING='utf-8'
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
            if($physics -eq 'box3d' -and $null -eq $new){$new=$actual}
            $expected=if($physics -eq 'legacy'){$reference}else{$new}
            $ok=$exitCode -eq 0 -and ($expected -join "`n") -ceq ($actual -join "`n")
            if($physics -eq 'box3d'){$ok=$ok -and $actual.Count -eq 1 -and $actual[0] -cmatch '^pyramid\s+box3d\s+[a-f0-9]{16}$'}
            $summary[$label]=@{pass=$ok;lines=$actual.Count;exit=$exitCode}
        }
    }
}
$env:KP_THREADS='1'
Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue
$summary.unit=Check-Program 'unit' "$bin/tests/unit-tests.exe" @()
if($Gcc){
    $summary.ctest=Check-Program 'ctest' (Get-Command ctest.exe).Source @('--test-dir',$bin,'--output-on-failure')
}else{
    $study=New-Item -ItemType Directory -Force "$src/build/validation/studies"
    Copy-Item "$bin/validation/studies/study-case-table.exe" "$study/study-case-table.exe" -Force
    $summary.cases=Check-Program 'cases' (Get-Command python.exe).Source @("$src/validation/case_table.py",'--check')
}
$summary|ConvertTo-Json -Depth 4|Set-Content -Encoding utf8 "$dest/summary.json"
if($summary.unit -ne 0 -or (!$Gcc -and $summary.cases -ne 0) -or @($summary.Keys|Where-Object {$_ -like 'hash-*' -and !$summary[$_].pass}).Count){exit 1}
