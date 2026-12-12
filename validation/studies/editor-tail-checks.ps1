# Проверка уже собранной физики на том же ядре, по эталону из переданного снимка.
param([Parameter(Mandatory)][string]$Build, [Parameter(Mandatory)][string]$Source,
      [Parameter(Mandatory)][string]$Out, [int[]]$Threads = @(1,4,12))
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/stand-core.ps1"
[Console]::OutputEncoding = [Text.Encoding]::UTF8
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
New-Item -ItemType Directory -Force $Out | Out-Null
$reference = @(Get-Content -Encoding utf8 "$Source/docs/reports/data/state-hash.txt")
$results = @()
$failures = 0
foreach ($memory in 'default','check') {
    if ($memory -eq 'check') { $env:KP_STEP_MEMORY = 'check' }
    else { Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue }
    $env:KP_THREADS='1'
    $load = Wait-EditorCore 25
    & "$Build/tests/unit-tests.exe" | Out-File -Encoding utf8 "$Out/unit-$memory.txt"
    $code = $LASTEXITCODE
    $results += "unit $memory threads=1 exit=$code load=$load"
    if ($code) { ++$failures }
    foreach ($n in $Threads) {
        $env:KP_THREADS="$n"
        $load = Wait-EditorCore 25
        $file = "$Out/hash-$memory-$n.txt"
        & "$Build/validation/studies/study-state-hash.exe" 60 | Out-File -Encoding utf8 $file
        $code = $LASTEXITCODE
        $actual = @(Get-Content -Encoding utf8 $file)
        $diff = @(Compare-Object $reference $actual -SyncWindow 0 -CaseSensitive).Count
        $results += "hash $memory threads=$n rows=$($actual.Count) differing=$diff exit=$code load=$load"
        if ($code -or $diff -or $actual.Count -ne $reference.Count) { ++$failures }
    }
}
$results | Set-Content -Encoding utf8 "$Out/results.txt"
if ($failures) { throw "$failures verification failures" }
