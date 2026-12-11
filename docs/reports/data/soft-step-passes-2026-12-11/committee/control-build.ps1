# Контрольные сборки P1 и P2: та же исполняемая работа, что у U5 (6f80b15), другая раскладка кода (P1) и памяти шага (P2).
# Наборы файлов — run\states\P1 и P2; программы — run\bin\P1 и P2. В конце в дерево возвращаются файлы U5 (без сборки).
(Get-Process -Id $PID).ProcessorAffinity = 0xC00
$root = 'C:\Users\sshuser\CODE\kinetica-fable'
Set-Location $root
Remove-Item Env:EDITOR_SCENE, Env:FRAMES, Env:TRACE, Env:POSES_OUT, Env:KP_THREADS, Env:B3_SPLIT, Env:BENCH, Env:KP_STEP_MEMORY -EA SilentlyContinue
function Apply($state) {
  $from = "$root\run\states\$state"
  $changed = 0
  foreach ($f in Get-ChildItem $from -Recurse -File) {
    $rel = $f.FullName.Substring($from.Length + 1)
    $to = Join-Path $root $rel
    if (-not (Test-Path $to) -or (Get-FileHash $f.FullName -Algorithm SHA1).Hash -ne (Get-FileHash $to -Algorithm SHA1).Hash) {
      Copy-Item $f.FullName $to -Force
      (Get-Item $to).LastWriteTime = Get-Date
      $changed++
    }
  }
  return $changed
}
$hot = 'solveDenseBlock|solveNormals|SoftContact6follow|faceAxis|responseMatrix|UpdatedCholesky6append|solveComplementarity'
function Places($exe) { & llvm-nm --defined-only $exe 2>&1 | ForEach-Object { "$_" } | Where-Object { $_ -match $hot -and $_ -notmatch 'lambda|\$_' } | Sort-Object { ($_ -split ' ')[2] } | ForEach-Object { ($_ -split ' ')[0].Substring(8) + ' ' + ($_ -split ' ')[2].Substring(0, [Math]::Min(60, ($_ -split ' ')[2].Length)) } }
'PLACES U5'; Places "$root\run\bin\U5\compare-ours.exe"
foreach ($state in 'P1', 'P2') {
  $changed = Apply $state
  $b = cmake --build build --target compare-ours study-state-hash -j 2 2>&1
  $code = $LASTEXITCODE
  $b | Select-String -Pattern ' error |\*\*\*' | Select-Object -First 10
  "STATE $state changed=$changed BUILD_EXIT=$code " + (Get-Date).ToString('HH:mm:ss')
  if ($code -ne 0) { break }
  $bin = "$root\run\bin\$state"
  New-Item -ItemType Directory -Force $bin | Out-Null
  Copy-Item build\validation\engines\compare-ours.exe, build\validation\studies\study-state-hash.exe $bin -Force
  'BIN ' + $state + ' ' + (Get-FileHash "$bin\compare-ours.exe" -Algorithm SHA1).Hash.Substring(0, 12)
  foreach ($t in '1', '12') {
    $env:KP_THREADS = $t
    $h = & "$bin\study-state-hash.exe" 60 2>&1 | ForEach-Object { "$_" }
    $d = Compare-Object $h (Get-Content -Encoding UTF8 docs\reports\data\state-hash.txt)
    "CHECK $state HASH threads=$t lines=" + @($h).Count + ' diff=' + @($d).Count
  }
  Remove-Item Env:KP_THREADS -EA SilentlyContinue
  "PLACES $state"; Places "$bin\compare-ours.exe"
}
'RESTORE U5 changed=' + (Apply 'U5')
'CONTROL_BUILD_DONE ' + (Get-Date).ToString('HH:mm:ss')
