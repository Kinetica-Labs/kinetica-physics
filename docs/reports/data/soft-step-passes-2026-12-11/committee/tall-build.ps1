# КАМЕНЬ для codex-tall: две программы из его исходников, собранные мной. База — git archive 3e769e0 (каталог tall), итог — она же
# с его ContactSystem.cpp (SHA-256 e4a634d6…). Одно дерево сборки: сначала база, затем подмена файла и пересборка. Ядра 10 и 11.
(Get-Process -Id $PID).ProcessorAffinity = 0xC00
Set-Location 'C:\Users\sshuser\CODE\kinetica-fable\tall'
$file = 'src\dynamics\event_driven\ContactSystem.cpp'
'BASE SRC ' + (Get-FileHash $file -Algorithm SHA256).Hash.ToLower()
'FINAL SRC ' + (Get-FileHash ..\run\tall-final\ContactSystem.cpp -Algorithm SHA256).Hash.ToLower()
$c = cmake -B build -G 'MinGW Makefiles' -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=clang++ -DKP_GPU=OFF 2>&1
"CONFIGURE_EXIT=$LASTEXITCODE"
foreach ($kind in 'base', 'final') {
  if ($kind -eq 'final') { Copy-Item ..\run\tall-final\ContactSystem.cpp $file -Force; (Get-Item $file).LastWriteTime = Get-Date }
  foreach ($target in 'compare-ours', 'study-state-hash') {
    $b = cmake --build build --target $target -j 2 2>&1
    "TALL $kind $target BUILD_EXIT=$LASTEXITCODE " + (Get-Date).ToString('HH:mm:ss')
    $b | Select-String -Pattern ' error |\*\*\*' | Select-Object -First 10
  }
  $dest = "..\run\bin\tall-$kind"
  New-Item -ItemType Directory -Force $dest | Out-Null
  Copy-Item build\validation\engines\compare-ours.exe, build\validation\studies\study-state-hash.exe $dest -Force
  'TALL ' + $kind + ' SRC ' + (Get-FileHash $file -Algorithm SHA256).Hash.ToLower().Substring(0, 16) + ' EXE ' + (Get-FileHash "$dest\compare-ours.exe" -Algorithm SHA1).Hash.Substring(0, 12)
  # Ответ шага против эталона ветки: 1 и 12 потоков, и с затиранием памяти шага.
  foreach ($t in '1', '12') {
    $env:KP_THREADS = $t
    $h = & "$dest\study-state-hash.exe" 60 2>&1 | ForEach-Object { "$_" }
    $d = Compare-Object $h (Get-Content -Encoding UTF8 docs\reports\data\state-hash.txt)
    "TALL $kind HASH threads=$t lines=" + @($h).Count + ' diff=' + @($d).Count
    Set-Content -Encoding UTF8 "..\run\tall-hash-$kind-$t.txt" $h
  }
  $env:KP_THREADS = '4'; $env:KP_STEP_MEMORY = 'check'
  $h = & "$dest\study-state-hash.exe" 60 2>&1 | ForEach-Object { "$_" }
  $d = Compare-Object $h (Get-Content -Encoding UTF8 docs\reports\data\state-hash.txt)
  "TALL $kind HASH memcheck threads=4 lines=" + @($h).Count + ' diff=' + @($d).Count
  Set-Content -Encoding UTF8 "..\run\tall-hash-$kind-check.txt" $h
  Remove-Item Env:KP_STEP_MEMORY, Env:KP_THREADS -EA SilentlyContinue
}
foreach ($t in '1', '12', 'check') {
  $d = Compare-Object (Get-Content -Encoding UTF8 "..\run\tall-hash-base-$t.txt") (Get-Content -Encoding UTF8 "..\run\tall-hash-final-$t.txt")
  "TALL HASH base против final ($t): строк " + @(Get-Content "..\run\tall-hash-base-$t.txt").Count + ', различий ' + @($d).Count
}
'TALL_BUILD_DONE ' + (Get-Date).ToString('HH:mm:ss')
