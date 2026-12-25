# Запуск на свободной машине из каталога сборки: build/remote/rrun.sh ".\validation\studies\gpu_stability.ps1"; строки JSON — в stability.jsonl.
# Устойчивость M2: ряды по времени (раз в 30 кадров) для дождя и одиночной колонны при разных настройках.
$out = "stability.jsonl"; Remove-Item $out -ErrorAction SilentlyContinue
$keys = @("KP_SCENE","KP_JITTER_MM","KP_RECYCLE_MM","KP_LABEL","KP_STAGES")
$env:KP_SERIES = "1"; $env:KP_REPORT_EVERY = "30"
$cases = @(
  @{label="дождь как есть"; args=@("100000","600","8","10","60"); env=@{}},
  @{label="дождь без сдвига вбок"; args=@("100000","600","8","10","60"); env=@{KP_JITTER_MM="0"}},
  @{label="дождь, 16 подшагов, 120 Гц"; args=@("100000","600","16","10","120"); env=@{}},
  @{label="дождь без постоянной площадки"; args=@("100000","600","8","10","60"); env=@{KP_RECYCLE_MM="0"}},
  @{label="колонна как есть"; args=@("10","1200","8","0","60"); env=@{KP_SCENE="column"}},
  @{label="колонна без сдвига вбок"; args=@("10","1200","8","0","60"); env=@{KP_SCENE="column"; KP_JITTER_MM="0"}},
  @{label="колонна, 16 подшагов, 120 Гц"; args=@("10","1200","16","0","120"); env=@{KP_SCENE="column"}}
)
foreach ($case in $cases) {
  foreach ($k in $keys) { Remove-Item "Env:$k" -ErrorAction SilentlyContinue }
  foreach ($k in $case.env.Keys) { Set-Item "Env:$k" $case.env[$k] }
  $env:KP_LABEL = $case.label
  $a = $case.args
  & .\build\gpu\gpu-cubes.exe @a 2>&1 | Where-Object { $_ -like '{*' } | Add-Content -Encoding utf8 $out
  "$($case.label): готово"
}
