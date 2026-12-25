# Абляции M2 (docs/reports/gpu-m2-2026-11-25.md): у полной сборки gpu-cubes выключается по одной детали; итоговые строки
# JSON — в ablation.jsonl. Запуск на свободной машине из каталога сборки: build/remote/rrun.sh ".\validation\studies\gpu_ablation.ps1"
$ErrorActionPreference = "Continue"
$out = "ablation.jsonl"; Remove-Item $out -ErrorAction SilentlyContinue
$keys = @("KP_NO_CARRY","KP_NO_WARM","KP_NO_RELAX","KP_RECYCLE_MM","KP_SPECULATIVE_MM","BENCH","KP_LABEL")
$cases = @(
  @{label="полная сборка"; env=@{}},
  @{label="без тёплого старта между кадрами"; env=@{KP_NO_CARRY="1"}},
  @{label="без тёплого старта на подшагах"; env=@{KP_NO_WARM="1"}},
  @{label="без расслабления"; env=@{KP_NO_RELAX="1"}},
  @{label="без постоянной площадки"; env=@{KP_RECYCLE_MM="0"}},
  @{label="без запаса сближения"; env=@{KP_SPECULATIVE_MM="0"}}
)
$scenes = @(
  @{name="pyramid"; bench="30"; args=@("0","300","4","0","30"); alt=@("0","300","8","0","60"); altLabel="8 подшагов, 60 Гц"},
  @{name="rain"; bench=$null; args=@("100000","240","8","10","60"); alt=@("100000","240","4","10","30"); altLabel="4 подшага, 30 Гц"}
)
$env:KP_STAGES = "1"
foreach ($scene in $scenes) {
  $all = $cases + @(@{label=$scene.altLabel; env=@{}; alt=$true})
  foreach ($case in $all) {
    foreach ($k in $keys) { Remove-Item "Env:$k" -ErrorAction SilentlyContinue }
    if ($scene.bench) { $env:BENCH = $scene.bench }
    foreach ($k in $case.env.Keys) { Set-Item "Env:$k" $case.env[$k] }
    $env:KP_LABEL = $case.label
    $a = if ($case.alt) { $scene.alt } else { $scene.args }
    $line = & .\build\gpu\gpu-cubes.exe @a 2>&1 | Where-Object { $_ -like '{*' } | Select-Object -Last 1
    Add-Content -Encoding utf8 $out $line
    $line
  }
}
