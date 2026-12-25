# Сырые строки рисунков AVBD (validation/studies/avbd_figures.py, отчёт docs/reports/gpu-avbd-roadmap-2026-11-26.md): прибор
# gpu-block (CPU, double) в вариантах H123–H126. Запуск на свободной машине из корня дерева:
#   powershell -NoProfile -ExecutionPolicy Bypass -File validation\studies\gpu_avbd.ps1
# Пишет docs/reports/data/gpu-avbd-checks-2026-11-26.jsonl (проверки) и gpu-avbd-series-2026-11-26.jsonl (ряды по кадрам).
$checks = "docs/reports/data/gpu-avbd-checks-2026-11-26.jsonl"; $series = "docs/reports/data/gpu-avbd-series-2026-11-26.jsonl"
$variants = @(
  @{label="по телам (A1)"; global="0"; slack="1e9"; iterations="4"},
  @{label="по телам, 8 итераций"; global="0"; slack="1e9"; iterations="8"},
  @{label="по телам, 16 итераций"; global="0"; slack="1e9"; iterations="16"},
  @{label="по телам, ℓ = 1 мм (H124)"; global="0"; slack="0.001"; iterations="4"},
  @{label="по всем телам"; global="1"; slack="1e9"; iterations="4"},
  @{label="по всем телам, ℓ = 1 мм"; global="1"; slack="0.001"; iterations="4"},
  @{label="по всем телам, ℓ = 0,5 мм"; global="1"; slack="0.0005"; iterations="4"},
  @{label="по всем телам, ℓ = 0,2 мм"; global="1"; slack="0.0002"; iterations="4"},
  @{label="по всем телам, ℓ = 0,1 мм"; global="1"; slack="0.0001"; iterations="4"})
$checkRows = @(); $seriesRows = @()
foreach ($v in $variants) {
  $env:KP_LABEL = $v.label; $env:KP_GLOBAL = $v.global; $env:KP_LOAD_SLACK = $v.slack; $env:KP_ITERATIONS = $v.iterations; $env:KP_JSON = "1"
  Remove-Item Env:KP_SERIES -ErrorAction SilentlyContinue
  $checkRows += .\build\gpu\gpu-block.exe | Where-Object { $_ -like "{*" }
  if ($v.iterations -eq "4" -and ($v.slack -eq "1e9" -or $v.slack -eq "0.0005")) {
    foreach ($scene in "heavy", "column100") {
      $env:KP_SERIES = $scene
      $seriesRows += .\build\gpu\gpu-block.exe | Where-Object { $_ -like "{*`"scene`"*" }
    }
  }
}
[IO.File]::WriteAllLines($checks, [string[]]$checkRows, (New-Object Text.UTF8Encoding $false))
[IO.File]::WriteAllLines($series, [string[]]$seriesRows, (New-Object Text.UTF8Encoding $false))
"строк проверок: $($checkRows.Count), строк рядов: $($seriesRows.Count)"
