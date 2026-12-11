# Попеременные круги по протоколу «Дополнение 8»: программы из $env:KP_KINDS (имя состояния из run\bin\<имя>, H — эталон
# 2873490, B — Box3D 32/240/480), один поток, ядро 14 (маска 0x4000), 600 кадров, TRACE=1. Порядок программ сдвигается на один
# каждый круг. Перед каждым запуском два снимка загрузки ядра 14 и его двойника 15: оба не выше 25 %, иначе ждать (не дольше
# 5 мин — тогда запуск помечается busy). Строка на запуск: R круг сцена программа load | время кадра | кадр 599 следа.
(Get-Process -Id $PID).ProcessorAffinity = 0x4000
$env:KP_THREADS = '1'; $env:FRAMES = if ($env:KP_FRAMES) { $env:KP_FRAMES } else { '600' }; $env:TRACE = '1'
$last = [int]$env:FRAMES - 1
$scn = 'C:\Users\sshuser\CODE\kp-scenes'
$kinds = if ($env:KP_KINDS) { $env:KP_KINDS -split ',' } else { 'W', 'H', 'B' }
$exe = @{ H = 'C:\Users\sshuser\CODE\kinetica-fable-h\build\validation\engines\compare-ours.exe'; B = 'C:\Users\sshuser\CODE\kinetica-gpu\build-box3d-mt\compare-box3d-split.exe'
          W = 'C:\Users\sshuser\CODE\kinetica-fable\build\validation\engines\compare-ours.exe' }
foreach ($k in $kinds) { if (-not $exe.ContainsKey($k)) { $exe[$k] = "C:\Users\sshuser\CODE\kinetica-fable\run\bin\$k\compare-ours.exe" } }
$rounds = if ($env:KP_ROUNDS) { [int]$env:KP_ROUNDS } else { 5 }
$scenes = if ($env:KP_SCENES) { $env:KP_SCENES -split ',' } else { 'stack-pyr140','stack-pyr285','stack-pyr385','stack-pyr385-j','stack-towers200','stack-towers200-j','column100','column400','column400-j','editor-scene','editor-bounded','heap-8','heap-27','heap-64','heapb-27','heapb-64' }
function Calm {
  $deadline = (Get-Date).AddMinutes(5)
  while ($true) {
    $worst = 0
    foreach ($n in 1..2) {
      Start-Sleep -Milliseconds 600
      $s = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='14' OR Name='15'"
      foreach ($c in $s) { if ([int]$c.PercentProcessorTime -gt $worst) { $worst = [int]$c.PercentProcessorTime } }
    }
    if ($worst -le 25) { return "calm$worst" }
    if ((Get-Date) -gt $deadline) { return "busy$worst" }
    Start-Sleep 4
  }
}
foreach ($k in $kinds) { 'EXE ' + $k + ' ' + $exe[$k] + ' ' + (Get-FileHash $exe[$k] -Algorithm SHA1).Hash.Substring(0, 12) }
$null = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='14'"
$first = if ($env:KP_FIRST_ROUND) { [int]$env:KP_FIRST_ROUND } else { 1 }
foreach ($r in $first..$rounds) {
  foreach ($sc in $scenes) {
    $env:EDITOR_SCENE = "$scn\$sc.txt"
    $shift = ($r - 1) % $kinds.Count
    $order = @($kinds[$shift..($kinds.Count - 1)]) + @($kinds[0..($shift - 1)] | Where-Object { $shift -gt 0 })
    foreach ($k in $order) {
      $l = Calm
      if ($k -eq 'B') { $env:B3_SPLIT = '1'; $o = & $exe[$k] 32 240 480 2>&1 } else { Remove-Item Env:B3_SPLIT -EA SilentlyContinue; $o = & $exe[$k] realtime 8 2>&1 }
      $t = ($o | Select-String 'медиана' | Select-Object -First 1).Line
      $f = ($o | Select-String ('^\{.frame.:' + $last + ',') | Select-Object -First 1).Line
      "R $r $sc $k $l | $t | $f"
    }
  }
  "ROUND $r " + (Get-Date).ToString('HH:mm:ss')
}
'ROUNDS_DONE'
