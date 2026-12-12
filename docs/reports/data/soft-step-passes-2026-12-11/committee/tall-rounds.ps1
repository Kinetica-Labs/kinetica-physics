# КАМЕНЬ для codex-tall: повтор его замера final-pairs моими сборками его исходников. column400, FRAMES=1200,
# realtime 8 --direct-rows=2048, без TRACE, один поток, ядро 14 (0x4000). Порядок в круге чередуется: нечётный круг — base, final;
# чётный — final, base. Перед запуском два снимка загрузки ядер 14 и 15: оба не выше 25 %, иначе ждать (до 5 мин — тогда busy).
# Затем позы всех тел 1 200 кадров обеих сборок: column400 при 2048 и column400-j при 4096 — SHA-256 файлов поз.
(Get-Process -Id $PID).ProcessorAffinity = 0x4000
Remove-Item Env:TRACE, Env:POSES_OUT, Env:KP_OVERLAP, Env:KP_FRAME_STAGES, Env:B3_SPLIT, Env:BENCH, Env:KP_STEP_MEMORY -EA SilentlyContinue
$env:KP_THREADS = '1'; $env:FRAMES = '1200'
$scn = 'C:\Users\sshuser\CODE\kp-scenes'
$bin = 'C:\Users\sshuser\CODE\kinetica-fable\run\bin'
$exe = @{ base = "$bin\tall-base\compare-ours.exe"; final = "$bin\tall-final\compare-ours.exe" }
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
foreach ($k in 'base', 'final') { 'EXE ' + $k + ' ' + (Get-FileHash $exe[$k] -Algorithm SHA1).Hash.Substring(0, 12) }
$null = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='14'"
$rounds = if ($env:KP_ROUNDS) { [int]$env:KP_ROUNDS } else { 10 }
$env:EDITOR_SCENE = "$scn\column400.txt"
foreach ($r in 1..$rounds) {
  $order = if ($r % 2 -eq 1) { 'base', 'final' } else { 'final', 'base' }
  foreach ($k in $order) {
    $l = Calm
    $o = & $exe[$k] realtime 8 --direct-rows=2048 2>&1
    $t = ($o | Select-String 'медиана' | Select-Object -Last 1).Line
    "T $r column400 $k $l | $t"
  }
}
'TALL_ROUNDS_DONE ' + (Get-Date).ToString('HH:mm:ss')
foreach ($case in @(@('column400', '2048'), @('column400-j', '4096'))) {
  $env:EDITOR_SCENE = "$scn\" + $case[0] + '.txt'
  foreach ($k in 'base', 'final') {
    $p = "C:\Users\sshuser\CODE\kinetica-fable\run\tall-poses-" + $case[0] + "-$k.txt"
    $env:POSES_OUT = $p
    $o = & $exe[$k] realtime 8 ("--direct-rows=" + $case[1]) 2>&1
    $t = ($o | Select-String 'медиана' | Select-Object -Last 1).Line
    if (Test-Path $p) { 'POSES ' + $case[0] + ' rows=' + $case[1] + " $k bytes=" + (Get-Item $p).Length + ' sha256=' + (Get-FileHash $p -Algorithm SHA256).Hash.ToLower() + " | $t"; Remove-Item $p }
    else { 'POSES ' + $case[0] + ' ' + $k + ' файла поз нет | ' + $t }
  }
}
Remove-Item Env:POSES_OUT -EA SilentlyContinue
'TALL_POSES_DONE ' + (Get-Date).ToString('HH:mm:ss')
