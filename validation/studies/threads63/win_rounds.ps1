# Попеременные круги M и Box3D на Windows-стенде: сцены × потоки × движки, порядок движков меняется по кругам.
# Запуск отдельным процессом; строки «круг сцена потоки движок | вывод» — в win-rounds.txt, в конце строка DONE.
param([int]$Rounds = 6, [string]$Out = "win-rounds.txt")
# Отдельный процесс не наследует PATH сеанса ssh: программам нужны libc++.dll и libunwind.dll.
$env:PATH = "C:\kp-tools\llvm-mingw-20261117-ucrt-x86_64\bin;" + $env:PATH
# Box3D — из нынешнего validation/engines/box3d.cpp и libbox3d.a ревизии be8c731 (box3d-ref): пишет время каждого кадра.
$B = ".\build-box3d\compare-box3d.exe"
$M = ".\build\validation\engines\compare-ours.exe"
# Маски сродства: чётные логические ядра — разные физические (HT-пары 2k/2k+1 на Windows).
$masks = @{ 1 = 0x10; 8 = 0x5555; 12 = 0x555555 }
$scenes = @(@{ name = "rain1000"; env = @{ RAIN = "1000"; FRAMES = "300" } }, @{ name = "bench14"; env = @{ BENCH = "14" } })
Remove-Item $Out -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force win-raw | Out-Null
# Время каждого кадра — FRAME_TIMES_OUT (Box3D не печатает медиану); вывод программы — рядом.
function Run($exe, $args_, $mask, $tag) {
    $env:FRAME_TIMES_OUT = "win-raw\$tag.frames"
    $p = Start-Process -FilePath $exe -ArgumentList $args_ -NoNewWindow -PassThru -RedirectStandardOutput "win-raw\$tag.out"
    $p.ProcessorAffinity = $mask; $p.WaitForExit()
    "exit=$($p.ExitCode)"
}
for ($r = 0; $r -lt $Rounds; $r++) {
    foreach ($s in $scenes) {
        foreach ($k in "RAIN", "BENCH", "FRAMES") { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
        foreach ($kv in $s.env.GetEnumerator()) { Set-Item "env:$($kv.Key)" $kv.Value }
        foreach ($t in 1, 8, 12) {
            $env:KP_THREADS = "$t"
            $order = if ($r % 2) { "B", "M" } else { "M", "B" }
            foreach ($e in $order) {
                $tag = "$r-$($s.name)-$t-$e"
                $line = if ($e -eq "M") { Run $M @("realtime", "32", "--box3d") $masks[$t] $tag } else { Run $B @("32", "240", "480") $masks[$t] $tag }
                Add-Content $Out "$r $($s.name) $t $e | $line"
            }
        }
    }
}
Add-Content $Out "DONE"
