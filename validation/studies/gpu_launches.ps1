# Запуск: build/remote/rrun.sh ".\validation\studies\gpu_launches.ps1"; строки — launches.csv.
# Время каждого запуска решателя в одном кадре дождя из 100 000 кубов (кадр 120: куча стоит) против числа нитей.
$ncu = "C:\Program Files\NVIDIA Corporation\Nsight Compute 2024.3.0\ncu.bat"
Remove-Item Env:KP_SERIES, Env:KP_PAIRS_PER_BODY, Env:KP_REPORT_EVERY, Env:BENCH -ErrorAction SilentlyContinue
& $ncu -f -o prof-launches --kernel-name cubeSolvePairs --launch-skip 20000 --launch-count 400 --metrics gpu__time_duration.sum,launch__grid_size,launch__block_size .\build\gpu\gpu-cubes.exe 100000 122 8 10 60 | Select-Object -Last 2
& $ncu -i prof-launches.ncu-rep --page raw --csv --metrics gpu__time_duration.sum,launch__grid_size,launch__block_size | Set-Content -Encoding utf8 launches.csv
(Get-Content launches.csv).Count
