# Измеритель вызовов. Изменённые единицы заменяют свои объекты в штатной библиотеке при компоновке.
param([string]$Source, [string]$Mode = 'base', [string]$Library = 'raw\round2\witness-build\src\libkinetica-physics.a',
      [switch]$IncludeBox)
$ErrorActionPreference = 'Stop'
(Get-Process -Id $PID).ProcessorAffinity = 0x2000
. "$PSScriptRoot/stand-core.ps1"
$dest = (Resolve-Path 'raw\round3').Path
$src = (Resolve-Path $Source).Path
$objs = "$dest\$Mode-objects"
New-Item -ItemType Directory -Force $objs | Out-Null
$load = Wait-EditorCore 25
# Точное совпадение меток проверяет скрипт до компиляции.
& python -X utf8 "$PSScriptRoot/editor-tail-instrument.py" ours $src
if ($LASTEXITCODE) { throw "instrument $Mode" }
$units = @('src/collision/narrowphase/Gjk.cpp','src/collision/narrowphase/Sat.cpp','src/collision/narrowphase/HullVsHullAlgorithm.cpp',
 'src/collision/ContactPair.cpp','src/collision/ManifoldMemory.cpp','src/collision/PairFinder.cpp',
 'src/dynamics/time_stepping/PreparedNormals.cpp','src/dynamics/time_stepping/SoftStep.cpp','src/dynamics/time_stepping/SoftContact.cpp','validation/engines/ours.cpp')
$flags=@('-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',"-I$src/include","-I$src/validation/studies")
$objects=@()
foreach ($unit in $units) {
    $out = "$objs/"+[IO.Path]::GetFileNameWithoutExtension($unit)+'.obj'
    & clang++ @flags -c "$src/$unit" -o $out
    if ($LASTEXITCODE) { throw "compile $unit" }
    $objects += $out
}
& clang++ @objects $Library -lpthread -o "$dest/$Mode-diag.exe"
if ($LASTEXITCODE) { throw "link $Mode" }
if ($IncludeBox) {
    & python -X utf8 "$PSScriptRoot/editor-tail-instrument.py" box $src --output $dest --box-root ..\kinetica-gpu
    if ($LASTEXITCODE) { throw 'box probe' }
}
