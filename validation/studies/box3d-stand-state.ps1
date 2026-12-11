# Инвентаризация серии после разрыва SSH. Из корня kinetica-x, до повторного запуска драйвера.
$ErrorActionPreference='Stop'
if($env:COMPUTERNAME -ne 'DESKTOP-N3RC7NA'){throw "different computer $env:COMPUTERNAME"}
$base=(Resolve-Path 'raw/box9').Path
$series='bf24ca6','0e03a68','cfa19eb','e14cbd2','a592312','b4ee952','b1afa2f'
$phases='stages','time','overlap','long','checks-clang','checks-gcc'
$inventories=foreach($revision in $series){
    $dir=Join-Path $base $revision
    $runs=@{}
    foreach($phase in $phases){
        $folder=Join-Path $dir $phase
        $checks=$phase.StartsWith('checks-')
        $filter=if($checks){'hash-*.json'}else{'*.ok'}
        $marker=if($checks){'summary.json'}else{'done.txt'}
        $count=if(Test-Path $folder){@(Get-ChildItem -File -LiteralPath $folder -Filter $filter).Count}else{0}
        $runs[$phase]=@{receipts=$count;marker_name=$marker;marker=(Test-Path "$folder/$marker")}
    }
    @{revision=$revision;clang=(Test-Path "$dir/bin-clang/images.json");gcc=(Test-Path "$dir/bin-gcc/images.json");
      receipts=$runs;full_archive=(Test-Path "$base/$revision-raw.tar.gz")}
}
$known='cfa19eb/replay','0ff5a03-features','peer-u5-1200','atom-step-a378','atom-geometry-a378-bf24',
       'atom-solver-a378/Packing','atom-solver-a378/Sampled'
$markers=@{}
foreach($d in $known){$markers[$d]=Test-Path "$base/$d/done.txt"}
$programs=Get-CimInstance Win32_Process|Where-Object {
    ($_.ExecutablePath -and $_.ExecutablePath.StartsWith($base,[StringComparison]::OrdinalIgnoreCase)) -or
    ($_.Name -eq 'powershell.exe' -and $_.CommandLine -match 'box3d-(protocol|atom-run|geometry-atoms|solver-atoms|witness|peer-poses)\.ps1')
}|Select-Object ProcessId,ParentProcessId,Name,ExecutablePath
@{computer=$env:COMPUTERNAME;free_mib=[math]::Floor((Get-PSDrive C).Free/1MB);time_utc=[DateTime]::UtcNow.ToString('o');
  revisions=@($inventories);diagnostic_markers=$markers;processes=@($programs)}|ConvertTo-Json -Depth 6
