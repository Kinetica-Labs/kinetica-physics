# Два снимка всех логических ядер из массива $cores. Интервал не меньше 700 мс.
function Read-CoreSample {
    $all=Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor
    $sample=@{}
    foreach($i in $cores){
        $row=@($all|Where-Object Name -eq "$i")
        if($row.Count -ne 1 -or $null -eq $row[0].PercentProcessorTime){throw "missing CPU $i"}
        $sample["$i"]=[int]$row[0].PercentProcessorTime
    }
    return $sample
}
function Ready-Samples {
    do{
        $first=Read-CoreSample
        $start=[DateTime]::UtcNow
        Start-Sleep -Milliseconds 700
        $second=Read-CoreSample
        $end=[DateTime]::UtcNow
        $busy=@(@($first.Values)+@($second.Values)|Where-Object {$_ -gt 25}).Count
        if($busy){Start-Sleep -Seconds 2}
    }while($busy)
    return @{first=$first;second=$second;first_utc=$start.ToString('o');second_utc=$end.ToString('o')}
}
