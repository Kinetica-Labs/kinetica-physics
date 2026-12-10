# Два снимка счётчиков Windows. Первый задаёт начало интервала опроса.
function Wait-EditorCore {
    param([int]$SiblingLimit = 60)
    do {
        $null = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor
        Start-Sleep -Milliseconds 700
        $sample = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor
        $own = $sample | Where-Object Name -eq '13'
        $pair = $sample | Where-Object Name -eq '12'
        if ($null -eq $own -or $null -eq $pair) { throw 'Processor counters 13/12 unavailable' }
        $busy = $own.PercentProcessorTime -gt 25 -or $pair.PercentProcessorTime -gt $SiblingLimit
        if ($busy) { Start-Sleep -Seconds 2 }
    } while ($busy)
    return "$($own.PercentProcessorTime)/$($pair.PercentProcessorTime)"
}
