# Все независимые приборы пользуются одним ядром. Сборки на 10–11 могут продолжаться.
function Acquire-TestCore {
    $path=Join-Path (Resolve-Path raw/box9).Path 'test-core13.lock'
    while($true){
        try{return [IO.File]::Open($path,'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{
            if(($_.Exception.HResult -band 65535) -notin 32,33){throw}
            Start-Sleep -Seconds 2
        }
    }
}
