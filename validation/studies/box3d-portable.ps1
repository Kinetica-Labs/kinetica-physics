# Второй поставщик BoxStep::runFrame на том же процессоре. Остальные члены библиотеки берём из проверенной сборки.
param([Parameter(Mandatory)][string]$Source,[Parameter(Mandatory)][string]$Build,
      [Parameter(Mandatory)][string]$Frozen,[Parameter(Mandatory)][string]$Out,
      [Parameter(Mandatory)][string]$Revision,[ValidateSet('Build','Check','All')][string]$Phase='All')
$ErrorActionPreference='Stop'
$src=(Resolve-Path $Source).Path
$bin=(Resolve-Path $Build).Path
$original=(Resolve-Path $Frozen).Path
$dest=(New-Item -ItemType Directory -Force $Out).FullName
$probe=(Resolve-Path "$PSScriptRoot/box3d_layout.cpp").Path
$library=(Resolve-Path "$bin/src/libkinetica-physics.a").Path
$cfg='CMakeFiles/kinetica-physics.dir'
$nativeFrame=(Resolve-Path "$bin/src/$cfg/dynamics/box_step/Frame.cpp.obj").Path
$frame=(Resolve-Path "$src/src/dynamics/box_step/Frame.cpp").Path
$manifest=Get-Content "$original/images.json" -Raw -Encoding utf8|ConvertFrom-Json
if($manifest.revision -ne $Revision){throw 'frozen revision mismatch'}
$cxx=$manifest.compiler
$env:Path=(Split-Path $cxx -Parent)+';'+$env:Path
$cache=Get-Content "$bin/CMakeCache.txt"
$cores=12,13
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"

function Config-Value($key){
    $pattern='^'+[regex]::Escape($key)+':'
    $item=@($cache|Where-Object {$_ -match $pattern})
    if($item.Count -ne 1){throw "missing CMake setting: $key"}
    return $item[0].Substring($item[0].IndexOf('=')+1)
}
function Disk-Available {
    if([IO.DriveInfo]::new([IO.Path]::GetPathRoot($dest)).AvailableFreeSpace -lt 0.5GB){throw 'less than 0.5 GiB free'}
}
function Tool-Path($setting,[string[]]$names){
    $entry=@($cache|Where-Object {$_.StartsWith($setting+':')})
    if($entry.Count -eq 1){
        $path=($entry[0] -split '=',2)[1]
        if(Test-Path -LiteralPath $path -PathType Leaf){return $path}
    }
    foreach($name in $names){
        $path=Join-Path (Split-Path $cxx) $name
        if(Test-Path -LiteralPath $path -PathType Leaf){return $path}
    }
    throw "missing tool $setting for $cxx"
}
function Write-Response($path,$line){
    [IO.File]::WriteAllText($path,$line,[Text.UTF8Encoding]::new($false))
}
function Compile-Flags {
    $recipes=Get-Content "$bin/src/$cfg/build.make"
    $lines=@($recipes|Where-Object {$_ -match '\$\(CXX_DEFINES\).* -c .*[/\\]Frame\.cpp"?$'})
    if($lines.Count -ne 1){throw 'expected one Frame compile recipe'}
    $cmd=$lines[0].Substring($lines[0].IndexOf('$(CXX_DEFINES)'))
    $flags=($cmd -split '\s+-MD\s+-MT\s+',2)[0]
    if($flags -eq $cmd){throw "unknown dependency flags in: $cmd"}
    $generated=Get-Content "$bin/src/$cfg/flags.make"
    foreach($name in 'CXX_DEFINES','CXX_INCLUDES','CXX_FLAGS'){
        $value=@($generated|Where-Object {$_ -match "^$name\s*="})
        if($value.Count -ne 1){throw "unknown compile flags $name"}
        $text=($value[0] -split '=',2)[1].Trim()
        if($text.StartsWith('@')){$text=[IO.File]::ReadAllText((Join-Path "$bin/src" $text.Substring(1).Trim('"'))).Trim()}
        $flags=$flags.Replace('$('+$name+')',$text)
    }
    $define='(?<!\S)-DKP_BOX_W8(?=\s|$)'
    if([regex]::Matches($flags,$define).Count -ne 1 -or $flags -notmatch '(?<!\S)-ffp-contract=off(?!\S)'){throw 'unexpected Frame flags'}
    Write-Response "$dest/native-frame.rsp" $flags
    Write-Response "$dest/scalar-frame.rsp" ([regex]::Replace($flags,$define,''))
}
function Run-Tool($program,[string[]]$parameters,$directory,$label){
    Disk-Available
    Push-Location $directory
    try{
        $ErrorActionPreference='Continue'
        & $program @parameters > "$dest/$label.log" 2>&1
        $result=$LASTEXITCODE
    }finally{Pop-Location}
    if($result -ne 0){throw "$label failed ($result), see $dest/$label.log"}
}
function Link-Probe($subdir,$target,$useLibrary,$label,[switch]$Layout){
    $directory="$bin/$subdir"
    $settings="$directory/CMakeFiles/$target.dir"
    $last=(Get-Content "$settings/link.txt")[-1].Replace('\','/')
    $line=$last -replace '^(?:"[^"]+"|\S+)\s+',''
    $group='-Wl,--whole-archive\s+\S+objects\.a\s+-Wl,--no-whole-archive'
    if($line -notmatch $group){throw "unknown generated link recipe: $last"}
    $objects=if($Layout){'"'+$dest+'/layout.obj"'}else{[IO.File]::ReadAllText("$settings/objects1.rsp").Trim()}
    $libs=[IO.File]::ReadAllText("$settings/linkLibs.rsp").Trim().Replace('\','/')
    $old='"[^"]*libkinetica-physics\.a"'
    if([regex]::Matches($libs,$old).Count -ne 1){throw "expected engine archive in $libs"}
    $libs=[regex]::Replace($libs,$old,('"'+$useLibrary.Replace('\','/')+'"'))
    $line=[regex]::Replace($line,$group,$objects.Replace('\','/'))
    $line=$line.Replace("-o $target.exe",('-o "'+$dest+'/'+$label+'.exe"'))
    $line=$line.Replace("-Wl,--out-implib,lib$target.dll.a",('"-Wl,--out-implib,'+$dest+'/'+$label+'.dll.a"'))
    $line=$line.Replace("@CMakeFiles/$target.dir/linkLibs.rsp",$libs).Replace('\','/')
    if(!$line.Contains("$label.exe") -or $line -match ' -o [^"]' -or $line -match 'linkLibs\.rsp'){throw 'ambiguous output or library path'}
    Write-Response "$dest/$label.rsp" $line
    Run-Tool $cxx @("@$dest/$label.rsp") $directory "link-$label"
}
function Build-Portable {
    $ar=Tool-Path 'CMAKE_AR' @('llvm-ar.exe','ar.exe','x86_64-w64-mingw32-ar.exe')
    $nm=Tool-Path 'CMAKE_NM' @('llvm-nm.exe','nm.exe','x86_64-w64-mingw32-nm.exe')
    Compile-Flags
    Run-Tool $cxx @("@$dest/scalar-frame.rsp",'-c',$frame,'-o',"$dest/Frame.cpp.obj") "$bin/src" 'compile-frame'
    Run-Tool $cxx @("@$dest/scalar-frame.rsp","-I$src/src/dynamics/box_step",'-c',$probe,'-o',"$dest/layout.obj") "$bin/src" 'compile-layout'
    Run-Tool $nm @('-C','-u',$nativeFrame) $dest 'native-undefined'
    Run-Tool $nm @('-C','-u',"$dest/Frame.cpp.obj") $dest 'scalar-undefined'
    if(!(Select-String -Path "$dest/native-undefined.log" -Pattern 'kp::boxstep::makeWide\(' -Quiet) -or
        (Select-String -Path "$dest/scalar-undefined.log" -Pattern 'kp::boxstep::makeWide\(' -Quiet)){throw 'unexpected Frame linkage'}
    $replacement="$dest/libkinetica-scalar.a"
    Copy-Item -Force $library $replacement
    Run-Tool $ar @('t',$library) $dest 'native-members'
    Run-Tool $ar @('rs',$replacement,"$dest/Frame.cpp.obj") $dest 'replace-frame'
    Run-Tool $ar @('t',$replacement) $dest 'scalar-members'
    $members=Get-Content "$dest/native-members.log"
    if(@($members|Where-Object {$_ -ceq 'Frame.cpp.obj'}).Count -ne 1 -or
       ($members -join "`n") -cne ((Get-Content "$dest/scalar-members.log") -join "`n")){throw 'archive membership changed'}
    Link-Probe 'tests' 'unit-tests' $replacement 'unit-scalar'
    Link-Probe 'validation/studies' 'study-state-hash' $replacement 'hash-scalar'
    Link-Probe 'tests' 'unit-tests' $replacement 'layout-scalar' -Layout
    Link-Probe 'tests' 'unit-tests' $library 'layout-native' -Layout
}
function Measure-Image($label,$image,[string[]]$parameters){
    Disk-Available
    $stem="$dest/$label"
    $meta=[ordered]@{executable=(Get-FileHash $image).Hash;arguments=@($parameters);threads=$env:KP_THREADS;memory=$env:KP_STEP_MEMORY;mask=8192}
    if(Test-Path "$stem.json"){
        $saved=Get-Content "$stem.json" -Raw -Encoding utf8|ConvertFrom-Json
        if($saved.executable -ne $meta.executable -or $saved.threads -ne $meta.threads -or
           $saved.memory -ne $meta.memory -or ($saved.arguments -join "`n") -cne ($parameters -join "`n") -or
           $saved.stdout -ne (Get-FileHash "$stem.log").Hash -or $saved.stderr -ne (Get-FileHash "$stem.err").Hash){throw "stale result $label"}
        if($saved.exit -eq 0){return}
        $attempt=$stem+'-failed-'+[DateTime]::UtcNow.ToString('yyyyMMddTHHmmssfffffff')
        foreach($ext in 'err','log','json'){Move-Item -LiteralPath "$stem.$ext" -Destination "$attempt.$ext"}
    }
    $meta.loads=Ready-Samples
    $cmd=@{FilePath=$image;NoNewWindow=$true;Wait=$true;PassThru=$true;RedirectStandardOutput="$stem.log";RedirectStandardError="$stem.err"}
    if($parameters.Count){$cmd.ArgumentList=@($parameters|ForEach-Object {'"'+$_+'"'})}
    $p=Start-Process @cmd
    $meta.exit=$p.ExitCode
    $meta.stdout=(Get-FileHash "$stem.log").Hash
    $meta.stderr=(Get-FileHash "$stem.err").Hash
    $meta|ConvertTo-Json -Depth 6|Set-Content -Encoding utf8 "$stem.json"
    if($p.ExitCode){throw "$label exited $($p.ExitCode)"}
}
function Signature($path){return [IO.File]::ReadAllLines($path) -join "`n"}
function Check-Portable {
    $env:KP_THREADS='1'; Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue
    Measure-Image 'probe-native' "$dest/layout-native.exe" @('native')
    Measure-Image 'probe-scalar' "$dest/layout-scalar.exe" @('scalar',"$dest/probe-native.log")
    Measure-Image 'unit' "$dest/unit-scalar.exe" @()
    Measure-Image 'hash-native-legacy' "$original/study-state-hash.exe" @('60')
    Measure-Image 'hash-native-box3d' "$original/study-state-hash.exe" @('60','box3d')
    $legacy=Signature "$src/docs/reports/data/state-hash.txt"
    $native=Signature "$dest/hash-native-box3d.log"
    if((Signature "$dest/hash-native-legacy.log") -cne $legacy -or $native -cne (Signature "$src/docs/reports/data/state-hash-box3d.txt")){throw 'frozen reference mismatch'}
    $seen=$null
    foreach($n in 1,4,12){foreach($memory in 'usual','check'){
        $env:KP_THREADS="$n"
        if($memory -eq 'check'){$env:KP_STEP_MEMORY='check'}else{Remove-Item Env:KP_STEP_MEMORY -ErrorAction SilentlyContinue}
        $old="legacy-$n-$memory"; $new="box3d-$n-$memory"
        Measure-Image $old "$dest/hash-scalar.exe" @('60')
        Measure-Image $new "$dest/hash-scalar.exe" @('60','box3d')
        if((Signature "$dest/$old.log") -cne $legacy){throw "$old differs from legacy reference"}
        $hash=Signature "$dest/$new.log"
        if($hash -cnotmatch '^pyramid\s+box3d\s+[a-f0-9]{16}$' -or ($null -ne $seen -and $seen -cne $hash)){throw "nondeterministic $new"}
        $seen=$hash
    }}
    $verdict=@{legacy_lines=([IO.File]::ReadAllLines("$src/docs/reports/data/state-hash.txt")).Length;native_hash=$native;scalar_hash=$seen;
        scalar_matches_native=($seen -ceq $native);portable_unit_exit=0;scalar_hash_runs=6;legacy_scalar_runs=6;
        native_probe=@(Get-Content "$dest/probe-native.log"|Select-String '^(layout|coverage) ' | ForEach-Object {$_.Line});
        scalar_probe=@(Get-Content "$dest/probe-scalar.log"|Select-String '^(layout|coverage|difference) ' | ForEach-Object {$_.Line})}
    $verdict|ConvertTo-Json|Set-Content -Encoding utf8 "$dest/summary.json"
}

$process=Get-Process -Id $PID
$previous=$process.ProcessorAffinity
$lease=$null
try{
$process.ProcessorAffinity=0xC00
if((Resolve-Path (Config-Value 'CMAKE_HOME_DIRECTORY')).Path -ne $src){throw 'this build uses another source tree'}
$identity=[ordered]@{revision=$Revision;compiler=(Get-FileHash $cxx).Hash;engine=(Get-FileHash $library).Hash;frame=(Get-FileHash $frame).Hash;
    native_frame=(Get-FileHash $nativeFrame).Hash;layout=(Get-FileHash $probe).Hash;runner=(Get-FileHash $PSCommandPath).Hash;build_mask=3072}
foreach($path in 'tests/unit-tests.exe','validation/studies/study-state-hash.exe'){
    $base=Split-Path $path -Leaf
    $sha=(Get-FileHash "$bin/$path").Hash
    if($manifest.PSObject.Properties[$path].Value -ne $sha -or $sha -ne (Get-FileHash "$original/$base").Hash){throw "wrong frozen $path"}
    $identity[$base]=$sha
}
$outputs='Frame.cpp.obj','libkinetica-scalar.a','unit-scalar.exe','hash-scalar.exe','layout-native.exe','layout-scalar.exe'
    if(Test-Path "$dest/images.json"){
        $images=Get-Content "$dest/images.json" -Raw -Encoding utf8|ConvertFrom-Json
        foreach($key in $identity.Keys){if($images.input.PSObject.Properties[$key].Value -ne $identity[$key]){throw "stale $key"}}
        foreach($key in $outputs){if($images.output.PSObject.Properties[$key].Value -ne (Get-FileHash "$dest/$key").Hash){throw "stale $key"}}
    }else{
        if($Phase -eq 'Check'){throw 'portable images are not frozen'}
        Build-Portable
        $digests=@{}; foreach($item in $outputs){$digests[$item]=(Get-FileHash "$dest/$item").Hash}
        @{input=$identity;output=$digests}|ConvertTo-Json -Depth 4|Set-Content -Encoding utf8 "$dest/images.json"
    }
    if($Phase -ne 'Build'){
        $process.ProcessorAffinity=0x2000
        $lease=Acquire-TestCore
        Check-Portable
        'DONE'|Set-Content -Encoding ascii "$dest/done.txt"
    }
}finally{if($lease){$lease.Dispose()};$process.ProcessorAffinity=$previous}
