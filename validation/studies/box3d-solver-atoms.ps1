# Windows, из kinetica-x. States — каталог box3d-atom-run.ps1. Packing не использует sampler и DWARF.
param([Parameter(Mandatory)][string]$States,[Parameter(Mandatory)][string]$Out,
      [ValidateSet('Packing','Sampled')][string]$Mode='Packing',[string]$SamplerSource,
      [ValidateSet('Build','Run','All')][string]$Phase='All')
$ErrorActionPreference='Stop'
$common=(Resolve-Path $States).Path
$base=(Resolve-Path raw/box9).Path
$parentArchive="$base/atom-step-a378.tar.gz"
$src="$common/source"; $kinBuild="$common/build"; $adapter="$common/adapter"
$ref=(Resolve-Path '../kinetica-gpu/box3d-ref').Path
$boxBuild=(Resolve-Path '../kinetica-gpu/build-box3d-mt').Path
$engine=(Resolve-Path "$PSScriptRoot/../engines").Path
$tool="$PSScriptRoot/box3d_solver_atoms.py"
$dir=$ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath((Join-Path $Out $Mode))
$kin="$kinBuild/src/libkinetica-physics.a"; $box="$boxBuild/src/libbox3d.a"
$cores=12,13; $programs=@('ours','box'); $scenes=@('heap-64','heapb-64')
. "$PSScriptRoot/formal-load.ps1"
. "$PSScriptRoot/box3d-test-core.ps1"
function Hex($path){return (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash}
function Json($path){return Get-Content -LiteralPath $path -Raw -Encoding utf8|ConvertFrom-Json}
function Write-Json($path,$value){
    $value|ConvertTo-Json -Depth 9|Set-Content -Encoding utf8 "$path.partial"
    Move-Item -Force "$path.partial" $path
}
function Room {if((Get-PSDrive C).Free -lt 600MB){throw 'less than 600 MiB for diagnostic output'}}
function Need($condition,$reason){if(!$condition){throw $reason}}
function Tool($p,[string[]]$opts,$log) {
    $ErrorActionPreference='Continue'
    & $p @opts > "$dir/$log" 2>&1
    if($LASTEXITCODE){throw "command failed ($LASTEXITCODE), see $dir/$log"}
}
function CMake-Value($build,$key){
    $line=@(Get-Content "$build/CMakeCache.txt"|Where-Object {$_.StartsWith($key+':')})
    Need ($line.Count -eq 1) "missing CMake setting $key"
    return ($line[0] -split '=',2)[1]
}
function Target($build,$label,$name,$lang){
    $cfg="$build/src/CMakeFiles/$label.dir"
    $recipe=@(Get-Content "$cfg/build.make"|Where-Object {
        $_.Contains('$('+$lang+'_DEFINES)') -and $_ -match (' -c .*[/\\]'+[regex]::Escape($name)+'"?$')
    })
    Need ($recipe.Count -eq 1) "no unique recipe for $name"
    $cmd=$recipe[0].Substring($recipe[0].IndexOf('$('+$lang+'_DEFINES)'))
    $flags=($cmd -split '\s+-MD\s+-MT\s+',2)[0]
    Need ($flags -ne $cmd) "unknown dependency flags for $name"
    foreach($kind in 'DEFINES','INCLUDES','FLAGS'){
        $key=$lang+'_'+$kind
        $v=@(Get-Content "$cfg/flags.make"|Where-Object {$_ -match "^$key\s*="})
        Need ($v.Count -eq 1) "missing $key"
        $txt=($v[0] -split '=',2)[1].Trim()
        if($txt.StartsWith('@')){$txt=[IO.File]::ReadAllText((Join-Path "$build/src" $txt.Substring(1).Trim('"'))).Trim()}
        $flags=$flags.Replace('$('+$key+')',$txt)
    }
    Need (!$flags.Contains('$(')) "unresolved generated flags for $name"
    $obj=@(Get-ChildItem -LiteralPath $cfg -Recurse -File -Filter "$name.obj")
    Need ($obj.Count -eq 1) "missing or ambiguous original object $name"
    $rsp="$dir/$name.flags.rsp"
    [IO.File]::WriteAllText($rsp,$flags,[Text.UTF8Encoding]::new($false))
    return @{flags="@$rsp";object=$obj[0].FullName;compiler=CMake-Value $build ("CMAKE_"+$lang+"_COMPILER")}
}
function One-Symbol($nm,$path,$options,$pattern){
    $lines=@(& $nm @options $path|Select-String -Pattern $pattern)
    Need ($LASTEXITCODE -eq 0 -and $lines.Count -eq 1) "missing or duplicate $pattern in $path"
    return $lines[0].Matches[0].Groups[1].Value
}
function Machine-Text($obj,$tag){
    $dump=(Get-Command llvm-objdump.exe -ErrorAction SilentlyContinue).Source
    if(!$dump){$dump=CMake-Value $kinBuild 'CMAKE_OBJDUMP'}
    Tool $dump @('-d','-r',$obj) "$tag.disasm"
    $body=[IO.File]::ReadAllText("$dir/$tag.disasm")
    $begin=$body.IndexOf('Disassembly of section ')
    Need ($begin -ge 0) "missing code $obj"
    return $body.Substring($begin).Trim()
}
function Debug-Object($build,$label,$lang,$sourceFile){
    $name=Split-Path $sourceFile -Leaf
    $target=Target $build $label $name $lang
    $obj="$dir/$name.debug.obj"
    Push-Location "$build/src"
    try{Tool $target.compiler @($target.flags,'-g','-gdwarf-4','-c',$sourceFile,'-o',$obj) "$name.debug-build.log"}
    finally{Pop-Location}
    $old=Machine-Text $target.object "$name.release"
    $new=Machine-Text $obj "$name.debug"
    Need ($old -ceq $new) "debug machine instructions or code relocations differ for $name; sampled attribution unavailable"
    return $obj
}
function Source-Seal {
    $files=@($tool,$PSCommandPath,"$engine/AtomSolverPacking.h","$engine/AtomSolverKinetica.cpp","$engine/AtomSolverBox.cpp",
             "$PSScriptRoot/formal-load.ps1","$PSScriptRoot/box3d-test-core.ps1","$adapter/ours.cpp","$adapter/box3d.cpp",
             "$adapter/AtomStateStream.h","$adapter/AtomKinetica.h","$adapter/AtomBox3D.h",
             "$src/src/dynamics/box_step/ContactKernel.h","$src/src/dynamics/box_step/PacketOrder.h",
             "$ref/src/contact_solver.c","$ref/src/contact_solver_wide.inl","$ref/src/solver.c")
    if($Mode -eq 'Sampled'){$files+=$SamplerSource}
    $result=@{};foreach($f in $files){$result[(Split-Path $f -Leaf)]=Hex $f}
    return $result
}
function Build-Instruments {
    Room
    $cc=CMake-Value $kinBuild 'CMAKE_CXX_COMPILER'
    $c=CMake-Value $boxBuild 'CMAKE_C_COMPILER'
    $nm=(Get-Command llvm-nm.exe -ErrorAction SilentlyContinue).Source
    if(!$nm){$nm=CMake-Value $kinBuild 'CMAKE_NM'}
    $kinObj=@();$boxObj=@();$kinLink=@();$boxLink=@()
    if($Mode -eq 'Packing'){
        $frame=Target $kinBuild 'kinetica-physics' 'Frame.cpp' 'CXX'
        $sym=One-Symbol $nm $frame.object @('-u') '^\s*U\s+(\S*makeWide\S*)\s*$'
        $null=One-Symbol $nm $kin @('--defined-only') ('^\s*[a-fA-F0-9]+\s+T\s+('+[regex]::Escape($sym)+')\s*$')
        $native=Target $boxBuild 'box3d' 'solver.c' 'C'
        $null=One-Symbol $nm $native.object @('-u') '^\s*U\s+(b3PrepareContacts_Overflow)\s*$'
        $kinObj=@("$dir/kin-wrap.obj");$boxObj=@("$dir/box-wrap.obj")
        Push-Location "$kinBuild/src"
        try{Tool $cc @($frame.flags,"-I$src/src/dynamics/box_step","-DKP_ATOM_MAKE_WIDE=$sym",'-c',"$engine/AtomSolverKinetica.cpp",'-o',$kinObj[0]) 'kin-wrap.log'}
        finally{Pop-Location}
        Push-Location "$boxBuild/src"
        try{Tool $c @($native.flags,"-I$ref/src",'-x','c','-c',"$engine/AtomSolverBox.cpp",'-o',$boxObj[0]) 'box-wrap.log'}
        finally{Pop-Location}
        $kinLink=@("-Wl,--wrap=$sym");$boxLink=@('-Wl,--wrap=b3PrepareContacts_Overflow')
    }else{
        Need ((Hex $SamplerSource) -eq '9D0A3C69384473B92C9D8B62575192C7E4BCFD46EE35190CE324CAC173E787B4') 'unexpected sampler source'
        $tmp="$dir/sampler-$([guid]::NewGuid().ToString('N')).cpp"
        Tool python @($tool,'sampler-source',$SamplerSource,$tmp) 'sampler-source.log'
        Move-Item -Force $tmp "$dir/sampler.cpp"
        Tool $cc @('-std=c++17','-O2',"$dir/sampler.cpp",'-lpsapi','-ldbghelp','-lwinmm','-o',"$dir/sampler.exe") 'sampler-build.log'
        foreach($f in 'Wide.cpp','Scalar.cpp','Frame.cpp'){$kinObj+=Debug-Object $kinBuild 'kinetica-physics' 'CXX' "$src/src/dynamics/box_step/$f"}
        foreach($f in 'wide8.c','contact_solver.c'){$boxObj+=Debug-Object $boxBuild 'box3d' 'C' "$ref/src/$f"}
    }
    $flags=@('-std=c++17','-DNDEBUG','-O3','-ffp-contract=off',"-I$src/validation/engines")
    Tool $cc ($flags+@("-I$src/include","-I$src/src/dynamics/box_step","$adapter/ours.cpp")+$kinObj+$kinLink+@($kin,'-lpthread','-o',"$dir/ours.exe")) 'kin-link.log'
    Tool $cc ($flags+@("-I$ref/include","$adapter/box3d.cpp")+$boxObj+$boxLink+@($box,'-lpthread','-o',"$dir/box.exe")) 'box-link.log'
    if($Mode -eq 'Packing'){
        foreach($p in $programs){
            $s=if($p -eq 'ours'){$sym}else{'b3PrepareContacts_Overflow'}
            $null=One-Symbol $nm "$dir/$p.exe" @('--defined-only') ('^\s*[a-fA-F0-9]+\s+T\s+(__wrap_'+[regex]::Escape($s)+')\s*$')
            $null=One-Symbol $nm "$dir/$p.exe" @('--defined-only') ('^\s*[a-fA-F0-9]+\s+T\s+('+[regex]::Escape($s)+')\s*$')
        }
    }
    $manifest=@{ours=Hex "$dir/ours.exe";box=Hex "$dir/box.exe";compiler=$cc;native_compiler=$c;dependencies=Source-Seal;
        parent_images=Hex "$common/images.json";kin_library=Hex $kin;box_library=Hex $box;mode=$Mode}
    if($Mode -eq 'Sampled'){$manifest.sampler=Hex "$dir/sampler.exe"}
    Write-Json "$dir/images.json" $manifest
}
function CmdArgs([string[]]$items){
    foreach($item in $items){Need ($item -notmatch '["\r\n]' -and !$item.EndsWith('\')) 'unsupported argument quoting'}
    return (($items|ForEach-Object {'"'+$_+'"'}) -join ' ')
}
function Analyze([string[]]$argv,$output){
    $python=(Get-Command python.exe).Source
    $procSelf=Get-Process -Id $PID;$affinity=$procSelf.ProcessorAffinity
    try{
        $procSelf.ProcessorAffinity=0xc00
        $proc=Start-Process -FilePath $python -ArgumentList (CmdArgs (@($tool)+$argv)) -NoNewWindow -PassThru -Wait `
            -RedirectStandardOutput "$output.partial" -RedirectStandardError "$output.err"
    }finally{$procSelf.ProcessorAffinity=$affinity}
    Need ($proc.ExitCode -eq 0) "analysis failed, see $output.err"
    Move-Item -Force "$output.partial" $output
}
function Run-One($scene,$source,$p,$round,$pos) {
    Room
    $name="$round-$scene-$source-$p";$stem="$dir/$name";$clean="$common/$name"
    $state="$common/$scene-$source.kpstate";$old=Json "$clean.json";$capture=Json "$common/capture-$scene-$source.json"
    $sceneFile=(Resolve-Path "../kp-scenes/$scene.txt").Path
    $stateSha=Hex $state
    Need ($old.pose_sha -eq $stateSha -and $capture.pose_sha -eq $stateSha -and $old.scene_sha -eq (Hex $sceneFile) -and
          $old.position -eq $pos -and $old.exe_sha -eq $parent.$p) "changed parent replay $name"
    $ext=if($Mode -eq 'Packing'){'solver_packing'}else{'solver_samples'}
    $exe="$dir/$p.exe";$exeSha=Hex $exe
    Need ($exeSha -eq $images.$p) "changed diagnostic image $p"
    if(Test-Path "$stem.json"){
        $accepted=Json "$stem.json"
        Need ($accepted.pose_sha -eq $stateSha -and $accepted.exe_sha -eq $exeSha -and $accepted.sha256.$ext -eq (Hex "$stem.$ext") -and
              $accepted.sha256.log -eq (Hex "$stem.log") -and $accepted.sha256.readback -eq $old.sha256.readback -and
              $accepted.parent_receipt -eq (Hex "$clean.json")) "stale receipt $name"
    }else{
        foreach($v in @(Get-ChildItem Env:|Where-Object {$_.Name -match '^(KP_|B3_|FRAME_TIMES_OUT$|SHIFT_|POSES_OUT$|BENCH$|GRAVITY$)'})){
            [Environment]::SetEnvironmentVariable($v.Name,$null,'Process')
        }
        $env:KP_THREADS='1';$env:B3_SPLIT='1';$env:TRACE='1';$env:FRAMES='600';$env:EDITOR_SCENE=$sceneFile
        $env:KP_ATOM_REPLAY=$state;$env:KP_ATOM_CLOCK="$stem.clock.partial";$env:KP_ATOM_READBACK="$stem.readback.partial"
        $argv=if($p -eq 'ours'){@('realtime','32','--box3d')}else{@('32','240','480')};$call=$argv;$command=$exe
        if($Mode -eq 'Packing'){$env:KP_SOLVER_PACKING="$stem.$ext.partial"}
        else{$command="$dir/sampler.exe";$call=@("$stem.$ext.partial",$exe)+$argv}
        $loads=Ready-Samples;$start=[DateTime]::UtcNow.ToString('o')
        $proc=Start-Process -FilePath $command -ArgumentList (CmdArgs $call) -NoNewWindow -PassThru -Wait -RedirectStandardOutput "$stem.log.partial" -RedirectStandardError "$stem.err"
        $end=[DateTime]::UtcNow.ToString('o')
        Need ($proc.ExitCode -eq 0) "diagnostic process failed $name; see $stem.err"
        $rb=Hex "$stem.readback.partial"
        Need ($rb -eq $old.sha256.readback -and $rb -eq (Hex "$clean.readback")) "different restored states $name"
        foreach($f in @($ext,'log','clock')){Move-Item -Force "$stem.$f.partial" "$stem.$f"}
        $hashes=@{log=Hex "$stem.log";clock=Hex "$stem.clock";readback=$rb};$hashes[$ext]=Hex "$stem.$ext"
        Write-Json "$stem.json" @{scene=$scene;scene_sha=$old.scene_sha;source=$source;program=$p;round=$round;position=$pos;
            pose_sha=$stateSha;exe_sha=$exeSha;parent_receipt=Hex "$clean.json";threads=1;mask=8192;frames=600;arguments=@($argv);
            start_utc=$start;end_utc=$end;loads=$loads;exit=$proc.ExitCode;sha256=$hashes}
        Remove-Item -LiteralPath "$stem.readback.partial"
    }
    if($Mode -eq 'Packing'){
        $reference=if($p -eq 'ours'){"$clean.packing"}else{"$clean.stages"}
        $command=@('packing',"$stem.$ext",$reference)
    }else{
        $sources=if($p -eq 'ours'){"$src/src/dynamics/box_step"}else{"$ref/src"}
        $command=@('sampled',"$stem.$ext",$exe,$sources)
    }
    Analyze ($command+@($p,$state,"$stem.log","$clean.log")) "$stem.result"
}
function Acquire-Solver {
    while($true){
        try{return [IO.File]::Open("$base/solver-core13.lock",'OpenOrCreate','ReadWrite','None')}
        catch [IO.IOException]{if(($_.Exception.HResult -band 65535) -notin 32,33){throw};Start-Sleep -Seconds 3}
    }
}
Need ($dir.StartsWith($base+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase) -and
      !$dir.StartsWith($common+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase)) 'Out must be independent under raw/box9'
$null=New-Item -Force -ItemType Directory $dir
$parent=Json "$common/images.json"
Need ($parent.source_sha -eq 'E225C99E109BE1BE3D507477B9C3E3A4808CE9D2A942C0C7C72AB4A15FCD424D' -and $parent.library -eq (Hex $kin) -and
      $parent.box_library -eq (Hex $box) -and $parent.box_library -eq '7C532E75113D7290451D80BA4A8A77361A4646F24C59295AE82CC3B46ECBF340' -and
      $parent.native -eq (Hex "$boxBuild/compare-box3d-split.exe") -and $parent.native -eq '470C64FB368408F46D74145A231F431D382AA8F8026A8242B3EB7148712545C9' -and
      $parent.control -eq 'DEB2874812D8D1E113EBAD6DE66C7E38B1B1FD7BED071FB7D5C3AE3F40C4D34B') 'wrong a378c2e / be8c731 common run'
if($Mode -eq 'Sampled'){Need ([bool]$SamplerSource) 'Sampled requires -SamplerSource'; $SamplerSource=(Resolve-Path $SamplerSource).Path}
$self=Get-Process -Id $PID;$previous=$self.ProcessorAffinity;$lock=$null;$tests=$null
try{
    $self.ProcessorAffinity=0xc00
    if(!(Test-Path "$dir/images.json")){Need ($Phase -ne 'Run') 'missing build receipt'; Build-Instruments}
    $images=Json "$dir/images.json";$seal=Source-Seal
    foreach($k in $seal.Keys){Need ($images.dependencies.$k -eq $seal[$k]) "changed frozen source $k"}
    Need ($images.mode -eq $Mode -and $images.parent_images -eq (Hex "$common/images.json") -and
          $images.kin_library -eq (Hex $kin) -and $images.box_library -eq (Hex $box)) 'rebuild required in a new directory'
    foreach($p in $programs){Need ($images.$p -eq (Hex "$dir/$p.exe") -and $parent.$p -eq (Hex "$common/$p.exe")) "modified $p image"}
    if($Mode -eq 'Sampled'){Need ($images.sampler -eq (Hex "$dir/sampler.exe")) 'collector image changed'}
    if($Phase -eq 'Build'){return}
    $completed=Json "$common/done.txt"
    Need ($completed.status -eq 'DONE' -and $completed.archive_sha -eq (Hex $parentArchive)) 'KPSTATE1 parent run not complete'
    Analyze @('parent',$common,$parentArchive) "$dir/parent.json"
    $lock=Acquire-Solver;$tests=Acquire-TestCore;$self.ProcessorAffinity=0x2000
    for($r=1;$r -le 5;$r++){for($i=0;$i -lt 2;$i++){for($j=0;$j -lt 2;$j++){
        $s=($i+$r-1)%2;$w=($j+$r-1)%2
        for($pos=0;$pos -lt 2;$pos++){Run-One $scenes[$s] $programs[$w] $programs[($s+$w+$r-1+$pos)%2] $r $pos}
    }}}
    Analyze @('summary',$Mode,$dir) "$dir/summary.json"
    $summary=Json "$dir/summary.json"
    Write-Json "$dir/done.txt" @{status=$summary.status;mode=$Mode;records=40;images=Hex "$dir/images.json";parent=$completed.archive_sha;summary=Hex "$dir/summary.json"}
}finally{if($tests){$tests.Dispose()};if($lock){$lock.Dispose()};$self.ProcessorAffinity=$previous}
