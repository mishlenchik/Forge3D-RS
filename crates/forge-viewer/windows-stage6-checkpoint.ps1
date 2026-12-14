# Run in hidden PowerShell 7; no desktop, screen capture, or input technologies.
param(
  [Parameter(Mandatory)][string] $Forge3dPath,
  [Parameter(Mandatory)][string] $InputGlb,
  [Parameter(Mandatory)][string] $ExpectedExeSha256,
  [Parameter(Mandatory)][string] $ExpectedGlbSha256,
  [Parameter(Mandatory)][string] $OutDir
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
if ($env:OS -ne 'Windows_NT') { throw 'Native Windows only.' }
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
$exe=(Resolve-Path -LiteralPath $Forge3dPath).ProviderPath
$asset=(Resolve-Path -LiteralPath $InputGlb).ProviderPath
$root=[IO.Path]::GetFullPath($OutDir)
if ([IO.Directory]::Exists($root) -or [IO.File]::Exists($root)) { throw 'Output must be a new directory.' }
function Digest([string]$path) {
  $stream=[IO.File]::OpenRead($path)
  try { return [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($stream)).ToLowerInvariant() }
  finally { $stream.Dispose() }
}
function VerifyInputs {
  if ((Digest $exe) -ne $ExpectedExeSha256.ToLowerInvariant()) { throw 'Relinked or changed proof EXE.' }
  if ((Digest $asset) -ne $ExpectedGlbSha256.ToLowerInvariant()) { throw 'Unexpected checkpoint GLB contents.' }
}
VerifyInputs
[void][IO.Directory]::CreateDirectory($root)
function Capture([string[]]$arguments,[string]$label,[int]$timeout=240000){
  $si=[Diagnostics.ProcessStartInfo]::new($exe)
  $si.UseShellExecute=$false
  $si.CreateNoWindow=$true
  $si.WindowStyle=[Diagnostics.ProcessWindowStyle]::Hidden
  $si.RedirectStandardOutput=$true
  $si.RedirectStandardError=$true
  $si.WorkingDirectory=$root
  foreach($item in $arguments){$si.ArgumentList.Add($item)}
  $created=[DateTimeOffset]::UtcNow.ToString('o')
  $wall=[Diagnostics.Stopwatch]::StartNew()
  $p=[Diagnostics.Process]::Start($si)
  try {
    $o=$p.StandardOutput.ReadToEndAsync()
    $e=$p.StandardError.ReadToEndAsync()
    if(-not $p.WaitForExit($timeout)){ $p.Kill($true); throw "Child timed out: $label" }
    $stdout=$o.GetAwaiter().GetResult()
    $stderr=$e.GetAwaiter().GetResult()
    $wall.Stop()
    [IO.File]::WriteAllText((Join-Path $root "$label.stdout.txt"),$stdout)
    [IO.File]::WriteAllText((Join-Path $root "$label.stderr.txt"),$stderr)
    $info=[ordered]@{
      command=@([IO.Path]::GetFileName($exe))+@($arguments | ForEach-Object {if([IO.Path]::IsPathRooted($_)){[IO.Path]::GetFileName($_)}else{$_}})
      exit_code=$p.ExitCode; process_id=$p.Id; utc_start=$created; wall_ms=$wall.Elapsed.TotalMilliseconds
    }
    $info | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath (Join-Path $root "$label.command.json") -Encoding utf8
    if($p.ExitCode -ne 0){throw "Child $label exit $($p.ExitCode)"}
    return [pscustomobject]@{info=$info; output=($stdout | ConvertFrom-Json -AsHashtable)}
  } finally {$p.Dispose()}
}
$samples=@()
# No doctor warm-up invocation. Measure process launch + redirected capture
# as observed by this parent; do not claim the OS file cache was flushed.
foreach ($i in 1..21) {
  $r=Capture @('doctor') ('doctor-{0:d2}' -f $i) 30000
  if($r.output.status -ne 'passed' -or $null -eq $r.output.elapsed_ms -or
    [double]$r.output.elapsed_ms -lt 0){throw "doctor JSON proof failed for run $i"}
  $samples+= [ordered]@{
    process=$i; pid=$r.info.process_id; utc_start=$r.info.utc_start;
    wall_ms=$r.info.wall_ms; internal_elapsed_ms=$r.output.elapsed_ms
  }
}
$p50=($samples.wall_ms | Sort-Object)[10]
$internalP50=($samples.internal_elapsed_ms | Sort-Object)[10]
$paintDir=Join-Path $root 'stage6-native-outputs'
$bench=Capture @('stage6-rtx',$asset,$paintDir) 'stage6-rtx'
function PickFile($name) {
  if([string]::IsNullOrWhiteSpace($name)){throw 'Missing reported PNG path'}
  $leaf=[IO.Path]::GetFileName($name)
  $file=Join-Path $paintDir $leaf
  $stream=[IO.File]::OpenRead($file)
  try {
    $header=[byte[]]::new(24)
    $stream.ReadExactly($header) 
    if([Convert]::ToHexString($header[0..7]) -ne '89504E470D0A1A0A'){throw 'Missing PNG signature'}
    $width=([uint32]$header[16] -shl 24) -bor ([uint32]$header[17] -shl 16) -bor ([uint32]$header[18] -shl 8) -bor [uint32]$header[19]
    $height=([uint32]$header[20] -shl 24) -bor ([uint32]$header[21] -shl 16) -bor ([uint32]$header[22] -shl 8) -bor [uint32]$header[23]
    if($width -lt 64 -or $height -lt 64 -or $stream.Length -lt 256){throw 'Invalid checkpoint PNG extent'}
    $length=$stream.Length
  } finally {$stream.Dispose()}
  [ordered]@{file="stage6-native-outputs/$leaf";sha256=(Digest $file);bytes=$length;width=$width;height=$height}
}
$r=$bench.output
$adapter=$r.adapter
if($r.status -ne 'passed' -or $r.headless -ne $true -or $r.strict_rtx -ne $true -or
   $adapter.name -notmatch '^NVIDIA\b.*\bRTX 4060\b' -or $adapter.name -match '\bRTX 4060 Ti\b' -or
   ([uint32]$adapter.vendor) -ne 4318 -or $adapter.device_type -notmatch 'discrete' -or
   $adapter.backend -notin @('vulkan','dx12') -or $r.software_fallback -ne $false -or
   $r.input_sha256 -ne $ExpectedGlbSha256.ToLowerInvariant() -or
   $r.exe_sha256 -ne $ExpectedExeSha256.ToLowerInvariant()
) {throw 'Native Stage6 renderer/identity evidence did not prove strict RTX 4060.'}
foreach($proofAdapter in @($r.frame_adapter,$r.strip_adapter)){
  if($proofAdapter.name -ne $adapter.name -or $proofAdapter.vendor -ne $adapter.vendor -or
    $proofAdapter.device -ne $adapter.device -or $proofAdapter.backend -ne $adapter.backend -or
    $proofAdapter.device_type -ne $adapter.device_type) { throw 'Paint, frame and strip adapter reports differ.' }
}
if(@($r.strip_frame_ms).Count -ne 6){throw 'Expected six individual frame timings.'}
foreach($key in @('paint_stroke_ms','frame_render_ms','strip_render_ms')){
  if(-not $r.Contains($key)){throw "Missing $key"}
  foreach($n in @($r[$key])){if(-not [double]::IsFinite($n) -or [double]$n -le 0){throw "Invalid timing $key"}}
}
$painted=PickFile $r.painted_png
$strip=PickFile $r.motion_strip_png
$fullFrame=PickFile $r.painted_frame_png
if($painted.sha256 -ne $r.painted_png_sha256 -or $strip.sha256 -ne $r.motion_strip_sha256){
    throw 'PNG evidence hashes differ from child-reported output.'
}
$paintedGlb=Join-Path $paintDir ([IO.Path]::GetFileName($r.painted_glb))
if((Digest $paintedGlb) -ne $r.painted_glb_sha256){throw 'Painted export digest differs from the child report.'}
if($painted.sha256 -eq $strip.sha256){throw 'Paint frame and strip must be distinct output images.'}
VerifyInputs
$proof=[ordered]@{
  status='passed';hardware=$adapter;exe_sha256=(Digest $exe);input_sha256=(Digest $asset);
  headless=$true;software_fallback=$false;native_process=$bench.info;
  paint_stroke_ms=$r.paint_stroke_ms;frame_render_ms=$r.frame_render_ms;strip_render_ms=$r.strip_render_ms;
  benchmark_notes='Paint/render timings are scopes reported by stage6-rtx. Doctor timings are outer child process wall and separate in-program stopwatch; no extra warm-up invocations, discarded outliers, or explicit OS cache flush. The executable checksum reads its bytes before launch.';
  doctor_first_wall_ms=$samples[0].wall_ms;doctor_median_wall_ms=$p50;doctor_median_internal_ms=$internalP50;
  doctor_passed_sub5_ms=($p50 -lt 5.0);doctor_processes=$samples;
  painted_png=$painted;painted_frame_png=$fullFrame;motion_strip_png=$strip;
  painted_glb_sha256=$r.painted_glb_sha256;scope=$r.measurements_scope;per_frame_strip_ms=$r.strip_frame_ms;per_stroke_ms=$r.paint_strokes_ms
}
$json=$proof | ConvertTo-Json -Depth 10
$json | Set-Content -LiteralPath (Join-Path $root 'stage6-rtx-checkpoint.json') -Encoding utf8
$json
