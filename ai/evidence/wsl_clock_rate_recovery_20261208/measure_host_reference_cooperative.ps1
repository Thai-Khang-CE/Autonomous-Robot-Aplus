param([Parameter(Mandatory=$true)][ValidatePattern('^[a-z_0-9]+$')][string]$Phase,[int]$Samples=65)
$ErrorActionPreference='Stop'
$base='\\wsl.localhost\Ubuntu-24.04\home\nvviet05\robot_aplus_ws\repo\ai\evidence\wsl_clock_rate_recovery_20261208'
$out=Join-Path $base ($Phase+'.host.jsonl')
$fs=[IO.File]::Open($out,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write,[IO.FileShare]::Read)
$writer=[IO.StreamWriter]::new($fs,[Text.UTF8Encoding]::new($false));$writer.AutoFlush=$true
$psi=[Diagnostics.ProcessStartInfo]::new();$psi.FileName='wsl.exe';$psi.UseShellExecute=$false;$psi.CreateNoWindow=$true
$psi.RedirectStandardInput=$true;$psi.RedirectStandardOutput=$true;$psi.RedirectStandardError=$true
foreach($arg in @('-d','Ubuntu-24.04','--exec','/home/nvviet05/robot_aplus_ws/audit_sandbox/aplus_clock_probe')){$psi.ArgumentList.Add($arg)}
$proc=[Diagnostics.Process]::new();$proc.StartInfo=$psi
try {
 if(-not $proc.Start()){throw 'Could not start clock probe'}
 $ready=$proc.StandardOutput.ReadLine() | ConvertFrom-Json
 if(-not $ready.ready){throw 'Clock probe not ready'}
 $observedSamples=0
 for($i=0;$i -lt $Samples;$i++){
  if(Test-Path -LiteralPath (Join-Path $base ($Phase+'.stop'))){break}
  $before=[Diagnostics.Stopwatch]::GetTimestamp();$proc.StandardInput.WriteLine('sample');$proc.StandardInput.Flush()
  $line=$proc.StandardOutput.ReadLine();$after=[Diagnostics.Stopwatch]::GetTimestamp()
  if(-not $line){throw 'Clock probe ended unexpectedly'}
  $guest=$line | ConvertFrom-Json
  $row=[ordered]@{phase=$Phase;index=$i;qpc_before_ticks=$before;qpc_after_ticks=$after;qpc_frequency=[Diagnostics.Stopwatch]::Frequency;host_utc_ms=[DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds();guest=$guest}
  $writer.WriteLine(($row | ConvertTo-Json -Compress -Depth 5));$observedSamples++
  if(($i % 15) -eq 0){Write-Output "phase=$Phase sample=$i tick_us=$($guest.tick_us) freq_ppm=$([double]$guest.freq_scaled_ppm/65536)"}
  if($i+1 -lt $Samples){[Threading.Thread]::Sleep(1000)}
 }
 $proc.StandardInput.WriteLine('quit');$proc.StandardInput.Flush()
 if(-not $proc.WaitForExit(5000)){throw 'Clock probe has not exited'}
 $metadata=[ordered]@{phase=$Phase;samples=$observedSamples;maximum_samples=$Samples;exit_code=$proc.ExitCode;stopwatch_high_resolution=[Diagnostics.Stopwatch]::IsHighResolution;qpc_frequency=[Diagnostics.Stopwatch]::Frequency;stderr=$proc.StandardError.ReadToEnd()}
 $metadataPath=Join-Path $base ($Phase+'.metadata.json')
 if(Test-Path -LiteralPath $metadataPath){throw 'Existing metadata preserved'}
 [IO.File]::WriteAllText($metadataPath,($metadata | ConvertTo-Json -Depth 4),[Text.UTF8Encoding]::new($false))
 if($proc.ExitCode -ne 0){throw "Clock probe failed: $($proc.ExitCode)"}
 Write-Output "COMPLETE phase=$Phase samples=$Samples exit=$($proc.ExitCode)"
} finally {
 try{if(-not $proc.HasExited){$proc.StandardInput.WriteLine('quit');$proc.StandardInput.Flush();[void]$proc.WaitForExit(5000)}}catch{}
 $writer.Dispose();$proc.Dispose()
}