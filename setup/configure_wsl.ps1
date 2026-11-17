# Create/update %USERPROFILE%\.wslconfig [wsl2] keys safely (backs up, preserves unrelated settings).
param([string]$Memory = '32GB', [int]$Processors = 12, [string]$Swap = '16GB')
$path = "$env:USERPROFILE\.wslconfig"
$want = [ordered]@{ memory = $Memory; processors = "$Processors"; swap = $Swap; guiApplications = 'true' }
$lines = @(); if (Test-Path $path) { Copy-Item $path "$path.bak.$(Get-Date -Format yyyyMMddHHmmss)"; $lines = Get-Content $path }
if (-not ($lines -match '^\s*\[wsl2\]\s*$')) { $lines += '[wsl2]' }
$out = New-Object System.Collections.Generic.List[string]; $inWsl2 = $false; $done = @{}
foreach ($l in $lines) {
  if ($l -match '^\s*\[(.+)\]\s*$') {
    if ($inWsl2) { foreach ($k in $want.Keys) { if (-not $done[$k]) { $out.Add("$k=$($want[$k])"); $done[$k] = $true } } }
    $inWsl2 = ($matches[1] -eq 'wsl2'); $out.Add($l); continue }
  if ($inWsl2 -and $l -match '^\s*([A-Za-z]+)\s*=') { $k = $matches[1]; if ($want.Contains($k)) { $out.Add("$k=$($want[$k])"); $done[$k] = $true; continue } }
  $out.Add($l)
}
if ($inWsl2) { foreach ($k in $want.Keys) { if (-not $done[$k]) { $out.Add("$k=$($want[$k])") } } }
$out | Set-Content $path -Encoding ascii
Get-Content $path
"Apply with: wsl --shutdown   (stops all distros, including Docker Desktop)"
