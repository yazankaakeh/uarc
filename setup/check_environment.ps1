# UARC Phase 1 host audit (read-only). Run: powershell -ExecutionPolicy Bypass -File check_environment.ps1
$os = Get-CimInstance Win32_OperatingSystem
$cpu = Get-CimInstance Win32_Processor
"OS        : $($os.Caption) build $($os.BuildNumber) ($((Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion').DisplayVersion))"
"CPU       : $($cpu.Name) | cores $($cpu.NumberOfCores) | logical $($cpu.NumberOfLogicalProcessors)"
"RAM       : $([math]::Round($os.TotalVisibleMemorySize/1MB,1)) GB"
"Hypervisor: $((Get-CimInstance Win32_ComputerSystem).HypervisorPresent)  (True = virtualization active)"
Get-CimInstance Win32_VideoController | ForEach-Object { "GPU       : $($_.Name) | driver $($_.DriverVersion)" }
"nvidia-smi: $(nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader 2>&1)"
Get-PSDrive -PSProvider FileSystem | Where-Object Used -ne $null | ForEach-Object { "Disk $($_.Name): : $([math]::Round($_.Free/1GB,1)) GB free" }
"--- WSL";   (wsl --version 2>&1) -replace "`0",''
"--- Distros"; (wsl -l -v 2>&1) -replace "`0",''
"--- .wslconfig"; if (Test-Path "$env:USERPROFILE\.wslconfig") { Get-Content "$env:USERPROFILE\.wslconfig" } else { '(none)' }
