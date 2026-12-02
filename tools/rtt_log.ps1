# Stream SEGGER RTT channel 0 from the nRF52832 over J-Link into a log file
# (and the console). Uses only the J-Link probe - never touches the PPK2 COM port.
#   powershell -File tools\rtt_log.ps1                # -> .pio\rtt.log
#   powershell -File tools\rtt_log.ps1 my.log
param([string]$LogFile = ".pio\rtt.log")

$logger = Get-ChildItem "C:\Program Files\SEGGER\JLink*\JLinkRTTLogger.exe" -ErrorAction SilentlyContinue |
          Sort-Object FullName | Select-Object -Last 1
if (-not $logger) { Write-Error "JLinkRTTLogger.exe not found"; exit 1 }

Write-Host "Logging RTT to $LogFile (Ctrl+C to stop)"
& $logger.FullName -Device NRF52832_XXAA -If SWD -Speed 4000 -RTTChannel 0 $LogFile
