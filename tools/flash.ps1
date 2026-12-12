# Заливка прошивки без кнопок BOOT/RST: скрипт сам переводит ESP32
# в загрузочный режим линиями DTR/RTS (CH340), затем запускает esptool
# с --before no_reset.
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Port COM6
param(
  [string]$Port = 'COM6',
  [string]$ProjectDir = "$(Split-Path -Parent $PSScriptRoot)\firmware"
)

$ErrorActionPreference = 'Stop'
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"

Write-Output "[flash] hold ESP32 in download mode via DTR/RTS on $Port"
$sp = New-Object System.IO.Ports.SerialPort $Port, 115200, 'None', 8, 'One'
$sp.Open()
$sp.DtrEnable = $false        # IO0 high
$sp.RtsEnable = $true         # EN low -> reset
Start-Sleep -Milliseconds 150
$sp.DtrEnable = $true         # IO0 low
$sp.RtsEnable = $false        # EN high -> boot from download
Start-Sleep -Milliseconds 80
$sp.DtrEnable = $false        # IO0 high (latched already)
Start-Sleep -Milliseconds 100
$sp.Close()
Start-Sleep -Milliseconds 150

Write-Output "[flash] upload"
& $pio run -d $ProjectDir -t upload --upload-port $Port
exit $LASTEXITCODE
