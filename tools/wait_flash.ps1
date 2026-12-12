# Ждёт, пока плату переведут в режим загрузки вручную (IO0 на GND + RST),
# и повторяет заливку, пока не получится.
#   powershell -ExecutionPolicy Bypass -File tools\wait_flash.ps1 -Port COM6 -Minutes 6
param(
  [string]$Port = 'COM6',
  [int]$Minutes = 6,
  [string]$ProjectDir = "$(Split-Path -Parent $PSScriptRoot)\firmware"
)

$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"
$log = Join-Path $ProjectDir 'flash.log'
$deadline = (Get-Date).AddMinutes($Minutes)
$attempt = 0

while ((Get-Date) -lt $deadline) {
  $attempt++
  Write-Output "=== attempt $attempt $(Get-Date -Format HH:mm:ss) ==="
  $out = & $pio run -d $ProjectDir -t upload --upload-port $Port 2>&1
  $out | Add-Content -LiteralPath $log -Encoding UTF8
  $tail = $out | Select-Object -Last 4
  $tail | ForEach-Object { Write-Output $_ }
  if ($LASTEXITCODE -eq 0) {
    Write-Output "FLASH_OK"
    exit 0
  }
  Start-Sleep -Seconds 3
}
Write-Output "FLASH_TIMEOUT"
exit 1
