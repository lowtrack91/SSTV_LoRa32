# Опрос тестовой прошивки по Serial без интерактивного монитора.
# Пример:
#   powershell -ExecutionPolicy Bypass -File tools\serial_probe.ps1 -Port COM6 `
#       -BootSeconds 10 -Commands i,t,p,a -WaitSeconds 8
param(
  [string]$Port = 'COM6',
  [int]$Baud = 115200,
  [int]$BootSeconds = 8,
  [string[]]$Commands = @(),
  [int]$WaitSeconds = 6,
  [switch]$Reset
)

$ErrorActionPreference = 'Stop'
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8 } catch { }

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.Encoding = [System.Text.Encoding]::UTF8
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.ReadTimeout = 300
$sp.WriteTimeout = 1000
$sp.Open()
Start-Sleep -Milliseconds 100

if ($Reset) {
  # Автосброс платы: RTS -> EN, DTR -> GPIO0 (DTR оставляем в false)
  $sp.DtrEnable = $false
  $sp.RtsEnable = $true
  Start-Sleep -Milliseconds 120
  $sp.RtsEnable = $false
  Start-Sleep -Milliseconds 50
}

function Read-For([int]$seconds) {
  $sw = [Diagnostics.Stopwatch]::StartNew()
  while ($sw.Elapsed.TotalSeconds -lt $seconds) {
    try {
      $line = $sp.ReadLine()
      Write-Output $line
    } catch [System.TimeoutException] {
      # нет данных — ждём дальше
    }
  }
}

Write-Output "=== boot log ($BootSeconds s) ==="
Read-For $BootSeconds

foreach ($cmd in $Commands) {
  if ([string]::IsNullOrWhiteSpace($cmd)) { continue }
  Write-Output "=== cmd '$cmd' ==="
  $sp.Write($cmd + "`n")
  Read-For $WaitSeconds
}

$sp.Close()
Write-Output "=== end ==="
