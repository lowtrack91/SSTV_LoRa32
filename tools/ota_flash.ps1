<#
.SYNOPSIS
  OTA-прошивка платы через её точку доступа с автоматическим возвратом Wi-Fi.

.DESCRIPTION
  1. Запоминает текущую Wi-Fi-сеть (домашнюю, с интернетом).
  2. Переключает адаптер на точку доступа платы SSTV_LoRa32 (192.168.4.1).
     Если плата в этот момент передаёт SSTV и AP погашена (quiet TX),
     подключение повторяется до истечения таймаута.
  3. Выключает маяк через /api/beacon?en=0, чтобы передача не оборвала OTA.
  4. Собирает env ota и прошивает плату (espota, пароль sstv).
  5. Проверяет /api/status (метка сборки, флаг bcn.auto).
  6. Возвращает ноутбук в домашнюю сеть и проверяет интернет.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File tools\ota_flash.ps1

.EXAMPLE
  # прошить, но остаться в сети платы (например, чтобы открыть веб-интерфейс)
  powershell -ExecutionPolicy Bypass -File tools\ota_flash.ps1 -KeepBoardNetwork
#>
param(
  [string]$BoardSsid = 'SSTV_LoRa32',
  [string]$BoardIp   = '192.168.4.1',
  [string]$HomeSsid  = '',
  [int]$ConnectTimeoutSec = 180,
  [switch]$SkipBeaconOff,
  [switch]$KeepBoardNetwork,
  [switch]$VerifyOnly
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$fw = Join-Path $root 'firmware'

function Get-WlanSsid {
  $out = netsh wlan show interfaces
  foreach ($line in $out) {
    if ($line -match '^\s+SSID\s+:\s*(.+?)\s*$') { return $Matches[1] }
  }
  return ''
}

function Connect-Wlan([string]$ssid) {
  $out = netsh wlan connect name="$ssid" ssid="$ssid" 2>&1
  Write-Host ("[wifi] connect '{0}': {1}" -f $ssid, (($out | Out-String).Trim()))
}

function Wait-Board {
  param([int]$TimeoutSec)
  $deadline = (Get-Date).AddSeconds($TimeoutSec)
  while ((Get-Date) -lt $deadline) {
    if ((Get-WlanSsid) -ne $BoardSsid) {
      Connect-Wlan $BoardSsid
      Start-Sleep -Seconds 3
      continue
    }
    if (Test-Connection -ComputerName $BoardIp -Count 1 -Quiet -ErrorAction SilentlyContinue) {
      Write-Host "[wifi] подключено к '$BoardSsid', $BoardIp отвечает"
      return $true
    }
    Start-Sleep -Seconds 3
  }
  return $false
}

$prevSsid = $HomeSsid
if (-not $prevSsid) { $prevSsid = Get-WlanSsid }
if ($prevSsid -eq $BoardSsid) { $prevSsid = '' }
Write-Host "[wifi] домашняя сеть: '$prevSsid'"

$switched = $false
$ok = $false
try {
  if ((Get-WlanSsid) -ne $BoardSsid) {
    $switched = $true
    Connect-Wlan $BoardSsid
  }
  if (-not (Wait-Board -TimeoutSec $ConnectTimeoutSec)) {
    throw "не удалось подключиться к '$BoardSsid' / $BoardIp"
  }

  if ($VerifyOnly) {
    $page = Invoke-WebRequest -UseBasicParsing -TimeoutSec 8 "http://$BoardIp/"
    # PowerShell 5.1 декодирует text/html без charset как Latin-1, поэтому
    # берём сырые байты и декодируем UTF-8 вручную.
    $bytes = $page.RawContentStream.ToArray()
    $html = [System.Text.Encoding]::UTF8.GetString($bytes)
    $st = Invoke-RestMethod -TimeoutSec 5 "http://$BoardIp/api/status"
    Write-Host ("[board] fw={0}; beacon en={1}, auto={2}" -f $st.fw, $st.bcn.en, $st.bcn.auto)
    foreach ($needle in @('b_auto', 'Интервал', 'Маяк', 'Запускать при включении')) {
      Write-Host ("[ui] '{0}': {1}" -f $needle, $html.Contains($needle))
    }
    $ok = $true
    return
  }

  if (-not $SkipBeaconOff) {
    $off = $false
    for ($i = 0; $i -lt 10 -and -not $off; $i++) {
      try {
        $r = Invoke-WebRequest -UseBasicParsing -TimeoutSec 5 "http://$BoardIp/api/beacon?en=0"
        Write-Host "[board] маяк выключен (HTTP $($r.StatusCode))"
        $off = $true
      } catch {
        Start-Sleep -Seconds 2
      }
    }
    if (-not $off) { Write-Warning "[board] не удалось выключить маяк, продолжаю" }
  }

  Write-Host "[pio] сборка и OTA-прошивка (env ota)..."
  & python -m platformio run -d $fw -e ota -t upload
  if ($LASTEXITCODE -ne 0) { throw "PlatformIO upload завершился с кодом $LASTEXITCODE" }

  # После OTA плата перезагружается: ждём, пока снова ответит веб.
  Write-Host "[board] ожидание перезагрузки..."
  $status = $null
  $deadline = (Get-Date).AddSeconds(45)
  while ((Get-Date) -lt $deadline) {
    try {
      $status = Invoke-RestMethod -TimeoutSec 4 "http://$BoardIp/api/status"
      break
    } catch {
      Start-Sleep -Seconds 2
    }
  }
  if ($status) {
    Write-Host ("[board] новая прошивка: fw={0}; beacon auto={1}" -f $status.fw, $status.bcn.auto)
  } else {
    Write-Warning "[board] плата не ответила после перезагрузки (проверьте по USB/Serial)"
  }
  $ok = $true
}
finally {
  if ($switched -and $prevSsid -and -not $KeepBoardNetwork) {
    Write-Host "[wifi] возврат на '$prevSsid'..."
    Connect-Wlan $prevSsid
    $back = $false
    for ($i = 0; $i -lt 20; $i++) {
      if ((Get-WlanSsid) -eq $prevSsid) { $back = $true; break }
      Start-Sleep -Seconds 2
    }
    Start-Sleep -Seconds 3
    if ($back) {
      if (Test-Connection -ComputerName 8.8.8.8 -Count 1 -Quiet -ErrorAction SilentlyContinue) {
        Write-Host "[wifi] '$prevSsid' подключена, интернет доступен"
      } else {
        Write-Warning "[wifi] '$prevSsid' подключена, но интернет не отвечает"
      }
    } else {
      Write-Warning "[wifi] не удалось вернуться на '$prevSsid' (профиль мог быть удалён)"
    }
  }
}

if ($ok) { exit 0 } else { exit 1 }
