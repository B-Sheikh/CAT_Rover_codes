param([Parameter(Mandatory=$true)][string]$Port,
      [ValidateSet('esp32','esp32s3')][string]$Chip='esp32')
$ErrorActionPreference = 'Stop'
$toolRoot = Join-Path $env:LOCALAPPDATA 'Arduino15\packages\esp32\tools\esptool_py'
$tool = Get-ChildItem -LiteralPath $toolRoot -Directory |
    Sort-Object { [version]$_.Name } -Descending |
    ForEach-Object { Join-Path $_.FullName 'esptool.exe' } |
    Where-Object { Test-Path -LiteralPath $_ } |
    Select-Object -First 1
if (-not $tool) { throw 'Install esp32 by Espressif Systems in Arduino IDE first.' }
Write-Host "Check the $Chip board with motor power disconnected and USB only. Close Serial Monitor first."
$oldPreference = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
$lines = & $tool --chip $Chip --port $Port --baud 115200 --after no-reset --no-stub flash-id 2>&1
$resultCode = $LASTEXITCODE
$ErrorActionPreference = $oldPreference
$output = $lines | Out-String
Write-Host $output
$logPath = Join-Path $PSScriptRoot 'flash-check.txt'
[IO.File]::WriteAllText($logPath, $output)
if ($resultCode -ne 0 -or $output -match '(?im)Manufacturer:\s*(?:0x)?(?:ff|00)\s*$' -or
    $output -match 'Detected flash size:\s*Unknown' -or
    $output -notmatch 'Detected flash size:\s*\d+\s*[KM]B') {
    Write-Host 'FAILED: no trustworthy flash identification. Do not erase or upload yet.' -ForegroundColor Red
    Write-Host 'Try another USB data cable/direct USB port. Persistent failure on the bare board needs hardware repair/replacement.'
    exit 1
}
Write-Host 'Flash identified. Configure its actual size and a matching partition layout before uploading.' -ForegroundColor Green
Write-Host 'Board remains in bootloader; normal Arduino upload can reset and program it.'
