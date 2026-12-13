param([string]$IdfRoot = 'D:/esp/v6.1/esp-idf')
$ErrorActionPreference = 'Stop'
$src = Join-Path $IdfRoot 'components/esp_driver_twai/esp_twai_onchip.c'
if (!(Test-Path -LiteralPath $src -PathType Leaf)) { throw "Driver source not found: $src" }
Write-Output "IDF_ROOT=$IdfRoot"
git -C $IdfRoot rev-parse HEAD
git -C $IdfRoot describe --tags --always --dirty
git -C $IdfRoot status --short -- components/esp_driver_twai
Get-FileHash -Algorithm SHA256 -LiteralPath $src | Format-List
$c = Get-Content -LiteralPath $src
Write-Output '=== ISR / TX OWNERSHIP ==='
260..([Math]::Min(340,$c.Length)) | ForEach-Object { '{0}: {1}' -f $_,$c[$_-1] }
Write-Output '=== TX submission / current slot references ==='
Select-String -LiteralPath $src -Pattern 'p_curr_tx','tx_slot_num','twai_node_transmit','on_tx_done','arb_lost' -Context 3,3
Write-Output 'TWAI_INSPECT_END (read only, no motor or SDK changes)'
