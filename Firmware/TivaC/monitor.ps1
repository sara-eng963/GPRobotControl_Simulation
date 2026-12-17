param([string]$Port = 'COM5')
$ErrorActionPreference = 'Stop'
# Uses the existing Python/pyserial environment, same as CAN_Physical_Analyzer.
& python -m serial.tools.miniterm $Port 115200 --eol LF
if ($LASTEXITCODE -ne 0) { throw "Serial monitor failed ($LASTEXITCODE). Use the existing pyserial venv." }
