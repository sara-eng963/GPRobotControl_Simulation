# LM Flash Build 1613. Default enumeration does not touch the target.
param([ValidateSet('Inspect','Backup','Program')][string]$Action='Inspect',
      [string]$Programmer=$env:LMFLASH_EXE, [switch]$Inhibited)
$ErrorActionPreference='Stop'
$devices=@(Get-CimInstance Win32_PnPEntity | Where-Object DeviceID -like 'USB\VID_1CBE&PID_00FD*')
$devices | Format-Table Name,Status,ConfigManagerErrorCode | Out-Host
$debug=@($devices | Where-Object DeviceID -like '*&MI_02\*')
if ($debug.Count -ne 1 -or $debug[0].ConfigManagerErrorCode -ne 0) {
    throw 'Require one healthy ICDI JTAG/SWD device. Check DEBUG cable, power and driver.'
}
if (!$Programmer) { $Programmer=(Get-Command LMFlash.exe -ErrorAction SilentlyContinue).Source }
if (!$Programmer) {
    $key='HKLM:\SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall\*'
    $install=Get-ItemProperty $key | Where-Object DisplayName -eq 'LM Flash Programmer' | Select-Object -First 1
    $paths=@("$($install.InstallLocation)\LMFlash.exe","$($install.InstallSource)lmflash\LMFlash.exe",
        "${env:ProgramFiles(x86)}\Texas Instruments\Stellaris\LM Flash Programmer\LMFlash.exe")
    $Programmer=$paths | Where-Object {Test-Path -LiteralPath $_ -PathType Leaf} | Select-Object -First 1
}
if (!$Programmer) {throw 'Supply -Programmer with the full path to LMFlash.exe'}
$version=(& $Programmer --version | Out-String).Trim()
if ($version -ne 'Build 1613') {throw "Unexpected LM Flash version $version"}
Write-Host "$Programmer $version"
if ($Action -eq 'Inspect') {return}
if (!$Inhibited) {throw 'Readback may halt/reset MCU. Confirm independent inhibition with -Inhibited.'}
if (Get-Process LMFlash -ErrorAction SilentlyContinue) {throw 'Close LM Flash Programmer GUI first'}
$dir=Join-Path $PSScriptRoot 'build'
[void][IO.Directory]::CreateDirectory($dir)
Push-Location $dir
try {
    $file="backup-$(Get-Date -Format yyyyMMdd-HHmmss-fff).bin"
    if (Test-Path $file) {throw 'Backup already exists'}
    & $Programmer -q ek-tm4c123gxl -u "all,$file" | Select-Object -Last 2 | Out-Host
    if ($LASTEXITCODE -or (Get-Item $file).Length -ne 262144) {throw 'Readback failed. No programming.'}
    Write-Host "$file SHA256=$((Get-FileHash $file).Hash)"
    if ($Action -eq 'Program') {
        $old=[IO.File]::ReadAllBytes((Join-Path $dir $file))
        $bin=[IO.File]::ReadAllBytes((Join-Path $dir 'j6_can.bin'))
        $reset=[BitConverter]::ToUInt32($bin,4)
        if ([BitConverter]::ToUInt32($old,0) -ne 0x20008000 -or
            [Text.Encoding]::ASCII.GetString($old) -notmatch 'READY,V=[234],CAN_DISABLED' -or
            [BitConverter]::ToUInt32($bin,0) -ne 0x20008000 -or $bin.Length -gt 262144 -or
            ($reset -band 1) -ne 1 -or $reset -ge $bin.Length -or
            ![Text.Encoding]::ASCII.GetString($bin).Contains('READY,V=4,CAN_DISABLED')) {
            throw 'Expected existing diagnostic and valid V4 image. No programming.'
        }
        # No -e. Build 1613 erases only pages needed by the binary.
        & $Programmer -q ek-tm4c123gxl -v -r j6_can.bin | Select-Object -Last 2 | Out-Host
        if ($LASTEXITCODE) {throw 'Program/verify failed. Preserve backup and inspect ICDI.'}
    }
} finally {Pop-Location}
