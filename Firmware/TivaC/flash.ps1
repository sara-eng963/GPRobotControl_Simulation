# LM Flash Build 1613. Default enumeration does not touch the target.
param([ValidateSet('Inspect','Backup','Program')][string]$Action='Inspect',
      [string]$Programmer=$env:LMFLASH_EXE, [switch]$Inhibited, [switch]$Studio,
      [switch]$RecoverPartial)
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
        $imageName = if ($Studio) { 'studio_j6.bin' } else { 'j6_can.bin' }
        $targetMarker = if ($Studio) { 'STUDIO_BOOT,3' } else { 'READY,V=5,CAN_DISABLED' }
        $old=[IO.File]::ReadAllBytes((Join-Path $dir $file))
        $bin=[IO.File]::ReadAllBytes((Join-Path $dir $imageName))
        $reset=[BitConverter]::ToUInt32($bin,4)
        $oldText=[Text.Encoding]::ASCII.GetString($old)
        $binText=[Text.Encoding]::ASCII.GetString($bin)
        $oldKnown=([BitConverter]::ToUInt32($old,0) -eq 0x20008000 -and
            ($oldText -match 'READY,V=[2345],CAN_DISABLED' -or
             $oldText.Contains('STUDIO_BOOT,3')))
        if ([BitConverter]::ToUInt32($bin,0) -ne 0x20008000 -or $bin.Length -gt 262144 -or
            ($reset -band 1) -ne 1 -or $reset -ge $bin.Length -or
            !$binText.Contains($targetMarker)) {
            throw "Invalid target image or missing marker $targetMarker. No programming."
        }
        if (!$oldKnown -and !$RecoverPartial) {
            throw "Existing flash is not a recognized diagnostic/Studio image. Backup preserved; confirm target identity then use -RecoverPartial. No programming."
        }
        if (!$oldKnown) {
            Write-Host 'Existing flash is recognized as partial/blank; reprogramming with -RecoverPartial.'
        }
        # Build 1613 intermittently returned Programming error 0x1/0x4 with the
        # default quick set or 500 kHz after writing only part of the image.
        # Manual ICDI JTAG with the board's 16 MHz clock succeeded at 100 kHz;
        # retry at a lower debug clock. The backup above preserves the old image.
        $programmed=$false
        foreach ($speed in @(100000,50000)) {
            Write-Host "Programming at $speed Hz with full erase and verify..."
            & $Programmer -q manual -i ICDI --debug-port JTAG -s $speed -x 16 -e all -v -r $imageName | Select-Object -Last 2 | Out-Host
            if (!$LASTEXITCODE) { $programmed=$true; break }
            Write-Host "Programming at $speed Hz failed; preserving backup and retrying at lower debug clock."
        }
        if (!$programmed) {throw 'Program/verify failed at all debug clocks. Preserve backup; reconnect DEBUG USB directly and retry with -RecoverPartial.'}
    }
} finally {Pop-Location}
