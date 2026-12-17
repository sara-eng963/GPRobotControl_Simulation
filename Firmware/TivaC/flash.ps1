# GUI workflow until Build 1613 command-line arguments are verified.
$ErrorActionPreference = 'Stop'
$bin = Join-Path $PSScriptRoot 'build\j6_can.bin'
if (-not (Test-Path -LiteralPath $bin -PathType Leaf)) { throw 'Run build.ps1 first.' }
Set-Clipboard -Value $bin
Write-Host "Binary path copied to clipboard: $bin"
Write-Host 'LM Flash Programmer: TM4C123G LaunchPad, Program -> Browse -> paste path.'
Write-Host 'Offset 0, Verify After Program, Reset MCU After Program. Program only with independent inhibition.'
$existing = Get-Process LMFlash -ErrorAction SilentlyContinue
if ($existing) { Write-Host 'LM Flash Programmer is already open.'; return }
$paths = @()
foreach ($base in @($env:ProgramFiles, ${env:ProgramFiles(x86)})) {
    if ($base) {
        $ti = Join-Path $base 'Texas Instruments'
        if (Test-Path $ti) { $paths += @(Get-ChildItem $ti -Recurse -Filter LMFlash.exe -File -ErrorAction SilentlyContinue) }
    }
}
if ($paths.Count -gt 0) { Start-Process -FilePath $paths[0].FullName }
else { Write-Host 'Open LM Flash Programmer from Start menu.' }
