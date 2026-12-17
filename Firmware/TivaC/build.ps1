$ErrorActionPreference = 'Stop'
$root = $env:TIVAWARE_ROOT
if (-not $root) { $root = [Environment]::GetEnvironmentVariable('TIVAWARE_ROOT','User') }
if (-not $root) { $root = 'C:\ti\TivaWare_C_Series-2.2.0.295' }
$startup = Join-Path $PSScriptRoot 'startup.c'
$linker = Join-Path $PSScriptRoot 'tm4c123.ld'
$lib = Join-Path $root 'driverlib\gcc\libdriver.a'
foreach ($p in @($startup,$linker,$lib)) { if (-not (Test-Path -LiteralPath $p -PathType Leaf)) { throw "Missing SDK file: $p" } }
$build = Join-Path $PSScriptRoot 'build'
New-Item -ItemType Directory -Force $build | Out-Null
$elf = Join-Path $build 'j6_can.elf'
$bin = Join-Path $build 'j6_can.bin'
Remove-Item $elf,$bin -ErrorAction SilentlyContinue
$gcc = (Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue).Source
if (-not $gcc) {
    $key='HKLM:\SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall\Arm GNU Toolchain * arm-none-eabi'
    foreach ($entry in Get-ItemProperty -Path $key -ErrorAction SilentlyContinue) {
        $folder=Split-Path ($entry.UninstallString.Trim('"'))
        $candidate=Join-Path $folder 'bin\arm-none-eabi-gcc.exe'
        if (Test-Path -LiteralPath $candidate) { $gcc=$candidate; break }
    }
}
if (-not $gcc) { throw 'Arm GCC missing. Add the toolchain bin directory to PATH.' }
$tools=Split-Path $gcc
& $gcc --version | Select-Object -First 1
$argsGcc = @('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-g','-std=c11','-Wall','-Wextra','-Werror=format','-ffunction-sections','-fdata-sections','-DPART_TM4C123GH6PM','-DTARGET_IS_TM4C123_RB1',"-I$root","-T$linker",'-Wl,--gc-sections','-Wl,-e,ResetISR','--specs=nano.specs','--specs=nosys.specs','-nostartfiles', (Join-Path $PSScriptRoot 'main.c'),$startup,(Join-Path $PSScriptRoot 'heap.c'),$lib,'-o',$elf)
& $gcc @argsGcc
if ($LASTEXITCODE -ne 0) { throw "GCC failed: $LASTEXITCODE" }
& (Join-Path $tools 'arm-none-eabi-objcopy.exe') -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { throw "objcopy failed: $LASTEXITCODE" }
& (Join-Path $tools 'arm-none-eabi-size.exe') $elf
if ($LASTEXITCODE -ne 0) { throw "size failed: $LASTEXITCODE" }
$image=[IO.File]::ReadAllBytes($bin)
$reset=[BitConverter]::ToUInt32($image,4)
if ([BitConverter]::ToUInt32($image,0) -ne 0x20008000 -or ($reset -band 1) -ne 1 -or
    $reset -ge $image.Length -or $image.Length -gt 262144) {throw 'Invalid LaunchPad vector or size'}
Write-Host "BUILD_OK,$bin,SHA256=$((Get-FileHash -LiteralPath $bin).Hash)"
