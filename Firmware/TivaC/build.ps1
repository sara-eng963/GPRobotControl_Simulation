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
$gcc = (Get-Command arm-none-eabi-gcc -ErrorAction Stop).Source
$argsGcc = @('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-g','-std=c11','-Wall','-Wextra','-ffunction-sections','-fdata-sections','-DPART_TM4C123GH6PM','-DTARGET_IS_TM4C123_RB1',"-I$root","-T$linker",'-Wl,--gc-sections','-Wl,-e,ResetISR','--specs=nano.specs','--specs=nosys.specs','-nostartfiles', (Join-Path $PSScriptRoot 'main.c'),$startup,(Join-Path $PSScriptRoot 'heap.c'),$lib,'-o',$elf)
& $gcc @argsGcc
if ($LASTEXITCODE -ne 0) { throw "GCC failed: $LASTEXITCODE" }
& arm-none-eabi-objcopy -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { throw "objcopy failed: $LASTEXITCODE" }
& arm-none-eabi-size $elf
if ($LASTEXITCODE -ne 0) { throw "size failed: $LASTEXITCODE" }
Write-Host "BUILD_OK,$bin"
