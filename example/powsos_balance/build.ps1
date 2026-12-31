# 使用已安装的 Keil MDK、STM32F1 器件包和 CMSIS 离线生成固件，不访问烧录器。
param(
    [string]$ArmRoot = 'D:/keil/ARM',
    [string]$DevicePack = '2.3.0',
    [string]$CmsisPack = '5.3.0',
    [string]$Out = (Join-Path $PSScriptRoot '../../build/powsos'),
    [switch]$Bench
)
$ErrorActionPreference = 'Stop'
$tools = Join-Path $ArmRoot 'ARMCLANG/bin'
$pack = Join-Path $ArmRoot "PACK/Keil/STM32F1xx_DFP/$DevicePack/Device"
$cmsis = Join-Path $ArmRoot "PACK/ARM/CMSIS/$CmsisPack/CMSIS/Include"
$variant = if ($Bench) { 'bench' } else { 'diag' }
$dir = (New-Item -ItemType Directory -Force -Path (Join-Path $Out $variant)).FullName
$flags = @(
    '--target=arm-arm-none-eabi', '-mcpu=cortex-m3', '-mthumb', '-std=c99',
    '-O1', '-Wall', '-Wextra', '-Werror', '-DSTM32F10X_MD', '-D__MICROLIB',
    '-isystem', "$pack/Include", '-isystem', $cmsis
)
$sources = @('main', 'imu', 'tilt')
if ($Bench) {
    $flags += '-DBENCH_JOG'
    $sources += 'jog'
}
$objects = @("$dir/startup.o")
& "$tools/armasm.exe" '--cpu=Cortex-M3' --apcs=interwork --pd '__MICROLIB SETA 1' `
    -o $objects[0] "$pack/Source/ARM/startup_stm32f10x_md.s"
if ($LASTEXITCODE) { throw 'startup' }
foreach ($name in $sources) {
    $obj = "$dir/$name.o"
    & "$tools/armclang.exe" @flags -c "$PSScriptRoot/$name.c" -o $obj
    if ($LASTEXITCODE) { throw $name }
    $objects += $obj
}
$target = "$dir/powsos-$variant"
& "$tools/armlink.exe" --cpu=Cortex-M3 --library_type=microlib --entry=Reset_Handler `
    --ro_base=0x08000000 --rw_base=0x20000000 '--first=startup.o(RESET)' `
    --map --list "$target.map" -o "$target.axf" @objects
if ($LASTEXITCODE) { throw 'link' }
& "$tools/fromelf.exe" --i32combined --output "$target.hex" "$target.axf"
if ($LASTEXITCODE) { throw 'hex' }
& "$tools/fromelf.exe" --bincombined --output "$target.bin" "$target.axf"
if ($LASTEXITCODE) { throw 'bin' }
# 检查初始栈、拇指指令入口和片上 Flash 范围，避免输出起始地址错误的固件。
$data = [IO.File]::ReadAllBytes("$target.bin")
$sp = [BitConverter]::ToUInt32($data, 0)
$pc = [BitConverter]::ToUInt32($data, 4)
if ($data.Length -gt 131072 -or $sp -le 0x20000000 -or $sp -gt 0x20005000 `
        -or ($sp % 8) -ne 0 -or $pc -lt 0x08000001 -or ($pc % 2) -ne 1 `
        -or $pc -ge (0x08000000 + $data.Length)) { throw 'Invalid vectors' }
Write-Output ("{0}.hex  {1} B  SP 0x{2:X8}  PC 0x{3:X8}" -f $target,$data.Length,$sp,$pc)
Get-FileHash -LiteralPath "$target.hex" -Algorithm SHA256 | Format-List Hash
