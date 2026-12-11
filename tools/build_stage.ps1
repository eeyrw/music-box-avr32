# Minimal S2 bring-up build: clock + FreeRTOS + two dummy tasks.
$ErrorActionPreference = 'Stop'
$repo = 'C:\Users\yuan\Desktop\music-box-avr32'
$src  = Join-Path $repo 'music-box-avr32\src'
$out  = Join-Path $repo 'build_stage'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$gcc  = 'D:\Atmel\Studio\7.0\toolchain\avr32\avr32-gnu-toolchain\bin\avr32-gcc.exe'
$objcopy = 'D:\Atmel\Studio\7.0\toolchain\avr32\avr32-gnu-toolchain\bin\avr32-objcopy.exe'
$dfp  = 'D:\Atmel\Studio\7.0\packs\atmel\UC3B_DFP\1.0.29\include\AT32UC3B0512'

$inc = @(
  'ASF\avr32\drivers\gpio','ASF\avr32\utils\preprocessor','ASF\avr32\utils','ASF\common\utils',
  'ASF\avr32\drivers\intc','ASF\avr32\drivers\pm','ASF\avr32\drivers\flashc','ASF\avr32\drivers\ssc\i2s',
  '.','Config','ASF\avr32\drivers\usart','ASF\avr32\utils\debug','ASF\common\boards','ASF\avr32\drivers\usbb',
  'ASF\common\services\clock','ASF\common\services\sleepmgr','ASF\common\services\usb','ASF\common\services\usb\udc',
  'ASF\avr32\drivers\adc','ASF\avr32\drivers\pwm','ASF\avr32\drivers\cpu\cycle_counter','ASF\common\services\delay',
  'ASF\common\services\usb\class\vendor','ASF\common\services\usb\class\vendor\device','ASF\common\services\usb\class\cdc',
  'ASF\common\services\usb\class\cdc\device','ASF\common\services\usb\class\midi\device','ASF\common\services\usb\class\audio\device',
  'ASF\common\boards\user_board','ASF\avr32\drivers\pdca','ASF\common\services\usb\class\composite',
  'BankSynth','FreeRTOS\include','FreeRTOS\portable\GCC_AVR32_UC3','FreeRTOS\compat'
)
$I = @(); foreach($d in $inc){ $I += ('-I' + (Join-Path $src $d)) }; $I += ('-I' + $dfp)

$cflags = @('-x','c','-DDEBUG','-DBOARD=USER_BOARD','-DUDD_ENABLE') + $I + @(
  '-O1','-fdata-sections','-ffunction-sections','-masm-addr-pseudos','-g3','-Wall',
  '-mpart=uc3b0512','-c','-std=gnu99','-fno-strict-aliasing','-Wstrict-prototypes',
  '-Wmissing-prototypes','-Werror-implicit-function-declaration','-Wpointer-arith',
  '-mrelax','-mno-cond-exec-before-reload')
$sflags = @('-x','assembler-with-cpp','-c','-mpart=uc3b0512','-mrelax','-DBOARD=USER_BOARD') + $I

$c_src = @(
  'ASF\avr32\drivers\gpio\gpio.c','ASF\avr32\drivers\intc\intc.c',
  'ASF\avr32\drivers\pm\pm.c','ASF\avr32\drivers\pm\pm_conf_clocks.c',
  'ASF\avr32\drivers\pm\power_clocks_lib.c','ASF\common\services\clock\uc3b0_b1\sysclk.c',
  'ASF\common\services\sleepmgr\uc3\sleepmgr.c','ASF\common\boards\user_board\init.c',
  'ASF\avr32\drivers\usart\usart.c','ASF\avr32\utils\debug\debug.c',
  'ASF\avr32\utils\debug\print_funcs.c','ASF\avr32\drivers\flashc\flashc.c',
  'FreeRTOS\tasks.c','FreeRTOS\queue.c','FreeRTOS\list.c','FreeRTOS\heap_4.c',
  'FreeRTOS\portable\GCC_AVR32_UC3\port.c','FreeRTOS\compat\compat.c',
  'stage_main.c'
)
$s_src = @(
  'ASF\avr32\utils\startup\startup_uc3.S','ASF\avr32\utils\startup\trampoline_uc3.S',
  'FreeRTOS\portable\GCC_AVR32_UC3\exception.S'
)

$objs = @()
foreach($rel in $c_src){
  $p = Join-Path $src $rel
  $o = Join-Path $out (($rel -replace '[\\/]','_') + '.o')
  & $gcc @cflags $p '-o' $o
  if($LASTEXITCODE -ne 0){ throw "compile failed: $rel" }
  $objs += $o
}
foreach($rel in $s_src){
  $p = Join-Path $src $rel
  $o = Join-Path $out (($rel -replace '[\\/]','_') + '.o')
  & $gcc @sflags $p '-o' $o
  if($LASTEXITCODE -ne 0){ throw "assemble failed: $rel" }
  $objs += $o
}

$elf = Join-Path $out 'stage.elf'
$map = Join-Path $out 'stage.map'
$link = @('-o',$elf) + $objs + @(
  '-nostartfiles', ("-Wl,-Map=" + $map),
  '-Wl,--start-group','-lm','-Wl,--end-group','-Wl,--gc-sections','--rodata-writable',
  '-Wl,--direct-data','-mpart=uc3b0512','-Wl,--relax','-Wl,-e,_trampoline')
& $gcc @link
if($LASTEXITCODE -ne 0){ throw "link failed" }
& $objcopy -O ihex -R .eeprom -R .fuse -R .lock -R .signature $elf (Join-Path $out 'stage.hex')
& 'D:\Atmel\Studio\7.0\toolchain\avr32\avr32-gnu-toolchain\bin\avr32-size.exe' $elf
Write-Output "BUILD OK -> $elf"
