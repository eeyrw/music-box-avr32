# Flash the AVR32 firmware with a fast JTAG clock and no `reset` command.
# Usage: powershell -File tools/flash.ps1 [-Elf build_cmake\music-box-avr32.elf] [-Clock 1mhz]
param(
    [string]$Elf = "build_cmake\music-box-avr32.elf",
    [string]$Clock = "1mhz"
)
$ErrorActionPreference = 'Stop'
$ap = 'D:\Atmel\Studio\7.0\atbackend\atprogram.exe'
if (-not (Test-Path $Elf)) { throw "ELF not found: $Elf" }
$sw = [Diagnostics.Stopwatch]::StartNew()
& $ap -cl $Clock -t jtagice3 -i JTAG -d at32uc3b0512 program -f $Elf
$rc = $LASTEXITCODE
$sw.Stop()
"flash exit=$rc  ({0:N1} s)" -f $sw.Elapsed.TotalSeconds
exit $rc
