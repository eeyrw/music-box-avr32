cmake_minimum_required(VERSION 3.20)

# Cross-compile the AVR32 firmware with the Atmel GNU toolchain.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR avr32)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Toolchain location: the Windows build uses Atmel Studio 7, the Linux/WSL
# build uses the local avr32-gcc installation.  Override with
# -DAVR32_TOOLCHAIN=<prefix> if needed.
#
# The UC3B DFP headers are vendored under music-box-avr32/src/DFP, so no
# external Atmel Studio device pack is required.  DFP can still be overridden.
if(CMAKE_HOST_WIN32)
  set(AVR32_TOOLCHAIN_DEFAULT "D:/Atmel/Studio/7.0/toolchain/avr32/avr32-gnu-toolchain")
  set(AVR32_EXE_SUFFIX ".exe")
else()
  set(AVR32_TOOLCHAIN_DEFAULT "/home/yuan/avr32_gcc_install/avr32-toolchain")
  set(AVR32_EXE_SUFFIX "")
endif()

set(AVR32_TOOLCHAIN "${AVR32_TOOLCHAIN_DEFAULT}" CACHE PATH "AVR32 GCC toolchain prefix")
set(DFP "${CMAKE_CURRENT_SOURCE_DIR}/music-box-avr32/src/DFP/AT32UC3B0512"
    CACHE PATH "UC3 device headers (vendored by default)")
set(ATOOL "${AVR32_TOOLCHAIN}/bin")

set(CMAKE_C_COMPILER   "${ATOOL}/avr32-gcc${AVR32_EXE_SUFFIX}" CACHE FILEPATH "" FORCE)
set(CMAKE_ASM_COMPILER "${ATOOL}/avr32-gcc${AVR32_EXE_SUFFIX}" CACHE FILEPATH "" FORCE)
set(CMAKE_OBJCOPY      "${ATOOL}/avr32-objcopy${AVR32_EXE_SUFFIX}" CACHE FILEPATH "")
set(CMAKE_SIZE         "${ATOOL}/avr32-size${AVR32_EXE_SUFFIX}" CACHE FILEPATH "")

project(music_box_avr32 C ASM)

set(SRC "${CMAKE_CURRENT_SOURCE_DIR}/music-box-avr32/src")

set(INC
  ${SRC}/ASF/avr32/drivers/gpio
  ${SRC}/ASF/avr32/utils/preprocessor
  ${SRC}/ASF/avr32/utils
  ${SRC}/ASF/common/utils
  ${SRC}/ASF/avr32/drivers/intc
  ${SRC}/ASF/avr32/drivers/pm
  ${SRC}/ASF/avr32/drivers/flashc
  ${SRC}/ASF/avr32/drivers/ssc/i2s
  ${SRC}
  ${SRC}/Config
  ${SRC}/ASF/avr32/drivers/usart
  ${SRC}/ASF/avr32/utils/debug
  ${SRC}/ASF/common/boards
  ${SRC}/ASF/avr32/drivers/usbb
  ${SRC}/ASF/common/services/clock
  ${SRC}/ASF/common/services/sleepmgr
  ${SRC}/ASF/common/services/usb
  ${SRC}/ASF/common/services/usb/udc
  ${SRC}/ASF/avr32/drivers/adc
  ${SRC}/ASF/avr32/drivers/pwm
  ${SRC}/ASF/avr32/drivers/cpu/cycle_counter
  ${SRC}/ASF/common/services/delay
  ${SRC}/ASF/common/services/usb/class/vendor
  ${SRC}/ASF/common/services/usb/class/vendor/device
  ${SRC}/ASF/common/services/usb/class/cdc
  ${SRC}/ASF/common/services/usb/class/cdc/device
  ${SRC}/ASF/common/services/usb/class/midi/device
  ${SRC}/ASF/common/services/usb/class/audio/device
  ${SRC}/ASF/common/boards/user_board
  ${SRC}/ASF/avr32/drivers/pdca
  ${SRC}/ASF/common/services/usb/class/composite
  ${SRC}/app
  ${SRC}/synth
  ${SRC}/score
  ${SRC}/storage
  ${SRC}/FreeRTOS/include
  ${SRC}/FreeRTOS/portable/GCC_AVR32_UC3
  ${SRC}/FreeRTOS/compat
  ${DFP}
)

set(C_SRCS
  ASF/avr32/drivers/adc/adc.c
  ASF/avr32/drivers/pdca/pdca.c
  ASF/avr32/drivers/pwm/pwm.c
  ASF/avr32/drivers/usart/usart.c
  ASF/avr32/drivers/usbb/usbb_device.c
  ASF/avr32/utils/debug/debug.c
  ASF/common/boards/user_board/init.c
  ASF/common/services/usb/class/cdc/device/udi_cdc.c
  ASF/common/services/usb/class/midi/device/udi_midi.c
  ASF/common/services/usb/class/composite/udi_composite_desc.c
  ASF/common/services/usb/class/audio/device/udi_audio.c
  ASF/common/services/usb/udc/udc.c
  ASF/common/services/sleepmgr/uc3/sleepmgr.c
  ASF/common/services/clock/uc3b0_b1/sysclk.c
  ASF/avr32/utils/debug/print_funcs.c
  ASF/avr32/drivers/flashc/flashc.c
  ASF/avr32/drivers/gpio/gpio.c
  ASF/avr32/drivers/intc/intc.c
  ASF/avr32/drivers/pm/pm.c
  ASF/avr32/drivers/pm/pm_conf_clocks.c
  ASF/avr32/drivers/pm/power_clocks_lib.c
  ASF/avr32/drivers/ssc/i2s/ssc_i2s.c
  app/main.c
  app/app_audio.c
  app/app_pot.c
  app/app_led.c
  app/app_download.c
  app/app_fault.c
  app/app_midi.c
  app/app_ui.c
  synth/SynthCore.c
  synth/compressor.c
  synth/audio_gain.c
  synth/synth_bench.c
  score/Player.c
  score/sspl_data.c
  storage/BankFlash.c
  storage/bank_be.c
  storage/spi_flash.c
  FreeRTOS/tasks.c
  FreeRTOS/queue.c
  FreeRTOS/list.c
  FreeRTOS/heap_4.c
  FreeRTOS/portable/GCC_AVR32_UC3/port.c
  FreeRTOS/compat/compat.c
)

set(ASM_SRCS
  ASF/avr32/utils/startup/startup_uc3.S
  ASF/avr32/utils/startup/trampoline_uc3.S
  synth/SynthRender_avr32.S
  FreeRTOS/portable/GCC_AVR32_UC3/exception.S
)

set(SRCS "")
foreach(f ${C_SRCS})
  list(APPEND SRCS "${SRC}/${f}")
endforeach()
foreach(f ${ASM_SRCS})
  list(APPEND SRCS "${SRC}/${f}")
endforeach()

set(ARCH_FLAGS "-mpart=uc3b0512")
set(DEFS "-DDEBUG -DBOARD=USER_BOARD -DUDD_ENABLE -DSYNTH_BENCH=0")

set(CMAKE_C_FLAGS   "${ARCH_FLAGS} ${DEFS} -O1 -fdata-sections -ffunction-sections -masm-addr-pseudos -g3 -Wall -Wextra -Wuninitialized -std=gnu99 -fno-strict-aliasing -Wstrict-prototypes -Wmissing-prototypes -Werror-implicit-function-declaration -Wpointer-arith -mno-cond-exec-before-reload")
set(CMAKE_ASM_FLAGS "${ARCH_FLAGS} ${DEFS} -x assembler-with-cpp -masm-addr-pseudos")
set(CMAKE_C_FLAGS_DEBUG   "")
set(CMAKE_C_FLAGS_RELEASE "")
set(CMAKE_ASM_FLAGS_DEBUG "")
set(CMAKE_ASM_FLAGS_RELEASE "")

add_executable(music-box-avr32.elf ${SRCS})
target_include_directories(music-box-avr32.elf PRIVATE ${INC})

target_link_options(music-box-avr32.elf PRIVATE
  -nostartfiles
  "-Wl,-Map=${CMAKE_BINARY_DIR}/music-box-avr32.map"
  "-Wl,--start-group"
  "-lm"
  "-Wl,--end-group"
  "-Wl,--gc-sections"
  --rodata-writable
  "-Wl,--direct-data"
  "-Wl,--section-start=.bank=0x80018200"
  ${ARCH_FLAGS}
  "-Wl,-e,_trampoline"
)
set_target_properties(music-box-avr32.elf PROPERTIES SUFFIX "")

add_custom_command(TARGET music-box-avr32.elf POST_BUILD
  # Full factory image: application + the compiled-in .bank section.
  COMMAND ${CMAKE_OBJCOPY} -O ihex
          -R .eeprom -R .fuse -R .lock -R .signature
          $<TARGET_FILE:music-box-avr32.elf>
          ${CMAKE_BINARY_DIR}/music-box-avr32.hex
  # Application-only image: no .bank, so flashing it preserves the
  # WaveTableBank and its metadata that were written over CDC.
  COMMAND ${CMAKE_OBJCOPY} -O ihex
          -R .eeprom -R .fuse -R .lock -R .signature -R .bank
          $<TARGET_FILE:music-box-avr32.elf>
          ${CMAKE_BINARY_DIR}/music-box-avr32-app.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:music-box-avr32.elf>
)
