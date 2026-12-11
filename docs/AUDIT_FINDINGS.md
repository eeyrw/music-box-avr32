# Audit findings — music-box-avr32

Status legend: ✅ fixed (this session, code only, not flashed) · ⏳ pending · ✔ verified not a bug ·
📝 recorded / deliberately unchanged.

## P0 — must fix (all fixed)

| ID | Finding | Evidence | Status |
|---|---|---|---|
| P0-1 | `audio_start()` missing `pdca_enable_interrupt_reload_counter_zero(0)` → PDCA reload IRQ never fires, engine stops after one block | app_audio.c; AT32UC3B §16.6.14 | ✅ |
| P0-2 | PDCA reload registers never primed (`.r_addr=NULL/.r_size=0`); RCZ level true at enable → premature ISR, first fill hits the playing half | app_audio.c; §16.5.4/§16.6.7 | ✅ (`.r_addr=2nd half, .r_size=512`, `g_active_half=0`) |
| P0-3 | `audio_recover_if_stalled()` tested TEN (software-set only) → dead; real stall = permanent silence | app_audio.c; §16.6.10 | ✅ (`TRC\|TERR` + SSC re-init per errata #2) |
| P0-4 | SynthAsm clobbered callee-saved r1–r7 (caller's `synth` in r7 corrupted) | SynthRender_avr32.S | ✅ in working tree; **HEAD commit still has the bug — commit needed** |
| P0-5 | Tick `COMPARE += period` grows without bound (COUNT clears on match) → tick slows/dies | port.c; arch doc | ✅ → `COMPARE = period` |
| P0-6 | Bank converter left the interpolation guard halfword little-endian → click every loop pass | wtb_to_be.py:82; bank_be.c off 30670 | ✅ (tool `(sample_len+1)*2`, bank byte `02 3d`) |

## P1 — fixed this session

| Finding | Evidence | Fix |
|---|---|---|
| `fill_half()` re-read inside the render loop (half could flip mid-block) | app_audio.c | latched once |
| `audio_start()` 200000-iteration frame-sync guard with IRQs off (~200 ms) | app_audio.c | 2000 |
| ASM fast path `pos + 8*inc` 32-bit overflow bypassing the wrap guard | SynthRender_avr32.S | `pos<len && inc<(len-pos)/8` |
| Stack check 2→1 hid ISR-frame overflow; USB ISR runs on the idle stack | FreeRTOSConfig.h/portmacro.h | check 2, idle 1024, `portSTACK_LIMIT_PADDING 32` |
| USB alt forced to 1 at SET_CONFIGURATION (GET_INTERFACE wrong; alt 0 unreachable; ring drained before EP6 allocated) | udi_audio.c | alt from `bAlternateSetting`, init 0 |
| `udc_iface_disable()` freed endpoints before `udi_api->disable()` (DPRAM slide loses in-flight ISO) | udc.c | disable first, then free |
| MIDI RX ISR re-arms the same buffer while the task copies it | udi_midi.c | `cpu_irq_save/restore` around copy |
| `bDelay = 1` vs real ~8–16 ms | udi_composite_desc.c | 8 frames |
| Compressor/gain copied but never called; fixed `>>4` (−24 dB) | app_audio.c | 64-sample blocks, slew, +2 dB makeup, 1-block look-ahead |
| ADC prescaler clamp `0xFF` (6-bit field) | app_pot.c | `0x3F` |
| Audio side uses the old `PlayerRt` API | app_midi.c | rewritten to `Player.h`/`PlayerNoteQueue()` |

## ⏳ Pending (not fixed)

| P | Finding | File / evidence |
|---|---|---|
| P1 | 8-bit PCM zones (`flags&4`) are silently dropped by `find_zones` (bank looks valid, plays nothing) | SynthCore.c:593; WaveTableBank.h:51 — reject the bank in `bank_ready()` |
| P1 | `bank_flash_valid()`/`bank_flash_state()` always return OK/1 (no magic/version/CRC); `bank_ready()` is the real gate | BankFlash.c:12-24 |
| P1 | `SynthBankReload()` clears only `s_bank_ok`; live zone pointers (`envelopeZone`, `s_pending[].zone`) and PCM base stay stale (dead today, unsafe if an upload path is added) | SynthCore.c:693-696 |
| P1 | `sample_offset` parity never checked → an odd offset would trap in `ld.sh` (alignment exception) | SynthCore.c:845-849 |
| P1 | `.data` VMA = 0x4 (4 mod 8): any 8-aligned object placed in `.data` traps on `ld.d/st.d`. No such object today | map; needs a project linker script `. = ALIGN(8)` |
| P1 | USB descriptor declares 32000 while the SSC delivers 32608.7 Hz (+1.9%, 32 cents). User decision: keep 32000 nominal | udi_composite_desc.c; ssc_i2s.c:69 |
| P1 | `udi_audio_as_enable()` (alt 1) does not flush the ring or reset `udi_audio_last` → up to 32 ms stale audio at stream start | udi_audio.c |
| P1 | USB capture ring producer store order not enforced (`ring[head]` vs `head=next`) — compiler could reorder | udi_audio.c 54-68; add a memory barrier |
| P1 | `app_midi.c` loop `i + 3 < nb` drops trailing partial USB-MIDI events (`nb & 3`) | app_midi.c |
| P2 | SYSTIMER CPU clock mask (CPUMASK bit 16) never explicitly enabled; tick depends on reset-value behaviour | conf_clock.h:39 / main.c |
| P2 | newlib heap (`__heap_start__..0x17000`, ~55 KB) coexists with `ucHeap` 24 KB; newlib malloc not thread-safe | map; optionally point `_sbrk` at the FreeRTOS heap |
| P2 | `xTaskCreate` return values unchecked; `vApplicationMallocFailedHook` silent spin | main.c; compat.c |
| P2 | EVBA margin only ~92 bytes before 0x200 (a growing `_intN` stub would silently break vectoring) | exception.S |
| P2 | `.reset` not KEEP'd; only safe while entry `_trampoline` | startup/CMake |
| P2 | `port.c:_init_startup()` never called; `exception.S ipr_val` unused; `ulCriticalNesting=9999` sentinel | port.c/exception.S |
| P2 | `sleepmgr_init()` never called though the USB stack locks a sleep mode | usbb/sleepmgr |
| P2 | `udi_cdc.c` SEND_BREAK (0x23) not decoded → STALL | udi_cdc.c |
| P2 | `sscr_player.c` RAM path `SSCR_Init()` does not validate version {0,3} (flash path does) | sscr_player.c |
| P2 | `tools/build_rtos.ps1` lists the removed `PlayerRt.c`/`score.c` — cannot rebuild; use CMake | build_rtos.ps1 |
| P2 | Dead tree: `src/stage_main.c`, `src/WaveTableSynthesizer/**` (uncompiled but would break a glob build) | — |
| P2 | Stale headers: `conf_usb.h` says "CDC + MIDI" (no Audio); `spi_flash.h` documents PIC32 pins; `udi_audio.*` say "adaptive"/"asynchronous" inconsistently | — |
| P2 | `--rodata-writable` inert; `-R .eeprom/.fuse/...` no-op on AVR32; EPSIZE 66 rounds to 128 (legal, add a comment) | CMakeLists; usbb_device |

## ✔ Verified not a bug (do not "fix")

- **`SynthInit` `st.d r12[1828]`** (g_synth 0x86d8 → 0x8dfc, 4 mod 8): disassembly confirms it, but the board runs, so the UC3B does not fault here. The flash agent's P0 claim was refuted by hardware.
- **EPSIZE 66**: `udd_format_endpoint_size(66)` = 128 (rounds up); short packets close via DMAEND; DPRAM 896/960. Not a bug.
- **`0x09` bmAttributes** = isochronous + **adaptive** (bits 3:2 = 10), not asynchronous; the "change to 0x05" suggestion was a mapping error.
- **`bank_be.bin`** does not exist (a claimed stale duplicate).
- **`19.2 MHz → PBA 51.2 MHz`** exact-32000 re-crystal: infeasible (PLL fIN 3.2 MHz < 4 MHz min; VCO < 80 MHz for the alternative). So 32.609 kHz stays.
- **PDCA ISR without a yield**: correct; `portYIELD()` is `scall`, forbidden in an ISR; the 0–1 ms dispatch delay is within the 8 ms budget.
- **Fill-half polarity** with the primed reload is correct (A plays, B queued, task fills B).
- **PLL0/PLL1 = 48.000 MHz**, FWS=1 @48 MHz, USART 57.554 kBd, PWM 1.000 kHz, ADC 1.846 MHz — all verified against the datasheet.

## 📝 Recorded, deliberately unchanged

- **Flash layout** — see `docs/FLASH_LAYOUT_NOTES.md`: image at 0x80000000 with an 8 KB `.reset` pad vs factory `BOOTPROT` (chip erase destroys the USB ISP; or re-link at 0x80002000). Not changed.

## Round-4 cleanup + flash test

Fixed this round:
- `bank_ready()` now rejects banks with 8-bit zones (`flags&4`) or an odd `sample_offset` instead of silently dropping them.
- `bank_flash_state()/bank_flash_valid()` validate the big-endian magic "WTB1", version 0x0008 and header size 0x0014.
- `SynthBankReload()` also calls `BankCancelPending()` and clears the cached PCM base/bytes.
- `SSCR_Init()` (RAM path) validates version {0,3} like the flash path.
- `udi_audio_capture_write()` publishes the sample before advancing `head` (compiler barrier); alt-1 enable resets the ring/`udi_audio_last`.
- `main()` enables the SYSTIMER CPU clock (`sysclk_enable_cpu_module(SYSCLK_SYSTIMER)`).
- `xTaskCreate` results checked (prints `TASK FAIL`); malloc-failed hook prints `MALLOC FAILED`.
- `conf_usb.h` header comment now mentions USB Audio.
- Archived dead tree to `archive/`: `stage_main.c`, `WaveTableSynthesizer/`, `build_rtos.ps1`, `build_stage.ps1`.

Flash/test (new tool, `pymcuprog` fork per `docs/AVR32_FLASH_DEBUG.md`):
- `write -c 1M ... --verify`: ping `3205003F`, both segments write+verify OK.
- `reset` OK.
- USB mic (`usb_mic_record.py 3`): 301 blocks / 96320 samples, **rms 2508, peak 19557**, 51295 non-zero — real music.

Still pending: `.data` 8-byte alignment (latent, needs a linker script), USB descriptor nominal 32000 (accepted),
`app_midi.c` trailing partial-packet handling, newlib/FreeRTOS dual heap, EVBA 0x200 margin guard,
`udi_audio` alt-1 flush (done), `bDelay`, `.reset` KEEP, `port.c` dead `_init_startup`, `sleepmgr_init`,
CDC `SEND_BREAK`, EPSIZE 66 comment.
