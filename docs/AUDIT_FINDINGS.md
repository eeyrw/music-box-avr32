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
| P0-6 | Bank converter left the interpolation guard halfword little-endian → click every loop pass | wtb_to_be.py:82; bank_be.c off 30670 | ✅ (tool `(sample_len+1)*2`, bank byte `02 3d`; converter later retired — WaveTableUtils now emits v8 big-endian directly) |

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
| P2 | `--rodata-writable` inert; `-R .eeprom/.fuse/...` no-op on AVR32; EPSIZE 66 rounds to 128 (legal, add a comment) | CMakeLists; usbb_device |

## ✔ Verified not a bug (do not "fix")

- **`SynthInit` `st.d r12[1828]`** (g_synth 0x86d8 → 0x8dfc, 4 mod 8): disassembly confirms it, but the board runs, so the UC3B does not fault here. The flash agent's P0 claim was refuted by hardware.
- **EPSIZE 66**: `udd_format_endpoint_size(66)` = 128 (rounds up); short packets close via DMAEND; DPRAM 896/960. Not a bug.
- ~~**`0x09` bmAttributes** = isochronous + adaptive; the "change to 0x05" suggestion was a mapping error.~~ **Corrected in Round 5:** bits 3:2 = 10 is adaptive, 01 is asynchronous. The audio endpoint is now `0x05` (asynchronous) per `docs/UAC_Review.md`.
- **`bank_be.bin`** does not exist (a claimed stale duplicate).
- ~~**`19.2 MHz → PBA 51.2 MHz`** exact-32000 re-crystal: infeasible.~~ **Corrected in Round 5:** Rev2 uses the 19.2 MHz crystal; the running firmware reports `CPU=51200000`, and the SSC DIV=25 path gives exactly 32000 Hz. The 8 MHz Rev1 path (≈32.609 kHz) is retired.
- **PDCA ISR without a yield**: correct; `portYIELD()` is `scall`, forbidden in an ISR; the 0–1 ms dispatch delay is within the 8 ms budget.
- **Fill-half polarity** with the primed reload is correct (A plays, B queued, task fills B).
- ~~**PLL0/PLL1 = 48.000 MHz**~~ **Corrected in Round 6:** PLL0 = 19.2 × 8 / 3 = **51.2 MHz** (CPU/PBA), PLL1 = 19.2 × 5 / 2 = **48.000 MHz** (USB). FWS=1 at 51.2 MHz; `sysclk_get_cpu_hz()` returns 51200000 (verified via CDC).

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

Still pending: `app_midi.c` trailing partial-packet handling, newlib/FreeRTOS dual heap,
EVBA 0x200 margin guard, `bDelay`, `.reset` KEEP, `port.c` dead `_init_startup`,
`sleepmgr_init`, CDC `SEND_BREAK`.

Note (Round-6): `.data` VMA=4 mod 8 is **not** a trap on UC3B — `ld.d/st.d`
support word-aligned doubleword accesses (AT32UC3B §6.3.5, Table 6-1). 8-byte
alignment is only a performance optimization.

## Round-5 — USB Audio (UAC_Review.md): fixed, flashed and verified

### Descriptor fixes

- MIDIStreaming header `wTotalLength` corrected from `0x0041` to `0x0025`
  (7-byte header + four jack descriptors = 37 bytes; it must not include the
  standard/CS endpoint descriptors).
- Audio EP6 IN changed from `0x09` (adaptive) to `0x05` (asynchronous) and
  `wMaxPacketSize` from 64 to 66 bytes (33 mono samples).
- Device descriptor changed to `EF/02/01` (Miscellaneous / Common / IAD) for
  Windows IAD composite compatibility.
- `udi_composite_desc.c` was rewritten with byte-by-byte field comments.

### Firmware fixes

- `AUD_MAX_PKT_SAMP` raised to 33 so a 33-sample frame no longer overflows the
  64-byte packet buffer.
- The asynchronous packetizer uses a 2048-slot ring, a 1024-slot target and a PI
  level control that emits 31/32/33-sample frames (normal 32) to absorb the
  host SOF vs I2S clock difference. No feedback endpoint.
- Isochronous IN pre-submit: one packet is built per SOF into a second buffer
  and armed from the previous transfer's `tx_done`, so the next IN token always
  finds data. This eliminated `epfail` (was 4–6 per 8 s, now 0).
- `udd_ep_alloc()` no longer asserts that `wMaxPacketSize` is a power of two;
  66 bytes legally rounds up to the controller's 128-byte EPSIZE bank.
- UDI alt-0 disable no longer aborts an EP6 that was never allocated.

### Flash / runtime verification (Linux, JTAGICE3 + pymcuprog fork)

- `write --verify` OK; reset OK; VID:PID `03eb:2423`.
- `lsusb -v`: MS `wTotalLength=0x25`; EP6 `Synch Type=Asynchronous`,
  `wMaxPacketSize=0x42 (66 bytes)`, `tSamFreq=32000`.
- 30 s MIDI playback + UAC1 capture: 960000 frames, `drop=0 under=0
  epfail=0`, `pkt=29991`, `p31=695 p32=28217 p33=1080`, ring level ≈1151,
  rms ≈4272, peak 24670.
- PipeWire/WirePlumber also records the stream (196608 frames, rms ≈3956).

## Round-6 — FreeRTOS port: 51.2 MHz time base (fixed, flashed & verified)

### Finding

`FreeRTOSConfig.h` still used `configCPU_CLOCK_HZ = 48000000` after the Rev2
hardware moved to the 19.2 MHz crystal (`PLL0 = 51.2 MHz`).  The COUNT/COMPARE
tick period is `configCPU_CLOCK_HZ / configTICK_RATE_HZ`, so the tick ran at
`51.2e6 / 48000 = 1066.7 Hz` instead of 1000 Hz — every `vTaskDelay`,
`pdMS_TO_TICKS()` timeout and time-slice was ~6.25% short.

Measured with the JTAG debugger (halt / read `xTickCount` / resume / sleep 5 s /
halt): **5339 ticks in 5.015 s = 1064.6 Hz**.

### Fix

- `configCPU_CLOCK_HZ` / `configPBA_CLOCK_HZ` = `51200000UL`.
- Added a compile-time guard in `main.c`:
  `configCPU_CLOCK_HZ == BOARD_OSC0_HZ * CONFIG_PLL0_MUL / CONFIG_PLL0_DIV`.
- Updated `prof_timer.h` comment (MCK/8 = 6.4 MHz at 51.2 MHz).
- 1 kHz remains exact: `51,200,000 / 1000 = 51,200` cycles, no approximation
  needed.  Verified `COMPARE` (sysreg 0x10C) = `0xC800` = 51200.

### Post-fix verification

- Tick measurement: **5005 ticks in 5.015 s = 998.0 Hz** (remaining error is the
  halt/resume overhead of the measurement, not the tick).
- `COMPARE = 51200` → exactly 1 ms at 51.2 MHz.
- 10 s MIDI playback + UAC1 capture: `drop=0 under=0 epfail=0`,
  `pkt=10006`, `p31=393 p32=9303 p33=311`, ring level ≈1138,
  `CPU=51200000`, audio rms ≈4255.

## Round-7 — Bank/CDC integrity audit (fixed, flashed & verified)

### Finding 1: bank images were only header-checked

`BankFlash.c` accepted any body whose first 20 bytes looked like a v8 header.
A wrong-rate, truncated or structurally invalid bank could be written and
accepted as `BANK_STATE_OK`, then rejected later by `SynthCore::bank_ready()`
(silence with a valid-looking `K` reply).

Fixed in two layers:

- Firmware: `bank_image_ok()` now validates `output_rate == 32000`, preset /
  instrument index ranges, zone `sample_len`/`loop_len`, `pitch_scale_q32`
  and every zone's PCM bounds before metadata is written
  (`bank_flash_body_ok()`, used by `bank_flash_state()` and `bank_finish()`).
- Host: `tools/upload_bank.py validate_bank()` runs the same checks before the
  device is erased, so a bad file cannot destroy the current bank.

Verified on hardware with a raw upload that bypassed the host check: a 197680 B
image with `output_rate=44100` returned `ERR bank`; `K` then reported
`state=0`; a valid Full upload restored `state=1 len=197680`.

### Finding 2: max-image constant was inconsistent

`BANK_FLASH_MAX_IMAGE` is `0x67C00` (424960 B), but docs and the host tool used
`0x67A00` (424448 B), rejecting a legal 512-byte tail. Fixed in
`BANK_DOWNLOAD_PROTOCOL.md`, `FLASH_LAYOUT_NOTES.md` and `upload_bank.py`.

### Finding 3: factory fallback is not a backup of arbitrary uploads

The compiled-in factory bank is the 58 KB MusicBox tier; the active internal
bank is the 197680 B Full tier uploaded over CDC. The metadata path is valid,
so playback uses Full. If an upload is interrupted, metadata is erased by
design (so a half-written bank is never played); the factory fallback then
checks the 58 KB size/CRC against the body, which is no longer that image, and
`K` reports EMPTY. The device is not bricked, but it needs another upload.
This is a deliberate trade-off; making the factory image Full (and reflashing
the app) is the only way to make the fallback match the Full tier.

### Round-7 verification

- Host validation: wrong rate / version 7 / truncated images are rejected
  before the port is opened.
- Firmware validation: wrong-rate raw upload -> `ERR bank`, `K state=0`.
- Valid Full upload -> `OK`, `K state=1 len=197680`.
- MusicBox Full held-note decay on hardware: RMS `2477 -> 1271 -> 508 -> 139
  -> 16 -> 0` (USB mic, no NoteOff).
- Envelope review: `ENV_DECAY` ramps to `sustain_cb`, then `ENV_SUSTAIN` holds;
  `keynum_to_decay` scaling and target-zero retirement are wired correctly.
