#ifndef APP_DOWNLOAD_H
#define APP_DOWNLOAD_H

/* CDC ACM download shell, compatible with the PIC32 flash_task protocol:
 *
 *   I                     -> INFO size=<spi bytes> count=<scores>
 *   X <len> <crc32>       -> erase internal bank region, reply R,
 *                            stream <len> bytes, verify CRC, write metadata,
 *                            reply OK (or ERR ...)
 *   W <addr> <len> <crc>  -> external SPI-flash score upload (reserved; the
 *                            chip is optional and auto-detected)
 *   K                     -> bank state=<0|1|2> len=<bytes>
 *   P/S/N/B/T             -> playback play/stop/next/prev/toggle, reply OK
 *   A                     -> panic: stop + all notes off
 *   F                     -> inject a test fault (WDT reset + PREV report)
 *   H                     -> help
 *
 * Debug telemetry is no longer sent over CDC; the physical debug UART
 * (USART1, print_dbg) remains the debug channel.
 */
void download_service(void);

/* Dedicated low-priority task: keeps CDC/FLASHC blocking out of control_task. */
void download_task(void *pv);

#endif /* APP_DOWNLOAD_H */
