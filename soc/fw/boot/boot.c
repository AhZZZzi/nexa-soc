/*==============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 *------------------------------------------------------------------------------
 *  File        : boot.c
 *  Module      : main (boot ROM firmware)
 *  Description : Reads BOOT_MODE from SYSCTRL, loads the application image into
 *                SRAM, verifies the checksum, then jumps to APP_BASE. No
 *                globals and no libc (ROM has no writable memory).
 *                Flash loading is a stub until the Flash control block exists:
 *                BOOT_MODE = flash currently falls back to UART.
 *  Version     : 1.2
 *  Notes       : Registers and the image format come from common/nexa_map.h.
 *                UART0 is not in the RTL yet, so this image cannot run on the
 *                SoC until it exists (it only has to build for now).
 *============================================================================*/
#include "nexa_map.h"

#define MODE_FLASH  0u
#define MODE_UART   1u

/* ---- UART helpers -------------------------------------------------------- */
static void uart_putc(char c)
{
    while (UART_STATUS & UART_TX_FULL) { }
    UART_TXDATA = (uint32_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static uint8_t uart_getc(void)
{
    while (!(UART_STATUS & UART_RX_VALID)) { }
    return (uint8_t)UART_RXDATA;
}

static uint32_t uart_get_word(void)             /* little-endian */
{
    uint32_t w = 0;
    w |= (uint32_t)uart_getc();
    w |= (uint32_t)uart_getc() << 8;
    w |= (uint32_t)uart_getc() << 16;
    w |= (uint32_t)uart_getc() << 24;
    return w;
}

/* ---- Loaders: return 0 on success ---------------------------------------- */
static int load_from_flash(void)
{
    return -1;      /* TODO: implement when the Flash control block is done */
}

static int load_from_uart(void)
{
    uint32_t len, sum = 0, i;
    volatile uint32_t *dst = (volatile uint32_t *)APP_BASE;

    uart_puts("NEXA-BOOT: waiting for image on UART\r\n");

    /* resync: discard bytes until the magic word is seen */
    {
        uint32_t win = 0;
        for (;;) {
            win = (win >> 8) | ((uint32_t)uart_getc() << 24);
            if (win == BOOT_MAGIC) break;
        }
    }

    len = uart_get_word();
    if (len == 0 || len > APP_MAX_BYTES) return -2;

    for (i = 0; i < len; i += 4) {
        uint32_t w = uart_get_word();
        *dst++ = w;
        sum   += w;
    }
    if (sum != uart_get_word()) return -3;
    return 0;
}

/* ---- Entry --------------------------------------------------------------- */
int main(void)
{
    uint32_t mode = SYS_BOOT_MODE & 0x3u;
    int rc;

    if (mode == MODE_FLASH) {
        rc = load_from_flash();
        if (rc != 0) {
            uart_puts("NEXA-BOOT: flash invalid, fallback to UART\r\n");
            rc = load_from_uart();
        }
    } else {
        rc = load_from_uart();
    }

    while (rc != 0) {                           /* retry over UART until OK */
        uart_puts("NEXA-BOOT: image error\r\n");
        rc = load_from_uart();
    }

    uart_puts("NEXA-BOOT: jump\r\n");
    ((void (*)(void))APP_BASE)();

    for (;;) { }
}