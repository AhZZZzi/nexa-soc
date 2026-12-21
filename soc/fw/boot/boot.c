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
    while (UART_ST & UART_ST_TX_FULL) { }
    UART_TXDATA = (uint32_t)(uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static uint8_t uart_getc(void)
{
    while (UART_ST & UART_ST_RX_EMPTY) { }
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

/* ---- Flash helpers & loader ---------------------------------------------- */
static void flash_push(uint32_t v)
{
    while (FLASH_STATUS & FLASH_ST_TX_F) { }
    FLASH_CMD_DATA = v;
}

static uint32_t flash_get_word(void)             /* little-endian from active CS0 stream */
{
    uint32_t w = 0;
    uint32_t i;

    flash_push(FLASH_CMD_RD | 3u);
    for (i = 0; i < 4u; i++) {
        uint32_t b;
        do {
            b = FLASH_CMD_DATA;
        } while (b & (1u << 31));
        w |= (b & 0xFFu) << (8u * i);
    }
    return w;
}

static void flash_release(void)
{
    FLASH_CTRL = FLASH_CTRL_EN | FLASH_CTRL_CS_REL;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE)) { }
}

/* ---- Loaders: return 0 on success ---------------------------------------- */
static int load_from_flash(void)
{
    uint32_t magic, len, sum = 0, i;
    volatile uint32_t *dst = (volatile uint32_t *)APP_BASE;

    FLASH_CTRL = FLASH_CTRL_EN | FLASH_CTRL_FLUSH_TX | FLASH_CTRL_FLUSH_RX;
    while (!(FLASH_STATUS & FLASH_ST_TX_E) || !(FLASH_STATUS & FLASH_ST_RX_E)) { }

    /* Sequential SPI NOR Read from 0x000000 on CS0 */
    flash_push(FLASH_CMD_START | 0x03u);
    flash_push(0x00u);
    flash_push(0x00u);
    flash_push(0x00u);

    magic = flash_get_word();
    if (magic != BOOT_MAGIC) {
        flash_release();
        return -1;
    }

    len = flash_get_word();
    if (len == 0 || (len & 3u) != 0 || len > APP_MAX_BYTES) {
        flash_release();
        return -2;
    }

    for (i = 0; i < len; i += 4u) {
        uint32_t w = flash_get_word();
        *dst++ = w;
        sum   += w;
    }

    if (sum != flash_get_word()) {
        flash_release();
        return -3;
    }

    flash_release();
    return 0;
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

    UART_CTRL(UART0_BASE) = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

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