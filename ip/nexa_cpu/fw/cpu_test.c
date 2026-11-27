/*==============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 *------------------------------------------------------------------------------
 *  File        : cpu_test.c
 *  Module      : main
 *  Description : Self-checking firmware for tb_nexa_cpu_top. Exercises ALU,
 *                branches, MUL/DIV (M), compressed code (C), byte/half/word
 *                load-store, recursion (stack) and bus-error accesses.
 *                Result mailbox: SRAM word 0 = 0x600D600D (PASS) or
 *                0xDEAD00xx (FAIL, xx = stage). SRAM word 1 = last stage.
 *  Version     : 1.0
 *============================================================================*/
#include <stdint.h>

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))
#define REG8(a)  (*(volatile uint8_t  *)(a))
#define SREG16(a) (*(volatile int16_t *)(a))
#define SREG8(a)  (*(volatile int8_t  *)(a))

#define ROM_BASE   0x00000000u
#define SRAM_BASE  0x10000000u
#define RESULT     REG32(SRAM_BASE)          /* word 0 */
#define STAGE      REG32(SRAM_BASE + 4u)     /* word 1 */
#define PASS_CODE  0x600D600Du

static void fail(uint32_t id) { RESULT = 0xDEAD0000u | id; for (;;); }
#define CHECK(id, cond) do { STAGE = (id); if (!(cond)) fail(id); } while (0)

static uint32_t fib(uint32_t n) { return (n < 2u) ? n : fib(n - 1u) + fib(n - 2u); }

int main(void)
{
    volatile uint32_t a = 0x12345678u, b = 0x0F0F0F0Fu;
    volatile int32_t  sa = (int32_t)0x80000000u;
    volatile uint32_t i, sum, t;

    /* 1: ALU */
    CHECK(1, (a + b) == 0x21436587u);
    CHECK(1, (a - b) == 0x03254769u);
    CHECK(1, (a ^ b) == 0x1D3B5977u);
    CHECK(1, (a & b) == 0x02040608u);
    CHECK(1, (a | b) == 0x1F3F5F7Fu);
    CHECK(1, (a << 4) == 0x23456780u);
    CHECK(1, (a >> 4) == 0x01234567u);
    CHECK(1, (uint32_t)(sa >> 4) == 0xF8000000u);

    /* 2: loop + branches, sum 1..100 */
    sum = 0;
    for (i = 1; i <= 100u; i++) sum += i;
    CHECK(2, sum == 5050u);

    /* 3: multiply */
    {
        volatile uint32_t x = 123456u, y = 789u;
        volatile int32_t  p = 0x7FFFFFFF, q = 4, r = -5, s = 7;
        CHECK(3, (x * y) == 0x05CE4F40u);
        CHECK(3, (uint32_t)(((int64_t)p * q) >> 32) == 1u);
        CHECK(3, (uint32_t)(((int64_t)r * s) >> 32) == 0xFFFFFFFFu);
    }

    /* 4: divide / remainder (incl. divide by zero per RISC-V spec) */
    {
        volatile uint32_t n = 100000u, d = 7u, z = 0u, m = 0xFFFFFFFFu, sh = 16u;
        volatile int32_t  sn = -100, sd = 7;
        CHECK(4, (n / d) == 14285u);
        CHECK(4, (n % d) == 5u);
        CHECK(4, (sn / sd) == -14);
        CHECK(4, (sn % sd) == -2);
        CHECK(4, (m / sh) == 0x0FFFFFFFu);
        CHECK(4, (n / z) == 0xFFFFFFFFu);
        CHECK(4, (n % z) == n);
    }

    /* 5: SRAM word write/read */
    for (i = 0; i < 16u; i++) REG32(SRAM_BASE + 0x100u + 4u * i) = 0x12340000u + i;
    for (i = 0; i < 16u; i++)
        CHECK(5, REG32(SRAM_BASE + 0x100u + 4u * i) == 0x12340000u + i);

    /* 6: byte/half strobes and sign/zero extension */
    t = SRAM_BASE + 0x200u;
    REG32(t) = 0x11223344u;
    REG8(t + 1u) = 0xAA;        CHECK(6, REG32(t) == 0x1122AA44u);
    REG16(t + 2u) = 0xBEEF;     CHECK(6, REG32(t) == 0xBEEFAA44u);
    REG32(t) = 0x80FF7F01u;
    CHECK(6, SREG8(t)      == 1);
    CHECK(6, SREG8(t + 1u) == 0x7F);
    CHECK(6, SREG8(t + 2u) == -1);
    CHECK(6, REG8(t + 2u)  == 0xFFu);
    CHECK(6, (uint16_t)SREG16(t + 2u) == 0x80FFu);
    CHECK(6, REG16(t) == 0x7F01u);

    /* 7: recursion (stack in SRAM) */
    CHECK(7, fib(10u) == 55u);

    /* 8: ROM readable (word at 0x10 is the irq_vector jump, never zero) */
    CHECK(8, REG32(ROM_BASE + 0x10u) != 0u);   /* irq_vector jump */

    /* two deliberate bus-error accesses. The core cannot see the response,
       the testbench counts bus_err_o pulses (expects 2). */
    REG32(ROM_BASE + 0x20u) = 0u;         /* SLVERR: write to Boot ROM    */
    (void)REG32(0x50000000u);            /* DECERR: unmapped AXI address */

    /* 9: CPU still alive after the errors */
    CHECK(9, REG32(SRAM_BASE + 0x100u) == 0x12340000u);

    RESULT = PASS_CODE;
    for (;;);
}
