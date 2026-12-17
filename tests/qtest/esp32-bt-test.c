/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "qemu/osdep.h"
#include "libqtest.h"

#define CLK_EN 0x3ff000cc
#define BT_BASE 0x3ff71000
#define BT_CLOCK (BT_BASE + 0x1c)
#define BLE_BASE_TIME (BT_BASE + 0x21c)
#define BLE_FINE_TIME (BT_BASE + 0x220)

static void test_clock(void)
{
    QTestState *s = qtest_init("-machine esp32 -nic none");

    qtest_writel(s, CLK_EN, 0);
    g_assert_cmphex(qtest_readl(s, BT_BASE + 4), ==, 0);
    qtest_writel(s, CLK_EN, 1U << 11);
    g_assert_cmphex(qtest_readl(s, BT_BASE + 4), ==, 0x08000b00);
    qtest_clock_step(s, 312500);
    qtest_writel(s, BT_CLOCK, 1U << 31);
    g_assert_cmpuint(qtest_readl(s, BT_CLOCK), ==, 1);
    g_assert_cmpuint(qtest_readl(s, BLE_BASE_TIME), ==, 0);
    qtest_clock_step(s, 312499);
    g_assert_cmpuint(qtest_readl(s, BLE_FINE_TIME), ==, 0);
    qtest_clock_step(s, 1);
    g_assert_cmpuint(qtest_readl(s, BT_CLOCK), ==, 1);
    g_assert_cmpuint(qtest_readl(s, BLE_BASE_TIME), ==, 1);
    g_assert_cmpuint(qtest_readl(s, BLE_FINE_TIME), ==, 624);
    qtest_clock_step(s, 5000000000LL);
    g_assert_cmpuint(qtest_readl(s, BLE_BASE_TIME), ==, 8001);
    qtest_writel(s, BT_CLOCK, 1U << 31);
    g_assert_cmpuint(qtest_readl(s, BT_CLOCK), ==, 16002);
    qtest_clock_step(s, ((1LL << 27) - 8001) * 625000);
    g_assert_cmpuint(qtest_readl(s, BLE_BASE_TIME), ==, 0);
    qtest_quit(s);
}

#define PRO_STATUS 0x3ff000ec
#define APP_STATUS 0x3ff000f8
#define RWBT_SOURCE (1U << 6)
#define BT_MASK (BT_BASE + 0x0c)
#define BT_STATUS (BT_BASE + 0x10)
#define BT_RAW (BT_BASE + 0x14)
#define BT_ACK (BT_BASE + 0x18)
#define BT_FINE (BT_BASE + 0x20)
#define BT_TARGET (BT_BASE + 0xb8)
#define FINE_IRQ (1U << 9)

static void test_fine_target(void)
{
    QTestState *s = qtest_init("-machine esp32 -nic none");

    qtest_writel(s, CLK_EN, 1U << 11);
    qtest_writel(s, BT_MASK, 0);
    qtest_writel(s, BT_TARGET, 1);
    qtest_clock_step(s, 312499);
    g_assert_cmpuint(qtest_readl(s, BT_FINE), ==, 312);
    qtest_clock_step(s, 1);
    g_assert_cmpuint(qtest_readl(s, BT_FINE), ==, 312);
    qtest_writel(s, BT_TARGET, 2);
    qtest_clock_step(s, 312499);
    g_assert_cmpuint(qtest_readl(s, BT_FINE), ==, 0);
    qtest_clock_step(s, 1);
    g_assert_cmpuint(qtest_readl(s, BT_FINE), ==, 624);
    qtest_clock_step(s, 624999);
    g_assert_cmphex(qtest_readl(s, BT_RAW) & FINE_IRQ, ==, 0);
    qtest_clock_step(s, 1);
    g_assert_cmphex(qtest_readl(s, BT_RAW) & FINE_IRQ, ==, FINE_IRQ);
    g_assert_cmphex(qtest_readl(s, BT_STATUS) & FINE_IRQ, ==, 0);
    g_assert_cmphex(qtest_readl(s, PRO_STATUS) & RWBT_SOURCE, ==, 0);
    qtest_writel(s, BT_MASK, FINE_IRQ);
    g_assert_cmphex(qtest_readl(s, PRO_STATUS) & RWBT_SOURCE, ==, RWBT_SOURCE);
    g_assert_cmphex(qtest_readl(s, APP_STATUS) & RWBT_SOURCE, ==, RWBT_SOURCE);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, FINE_IRQ);
    qtest_writel(s, BT_ACK, 1);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, FINE_IRQ);
    qtest_writel(s, BT_ACK, FINE_IRQ);
    g_assert_cmphex(qtest_readl(s, PRO_STATUS) & RWBT_SOURCE, ==, 0);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(s, BT_RAW) & FINE_IRQ, ==, 0);

    qtest_clock_step(s, ((1LL << 27) - 3) * 625000);
    qtest_writel(s, BT_TARGET, 0);
    qtest_clock_step(s, 624999);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, 0);
    qtest_clock_step(s, 1);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, FINE_IRQ);
    qtest_writel(s, BT_BASE, 1U << 31);
    g_assert_cmphex(qtest_readl(s, PRO_STATUS) & RWBT_SOURCE, ==, 0);
    g_assert_cmphex(qtest_readl(s, BT_STATUS), ==, 0);
    qtest_quit(s);
}

static void test_ble_exchange(void)
{
    QTestState *s = qtest_init("-machine esp32 -nic none");
    const unsigned et = 0x3ffb0000;
    const unsigned ble = BT_BASE + 0x200;

    qtest_writel(s, CLK_EN, 1U << 11);
    qtest_writel(s, ble, 0x100);
    qtest_writel(s, ble + 12, 0);
    qtest_writew(s, et + 4, 2);
    qtest_writew(s, et + 6, 0x3e0);
    qtest_writel(s, et + 8, 0x03e00002);
    qtest_writew(s, et + 8, 0);
    qtest_clock_step(s, 1249999);
    g_assert_cmphex(qtest_readl(s, et + 4), ==, 0x03e00002);
    qtest_clock_step(s, 1);
    g_assert_cmphex(qtest_readl(s, et + 4), ==, 0x03e00012);
    g_assert_cmphex(qtest_readl(s, ble + 20) & 8, ==, 8);
    g_assert_cmphex(qtest_readl(s, ble + 16) & 8, ==, 0);
    qtest_writel(s, ble + 12, 8);
    g_assert_cmphex(qtest_readl(s, ble + 16) & 8, ==, 8);
    qtest_writel(s, ble + 24, 8);
    qtest_clock_step(s, 625000);
    g_assert_cmphex(qtest_readl(s, et + 8), ==, 0x03e00000);
    g_assert_cmphex(qtest_readl(s, ble + 16) & 8, ==, 0);
    g_assert_cmphex(qtest_readl(s, ble + 20) & 8, ==, 0);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/esp32/bt/clock", test_clock);
    qtest_add_func("/esp32/bt/fine-target", test_fine_target);
    qtest_add_func("/esp32/bt/ble-exchange", test_ble_exchange);
    return g_test_run();
}
