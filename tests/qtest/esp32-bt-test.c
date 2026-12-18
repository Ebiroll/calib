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

static void test_ble_pcap(void)
{
    const unsigned em = 0x3ffb0000;
    const unsigned ble = BT_BASE + 0x200;
    static const uint8_t header[] = {
        0xa1, 0xb2, 0xc3, 0xd4, 0, 2, 0, 4, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 5, 0xdc, 0, 0, 1, 0,
    };
    /* Grey-A74, captured with HackRF on advertising channel 38. */
    static const uint8_t packet[] = {
        12, 0x81, 0, 0, 0, 0, 0, 0, 1, 0,
        0xd6, 0xbe, 0x89, 0x8e, 0x42, 0x13,
        0xc4, 0x91, 0x52, 0x7b, 0x3a, 0xd6, 2, 1, 4, 9, 9,
        'G', 'r', 'e', 'y', '-', 'A', '7', '4', 0x3b, 0x47, 0x30,
    };
    g_autofree char *dir = g_dir_make_tmp("esp32-ble-XXXXXX", NULL);
    g_autofree char *path = g_build_filename(dir, "test.pcap", NULL);
    g_autofree char *buf = NULL;
    gsize len;
    QTestState *s;

    g_assert_nonnull(dir);
    s = qtest_initf("-machine esp32,ble-pcap=%s -nic none", path);
    qtest_writel(s, CLK_EN, 1U << 11);
    qtest_writel(s, ble, 0x100);
    qtest_writel(s, ble + 0x24, 0x7b5291c4);
    qtest_writel(s, ble + 0x28, 0x1d63a);
    qtest_writel(s, ble + 0x90, 2);
    qtest_writeb(s, em + 0x4c, 24);
    qtest_writew(s, em + 0x3e0, 0xf604);
    qtest_writew(s, em + 0x3e6, 0xbed6);
    qtest_writew(s, em + 0x3e8, 0x8e89);
    qtest_writew(s, em + 0x3ea, 0x5555);
    qtest_writew(s, em + 0x3ec, 0x55);
    qtest_writew(s, em + 0x3f6, 0x620);
    qtest_writew(s, em + 0x622, 0x1302);
    qtest_writew(s, em + 0x624, 0xb70);
    qtest_memwrite(s, em + 0xb70, packet + 22, 13);
    qtest_writel(s, em, 0x03e00002);
    qtest_clock_step(s, 625000);
    /* Rotate channel 38 to 2480 MHz and change CRCInit as on the Grey. */
    qtest_writeb(s, em + 0x4c, 78);
    qtest_writeb(s, em + 0x3ea, 0x56);
    qtest_writel(s, em + 4, 0x03e00002);
    qtest_clock_step(s, 625000);
    /* Out-of-range payload and control pointers must not emit records. */
    qtest_writew(s, em + 0x624, 0x7fff);
    qtest_writel(s, em + 8, 0x03e00002);
    qtest_writel(s, em + 12, 0x7fff0002);
    qtest_clock_step(s, 1250000);
    qtest_quit(s);

    g_assert_true(g_file_get_contents(path, &buf, &len, NULL));
    g_assert_cmpuint(len, ==, 24 + 2 * (16 + sizeof(packet)));
    g_assert_cmpmem(buf, 24, header, sizeof(header));
    g_assert_cmpmem(buf + 40, sizeof(packet), packet, sizeof(packet));
    g_assert_cmpuint(buf[94], ==, 39);
    g_assert_cmpmem(buf + 95, 34, packet + 1, 34);
    g_assert_cmpmem(buf + len - 3, 3, "\xca\xeb\x37", 3);
    unlink(path);
    rmdir(dir);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/esp32/bt/clock", test_clock);
    qtest_add_func("/esp32/bt/fine-target", test_fine_target);
    qtest_add_func("/esp32/bt/ble-exchange", test_ble_exchange);
    qtest_add_func("/esp32/bt/ble-pcap", test_ble_pcap);
    return g_test_run();
}
