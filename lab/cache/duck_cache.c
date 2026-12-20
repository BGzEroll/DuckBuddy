// SPDX-License-Identifier: GPL-2.0
// Cortex-A55/A76 的非 CCIDX 格式。只改变本核查询选择器，返回前恢复。
#include <asm/sysreg.h>
#include <linux/module.h>
#include <linux/smp.h>

static void sample(void *unused) {
    unsigned cpu = smp_processor_id();
    u64 prev = read_sysreg(csselr_el1), clidr = read_sysreg(clidr_el1);
    unsigned sel;
    for (sel = 0; sel < 6; sel++) {
        unsigned level = sel / 2, type = (clidr >> (level * 3)) & 7;
        unsigned line, ways, sets, cc;
        if (!type || ((sel & 1) && type != 3))
            continue;
        write_sysreg(sel, csselr_el1);
        isb();
        cc = read_sysreg(ccsidr_el1);
        line = 16u << (cc & 7);
        ways = 1 + ((cc >> 3) & 1023);
        sets = 1 + ((cc >> 13) & 32767);
        pr_info("duck-cache cpu=%u midr=%llx L%u%s ccsidr=%x line=%u ways=%u sets=%u KiB=%u\n", cpu,
                read_sysreg(midr_el1), level + 1,
                type == 4   ? "U"
                : (sel & 1) ? "I"
                            : "D",
                cc, line, ways, sets, line * ways * sets / 1024);
    }
    write_sysreg(prev, csselr_el1);
    isb();
}
static int __init start(void) {
    on_each_cpu(sample, NULL, 1);
    return 0;
}
static void __exit stop(void) {}
module_init(start);
module_exit(stop);
MODULE_LICENSE("GPL");
