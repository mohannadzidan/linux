// SPDX-License-Identifier: GPL-2.0-only
/*
 * Local, whyred-only (Xiaomi Redmi Note 5 Pro, SDM636 speed bin 3) CPU
 * frequency and voltage scaling through OSM and CPRh.
 *
 * Rows are Xiaomi's bin-3 table up to the rated 1612.8 / 1804.8 MHz. Each
 * row's voltage comes from this chip's fuses (open loop; +24 mV below the
 * boot voltage, none above), 636..896 mV. No CPR closed loop, no ACD.
 * APM and MEM-ACC switching are done by the TZ-resident OSM sequencer from
 * thresholds computed as downstream clk-cpu-osm.c does.
 *
 * WARNING: the voltages in this file were computed from the fuses of ONE
 * phone. Only the speed bin is checked at run time; another whyred of the
 * same bin may need different voltages.
 *
 * Safety: the table is checked against all CPRh corners before OSM starts,
 * and a monitor restores the boot voltages if a rail leaves its window. The
 * monitor reacts after the fact; it cannot prevent anything.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/*
 * Absolute caps per cluster: Xiaomi's rated bin-3 maxima, never above. Their
 * fused open-loop voltage is 896 mV, which is also the highest rail value
 * allowed anywhere in this driver.
 */
#define OSM_PWRCL_MAX_HZ		1612800000UL
#define OSM_PERFCL_MAX_HZ		1804800000UL
#define OSM_MAX_MV			896
/* PM660 SMPS upper-limit register value (enforcement by the PMIC unverified) */
#define OSM_ULS_MV			912
#define OSM_WHYRED_SPEED_BIN		3
#define OSM_TEST_MANUAL			0	/* 1: no cpufreq, rows requested by hand */
/* Lowest row voltage of each cluster. The highest stays the boot value. */
#define OSM_PWRCL_MIN_MV		636
#define OSM_PERFCL_MIN_MV		724

/*
 * APM (CPU memory supply, MX -> APC) switches at the first row whose open-loop
 * voltage reaches 872 mV: virtual corner 5 (power), 4 (perf).
 */
#define OSM_PWRCL_APM_VC		5
#define OSM_PERFCL_APM_VC		4
#define SEQ_REG(n)			(0x300 + (n) * 4)
#define SEQ_REG1_OFFSET			0x1048

#define XO_HZ				19200000UL
/*
 * LUT rows with the GPLL0 source run from hmss_gpll0_clk_src. Downstream
 * moves it to 300 MHz; here it stays where the bootloader left it (600 MHz,
 * which also clocks OSM itself at 200 MHz as downstream intends), and those
 * rows are reported at that rate. It is the speed the CPUs run at today.
 */
#define AUX_HZ				600000000UL

#define OSM_TABLE_SIZE			40
#define OSM_REG_SIZE			32
#define OSM_CLUSTER_STRIDE		0x2000

#define ENABLE_REG			0x1004
#define INDEX_REG			0x1150
#define FREQ_REG			0x1154
#define VOLT_REG			0x1158
#define OVERRIDE_REG			0x115c
#define SPARE_REG			0x1164
#define DCVS_PERF_STATE_DESIRED_REG	0x1f10

/* freq_data fields (downstream clk_osm_print_osm_table()) */
#define FD_PLL_SRC			GENMASK(27, 26)
#define FD_CORE_COUNT			GENMASK(18, 16)
#define FD_L_VAL			GENMASK(7, 0)
#define FD_SRC_GPLL0			0
#define FD_SRC_PLL			1
#define MAX_CORE_COUNT			4

/* VOLT_REG fields (downstream clk_osm_setup_hw_table()) */
#define VOLT_VC				GENMASK(21, 16)
#define VOLT_MV				GENMASK(11, 0)

enum { OSM_PWRCL, OSM_PERFCL, OSM_NUM_CLUSTERS };

struct osm_row {
	u32 hz;
	u32 freq_data;
	u32 override_data;
	u32 spare_data;
	u32 vc;		/* virtual corner, 0 based */
	u32 mv;		/* must match the CPRh corner of the same number */
};

/*
 * Xiaomi sdm660_whyred.dtsi qcom,{pwrcl,perfcl}-speedbin3-v0 rows, verbatim.
 * mv is the author's chip's fused open-loop voltage (cprh-kbss arithmetic) plus 24 mV,
 * capped at the boot rail voltage.
 */
static const struct osm_row pwrcl_rows[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0, 636 },
	{  633600000, 0x05040021, 0x03200020, 0x1, 1, 636 },
	{  902400000, 0x0404002f, 0x04260026, 0x1, 2, 712 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x2, 3, 760 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 4, 852 },
	{ 1536000000, 0x04040050, 0x08400040, 0x2, 5, 872 },
	{ 1612800000, 0x04040054, 0x09430043, 0x2, 6, 896 },
};

static const struct osm_row perfcl_rows[] = {
	{  300000000, 0x0004000f, 0x01200020, 0x1, 0, 724 },
	{ 1113600000, 0x0404003a, 0x052e002e, 0x1, 1, 724 },
	{ 1401600000, 0x04040049, 0x073a003a, 0x2, 2, 792 },
	{ 1747200000, 0x0404005b, 0x09480048, 0x2, 3, 868 },
	{ 1804800000, 0x0404005e, 0x094b004b, 0x2, 4, 896 },
};

struct osm_cluster {
	struct clk_hw hw;
	void __iomem *base;
	phys_addr_t base_phys;
	const char *name;
	struct osm_row rows[OSM_TABLE_SIZE];	/* copy, GPLL0 rows at AUX_HZ */
	unsigned int num_rows;
	u32 rail_mv;		/* informational only, written to VOLT_REG */
	unsigned long max_hz;
};

struct osm_whyred {
	struct osm_cluster cl[OSM_NUM_CLUSTERS];
	struct clk_hw_onecell_data onecell;	/* must be last */
};

#define to_osm_cluster(_hw) container_of(_hw, struct osm_cluster, hw)

static void osm_write(struct osm_cluster *c, u32 val, u32 off)
{
	writel_relaxed(val, c->base + off);
}

static u32 osm_read(struct osm_cluster *c, u32 off)
{
	return readl_relaxed(c->base + off);
}

/* Read back to make sure earlier writes have landed (downstream clk_osm_mb). */
static void osm_mb(struct osm_cluster *c)
{
	readl_relaxed(c->base + ENABLE_REG);
}

static void osm_init_cluster(struct osm_cluster *c, const char *name,
			     const struct osm_row *rows, unsigned int n, u32 mv)
{
	unsigned int i;

	c->name = name;
	c->num_rows = n;
	c->rail_mv = mv;
	/* the 868 mV rail is the perf cluster */
	c->max_hz = mv == 868 ? OSM_PERFCL_MAX_HZ : OSM_PWRCL_MAX_HZ;
	for (i = 0; i < n; i++) {
		c->rows[i] = rows[i];
		if (FIELD_GET(FD_PLL_SRC, rows[i].freq_data) == FD_SRC_GPLL0)
			c->rows[i].hz = AUX_HZ;
	}
}

/*
 * The safety checks. Pure table inspection, no hardware access. Called at
 * probe before anything is written, so a bad table can never reach OSM.
 */
static int osm_check_rows(struct device *dev, const struct osm_cluster *c)
{
	unsigned int i;

	if (!c->num_rows || c->num_rows > OSM_TABLE_SIZE)
		return -EINVAL;

	for (i = 0; i < c->num_rows; i++) {
		const struct osm_row *r = &c->rows[i];
		u32 src = FIELD_GET(FD_PLL_SRC, r->freq_data);
		u32 lval = FIELD_GET(FD_L_VAL, r->freq_data);
		u32 ovr_lval = r->override_data & 0xff;
		bool ok;

		if (r->hz > c->max_hz ||
		    (i && r->hz <= c->rows[i - 1].hz) ||
		    FIELD_GET(FD_CORE_COUNT, r->freq_data) != MAX_CORE_COUNT)
			ok = false;
		else if (src == FD_SRC_GPLL0)
			ok = r->hz == AUX_HZ;
		else if (src == FD_SRC_PLL)
			ok = (u64)lval * XO_HZ == r->hz &&
			     (u64)lval * XO_HZ <= c->max_hz &&
			     ovr_lval <= lval;
		else
			ok = false;

		if (!ok) {
			dev_err(dev, "%s row %u (%u Hz, freq_data 0x%08x) fails the safety checks\n",
				c->name, i, r->hz, r->freq_data);
			return -EINVAL;
		}
	}

	return 0;
}

static int osm_find_row(struct osm_cluster *c, unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < c->num_rows; i++)
		if (c->rows[i].hz == rate)
			return i;

	return -EINVAL;
}

static int osm_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct osm_cluster *c = to_osm_cluster(hw);
	unsigned int i;

	/* Lowest row at or above the request, else the highest row. */
	for (i = 0; i < c->num_rows; i++) {
		if (c->rows[i].hz >= req->rate) {
			req->rate = c->rows[i].hz;
			return 0;
		}
	}
	req->rate = c->rows[c->num_rows - 1].hz;
	return 0;
}

/* Set once a rail or voltage request was wrong: no more speed changes. */
static bool osm_tripped;

static int osm_set_rate(struct clk_hw *hw, unsigned long rate,
			unsigned long parent_rate)
{
	struct osm_cluster *c = to_osm_cluster(hw);
	int idx = osm_find_row(c, rate);

	if (READ_ONCE(osm_tripped))
		return -EIO;
	if (idx < 0 || rate > c->max_hz)
		return -EINVAL;

	osm_write(c, idx, DCVS_PERF_STATE_DESIRED_REG);
	osm_mb(c);
	return 0;
}

static unsigned long osm_recalc_rate(struct clk_hw *hw,
				     unsigned long parent_rate)
{
	struct osm_cluster *c = to_osm_cluster(hw);
	u32 idx = osm_read(c, DCVS_PERF_STATE_DESIRED_REG);

	if (idx >= c->num_rows)
		return 0;
	return c->rows[idx].hz;
}

static const struct clk_ops osm_clk_ops = {
	.determine_rate	= osm_determine_rate,
	.set_rate	= osm_set_rate,
	.recalc_rate	= osm_recalc_rate,
};

/*
 * downstream clk_osm_setup_hw_table(): all 40 entries, unused ones repeat
 * the last (highest, still capped) row like downstream clk_osm_get_lut().
 * Each row has its own virtual corner (OSM does not switch rows otherwise);
 * all CPRh corners hold the rail voltage. One MEM-ACC level for every row.
 */
static void osm_program_table(struct osm_cluster *c)
{
	unsigned int i;

	for (i = 0; i < OSM_TABLE_SIZE; i++) {
		const struct osm_row *r = &c->rows[min(i, c->num_rows - 1)];
		u32 off = i * OSM_REG_SIZE;

		osm_write(c, i, INDEX_REG + off);
		osm_write(c, r->freq_data, FREQ_REG + off);
		osm_write(c, FIELD_PREP(VOLT_VC, r->vc) |
			     FIELD_PREP(VOLT_MV, r->mv), VOLT_REG + off);
		osm_write(c, r->override_data, OVERRIDE_REG + off);
		osm_write(c, r->spare_data, SPARE_REG + off);
	}
	osm_mb(c);
}

/* ------------------------------------------------------------------ CPRh */
#include "clk-cpu-osm-whyred-cprh.h"

#define CPR_CTL			0x0004	/* bit0: loop enable */
#define CPRH_CTL		0x3aa0	/* bit0: OSM interface enable */
#define CPRH_STATUS		0x3aa4
#define SAW_VCTL		0x900
#define SAW_AVS_CTL		0x904
#define SAW_AVS_LIMIT		0x908
#define SAW_PMIC_STS		0xc18
#define SAW_LIMIT_VAL		0x04580458
#define RBCPR_HZ		19200000UL

static const u32 cprh_phys[OSM_NUM_CLUSTERS] = { 0x179c8000, 0x179c4000 };
static const u32 saw_phys[OSM_NUM_CLUSTERS] = { 0x17912000, 0x17812000 };
static const u32 saw_ctl_val[OSM_NUM_CLUSTERS] = { 0x0101c031, 0x01010031 };
static const struct { unsigned int reg, mv, min; } cpu_rails[] = {
	{ 0x1440, 872, OSM_PWRCL_MIN_MV }, { 0x1740, 868, OSM_PERFCL_MIN_MV },
	{ 0x1a40, 868, OSM_PERFCL_MIN_MV },
};

static struct {
	void __iomem *cprh[OSM_NUM_CLUSTERS];
	void __iomem *saw[OSM_NUM_CLUSTERS];
	void __iomem *osm[OSM_NUM_CLUSTERS];
	struct regmap *pmic;
	struct delayed_work monitor;
	u32 last_status[OSM_NUM_CLUSTERS], last_sts[OSM_NUM_CLUSTERS];
	bool tripped;
} pw;

static bool rails_ok(const char *when)
{
	unsigned int i, mv;
	bool ok = true;

	for (i = 0; i < ARRAY_SIZE(cpu_rails); i++) {
		u8 b[2] = {};

		if (regmap_bulk_read(pw.pmic, cpu_rails[i].reg, b, 2)) {
			pr_crit("osm-whyred: %s: cannot read S%u\n", when, i + 1);
			ok = false;
			continue;
		}
		mv = b[0] | b[1] << 8;
		if (mv < cpu_rails[i].min || mv > OSM_MAX_MV) {
			pr_crit("osm-whyred: %s: RAIL CHANGED S%u = %u mV\n",
				when, i + 1, mv);
			ok = false;
		}
	}
	return ok;
}

static bool rails_watch(const char *when, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);

	do {
		if (!rails_ok(when))
			return false;
		usleep_range(500, 1000);
	} while (time_before(jiffies, end));
	return true;
}

/*
 * Something moved: stop frequency requests, stop the SAWs from sending, put
 * the original voltage back. A reaction, not a protection.
 */
static void power_trip(void)
{
	unsigned int i;

	WRITE_ONCE(osm_tripped, true);
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		if (pw.osm[i])
			writel(0, pw.osm[i] + DCVS_PERF_STATE_DESIRED_REG);
		writel(0, pw.saw[i] + SAW_AVS_CTL);
		writel(0, pw.saw[i] + SAW_AVS_LIMIT);
	}
	for (i = 0; i < ARRAY_SIZE(cpu_rails); i++) {
		u8 b[2] = { cpu_rails[i].mv & 0xff, cpu_rails[i].mv >> 8 };

		pr_crit("osm-whyred: restoring S%u to %u mV: %d\n", i + 1,
			cpu_rails[i].mv,
			regmap_bulk_write(pw.pmic, cpu_rails[i].reg, b, 2));
	}
}

static void cprh_off(void)
{
	unsigned int i;

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		void __iomem *c = pw.cprh[i];

		writel(readl(c + CPRH_CTL) & ~BIT(0), c + CPRH_CTL);
		writel(readl(c + CPR_CTL) & ~BIT(0), c + CPR_CTL);
		writel(0, pw.saw[i] + SAW_AVS_CTL);
		writel(0, pw.saw[i] + SAW_AVS_LIMIT);
	}
}

static void power_report(const char *when)
{
	unsigned int i;

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		pw.last_status[i] = readl(pw.cprh[i] + CPRH_STATUS);
		pw.last_sts[i] = readl(pw.saw[i] + SAW_PMIC_STS);
		pr_info("osm-whyred: %s: apc%u CPRh STATUS 0x%08x CTL 0x%08x, SAW VCTL 0x%08x PMIC_STS 0x%08x\n",
			when, i, pw.last_status[i], readl(pw.cprh[i] + CPRH_CTL),
			readl(pw.saw[i] + SAW_VCTL), pw.last_sts[i]);
	}
}

static void power_monitor(struct work_struct *work)
{
	unsigned int i;

	if (!rails_ok("monitor")) {
		power_trip();
		power_report("after trip");
		return;
	}
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		u32 sts = readl(pw.saw[i] + SAW_PMIC_STS);
		u32 asked = sts & 0xfff;

		u32 low = i ? OSM_PERFCL_MIN_MV : OSM_PWRCL_MIN_MV;

		if (asked && (asked < low || asked > OSM_MAX_MV)) {
			pr_crit("osm-whyred: apc%u asked the SAW for %u mV\n", i, asked);
			power_trip();
			power_report("after trip");
			return;
		}
	}
	schedule_delayed_work(&pw.monitor, msecs_to_jiffies(1000));
}

static bool cprh_activates(const struct cprh_wr *w, u32 off)
{
	return (off == CPR_CTL || off == CPRH_CTL) && (w->val & BIT(0));
}

/* Write the checked CPRh list without its activation bits, read it back. */
static int cprh_write_inert(struct device *dev)
{
	u32 want[ARRAY_SIZE(cprh_list)];
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(cprh_list); i++) {
		const struct cprh_wr *w = &cprh_list[i];
		unsigned int c = w->addr >= cprh_phys[0] ? 0 : 1;
		u32 off = w->addr - cprh_phys[c];
		void __iomem *p = pw.cprh[c] + off;
		u32 v;

		if (cprh_activates(w, off))
			continue;
		v = w->mask == 0xffffffff ? w->val :
		    (readl(p) & ~w->mask) | (w->val & w->mask);
		writel(v, p);
		want[i] = v;
	}
	for (i = 0; i < ARRAY_SIZE(cprh_list); i++) {
		const struct cprh_wr *w = &cprh_list[i];
		unsigned int c = w->addr >= cprh_phys[0] ? 0 : 1;
		u32 off = w->addr - cprh_phys[c], got;

		if (cprh_activates(w, off))
			continue;
		for (j = i + 1; j < ARRAY_SIZE(cprh_list); j++)
			if (cprh_list[j].addr == w->addr &&
			    !cprh_activates(&cprh_list[j], off))
				break;
		if (j < ARRAY_SIZE(cprh_list))
			continue;
		got = readl(pw.cprh[c] + off);
		if (got != want[i]) {
			dev_err(dev, "CPRh 0x%08x: want 0x%08x got 0x%08x\n",
				w->addr, want[i], got);
			return -EIO;
		}
	}
	return 0;
}

/* Everything that must exist before any write; may defer. */
static int power_get(struct device *dev)
{
	struct device *reg;
	struct clk *rbcpr;
	unsigned int i;

	reg = bus_find_device_by_name(&platform_bus_type, NULL,
				      "800f000.spmi:pmic@1:regulators");
	if (!reg)
		return -EPROBE_DEFER;
	pw.pmic = reg->parent ? dev_get_regmap(reg->parent, NULL) : NULL;
	put_device(reg);
	if (!pw.pmic)
		return -EPROBE_DEFER;

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		pw.cprh[i] = devm_ioremap(dev, cprh_phys[i], 0x4000);
		pw.saw[i] = devm_ioremap(dev, saw_phys[i], 0x1000);
		if (!pw.cprh[i] || !pw.saw[i])
			return -ENOMEM;
	}
	if (!rails_ok("probe"))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(cpu_rails); i++) {
		/* VSET is at base + 0x40, the upper limit at base + 0x68 */
		unsigned int uls = cpu_rails[i].reg + 0x28;
		u8 b[2] = { OSM_ULS_MV & 0xff, OSM_ULS_MV >> 8 }, got[2] = {};
		u32 old;

		if (regmap_bulk_read(pw.pmic, uls, got, 2))
			return -EIO;
		old = got[0] | got[1] << 8;
		if (old != 1396 && old != OSM_ULS_MV) {
			dev_err(dev, "S%u upper limit is %u mV, not expected\n", i + 1, old);
			return -EINVAL;
		}
		if (regmap_bulk_write(pw.pmic, uls, b, 2))
			return -EIO;
		/* the PMIC needs a moment before it reads the new value back */
		msleep(20);
		if (regmap_bulk_read(pw.pmic, uls, got, 2))
			return -EIO;
		/* extra, unverified protection only: carry on if it is refused */
		if ((got[0] | got[1] << 8) == OSM_ULS_MV)
			dev_info(dev, "S%u upper limit %u -> %u mV\n", i + 1, old, OSM_ULS_MV);
		else
			dev_warn(dev, "S%u upper limit NOT accepted, stays %u mV\n",
				 i + 1, got[0] | got[1] << 8);
	}

	rbcpr = devm_clk_get_enabled(dev, "rbcpr");
	if (IS_ERR(rbcpr))
		return dev_err_probe(dev, PTR_ERR(rbcpr), "no rbcpr clock\n");
	if (clk_get_rate(rbcpr) != RBCPR_HZ)
		return dev_err_probe(dev, -EINVAL, "rbcpr clock at %lu Hz\n",
				     clk_get_rate(rbcpr));
	return 0;
}

static int power_up(struct device *dev)
{
	unsigned int i;
	int ret;

	for (i = 0; i < OSM_NUM_CLUSTERS; i++)
		if ((readl(pw.cprh[i] + CPR_CTL) & BIT(0)) ||
		    (readl(pw.cprh[i] + CPRH_CTL) & BIT(0)) ||
		    readl(pw.saw[i] + SAW_AVS_CTL) ||
		    readl(pw.saw[i] + SAW_AVS_LIMIT) ||
		    readl(pw.saw[i] + SAW_VCTL))
			return dev_err_probe(dev, -EBUSY,
					     "CPRh or SAW already in use\n");

	ret = cprh_write_inert(dev);
	if (ret)
		return ret;
	dev_info(dev, "CPRh settings written and verified\n");

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		writel(SAW_LIMIT_VAL, pw.saw[i] + SAW_AVS_LIMIT);
		writel(saw_ctl_val[i], pw.saw[i] + SAW_AVS_CTL);
		if (!rails_watch("SAW on", 200))
			goto trip;
		writel(readl(pw.cprh[i] + CPR_CTL) | BIT(0), pw.cprh[i] + CPR_CTL);
		if (!rails_watch("CPRh loop on", 200))
			goto trip;
		writel(readl(pw.cprh[i] + CPRH_CTL) | BIT(0),
		       pw.cprh[i] + CPRH_CTL);
		if (!rails_watch("CPRh interface on", 500))
			goto trip;
	}
	power_report("CPRh active, OSM off");
	return 0;
trip:
	power_trip();
	cprh_off();
	return -EIO;
}

/* ------------------------------------------------------------------- OSM */

/* Xiaomi's retail (TZ) path writes exactly these threshold registers. */
/*
 * Further non-secure writes that Xiaomi's probe makes on whyred (except ACD).
 * OSM did not change frequency without this set. Values are computed from sdm660_whyred.dtsi
 * with osm-clk-rate 200 MHz. "or" entries are read-modify-write, as downstream.
 */
struct osm_extra {
	u32 off;
	bool or;
	u32 val;
	const char *name;
};

static const struct osm_extra osm_extras[] = {
	/* clk_osm_set_cc_policy() */
	{ 0x101c, true,  0x00c800c8, "SPM_CC_HYSTERESIS" },
	{ 0x100c, false, 0x00000001, "CC_ZERO_BEHAV_CTRL" },
	{ 0x1024, false, 0x00000000, "SPM_CORE_RET_MAPPING" },
	{ 0x1020, false, 0x00000000, "SPM_CC_DCVS_DISABLE" },
	/* clk_osm_set_llm_{freq,volt}_policy() */
	{ 0x102c, true,  0xffffffff, "LLM_FREQ_VOTE_HYSTERESIS" },
	{ 0x1034, true,  0x00000000, "LLM_INTF_DCVS_DISABLE" },
	{ 0x1030, true,  0xffffffff, "LLM_VOLT_VOTE_HYSTERESIS" },
	/* clk_osm_setup_fsms(): boost, safe, ps */
	{ 0x1070, true,  0x00000001, "PDN_FSM_CTRL cc-boost" },
	{ 0x1074, true,  0x03e807d0, "CC_BOOST_TIMER0" },
	{ 0x1078, true,  0x07d007d0, "CC_BOOST_TIMER1" },
	{ 0x107c, true,  0x000000c8, "CC_BOOST_TIMER2" },
	{ 0x1070, true,  0x00000004, "PDN_FSM_CTRL dcvs-boost" },
	{ 0x1084, true,  0x03e807d0, "DCVS_BOOST_TIMER0" },
	{ 0x1088, true,  0x07d007d0, "DCVS_BOOST_TIMER1" },
	{ 0x108c, true,  0x000000c8, "DCVS_BOOST_TIMER2" },
	{ 0x1070, true,  0x00000002, "PDN_FSM_CTRL ps-boost" },
	{ 0x1094, true,  0x03e807d0, "PS_BOOST_TIMER0" },
	{ 0x1098, true,  0x07d007d0, "PS_BOOST_TIMER1" },
	{ 0x109c, true,  0x000000c8, "PS_BOOST_TIMER2" },
	{ 0x10a0, false, 0x00000005, "BOOST_PROG_SYNC_DELAY" },
	/* wfx, pc/ret and dcvs droop */
	{ 0x1070, true,  0x00000010, "PDN_FSM_CTRL wfx" },
	{ 0x10ac, true,  0x00640000, "DROOP_UNSTALL_TIMER wfx" },
	{ 0x10b0, true,  0x00320000, "DROOP_RELEASE_WAIT0 wfx" },
	{ 0x1070, true,  0x00000008, "PDN_FSM_CTRL pc-ret" },
	{ 0x10ac, true,  0x00000064, "DROOP_UNSTALL_TIMER pc" },
	{ 0x10b0, true,  0x00000032, "DROOP_RELEASE_WAIT0 pc" },
	{ 0x1070, true,  0x00000020, "PDN_FSM_CTRL dcvs-droop" },
	{ 0x10bc, false, 0x00000001, "DROOP_PROG_SYNC_DELAY" },
	{ 0x10a8, false, 0x00000001, "DROOP_RELEASE_TIMER" },
	{ 0x10b8, false, 0x00000064, "DCVS_DROOP_TIMER" },
	{ 0x10a4, true,  0x80020008, "DROOP_CTRL" },
	{ 0x10c0, true,  0x00000001, "OSM_PLL_SW_OVERRIDE_EN" },
};

#define OSM_CYCLE_CTRL_REG	0x1f00
/* enable, OSM/XO ratio 10 - 1 in bits 5:1, use XO edge */
#define OSM_CYCLE_CTRL_VAL	0x113

static void osm_xiaomi_extras(struct device *dev, struct osm_cluster *c)
{
	unsigned int i, differ = 0;

	for (i = 0; i < ARRAY_SIZE(osm_extras); i++) {
		const struct osm_extra *e = &osm_extras[i];
		u32 old = osm_read(c, e->off);
		u32 val = e->or ? old | e->val : e->val;
		u32 now;

		osm_write(c, val, e->off);
		osm_mb(c);
		now = osm_read(c, e->off);
		differ += now != val;
		dev_dbg(dev, "%s: %04x %08x -> %08x read %08x %s\n",
			 c->name, e->off, old, val, now, e->name);
	}
	dev_info(dev, "%s: %u extra writes, %u read back differently\n",
		 c->name, i, differ);
}

static int osm_thresholds(struct device *dev, struct osm_cluster *c,
			  unsigned int cl)
{
	const u32 apm = cl == OSM_PWRCL ? OSM_PWRCL_APM_VC : OSM_PERFCL_APM_VC;
	const struct { u32 off, val; } w[] = {
		/* MEM-ACC level 1 -> 2 at VC 3 (power) / VC 2 (perf) */
		{ SEQ_REG(55), cl == OSM_PWRCL ? 2 : 1 },
		{ SEQ_REG(56), cl == OSM_PWRCL ? 3 : 2 },
		{ SEQ_REG(57), 0 }, { SEQ_REG(58), 1 },
		{ SEQ_REG(72), cl == OSM_PWRCL ? 8 : 7 },
		{ SEQ_REG(15), apm },
		{ SEQ_REG(31), apm - 1 },
		{ SEQ_REG(76), 0x39 | apm << 6 },
	};
	unsigned int i, got;
	int ret;

	osm_write(c, apm, SEQ_REG1_OFFSET);
	/* L_VAL of the VC 1 row, as downstream; TZ does not let it be read back */
	ret = qcom_scm_io_writel(c->base_phys + SEQ_REG(32),
				 FIELD_GET(FD_L_VAL, c->rows[1].freq_data));
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(w); i++) {
		ret = qcom_scm_io_writel(c->base_phys + w[i].off, w[i].val);
		if (!ret)
			ret = qcom_scm_io_readl(c->base_phys + w[i].off, &got);
		if (ret || got != w[i].val) {
			dev_err(dev, "%s: TZ register 0x%x: ret %d got 0x%x want 0x%x\n",
				c->name, w[i].off, ret, got, w[i].val);
			return ret ?: -EIO;
		}
	}
	return 0;
}

static int osm_whyred_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct osm_whyred *osm;
	struct resource *res;
	void __iomem *base;
	struct clk *aux;
	unsigned int i;
	u32 bin;
	int ret;

	osm = devm_kzalloc(dev, struct_size(osm, onecell.hws, OSM_NUM_CLUSTERS),
			   GFP_KERNEL);
	if (!osm)
		return -ENOMEM;

	static_assert(ARRAY_SIZE(pwrcl_rows) <= OSM_TABLE_SIZE);
	static_assert(ARRAY_SIZE(perfcl_rows) <= OSM_TABLE_SIZE);
	osm_init_cluster(&osm->cl[OSM_PWRCL], "pwrcl", pwrcl_rows,
			 ARRAY_SIZE(pwrcl_rows), 872);
	osm_init_cluster(&osm->cl[OSM_PERFCL], "perfcl", perfcl_rows,
			 ARRAY_SIZE(perfcl_rows), 868);

	/* 1. Checks that need no hardware writes. */
	/*
	 * qfprom reads whole 32-bit words, so the 3-bit cell comes back as a
	 * 4-byte buffer: use the variable-length helper, not _u8.
	 */
	ret = nvmem_cell_read_variable_le_u32(dev, "speed_bin", &bin);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read CPU speed bin\n");
	if (bin != OSM_WHYRED_SPEED_BIN)
		return dev_err_probe(dev, -ENODEV,
				     "speed bin %u, this driver is only for bin %u\n",
				     bin, OSM_WHYRED_SPEED_BIN);
	dev_info(dev, "CPU speed bin %u, frequency caps %lu / %lu Hz\n", bin,
		 OSM_PWRCL_MAX_HZ, OSM_PERFCL_MAX_HZ);

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		ret = osm_check_rows(dev, &osm->cl[i]);
		if (ret)
			return ret;
	}

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		osm->cl[i].base = base + i * OSM_CLUSTER_STRIDE;
		osm->cl[i].base_phys = res->start + i * OSM_CLUSTER_STRIDE;
	}

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;
	for (i = 0; i < OSM_NUM_CLUSTERS; i++)
		if (osm_read(&osm->cl[i], ENABLE_REG))
			return dev_err_probe(dev, -EBUSY, "OSM already enabled\n");

	/*
	 * 2. GPLL0 rows run from hmss_gpll0. It is not changed, only checked
	 * (and kept enabled), so the lowest row is the speed the CPUs run at now.
	 */
	aux = devm_clk_get_enabled(dev, "aux");
	if (IS_ERR(aux))
		return dev_err_probe(dev, PTR_ERR(aux), "no aux clock\n");
	if (clk_get_rate(aux) != AUX_HZ)
		return dev_err_probe(dev, -EINVAL, "aux clock is at %lu Hz, expected %lu\n",
				     clk_get_rate(aux), AUX_HZ);

	ret = power_get(dev);
	if (ret)
		return ret;

	/* 3. Program OSM (still disabled), then CPRh, then start OSM. */
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		/* downstream writes the cycle counter before the table */
		osm_write(&osm->cl[i], OSM_CYCLE_CTRL_VAL, OSM_CYCLE_CTRL_REG);
		osm_program_table(&osm->cl[i]);
		osm_xiaomi_extras(dev, &osm->cl[i]);
		ret = osm_thresholds(dev, &osm->cl[i], i);
		if (ret)
			return ret;
		pw.osm[i] = osm->cl[i].base;
	}

	ret = power_up(dev);
	if (ret)
		return ret;

	/* no corner slot at all may ask for more than the ceiling */
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		unsigned int slot;

		for (slot = 0; slot < 40; slot++) {
			u32 v = readl(pw.cprh[i] + 0x3a00 + 4 * slot);

			if (400 + 4 * (v & 0xff) > OSM_MAX_MV) {
				dev_err(dev, "CPRh %u slot %u above %u mV\n", i, slot, OSM_MAX_MV);
				power_trip();
				return -EINVAL;
			}
		}
	}

	/* every row's voltage must be what its CPRh corner actually holds */
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		struct osm_cluster *c = &osm->cl[i];
		unsigned int r;

		for (r = 0; r < c->num_rows; r++) {
			u32 v = readl(pw.cprh[i] + 0x3a00 + 4 * c->rows[r].vc);
			u32 mv = 400 + 4 * (v & 0xff);

			if (mv != c->rows[r].mv || mv > OSM_MAX_MV) {
				dev_err(dev, "%s row %u: corner holds %u mV, table says %u\n",
					c->name, r, mv, c->rows[r].mv);
				power_trip();
				return -EINVAL;
			}
		}
	}

	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		struct osm_cluster *c = &osm->cl[i];

		dev_info(dev, "%s: enabling OSM\n", c->name);
		osm_write(c, 0, DCVS_PERF_STATE_DESIRED_REG);
		/* downstream clk_osm_enable(): 5 us before and after */
		udelay(5);
		osm_write(c, 1, ENABLE_REG);
		osm_mb(c);
		udelay(5);
		if (!rails_watch("OSM enable", 500)) {
			power_trip();
			return -EIO;
		}
		power_report("OSM enabled");
	}
	if (OSM_TEST_MANUAL) {
		INIT_DELAYED_WORK(&pw.monitor, power_monitor);
		schedule_delayed_work(&pw.monitor, 0);
		dev_info(dev, "stage 2B: OSM at row 0, cpufreq NOT registered\n");
		return 0;
	}

	/* 4. Hand the clocks to cpufreq. */
	for (i = 0; i < OSM_NUM_CLUSTERS; i++) {
		struct osm_cluster *c = &osm->cl[i];
		struct clk_init_data init = {
			.name = devm_kasprintf(dev, GFP_KERNEL, "osm-%s", c->name),
			.ops = &osm_clk_ops,
		};

		if (!init.name)
			return -ENOMEM;
		c->hw.init = &init;
		ret = devm_clk_hw_register(dev, &c->hw);
		if (ret)
			return ret;
		osm->onecell.hws[i] = &c->hw;
		dev_info(dev, "%s: %u rows, max %u Hz, per-row voltages\n", c->name,
			 c->num_rows, c->rows[c->num_rows - 1].hz);
	}
	osm->onecell.num = OSM_NUM_CLUSTERS;

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  &osm->onecell);
	/* Last: nothing after this can fail and unmap what the monitor reads. */
	INIT_DELAYED_WORK(&pw.monitor, power_monitor);
	schedule_delayed_work(&pw.monitor, 0);
	return ret;
}

static const struct of_device_id osm_whyred_match[] = {
	{ .compatible = "local,sdm636-whyred-cpu-osm-fixed-voltage" },
	{ }
};
MODULE_DEVICE_TABLE(of, osm_whyred_match);

static struct platform_driver osm_whyred_driver = {
	.probe = osm_whyred_probe,
	.driver = {
		.name = "clk-cpu-osm-whyred",
		.of_match_table = osm_whyred_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(osm_whyred_driver);

MODULE_DESCRIPTION("whyred SDM636 OSM CPU frequency and voltage scaling driver");
MODULE_LICENSE("GPL");
