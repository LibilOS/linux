// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2025, Marc Lainez <marc.lainez@gmail.com>
 * Copyright (c) 2026, Val Packett <val@packett.cool>
 *
 * Qualcomm QGauge (QG) fuel gauge driver (PMI632, PM6150, ...).
 *
 * The QG hardware block provides battery voltage and current measurement
 * via FIFO-based sampling, open circuit voltage (OCV) measurement during
 * sleep states, and coulomb counting through V/I accumulators.
 *
 * This driver exposes battery state via the power_supply subsystem.
 * SOC is computed in-kernel using OCV-to-capacity lookup tables from
 * the monitored-battery simple-battery node.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/errno.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>
#include <linux/devm-helpers.h>

/* Peripheral type register */
#define QG_PERPH_TYPE			0x04
#define QG_PERPH_TYPE_VALUE		0x0D

/* The peripheral subtype tells the range of the current ADC */
#define QG_PERPH_SUBTYPE		0x05
#define QG_PERPH_SUBTYPE_IBAT_5A	0x03

/* Below this, the battery is neither charging nor discharging */
#define QG_CHARGING_MIN_UA		20000

/*
 * The charger holds the battery at its maximum voltage and the ADC may read
 * slightly above it, so only report an overvoltage beyond this margin.
 */
#define QG_OVERVOLTAGE_MARGIN_UV	40000

/* Status registers */
#define QG_STATUS1			0x08
#define  QG_STATUS1_BATT_PRESENT	BIT(0)

#define QG_STATUS2			0x09
#define  QG_STATUS2_GOOD_OCV		BIT(1)

#define QG_STATUS3			0x0A
#define  QG_STATUS3_FIFO_RT_COUNT	GENMASK(3, 0)

/* Data control */
#define QG_DATA_CTL1			0x41
#define  QG_DATA_CTL1_MASTER_HOLD	BIT(0)

#define QG_DATA_CTL2			0x42
#define  QG_DATA_CTL2_BURST_AVG_HOLD	BIT(0)

/* OCV data registers (16-bit little-endian) */
#define QG_S7_PON_OCV_V		0x70
#define QG_S3_GOOD_OCV_V		0x74

/* S2 (normal-mode) running-average data registers */
#define QG_S2_NORMAL_AVG_V		0x80
#define QG_S2_NORMAL_AVG_I		0x82

/* FIFO data registers */
#define QG_V_FIFO0			0x90
#define QG_I_FIFO0			0xA0

/* Last ADC data registers */
#define QG_LAST_ADC_V			0xC0
#define QG_LAST_ADC_I			0xC2
#define QG_LAST_BURST_AVG_I		0xC6

/* Sentinel value indicating FIFO entry is not yet written */
#define QG_FIFO_RESET_VAL		0x8000

/* Maximum hardware FIFO depth */
#define QG_MAX_FIFO_LENGTH		8

/* SDAM (shared direct access memory) offsets */
#define QG_SDAM_VALID_OFFSET		0x46	/* 1-byte validity marker */
#define QG_SDAM_SOC_OFFSET		0x47	/* 1-byte, percent */
#define QG_SDAM_OCV_OFFSET		0x4C	/* 4-byte, uV */
#define QG_SDAM_LEARNED_CAPACITY_OFFSET	0x68	/* 2-byte, mAh */

#define QG_OCV_STALE_SECS		180
#define QG_GAUGE_PERIOD_SECS		10
/* A longer sleep leaves the battery rested: its OCV is better than the count */
#define QG_LONG_SLEEP_SECS		1800
/* Trust the saved capacity if the power-on OCV agrees within this */
#define QG_SAVED_CAP_TOLERANCE		12

/* --- gauge begin --- */
/* The reported capacity moves at most 1% in this time */
#define QG_CAP_STEP_SECS		20
/* The loaded voltage is only a good OCV estimate after resting this long */
#define QG_REST_UA			200000
#define QG_REST_SECS			600
/* Time constants of the corrections */
#define QG_REST_TAU_SECS		600
#define QG_EMPTY_TAU_SECS		120
#define QG_FULL_TAU_SECS		60
#define QG_EMPTY_CAP			5
#define QG_EMPTY_MARGIN_UV		50000
/* The OCV estimate is too pessimistic above this current */
#define QG_HEAVY_UA			1500000
/* At rest, an error this big is corrected even if it looks odd */
#define QG_REST_ERROR			3
#define QG_FULL_MARGIN_UV		60000

struct qg_gauge {
	s64 full_uas;		/* full charge, uA * s */
	s64 charge_uas;		/* counted charge, uA * s */
	int rest_secs;
	int step_secs;
	int cap;		/* reported capacity */
	bool full;
};

struct qg_sample {
	int dt;			/* seconds since the previous sample */
	int vbat_uv;
	int ibat_ua;		/* positive while charging */
	int ocv_cap;		/* capacity for the estimated OCV, or -1 */
	int vmin_uv;
	int vmax_uv;
};

static void qg_gauge_pull(struct qg_gauge *g, int cap, int dt, int tau)
{
	s64 target = div_s64(g->full_uas * cap, 100);

	g->charge_uas += div_s64((target - g->charge_uas) * min(dt, tau), tau);
}

static int qg_gauge_raw_cap(const struct qg_gauge *g)
{
	return clamp((int)div64_s64(g->charge_uas * 100 + g->full_uas / 2,
				    g->full_uas), 0, 100);
}

static void qg_gauge_set(struct qg_gauge *g, int cap)
{
	g->charge_uas = div_s64(g->full_uas * cap, 100);
	g->cap = cap;
	g->rest_secs = 0;
	g->step_secs = 0;
	g->full = false;
}

/*
 * Count the charge that goes in and out. The voltage only corrects the count
 * where it says something reliable: at rest, almost empty and full.
 */
static void qg_gauge_step(struct qg_gauge *g, const struct qg_sample *s)
{
	int raw;

	g->charge_uas += (s64)s->ibat_ua * s->dt;

	if (abs(s->ibat_ua) < QG_REST_UA)
		g->rest_secs = min(g->rest_secs + s->dt, QG_REST_SECS);
	else
		g->rest_secs = 0;

	/* A small current at the float voltage is the end of the charge */
	if (s->ibat_ua > -QG_CHARGING_MIN_UA &&
	    s->ibat_ua < div_s64(g->full_uas, 3600 * 20) &&
	    s->vbat_uv > s->vmax_uv - QG_FULL_MARGIN_UV)
		g->full = true;
	else if (s->ibat_ua < -QG_CHARGING_MIN_UA)
		g->full = false;

	if (g->full)
		qg_gauge_pull(g, 100, s->dt, QG_FULL_TAU_SECS);
	else if (s->ocv_cap >= 0 && s->ibat_ua < 0 &&
		 s->ocv_cap <= QG_EMPTY_CAP &&
		 (s->ibat_ua > -QG_HEAVY_UA ||
		  s->vbat_uv < s->vmin_uv + QG_EMPTY_MARGIN_UV) &&
		 s->ocv_cap < qg_gauge_raw_cap(g))
		qg_gauge_pull(g, s->ocv_cap, s->dt, QG_EMPTY_TAU_SECS);
	else if (s->ocv_cap >= 0 && g->rest_secs >= QG_REST_SECS)
		qg_gauge_pull(g, s->ocv_cap, s->dt, QG_REST_TAU_SECS);

	g->charge_uas = clamp(g->charge_uas, 0LL, g->full_uas);

	raw = qg_gauge_raw_cap(g);
	/* 100% is only for a finished charge, 0% for an exhausted battery */
	if (raw == 100 && !g->full && g->cap < 100)
		raw = 99;
	if (raw == 0 && s->vbat_uv > s->vmin_uv)
		raw = 1;

	g->step_secs = min(g->step_secs + s->dt, QG_CAP_STEP_SECS);
	if (raw == g->cap || g->step_secs < QG_CAP_STEP_SECS)
		return;
	/* Do not go up while discharging nor down while charging */
	if (((raw > g->cap && s->ibat_ua < -QG_CHARGING_MIN_UA) ||
	     (raw < g->cap && s->ibat_ua > QG_CHARGING_MIN_UA)) &&
	    (g->rest_secs < QG_REST_SECS || abs(raw - g->cap) < QG_REST_ERROR))
		return;
	g->cap += raw > g->cap ? 1 : -1;
	g->step_secs = 0;
}
/* --- gauge end --- */

struct qcom_qg {
	struct device *dev;
	struct regmap *regmap;
	unsigned int base;

	struct power_supply *psy;
	struct power_supply_battery_info *batt_info;

	struct iio_channel *batt_therm;
	struct nvmem_device *sdam;

	struct mutex lock; /* protects the FIFO/burst hold register sequences */

	/* Cached measurements (updated from IRQs and on-demand reads) */
	unsigned int vbat_uv;
	int ibat_ua;
	unsigned int ocv_uv;
	time64_t ocv_time;
	int ibat_na_lsb;	/* current ADC resolution */

	struct mutex gauge_lock; /* protects the gauge and gauge_time */
	struct qg_gauge gauge;
	time64_t gauge_time;
	int saved_cap;
	struct delayed_work gauge_work;
	bool batt_present;
};

static inline unsigned int qg_raw_to_uv(u16 raw)
{
	return div_u64(194637ULL * raw, 1000);
}

static inline int qg_raw_to_ua(struct qcom_qg *qg, s16 raw)
{
	/*
	 * Hardware convention: positive = discharge, negative = charge.
	 * Power supply class convention (ABI): positive = charge.
	 */
	return -div_s64((s64)qg->ibat_na_lsb * raw, 1000);
}

static int qg_read16(struct qcom_qg *qg, unsigned int reg, u16 *val)
{
	int ret;
	__le16 raw;

	ret = regmap_bulk_read(qg->regmap, qg->base + reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = le16_to_cpu(raw);
	return 0;
}

static int qg_master_hold(struct qcom_qg *qg, bool hold)
{
	int ret;

	/* Clear first (required for 0->1 transition to latch) */
	ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL1,
				 QG_DATA_CTL1_MASTER_HOLD, 0);
	if (ret)
		return ret;

	if (hold)
		ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL1,
					 QG_DATA_CTL1_MASTER_HOLD,
					 QG_DATA_CTL1_MASTER_HOLD);

	return ret;
}

static int qg_read_battery_present(struct qcom_qg *qg, bool *present)
{
	unsigned int val;
	int ret;

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS1, &val);
	if (ret)
		return ret;

	*present = !!(val & QG_STATUS1_BATT_PRESENT);
	return 0;
}

static int qg_read_vbat(struct qcom_qg *qg, unsigned int *vbat_uv)
{
	u16 raw;
	int ret;

	ret = qg_read16(qg, QG_LAST_ADC_V, &raw);
	if (ret)
		return ret;

	*vbat_uv = qg_raw_to_uv(raw);
	return 0;
}

static int qg_read_ibat(struct qcom_qg *qg, int *ibat_ua)
{
	u16 raw;
	int ret;

	guard(mutex)(&qg->lock);

	/* Hold the burst average register to get a coherent reading */
	ret = regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL2,
				 QG_DATA_CTL2_BURST_AVG_HOLD,
				 QG_DATA_CTL2_BURST_AVG_HOLD);
	if (ret)
		return ret;

	ret = qg_read16(qg, QG_LAST_BURST_AVG_I, &raw);

	/* Always release the hold, even if the read failed */
	regmap_update_bits(qg->regmap, qg->base + QG_DATA_CTL2,
			   QG_DATA_CTL2_BURST_AVG_HOLD, 0);

	if (ret)
		return ret;

	*ibat_ua = qg_raw_to_ua(qg, (s16)raw);
	return 0;
}

static int qg_read_ocv(struct qcom_qg *qg, unsigned int reg,
		       unsigned int *ocv_uv)
{
	u16 raw;
	int ret;

	ret = qg_read16(qg, reg, &raw);
	if (ret)
		return ret;

	*ocv_uv = qg_raw_to_uv(raw);
	return 0;
}

static int qg_read_temperature(struct qcom_qg *qg, int *temp_decidegc)
{
	int ret, val;

	lockdep_assert_not_held(&qg->lock);

	if (!qg->batt_therm)
		return -ENODEV;

	ret = iio_read_channel_processed(qg->batt_therm, &val);
	if (ret < 0)
		return ret;

	/* SPMI ADC5 bat_therm channel returns millidegrees */
	*temp_decidegc = DIV_ROUND_CLOSEST(val, 100);

	return 0;
}

static bool qg_ocv_valid(struct qcom_qg *qg)
{
	return qg->ocv_uv &&
	       ktime_get_seconds() - qg->ocv_time <= QG_OCV_STALE_SECS;
}

static int qg_read_fifo_vbat(struct qcom_qg *qg)
{
	unsigned int count_reg;
	unsigned int fifo_count;
	u64 vbat_sum = 0;
	unsigned int valid = 0;
	u16 raw;
	int ret, i;

	guard(mutex)(&qg->lock);

	ret = qg_master_hold(qg, true);
	if (ret)
		return ret;

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS3, &count_reg);
	if (ret)
		goto release;

	fifo_count = FIELD_GET(QG_STATUS3_FIFO_RT_COUNT, count_reg);
	fifo_count = min_t(unsigned int, fifo_count, QG_MAX_FIFO_LENGTH);

	for (i = 0; i < fifo_count; i++) {
		ret = qg_read16(qg, QG_V_FIFO0 + i * 2, &raw);
		if (ret)
			goto release;

		if (raw == QG_FIFO_RESET_VAL)
			continue;

		vbat_sum += qg_raw_to_uv(raw);
		valid++;
	}

	if (valid)
		qg->vbat_uv = div_u64(vbat_sum, valid);

release:
	qg_master_hold(qg, false);
	return ret;
}

static int qg_update_ocv(struct qcom_qg *qg)
{
	unsigned int status2;
	unsigned int ocv_uv;
	int ret;

	lockdep_assert_held(&qg->lock);

	ret = regmap_read(qg->regmap, qg->base + QG_STATUS2, &status2);
	if (ret)
		return ret;

	/* Clear the sticky register by writing back */
	regmap_write(qg->regmap, qg->base + QG_STATUS2, 0);

	if (!(status2 & QG_STATUS2_GOOD_OCV))
		return 0;

	ret = qg_read_ocv(qg, QG_S3_GOOD_OCV_V, &ocv_uv);
	if (ret)
		return ret;

	qg->ocv_uv = ocv_uv;
	qg->ocv_time = ktime_get_seconds();

	return 0;
}

static int qg_get_charge_full(struct qcom_qg *qg, int *charge_uah)
{
	u8 valid;
	__le16 raw;
	int ret;

	if (!qg->sdam)
		return -ENODATA;

	ret = nvmem_device_read(qg->sdam, QG_SDAM_VALID_OFFSET, 1, &valid);
	if (ret < 0)
		return ret;
	if (ret != 1 || !valid)
		return -ENODATA;

	ret = nvmem_device_read(qg->sdam, QG_SDAM_LEARNED_CAPACITY_OFFSET,
				sizeof(raw), &raw);
	if (ret < 0)
		return ret;
	if (ret != sizeof(raw))
		return -EIO;

	/* 0 mAh means no full-charge learning cycle has completed yet */
	if (!le16_to_cpu(raw))
		return -ENODATA;

	*charge_uah = le16_to_cpu(raw) * 1000;

	return 0;
}

static int qg_ocv_to_cap(struct qcom_qg *qg, int ocv_uv)
{
	int temp_decidegc, cap;

	if (qg_read_temperature(qg, &temp_decidegc))
		temp_decidegc = 250; /* default 25.0 degC */

	/* The capacity tables are looked up in whole degrees Celsius */
	cap = power_supply_batinfo_ocv2cap(qg->batt_info, ocv_uv,
					   temp_decidegc / 10);
	return cap < 0 ? cap : clamp(cap, 0, 100);
}

/*
 * Keep the capacity in the PMIC, where it survives a reboot. The layout is the
 * one of the vendor kernel, so a vendor recovery shows the right value too.
 */
static void qg_save_capacity(struct qcom_qg *qg, int cap, int ocv_uv)
{
	__le32 ocv = cpu_to_le32(ocv_uv);
	u8 soc = cap, valid = 1;

	if (!qg->sdam || cap == qg->saved_cap)
		return;

	if (nvmem_device_write(qg->sdam, QG_SDAM_SOC_OFFSET, 1, &soc) < 0 ||
	    nvmem_device_write(qg->sdam, QG_SDAM_OCV_OFFSET, sizeof(ocv),
			       &ocv) < 0 ||
	    nvmem_device_write(qg->sdam, QG_SDAM_VALID_OFFSET, 1, &valid) < 0) {
		dev_warn_once(qg->dev, "Failed to save the capacity\n");
		return;
	}
	qg->saved_cap = cap;
}

static void qg_gauge_work(struct work_struct *work)
{
	struct qcom_qg *qg = container_of(to_delayed_work(work),
					  struct qcom_qg, gauge_work);
	int r_uohm = qg->batt_info->factory_internal_resistance_uohm;
	struct qg_sample s = {
		.vmin_uv = qg->batt_info->voltage_min_design_uv,
		.vmax_uv = qg->batt_info->voltage_max_design_uv,
		.ocv_cap = -1,
	};
	bool changed = false;
	time64_t now;
	int ocv_uv;
	u16 v, i;

	if (!qg->batt_present || qg_read16(qg, QG_S2_NORMAL_AVG_V, &v) ||
	    qg_read16(qg, QG_S2_NORMAL_AVG_I, &i))
		goto out;

	s.vbat_uv = qg_raw_to_uv(v);
	s.ibat_ua = qg_raw_to_ua(qg, (s16)i);
	ocv_uv = s.vbat_uv;
	if (r_uohm > 0) {
		/* ibat is negative while discharging */
		ocv_uv -= (int)div_s64((s64)s.ibat_ua * r_uohm, 1000000);
		s.ocv_cap = qg_ocv_to_cap(qg, ocv_uv);
	}

	scoped_guard(mutex, &qg->gauge_lock) {
		int cap = qg->gauge.cap;
		bool full = qg->gauge.full;

		now = ktime_get_boottime_seconds();
		s.dt = clamp_t(time64_t, now - qg->gauge_time, 0,
			       6 * QG_GAUGE_PERIOD_SECS);
		qg->gauge_time = now;
		/* The averages are not ready yet right after power on */
		if (v) {
			qg_gauge_step(&qg->gauge, &s);
			qg_save_capacity(qg, qg->gauge.cap, ocv_uv);
		}
		changed = cap != qg->gauge.cap || full != qg->gauge.full;
	}
	if (changed)
		power_supply_changed(qg->psy);
out:
	queue_delayed_work(system_freezable_wq, &qg->gauge_work,
			   QG_GAUGE_PERIOD_SECS * HZ);
}

static int qg_gauge_init(struct qcom_qg *qg)
{
	int full_uah, design_uah = qg->batt_info->charge_full_design_uah;
	int cap;
	u8 saved[2];

	if (design_uah <= 0)
		return -EINVAL;
	if (qg_get_charge_full(qg, &full_uah) || full_uah < design_uah / 2 ||
	    full_uah > design_uah / 10 * 11)
		full_uah = design_uah;
	qg->gauge.full_uas = (s64)full_uah * 3600;

	cap = qg_ocv_to_cap(qg, qg->ocv_uv);
	if (cap < 0)
		return cap;

	qg->saved_cap = -1;
	if (qg->sdam &&
	    nvmem_device_read(qg->sdam, QG_SDAM_VALID_OFFSET, sizeof(saved),
			      saved) == sizeof(saved) &&
	    saved[0] == 1 && saved[1] <= 100) {
		dev_info(qg->dev, "capacity: %d%% saved, %d%% at power on\n",
			 saved[1], cap);
		if (abs(saved[1] - cap) <= QG_SAVED_CAP_TOLERANCE)
			cap = saved[1];
	}

	qg_gauge_set(&qg->gauge, cap);
	qg->gauge_time = ktime_get_boottime_seconds();
	return 0;
}

static int qg_get_health(struct qcom_qg *qg, int *health)
{
	struct power_supply_battery_info *info = qg->batt_info;
	int temp_decidegc;
	int ret;

	if (!qg->batt_present) {
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;
		return 0;
	}

	if (info) {
		ret = qg_read_temperature(qg, &temp_decidegc);

		/* No thermistor is not a health fault */
		if (ret && ret != -ENODEV)
			return ret;

		if (!ret) {
			/* Unset thresholds stay 0; 0 degC is a valid reading. */
			if (info->temp_alert_max > 0 &&
			    temp_decidegc >= info->temp_alert_max) {
				*health = POWER_SUPPLY_HEALTH_HOT;
				return 0;
			}
			if (info->temp_alert_min > 0 &&
			    temp_decidegc <= info->temp_alert_min) {
				*health = POWER_SUPPLY_HEALTH_COLD;
				return 0;
			}
			if (info->temp_max > 0 &&
			    temp_decidegc >= info->temp_max) {
				*health = POWER_SUPPLY_HEALTH_WARM;
				return 0;
			}
			if (info->temp_min > 0 &&
			    temp_decidegc <= info->temp_min) {
				*health = POWER_SUPPLY_HEALTH_COOL;
				return 0;
			}
		}
	}

	*health = POWER_SUPPLY_HEALTH_GOOD;

	if (info && qg->vbat_uv) {
		if (qg->vbat_uv < info->voltage_min_design_uv)
			*health = POWER_SUPPLY_HEALTH_DEAD;
		else if (qg->vbat_uv >= info->voltage_max_design_uv +
					QG_OVERVOLTAGE_MARGIN_UV)
			*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	}

	return 0;
}

static irqreturn_t qg_fifo_done_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;
	int ret;

	ret = qg_read_fifo_vbat(qg);
	if (ret)
		dev_warn_once(qg->dev, "Failed to read FIFO: %d\n", ret);

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t qg_good_ocv_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;

	scoped_guard(mutex, &qg->lock)
		qg_update_ocv(qg);

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t qg_batt_missing_irq(int irq, void *data)
{
	struct qcom_qg *qg = data;
	bool present;

	if (!qg_read_battery_present(qg, &present))
		qg->batt_present = present;

	power_supply_changed(qg->psy);

	return IRQ_HANDLED;
}

/*
 * The PMIC charger runs on its own and may not be described as a supplier,
 * so trust the current that actually flows into the battery.
 */
static int qg_get_status(struct qcom_qg *qg, struct power_supply *psy, int *status)
{
	int ibat_ua, ret;
	u16 raw;

	ret = qg_read16(qg, QG_S2_NORMAL_AVG_I, &raw);
	if (ret)
		return ret;
	ibat_ua = qg_raw_to_ua(qg, (s16)raw);

	if (ibat_ua > QG_CHARGING_MIN_UA) {
		*status = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	}

	/* Without a described supplier, any online supply will do */
	ret = power_supply_am_i_supplied(psy);
	if (ret == -ENODEV || !ret)
		ret = power_supply_is_system_supplied();
	if (ret < 0)
		return ret;
	if (!ret || ibat_ua < -QG_CHARGING_MIN_UA) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	*status = qg->gauge.full ? POWER_SUPPLY_STATUS_FULL : POWER_SUPPLY_STATUS_NOT_CHARGING;
	return 0;
}

static int qg_get_property(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct qcom_qg *qg = power_supply_get_drvdata(psy);
	int ret;

	/*
	 * Not locking the mutex as we can't hold locks across the
	 * temperature ADC read. No writes here, should be fine.
	 */

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = qg->batt_present;
		return 0;

	case POWER_SUPPLY_PROP_STATUS:
		if (!qg->batt_present) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			return 0;
		}
		return qg_get_status(qg, psy, &val->intval);

	case POWER_SUPPLY_PROP_HEALTH:
		return qg_get_health(qg, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!qg->batt_present)
			return -ENODATA;
		/* Refresh from last ADC register */
		ret = qg_read_vbat(qg, &qg->vbat_uv);
		if (ret)
			return ret;
		val->intval = qg->vbat_uv;
		return 0;

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read_ibat(qg, &qg->ibat_ua);
		if (ret)
			return ret;
		val->intval = qg->ibat_ua;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		if (!qg->batt_present)
			return -ENODATA;
		if (!qg_ocv_valid(qg))
			return -ENODATA;
		val->intval = qg->ocv_uv;
		return 0;

	case POWER_SUPPLY_PROP_CAPACITY:
		if (!qg->batt_present)
			return -ENODATA;
		if (!qg->gauge.full_uas)
			return -ENODATA;
		scoped_guard(mutex, &qg->gauge_lock)
			val->intval = qg->gauge.cap;
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (!qg->batt_present || !qg->gauge.full_uas)
			return -ENODATA;
		scoped_guard(mutex, &qg->gauge_lock)
			val->intval = div_s64(qg->gauge.charge_uas, 3600);
		return 0;

	case POWER_SUPPLY_PROP_TEMP:
		if (!qg->batt_present)
			return -ENODATA;
		return qg_read_temperature(qg, &val->intval);

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		if (!qg->batt_info)
			return -ENODATA;
		val->intval = qg->batt_info->voltage_max_design_uv;
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (!qg->batt_info)
			return -ENODATA;
		val->intval = qg->batt_info->voltage_min_design_uv;
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!qg->batt_info ||
		    qg->batt_info->charge_full_design_uah < 0)
			return -ENODATA;
		val->intval = qg->batt_info->charge_full_design_uah;
		return 0;

	case POWER_SUPPLY_PROP_CHARGE_FULL:
		return qg_get_charge_full(qg, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_AVG: {
		u16 raw;

		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read16(qg, QG_S2_NORMAL_AVG_V, &raw);
		if (ret)
			return ret;
		val->intval = qg_raw_to_uv(raw);
		return 0;
	}

	case POWER_SUPPLY_PROP_CURRENT_AVG: {
		u16 raw;

		if (!qg->batt_present)
			return -ENODATA;
		ret = qg_read16(qg, QG_S2_NORMAL_AVG_I, &raw);
		if (ret)
			return ret;
		val->intval = qg_raw_to_ua(qg, (s16)raw);
		return 0;
	}

	default:
		return -EINVAL;
	}
}

static enum power_supply_property qg_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc qg_psy_desc = {
	.name = "qcom-qg",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qg_properties,
	.num_properties = ARRAY_SIZE(qg_properties),
	.get_property = qg_get_property,
};

static int qg_get_optional_irq(struct qcom_qg *qg, struct platform_device *pdev,
			       const char *name, irq_handler_t handler)
{
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(qg->dev, irq, NULL, handler,
					IRQF_ONESHOT, name, qg);
	if (ret)
		return dev_err_probe(qg->dev, ret,
				     "Failed to request %s IRQ", name);

	return 0;
}

static void qg_batt_info_cleanup(void *data)
{
	struct qcom_qg *qg = data;

	power_supply_put_battery_info(qg->psy, qg->batt_info);
}

static int qcom_qg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_qg *qg;
	struct power_supply_config psy_cfg = {};
	unsigned int perph_type;
	int ret;

	qg = devm_kzalloc(dev, sizeof(*qg), GFP_KERNEL);
	if (!qg)
		return -ENOMEM;

	qg->dev = dev;
	mutex_init(&qg->lock);
	mutex_init(&qg->gauge_lock);

	qg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!qg->regmap)
		return dev_err_probe(dev, -ENODEV,
				     "Failed to get parent regmap");

	ret = device_property_read_u32(dev, "reg", &qg->base);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read reg property");

	ret = regmap_read(qg->regmap, qg->base + QG_PERPH_TYPE, &perph_type);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read peripheral type");

	if (perph_type != QG_PERPH_TYPE_VALUE)
		return dev_err_probe(dev, -ENODEV,
				     "Unexpected peripheral type: 0x%02x",
				     perph_type);

	ret = regmap_read(qg->regmap, qg->base + QG_PERPH_SUBTYPE, &perph_type);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read peripheral subtype\n");
	qg->ibat_na_lsb = perph_type == QG_PERPH_SUBTYPE_IBAT_5A ?
			  152588 : 305176;
	dev_info(dev, "current ADC subtype %u\n", perph_type);

	ret = qg_read_battery_present(qg, &qg->batt_present);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read battery presence");

	ret = qg_read_ocv(qg, QG_S7_PON_OCV_V, &qg->ocv_uv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read PON OCV");

	qg->ocv_time = ktime_get_seconds();

	ret = qg_read_vbat(qg, &qg->vbat_uv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read battery voltage");

	qg->batt_therm = devm_iio_channel_get(dev, "batt-therm");
	if (IS_ERR(qg->batt_therm)) {
		ret = PTR_ERR(qg->batt_therm);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_dbg(dev, "No batt-therm IIO channel: %d\n", ret);
		qg->batt_therm = NULL;
	}

	qg->sdam = devm_nvmem_device_get(dev, NULL);
	if (IS_ERR(qg->sdam)) {
		ret = PTR_ERR(qg->sdam);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_dbg(dev, "No SDAM nvmem device: %d\n", ret);
		qg->sdam = NULL;
	}

	psy_cfg.drv_data = qg;
	psy_cfg.fwnode = dev_fwnode(dev);

	qg->psy = devm_power_supply_register(dev, &qg_psy_desc, &psy_cfg);
	if (IS_ERR(qg->psy))
		return dev_err_probe(dev, PTR_ERR(qg->psy),
				     "Failed to register power supply");

	ret = power_supply_get_battery_info(qg->psy, &qg->batt_info);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get battery info");

	ret = devm_add_action_or_reset(dev, qg_batt_info_cleanup, qg);
	if (ret)
		return ret;

	ret = qg_gauge_init(qg);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to start the gauge\n");

	ret = devm_delayed_work_autocancel(dev, &qg->gauge_work, qg_gauge_work);
	if (ret)
		return ret;

	ret = qg_get_optional_irq(qg, pdev, "fifo-done", qg_fifo_done_irq);
	if (ret && ret != -ENXIO)
		return ret;

	ret = qg_get_optional_irq(qg, pdev, "good-ocv", qg_good_ocv_irq);
	if (ret && ret != -ENXIO)
		return ret;

	ret = qg_get_optional_irq(qg, pdev, "batt-missing",
				  qg_batt_missing_irq);
	if (ret && ret != -ENXIO)
		return ret;

	platform_set_drvdata(pdev, qg);
	queue_delayed_work(system_freezable_wq, &qg->gauge_work, HZ);

	dev_dbg(dev, "QG: batt=%s OCV=%u uV VBAT=%u uV\n",
		qg->batt_present ? "present" : "absent",
		qg->ocv_uv, qg->vbat_uv);

	return 0;
}

static int qcom_qg_suspend(struct device *dev)
{
	struct qcom_qg *qg = dev_get_drvdata(dev);

	/*
	 * The QG hardware FSM will automatically transition to sleep
	 * states (S3) and measure OCV. Nothing special is needed here
	 * beyond ensuring we pick up the new OCV on resume.
	 */
	dev_dbg(qg->dev, "Suspending, last OCV=%u uV\n", qg->ocv_uv);

	return 0;
}

static int qcom_qg_resume(struct device *dev)
{
	struct qcom_qg *qg = dev_get_drvdata(dev);

	/*
	 * After resume, the hardware may have measured a good OCV during
	 * the sleep state. Check for it and update our cached value.
	 * Also refresh the battery voltage.
	 */
	scoped_guard(mutex, &qg->lock)
		qg_update_ocv(qg);

	qg_read_vbat(qg, &qg->vbat_uv);

	scoped_guard(mutex, &qg->gauge_lock) {
		time64_t now = ktime_get_boottime_seconds();
		int cap = -1;

		if (now - qg->gauge_time >= QG_LONG_SLEEP_SECS &&
		    qg_ocv_valid(qg))
			cap = qg_ocv_to_cap(qg, qg->ocv_uv);
		if (cap >= 0)
			qg_gauge_set(&qg->gauge, cap);
		/* The averages do not cover the sleep */
		qg->gauge_time = now;
	}

	dev_dbg(qg->dev, "Resumed, OCV=%u uV VBAT=%u uV\n",
		qg->ocv_uv, qg->vbat_uv);

	power_supply_changed(qg->psy);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_qg_pm_ops,
				qcom_qg_suspend, qcom_qg_resume);

static const struct of_device_id qcom_qg_of_match[] = {
	{ .compatible = "qcom,pm6150-qg" },
	{ .compatible = "qcom,pmi632-qg" },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_qg_of_match);

static struct platform_driver qcom_qg_driver = {
	.driver = {
		.name = "qcom-qg",
		.of_match_table = qcom_qg_of_match,
		.pm = pm_sleep_ptr(&qcom_qg_pm_ops),
	},
	.probe = qcom_qg_probe,
};
module_platform_driver(qcom_qg_driver);

MODULE_DESCRIPTION("Qualcomm QGauge fuel gauge driver");
MODULE_AUTHOR("Marc Lainez <marc.lainez@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
