/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ERHAI_BUCK_H
#define _ERHAI_BUCK_H

#include <linux/kernel.h>
#include <linux/jiffies.h>

/* Domestic project 24926 / 24924, oplus-chg-erhai-common.dtsi.
 * Port of oplus_chg_comm.c switch_ffc, ffc_start_work, check_ffc,
 * check_sw_full, check_hw_full and check_rechg (OnePlus cc463675855a).
 * Currents here use the power_supply convention: positive charges.
 */
/* oplus_chg_comm.c VBAT_COLD_WARM_COMP, used by check_allow_set_fv. */
#define ERHAI_BUCK_WARM_FV_MARGIN_MV 10

enum erhai_buck_phase {
	ERHAI_BUCK_OFF,
	ERHAI_BUCK_NORMAL,
	ERHAI_FFC_WAIT,
	ERHAI_FFC_FAST,
	ERHAI_FFC_IDLE,
	ERHAI_BUCK_FULL,
};

struct erhai_buck_sample {
	int mv, ma, temp, soc, cycles;
	bool qualified;
};

struct erhai_buck {
	enum erhai_buck_phase phase;
	bool ffc_used, disable, recharged, over_voltage;
	unsigned int step, voltage_count, current_count;
	unsigned int sw_count, hw_count, recharge_count, over_count;
	int temp_region, ffc_region, temp_boundary, temp_offset;
	int fv_mv, normal_fv_mv, cutoff_mv, cutoff_ma, fcc_ma, recharge_mv;
	int fv_decrement;
	unsigned long next_sample, wait_until;
	/* erhai_buck_stalled() */
	bool stall_timing, time_limited;
	unsigned int stall_retries, rearms;
	unsigned long stall_since, charge_since;
};

static inline int erhai_buck_age_mv(int cycles)
{
	/* dec-vol-cc-full-thr / dec-vol-fv-full-mv, including 1200 -> 40. */
	return cycles >= 800 ? 40 : cycles >= 400 ? 20 : 0;
}

static inline void erhai_buck_temperature(struct erhai_buck *b, int temp)
{
	static const int bounds[] = { -100, 0, 50, 120, 160, 350, 450, 530 };
	int region, boundary, previous_enum, next_enum;

	for (region = 0; region < ARRAY_SIZE(bounds); region++) {
		boundary = bounds[region];
		if (b->temp_offset && region == b->temp_boundary)
			boundary += b->temp_offset;
		if (temp < boundary)
			break;
	}
	if (region == b->temp_region)
		return;
	/* oplus_comm_temp_thr_update: only adjacent transitions get hysteresis. */
	b->temp_offset = 0;
	previous_enum = b->temp_region >= 2 ? b->temp_region + 1 : b->temp_region;
	next_enum = region >= 2 ? region + 1 : region;
	if (next_enum + 1 == previous_enum && region < 7 && b->temp_region < 8) {
		b->temp_boundary = region;
		b->temp_offset = 20;
	} else if (next_enum == previous_enum + 1 && region > 1) {
		b->temp_boundary = b->temp_region;
		b->temp_offset = -20;
	}
	b->temp_region = region;
	b->fv_decrement = 0;
}

static inline int erhai_ffc_region(int previous, int temp)
{
	static const int bounds[] = { 120, 210, 350, 440 };
	int i, bound;

	for (i = 0; i < ARRAY_SIZE(bounds); i++) {
		bound = bounds[i];
		if (i == previous - 1 && previous > 3)
			bound -= 20;
		else if (i == previous && previous < 3)
			bound += 20;
		if (temp < bound)
			break;
	}
	return i;
}

static inline void erhai_buck_normal_limits(struct erhai_buck *b,
					  const struct erhai_buck_sample *s)
{
	static const int fv[] = { 4490, 4490, 4490, 4490, 4490, 4490, 4470, 4130, 4130 };
	static const int sw[] = { 4440, 4440, 4440, 4440, 4440, 4440, 4420, 4080, 4080 };
	static const int recharge[] = { 0, 4190, 4290, 4390, 4390, 4390, 4370, 4030, 0 };
	int region = b->temp_region;
	int age = erhai_buck_age_mv(s->cycles);

	b->normal_fv_mv = s->qualified ? fv[region] - age : 3980;
	b->fv_mv = b->normal_fv_mv - b->fv_decrement;
	b->cutoff_mv = s->qualified ? sw[region] - age : 3930;
	b->cutoff_ma = 597;
	b->recharge_mv = s->qualified ? recharge[region] - age : 3680;
	b->fcc_ma = s->qualified ? 0 : 500; /* zero releases the FFC FCC vote */
	b->disable = region == 0 || region == 8 || b->over_voltage;
	/* check_allow_set_fv: warm battery above FV must not be charged
	 * against the old higher FV while the PMIC power path is retained.
	 */
	if (region >= 7 && s->mv > b->normal_fv_mv)
		b->disable = true;
}

static inline void erhai_buck_start(struct erhai_buck *b, unsigned long now)
{
	b->phase = ERHAI_BUCK_NORMAL;
	b->temp_region = -1;
	b->ffc_region = -1;
	b->recharged = false;
	b->next_sample = now;
	b->charge_since = now;
	b->time_limited = false;
}

static inline void erhai_buck_pump_done(struct erhai_buck *b, unsigned long now)
{
	/* FASTCHG_VOTER remains an output-disable vote until ffc_start_work. */
	b->phase = b->ffc_used ? ERHAI_BUCK_NORMAL : ERHAI_FFC_WAIT;
	b->ffc_used = true;
	b->recharged = false;
	b->disable = b->phase == ERHAI_FFC_WAIT;
	b->step = b->voltage_count = b->current_count = 0;
	b->sw_count = b->hw_count = b->recharge_count = 0;
	b->ffc_region = -1;
	b->wait_until = now + msecs_to_jiffies(15000);
	b->next_sample = now;
}

static inline void erhai_buck_update(struct erhai_buck *b,
				     const struct erhai_buck_sample *s,
				     unsigned long now)
{
	int hw_mv, over_mv;

	if (time_before(now, b->next_sample))
		return;
	b->next_sample = now + msecs_to_jiffies(4000); /* COUNT_TIMELIMIT */
	erhai_buck_temperature(b, s->temp);
	b->ffc_region = erhai_ffc_region(b->ffc_region, s->temp);
	/* common.dtsi vbatt-ov-thr-mv; check_vbatt_is_good has 200 mV recovery. */
	if (s->mv >= 4600)
		b->over_voltage = true;
	else if (s->mv < 4400)
		b->over_voltage = false;
	erhai_buck_normal_limits(b, s);
	if (b->phase == ERHAI_FFC_WAIT) {
		b->disable = true;
		if (time_before(now, b->wait_until)) {
			b->next_sample = min(b->next_sample, b->wait_until);
			return;
		}
		if (s->soc == 100 && s->mv >= 4485) {
			b->phase = ERHAI_BUCK_FULL; /* full_pre_ffc_judge */
		} else if (s->qualified && b->ffc_region >= 1 && b->ffc_region <= 3 &&
			   !b->over_voltage) {
			b->phase = ERHAI_FFC_FAST;
			b->disable = false;
		} else {
			b->phase = ERHAI_BUCK_NORMAL;
			erhai_buck_normal_limits(b, s);
		}
		goto limits;
	}
	if (b->phase == ERHAI_FFC_FAST) {
		if (!s->qualified || b->ffc_region < 1 || b->ffc_region > 3 ||
		    b->over_voltage) {
			b->phase = s->soc >= 100 ? ERHAI_BUCK_NORMAL : ERHAI_FFC_IDLE;
			if (s->soc >= 100)
				b->current_count = 0;
			goto limits;
		}
		/* The vendor accumulates voltage hits, but current hits are consecutive. */
		if (s->mv >= 4540 - erhai_buck_age_mv(s->cycles))
			b->voltage_count++;
		if (abs(s->ma) < (b->step ? 900 : 1300))
			b->current_count++;
		else
			b->current_count = 0;
		if (b->voltage_count >= 4 || b->current_count >= 2) {
			b->step++;
			b->voltage_count = b->current_count = 0;
			if (b->step >= 2)
				b->phase = s->soc >= 100 ? ERHAI_BUCK_NORMAL : ERHAI_FFC_IDLE;
		}
		goto limits;
	}
	if (b->phase == ERHAI_FFC_IDLE) {
		if (++b->current_count >= 12) {
			b->phase = ERHAI_BUCK_NORMAL;
			b->current_count = 0;
		}
		goto limits;
	}
	if (b->phase == ERHAI_BUCK_FULL) {
		if (!b->disable && s->mv <= b->recharge_mv)
			b->recharge_count++;
		else
			b->recharge_count = 0;
		if (b->recharge_count > 5) {
			b->phase = ERHAI_BUCK_NORMAL;
			b->sw_count = b->hw_count = b->recharge_count = 0;
			b->recharged = true;
			/* check_rechg restarts the charge timeout. */
			b->charge_since = now;
			b->time_limited = false;
		}
		goto limits;
	}
	if (b->disable)
		goto limits;
	hw_mv = b->normal_fv_mv + 18;
	b->hw_count = s->mv > hw_mv ? b->hw_count + 1 : 0;
	if (s->mv > b->cutoff_mv && s->ma <= b->cutoff_ma)
		b->sw_count++;
	else
		b->sw_count = 0;
	if (b->hw_count > 4 || b->sw_count > (s->ma > 0 ? 5 : 10)) {
		b->phase = ERHAI_BUCK_FULL;
		b->fv_decrement = 0;
	}
	/* check_fv_over: VFLOAT_OVER_NUM=2, reduce by sw-over-fv-dec-mv. */
	over_mv = s->qualified ? b->normal_fv_mv + 10 : 3990;
	b->over_count = s->mv > over_mv ? b->over_count + 1 : 0;
	if (b->over_count > 2 && b->phase != ERHAI_BUCK_FULL) {
		b->fv_decrement += 8;
		b->over_count = 0;
	}
limits:
	if (b->phase == ERHAI_BUCK_FULL)
		b->ffc_used = true;
	b->fv_mv = b->normal_fv_mv - b->fv_decrement;
	if (b->phase == ERHAI_FFC_FAST) {
		b->fv_mv = 4630;
		b->fcc_ma = b->step ? 1000 : 1500;
		b->cutoff_mv = 4540 - erhai_buck_age_mv(s->cycles);
		b->cutoff_ma = b->step ? 900 : 1300;
	} else if (b->phase == ERHAI_FFC_IDLE || b->phase == ERHAI_BUCK_FULL) {
		b->disable = true;
	}
}

/*
 * A charge the AP still wants can be ended by the charger firmware's own
 * charge timers: the ADSP battery manager's ChargeTimeoutTimer
 * (chg-done-timer-ms = 28080000, 7.8 h, in the signed adsp_dtb, with a
 * TDone state) and the PMIC fast-charge safety timer it programs
 * (PmSchgChgr_SetFastChargeSafetyTimerCfg).  On a USB 2.0 port charging
 * stopped 1.1 to 6.2 h into an AP boot: AP reboots do not restart these
 * timers, while a charge enable cycle restarted charging at once.  Neither
 * limit comes from this cell: a 2.5 W port needs more than a day to fill the
 * 12.1 Ah pack; the vendor AP charger bounds a charge by time itself, and
 * that bound is kept below (erhai_buck_charge_time()).
 *
 * The AP decides when charging ends, so the supervisor re-applies its
 * decision once the cell has taken no current for two charging heartbeats
 * (chg-heartbeat-timer-ms = 30000) while it enables charging below its full
 * threshold and inside the firmware JEITA hard window (0..55 C, regions
 * 2..7).  Nothing flows into the cell then, so a cycle costs nothing when
 * the system load merely uses the whole input; repeated cycles in one stall
 * back off up to 16 minutes.
 */
#define ERHAI_BUCK_STALL_MA		50
#define ERHAI_BUCK_STALL_MS		60000
#define ERHAI_BUCK_STALL_MAX_SHIFT	4

static inline bool erhai_buck_stalled(struct erhai_buck *b,
				      const struct erhai_buck_sample *s,
				      bool enabled, unsigned long now)
{
	unsigned int shift = min_t(unsigned int, b->stall_retries,
				   ERHAI_BUCK_STALL_MAX_SHIFT);

	if (!enabled || b->disable || b->time_limited ||
	    (b->phase != ERHAI_BUCK_NORMAL && b->phase != ERHAI_FFC_FAST) ||
	    b->temp_region < 2 || b->temp_region > 7 ||
	    s->mv >= b->cutoff_mv || s->ma > ERHAI_BUCK_STALL_MA) {
		b->stall_timing = false;
		b->stall_retries = 0;
		return false;
	}
	if (!b->stall_timing) {
		b->stall_timing = true;
		b->stall_since = now;
		return false;
	}
	if (time_before(now, b->stall_since + msecs_to_jiffies(ERHAI_BUCK_STALL_MS << shift)))
		return false;
	b->stall_timing = false;
	b->stall_retries++;
	b->rearms++;
	return true;
}

/*
 * The vendor AP charger's ceiling on one charge, enforced like the vendor's
 * charge_timeout_work: charging is disabled once it runs out, whatever the
 * source, until the cable is unplugged (oplus_chg_comm.c
 * MAH_TO_MAX_CHARGE_TIME: capacity / 250 * 3600 s with
 * oplus,batt_capacity_mah = <12140> from oplus-chg-qbg.dtsi, i.e. 48 h).
 * It runs from plug-in, is not checked while the battery is full and starts
 * over at each recharge, on jiffies like the vendor's delayed work.
 */
#define ERHAI_BUCK_CAPACITY_MAH		12140
#define ERHAI_BUCK_MAX_CHARGE_S		(ERHAI_BUCK_CAPACITY_MAH / 250 * 3600)

/* True once, when the vendor charge time runs out. */
static inline bool erhai_buck_charge_time(struct erhai_buck *b, unsigned long now)
{
	if (b->time_limited || b->phase == ERHAI_BUCK_OFF || b->phase == ERHAI_BUCK_FULL)
		return false;
	if (time_before(now, b->charge_since +
			msecs_to_jiffies(ERHAI_BUCK_MAX_CHARGE_S * 1000U)))
		return false;
	b->time_limited = true;
	return true;
}
#endif
