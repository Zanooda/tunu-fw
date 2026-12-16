// Closed-loop simulation of the FOC input current limit, old and new.
// cc -std=c99 -O2 -Wall -Wextra -Werror -I../../motor sim_foc_input_limit.c -lm -o sim && ./sim
//
// Models the parts of mcpwm_foc.c that decide the input current at full
// throttle: MTPA (IQ_MEASURED), field weakening with backoff, the input and
// motor current limits, the PI current controllers with voltage saturation and
// no decoupling, the mod_d/mod_q filters, and a dq motor with a sagging battery
// and vehicle mechanics. Motor and controller values are deep-blue's
// calibration; loop rate 15 kHz (f_zv 30 kHz, one sample per period).

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "foc_input_limit.h"

#define SQ(x) ((x) * (x))
#define SIGN(x) (((x) < 0.0f) ? -1.0f : 1.0f)

static const float R = 0.0207f, L = 44.6e-6f, DL = 14.04e-6f, LAMBDA = 0.015527f;
static const float KP = 0.0892f, KI = 41.4f;
static const float POLE_PAIRS = 24.0f, WHEEL_R = 0.208f, MASS = 140.0f;
static const float L_CURRENT_MAX = 210.0f, L_CURRENT_MIN = -90.0f, L_MAX_DUTY = 0.95f;
static const float FW_MAX = 50.0f, FW_DUTY_START = 0.9f, FW_RAMP = 0.2f, FW_Q_FACTOR = 0.02f, FW_BACKOFF = 2.0f;
static const float WATT_MAX = 7500.0f, V_OC = 58.2f, R_BATT = 0.0966f;
static const float DT = 1.0f / 15000.0f;

typedef struct {
	float id, iq, vd_int, vq_int, mod_d, mod_q, mod_d_f, mod_q_f, duty_f, i_fw;
	float id_f, iq_f, v_bus, i_bus, v_kmh, iq_target;
} sim_t;

typedef struct {
	const char *name;
	int new_limit;
	float in_max, in_min;
	float v0_kmh, t_end;
	float throttle_t0, throttle_ramp;   // full throttle starts at t0, ramps over this time (0 = step)
	float pre_rel;                      // throttle before t0
	int brake;                          // full brake instead of throttle
	int hold_speed;                     // constant speed (climb), otherwise free acceleration
} scen_t;

typedef struct {
	float peak, peak_80ms, peak_1s, steady, min, v_end, fw_max, ripple;
} result_t;

static float mtpa_id(float iq_ref) {
	return (LAMBDA - sqrtf(SQ(LAMBDA) + 8.0f * SQ(DL * iq_ref))) / (4.0f * DL);
}

static result_t run(const scen_t *sc) {
	sim_t s;
	memset(&s, 0, sizeof(s));
	s.v_bus = V_OC;
	s.v_kmh = sc->v0_kmh;
	const float ld = L - DL / 2.0f, lq = L + DL / 2.0f;
	result_t r = {0};
	r.min = 1e9f;
	// Moving averages over 80 ms and 1 s of the input current.
	static float hist[15000];
	int n80 = (int)(0.08f / DT), n1 = (int)(1.0f / DT);
	float sum80 = 0, sum1 = 0;
	int steps = (int)(sc->t_end / DT);
	float steady_sum = 0, steady_sq = 0;
	int steady_n = 0;

	for (int k = 0; k < steps; k++) {
		const float t = k * DT;
		const float w = s.v_kmh / 3.6f / WHEEL_R * POLE_PAIRS; // electrical rad/s

		// Throttle request as relative current, ramped like the ADC app.
		float rel = sc->pre_rel;
		if (t >= sc->throttle_t0) {
			float x = sc->throttle_ramp > 0.0f ? (t - sc->throttle_t0) / sc->throttle_ramp : 1.0f;
			rel = sc->pre_rel + (1.0f - sc->pre_rel) * fminf(x, 1.0f);
		}

		// Input limits as update_override_limits computes them.
		float lo_in_max = fminf(sc->in_max, WATT_MAX / s.v_bus);
		float lo_in_min = sc->in_min;

		float iq_set = sc->brake ? -rel * fabsf(L_CURRENT_MIN) : rel * L_CURRENT_MAX;

		// MTPA, IQ_MEASURED
		float iq_ref = fabsf(iq_set) < fabsf(s.iq_f) ? iq_set : s.iq_f;
		float id_set = mtpa_id(iq_ref);
		iq_set = SIGN(iq_set) * sqrtf(fmaxf(SQ(iq_set) - SQ(id_set), 0.0f));

		// Field weakening (foc_run_fw)
		float fw_now = 0.0f;
		if (s.duty_f > FW_DUTY_START * L_MAX_DUTY) {
			float i_fw_max = FW_MAX;
			float back = SIGN(w) * (s.iq - s.iq_target) / i_fw_max * FW_BACKOFF;
			back = fminf(fmaxf(back, 0.0f), 1.0f);
			i_fw_max *= 1.0f - back;
			fw_now = (s.duty_f - FW_DUTY_START * L_MAX_DUTY) / (L_MAX_DUTY - FW_DUTY_START * L_MAX_DUTY) * i_fw_max;
		}
		float step = DT / FW_RAMP * FW_MAX;
		if (s.i_fw < fw_now) s.i_fw = fminf(s.i_fw + step, fw_now);
		else s.i_fw = fmaxf(s.i_fw - step, fw_now);
		r.fw_max = fmaxf(r.fw_max, s.i_fw);

		id_set = fabsf(id_set) > s.i_fw ? id_set : -s.i_fw;
		iq_set -= SIGN(s.mod_q_f) * s.i_fw * FW_Q_FACTOR;

		// Input current limit
		if (sc->new_limit) {
			iq_set = foc_limit_iq_input_current(iq_set, id_set, s.mod_d_f, s.mod_q_f, lo_in_min, lo_in_max);
		} else if (s.mod_q_f > 0.001f) {
			iq_set = fminf(fmaxf(iq_set, lo_in_min / s.mod_q_f), lo_in_max / s.mod_q_f);
		} else if (s.mod_q_f < -0.001f) {
			iq_set = fminf(fmaxf(iq_set, lo_in_max / s.mod_q_f), lo_in_min / s.mod_q_f);
		}
		// Motor current limits
		iq_set = s.mod_q_f > 0.0f ? fminf(fmaxf(iq_set, L_CURRENT_MIN), L_CURRENT_MAX)
				: fminf(fmaxf(iq_set, -L_CURRENT_MAX), -L_CURRENT_MIN);
		float cmax = fmaxf(L_CURRENT_MAX, fabsf(L_CURRENT_MIN));
		id_set = fminf(fmaxf(id_set, -cmax), cmax);
		float iq_cap = sqrtf(SQ(cmax) - SQ(id_set));
		iq_set = fminf(fmaxf(iq_set, -iq_cap), iq_cap);
		s.iq_target = iq_set;

		// control_current: PI, no decoupling, voltage saturation
		float ed = id_set - s.id, eq = iq_set - s.iq;
		s.vd_int += ed * KI * DT;
		s.vq_int += eq * KI * DT;
		float vd = s.vd_int + ed * KP, vq = s.vq_int + eq * KP;
		float max_v = 0.57735f * L_MAX_DUTY * s.v_bus;
		float vd_lim = max_v * 0.98f;
		vd = fminf(fmaxf(vd, -vd_lim), vd_lim);
		s.vd_int = fminf(fmaxf(s.vd_int, -vd_lim), vd_lim);
		float max_vq = sqrtf(fmaxf(SQ(max_v) - SQ(vd), 0.0f));
		vq = fminf(fmaxf(vq, -max_vq), max_vq);
		s.vq_int = fminf(fmaxf(s.vq_int, -max_vq), max_vq);

		s.mod_d = vd * 1.5f / s.v_bus;
		s.mod_q = vq * 1.5f / s.v_bus;
		s.mod_q_f += 0.2f * (s.mod_q - s.mod_q_f);
		s.mod_d_f += 0.2f * (s.mod_d - s.mod_d_f);
		float duty = sqrtf(SQ(s.mod_d) + SQ(s.mod_q)) * 1.1547f;
		s.duty_f += 0.01f * (duty - s.duty_f);

		// Motor
		float did = (vd - R * s.id + w * lq * s.iq) / ld;
		float diq = (vq - R * s.iq - w * ld * s.id - w * LAMBDA) / lq;
		s.id += did * DT;
		s.iq += diq * DT;
		s.id_f += 0.1f * (s.id - s.id_f);
		s.iq_f += 0.1f * (s.iq - s.iq_f);

		// Input current and battery sag
		s.i_bus = s.mod_d * s.id + s.mod_q * s.iq;
		float v_target = V_OC - R_BATT * s.i_bus;
		s.v_bus += (v_target - s.v_bus) * 0.01f;

		// Vehicle
		if (!sc->hold_speed) {
			float torque = 1.5f * POLE_PAIRS * (LAMBDA * s.iq + (ld - lq) * s.id * s.iq);
			float v = s.v_kmh / 3.6f;
			float drag = 0.5f * 1.2f * 0.6f * v * v + 0.012f * MASS * 9.81f;
			v += (torque / WHEEL_R - drag) / MASS * DT;
			s.v_kmh = fmaxf(v, 0.0f) * 3.6f;
		}

		// Statistics after the throttle request starts
		hist[k % n1] = s.i_bus;
		sum1 += s.i_bus;
		if (k >= n1) sum1 -= hist[(k - n1) % n1];
		sum80 += s.i_bus;
		if (k >= n80) sum80 -= hist[(k - n80) % n1];
		if (t >= sc->throttle_t0) {
			r.peak = fmaxf(r.peak, s.i_bus);
			r.min = fminf(r.min, s.i_bus);
			if (k >= n80) r.peak_80ms = fmaxf(r.peak_80ms, sum80 / n80);
			if (k >= n1) r.peak_1s = fmaxf(r.peak_1s, sum1 / n1);
		}
		if (t > sc->t_end - 0.5f) {
			steady_sum += s.i_bus;
			steady_sq += SQ(s.i_bus);
			steady_n++;
		}
	}
	r.steady = steady_sum / steady_n;
	r.ripple = sqrtf(fmaxf(steady_sq / steady_n - SQ(r.steady), 0.0f));
	r.v_end = s.v_kmh;
	return r;
}

int main(void) {
	const scen_t base[] = {
		// name, new, in_max, in_min, v0, t_end, t0, ramp, pre, brake, hold
		{"climb 20 km/h, ramp 0.3 s", 0, 80, -10, 20, 3.0f, 0.5f, 0.3f, 0.0f, 0, 1},
		{"climb 30 km/h, ramp 0.3 s", 0, 80, -10, 30, 3.0f, 0.5f, 0.3f, 0.0f, 0, 1},
		{"climb 45 km/h (FW), ramp", 0, 80, -10, 45, 3.0f, 0.5f, 0.3f, 0.0f, 0, 1},
		{"climb 55 km/h (FW), ramp", 0, 80, -10, 55, 3.0f, 0.5f, 0.3f, 0.0f, 0, 1},
		{"30 km/h partial->full step", 0, 80, -10, 30, 2.0f, 0.5f, 0.0f, 0.18f, 0, 1},
		{"50 km/h partial->full step", 0, 80, -10, 50, 2.0f, 0.5f, 0.0f, 0.18f, 0, 1},
		{"accelerate 5 km/h, 25 s", 0, 80, -10, 5, 25.0f, 0.2f, 0.3f, 0.0f, 0, 0},
		{"brake 40 km/h, KERS -10 A", 0, 80, -10, 40, 2.0f, 0.5f, 0.1f, 0.0f, 1, 1},
	};
	const float limits[] = {75.0f, 80.0f, 120.0f};
	int failures = 0;

	printf("%-30s %5s  %-4s %7s %7s %7s %7s %6s %6s\n", "scenario", "limit", "fw", "peak", "80ms", "1s", "steady", "ripple", "fw_A");
	for (unsigned li = 0; li < sizeof(limits) / sizeof(limits[0]); li++) {
		for (unsigned i = 0; i < sizeof(base) / sizeof(base[0]); i++) {
			for (int nl = 0; nl <= 1; nl++) {
				scen_t sc = base[i];
				sc.new_limit = nl;
				sc.in_max = limits[li];
				result_t r = run(&sc);
				const float lim = sc.brake ? fabsf(sc.in_min) : fminf(sc.in_max, WATT_MAX / 45.0f);
				const float peak = sc.brake ? -r.min : r.peak;
				printf("%-30s %5.0f  %-4s %7.1f %7.1f %7.1f %7.1f %6.2f %6.1f%s\n", sc.name, sc.in_max, nl ? "new" : "old",
						(double)peak, (double)(sc.brake ? 0.0f : r.peak_80ms), (double)(sc.brake ? 0.0f : r.peak_1s),
						(double)r.steady, (double)r.ripple, (double)r.fw_max,
						sc.hold_speed ? "" : "  (free acceleration)");
				if (nl) {
					// New limit: 80 ms average within 1 % of the limit, steady state at most the limit.
					if (!sc.brake && (r.peak_80ms > lim * 1.01f || r.steady > lim + 0.3f)) {
						printf("  FAIL: exceeds %.1f A\n", (double)lim);
						failures++;
					}
					if (sc.brake && -r.min > lim * 1.05f) {
						printf("  FAIL: regen exceeds %.1f A\n", (double)lim);
						failures++;
					}
					if (r.ripple > 1.0f) {
						printf("  FAIL: steady-state ripple %.2f A\n", (double)r.ripple);
						failures++;
					}
				}
			}
		}
	}
	printf(failures ? "%d failure(s)\n" : "all passed\n", failures);
	return failures ? 1 : 0;
}
