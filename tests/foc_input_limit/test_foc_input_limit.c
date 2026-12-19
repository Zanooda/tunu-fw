// Host test for motor/foc_input_limit.h.
// cc -std=c99 -Wall -Wextra -Werror -I../../motor test_foc_input_limit.c -lm -o t && ./t

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "foc_input_limit.h"

static int failures = 0;

#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// The previous firmware limit, which ignores the d-axis term.
static float old_limit(float iq, float mod_q, float in_min, float in_max) {
	if (mod_q > 0.001f) {
		if (iq > in_max / mod_q) iq = in_max / mod_q;
		if (iq < in_min / mod_q) iq = in_min / mod_q;
	} else if (mod_q < -0.001f) {
		if (iq > in_min / mod_q) iq = in_min / mod_q;
		if (iq < in_max / mod_q) iq = in_max / mod_q;
	}
	return iq;
}

static float frand(float lo, float hi) {
	return lo + (hi - lo) * (float)rand() / (float)RAND_MAX;
}

// Steady-state motor voltages for the deep-blue 3 kW calibration, normalized
// like mcpwm_foc.c: mod = v * 1.5 / v_bus.
static void deep_blue_point(float id, float iq, float w, float v_bus, float *mod_d, float *mod_q) {
	const float r = 0.0207f, l = 44.6e-6f, dl = 14.04e-6f, lambda = 0.015527f;
	const float ld = l - dl / 2.0f, lq = l + dl / 2.0f;
	*mod_d = (r * id - w * lq * iq) * 1.5f / v_bus;
	*mod_q = (r * iq + w * ld * id + w * lambda) * 1.5f / v_bus;
}

int main(void) {
	// Without d-axis current the limit matches the previous behavior.
	srand(1);
	for (int i = 0; i < 100000; i++) {
		float iq = frand(-250.0f, 250.0f);
		float mod_q = frand(-1.0f, 1.0f);
		float mod_d = frand(-1.0f, 1.0f);
		float in_min = frand(-60.0f, 0.0f), in_max = frand(0.0f, 150.0f);
		float a = foc_limit_iq_input_current(iq, 0.0f, mod_d, mod_q, in_min, in_max);
		float b = old_limit(iq, mod_q, in_min, in_max);
		CHECK(fabsf(a - b) <= 1e-3f * fmaxf(1.0f, fabsf(b)), "id=0 mismatch iq=%f mod_q=%f: %f vs %f", iq, mod_q, a, b);
	}

	// Recorded deep-blue cutouts: 26-33 km/h at 50 V, MTPA id -17..-25 A, 80 A limit.
	// The old limit lets the estimated input current reach 84-86 A, the new one holds 80 A.
	const float points[][4] = {
		// w (rad/s), v_bus, id, iq request
		{1091.0f, 50.02f, -17.3f, 210.0f},
		{978.0f, 49.88f, -20.4f, 210.0f},
		{847.0f, 50.04f, -25.1f, 210.0f},
	};
	for (unsigned i = 0; i < sizeof(points) / sizeof(points[0]); i++) {
		const float w = points[i][0], v = points[i][1], id = points[i][2];
		// Fixed point: the limited iq changes the modulation, iterate as the control loop does.
		float iq_old = points[i][3], iq_new = points[i][3];
		for (int k = 0; k < 200; k++) {
			float md, mq;
			deep_blue_point(id, iq_old, w, v, &md, &mq);
			iq_old = 0.5f * iq_old + 0.5f * old_limit(points[i][3], mq, -10.0f, 80.0f);
			deep_blue_point(id, iq_new, w, v, &md, &mq);
			iq_new = 0.5f * iq_new + 0.5f * foc_limit_iq_input_current(points[i][3], id, md, mq, -10.0f, 80.0f);
		}
		float md, mq;
		deep_blue_point(id, iq_old, w, v, &md, &mq);
		const float bus_old = md * id + mq * iq_old;
		deep_blue_point(id, iq_new, w, v, &md, &mq);
		const float bus_new = md * id + mq * iq_new;
		printf("point %u: old %.1f A, new %.1f A\n", i, (double)bus_old, (double)bus_new);
		CHECK(bus_old > 83.0f, "old limit should overshoot, got %f", bus_old);
		CHECK(fabsf(bus_new - 80.0f) < 0.2f, "new limit should hold 80 A, got %f", bus_new);
	}

	// When the d-axis term alone exceeds the limit, iq goes to zero, not negative.
	CHECK(foc_limit_iq_input_current(100.0f, -60.0f, -0.5f, 0.6f, -10.0f, 20.0f) == 0.0f, "drive iq not held at 0");
	// Regen: positive d-axis losses allow slightly more braking iq, still within the regen limit.
	{
		float md = -0.2f, mq = 0.5f, id = -20.0f;
		float iq = foc_limit_iq_input_current(-300.0f, id, md, mq, -10.0f, 80.0f);
		CHECK(fabsf(md * id + mq * iq + 10.0f) < 1e-3f, "regen not at limit: %f", md * id + mq * iq);
	}
	// Reverse rotation (mod_q < 0) is limited symmetrically.
	{
		float md = 0.2f, mq = -0.5f, id = -20.0f;
		float iq = foc_limit_iq_input_current(-300.0f, id, md, mq, -10.0f, 80.0f);
		CHECK(fabsf(md * id + mq * iq - 80.0f) < 1e-3f, "reverse drive not at limit: %f", md * id + mq * iq);
		CHECK(iq < 0.0f, "reverse drive changed sign");
	}
	// Near zero modulation iq stays unlimited, as before.
	CHECK(foc_limit_iq_input_current(150.0f, -30.0f, 0.3f, 0.0005f, -10.0f, 80.0f) == 150.0f, "low modulation limited");

	if (failures) {
		printf("%d failure(s)\n", failures);
		return 1;
	}
	printf("all passed\n");
	return 0;
}
