/*
	Copyright 2026 Teal Bauer

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	The VESC firmware is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with this program.  If not, see <http://www.gnu.org/licenses/>.
	*/

#ifndef MOTOR_FOC_INPUT_LIMIT_H_
#define MOTOR_FOC_INPUT_LIMIT_H_

#include <math.h>

/*
 * Limit iq so that the estimated input current mod_d * id + mod_q * iq stays
 * within [in_min, in_max].
 *
 * The d-axis term is what MTPA and field weakening add to the input current.
 * Limiting only mod_q * iq lets the battery current exceed the configured
 * limit by mod_d * id, several amps on a reluctance motor at full current.
 *
 * The d-axis term only reduces the authority of iq: when id alone already
 * exceeds a limit, iq is limited to zero instead of being driven to the
 * opposite sign. Below |mod_q| = 0.001 iq is left unlimited, as before.
 */
static inline float foc_limit_iq_input_current(float iq, float id, float mod_d, float mod_q,
		float in_min, float in_max) {
	if (fabsf(mod_q) <= 0.001f) {
		return iq;
	}

	const float id_part = mod_d * id;
	const float q_max = fmaxf(in_max - id_part, 0.0f);
	const float q_min = fminf(in_min - id_part, 0.0f);

	float lo = q_min / mod_q;
	float hi = q_max / mod_q;
	if (mod_q < 0.0f) {
		const float tmp = lo;
		lo = hi;
		hi = tmp;
	}

	if (iq > hi) {
		iq = hi;
	} else if (iq < lo) {
		iq = lo;
	}

	return iq;
}

#endif /* MOTOR_FOC_INPUT_LIMIT_H_ */
