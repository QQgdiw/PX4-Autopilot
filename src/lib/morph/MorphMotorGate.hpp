// SPDX-License-Identifier: BSD-3-Clause
#pragma once

namespace morph
{
// Grounded folded rotors need an accepted takeoff operation before even idling.
// Once airborne, cancellation, folding and touchdown must not cut propulsion.
class MotorGate
{
public:
	bool update(bool enabled, bool armed, bool landed, bool takeoff, bool arms_open)
	{
		if (!armed) {
			_airborne = false;

		} else if (!landed) {
			_airborne = true;
		}

		return !enabled || _airborne || takeoff || arms_open;
	}

private:
	bool _airborne{false};
};
}
