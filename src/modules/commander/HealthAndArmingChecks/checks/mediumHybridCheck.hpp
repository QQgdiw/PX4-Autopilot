// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "../Common.hpp"
#include <uORB/Subscription.hpp>
#include <uORB/topics/hybrid_vehicle_status.h>

class MediumHybridCheck : public HealthAndArmingCheckBase
{
public:
	void checkAndReport(const Context &context, Report &reporter) override;
private:
	uORB::Subscription _hybrid_status{ORB_ID(hybrid_vehicle_status)};
};
