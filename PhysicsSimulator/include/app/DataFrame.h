#pragma once
#include "../math/Vec3.h"

struct DataFrame
{
	double time{};

	Vec3 position{};

	Vec3 velocity{};

	double speed{};

	Vec3 acceleration{};

	double gForce{};

	Vec3 orientation{};
	Vec3 angularVelocity{};
	
	double angularSpeed{};

	double airDensity{};
	double temperature{};
	double pressure{};
};