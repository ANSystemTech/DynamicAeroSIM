#pragma once
#include "math/Vec3.h"
#include "math/Quaternion.h"

struct DataFrame
{
	double time{};

	Vec3 position{};

	Vec3 velocity{};

	double speed{};

	Vec3 acceleration{};

	double gForce{};

	Quaternion orientation{};
	Vec3 angularVelocity{};
	
	double angularSpeed{};

	double airDensity{};
	double temperature{};
	double pressure{};

	double mach{};
	double effectiveC_d{};

	double dt{};
};