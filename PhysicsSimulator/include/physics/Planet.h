#pragma once
#include "math/Vec3.h"
#include <vector>

struct AtmosphericLayer
{
	double baseAltitude{};
	double baseTemperature{};
	double lapseRate{};
	double basePressure{};
};

class Planet
{
private:
	double surfaceGravity{ 9.80665 };
	double radius{ 6371000.0 };
	double gasConstant{ 287.05287 };
	double maxAtmosphericAltitude{ 86000.0 };
	double adiabaticIndex{ 1.4 };

	Vec3 baseWind{};

	std::vector<AtmosphericLayer> layers{};

	[[nodiscard]] const AtmosphericLayer& getLayerAt(double altitude) const noexcept;

public:

	Planet(double surfaceGravityT, double radiusT, double gasConstantT, double maxAltitudeT,
		const Vec3& baseWindT, double adiabaticIndexT, const std::vector<AtmosphericLayer>& layersT) noexcept
		: surfaceGravity{ surfaceGravityT }
		, radius{ radiusT }
		, gasConstant{ gasConstantT }
		, maxAtmosphericAltitude{ maxAltitudeT }
		, baseWind{ baseWindT }
		, adiabaticIndex{ adiabaticIndexT }
		, layers{ layersT }
	{ }

	[[nodiscard]] static Planet createEarth(const Vec3& surfaceWind = Vec3{ 5.0, 0.0, 0.0 }) noexcept;
	[[nodiscard]] static Planet createMars(const Vec3& surfaceWind = Vec3{ 5.0, 0.0, 0.0 }) noexcept;

	[[nodiscard]] Vec3 getGravity(double altitude) const noexcept;
	[[nodiscard]] double getTemperature(double altitude) const noexcept;
	[[nodiscard]] double getPressure(double altitude) const noexcept;
	[[nodiscard]] double getAirDensity(double altitude) const noexcept;
	[[nodiscard]] Vec3 getWind(double altitude) const noexcept;
	[[nodiscard]] double getSpeedOfSound(double altitude) const noexcept;
};