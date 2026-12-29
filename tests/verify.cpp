#include "math/Vec3.h"
#include "math/Quaternion.h"
#include "math/Mat3.h"
#include "physics/Planet.h"
#include "physics/PhysicsObject.h"
#include "physics/PhysicsWorld.h"
#include "math/Math.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>
#include <vector>
#include <cstdlib>

#define CHECK(cond) \
	do { \
		if (!(cond)) { \
			std::cerr << "[FAIL] " << #cond << " (" << __FILE__ << ":" << __LINE__ << ")\n"; \
			std::exit(1); \
		} \
	} while (false)

void testQuaternionAndMat3Consistency()
{
	Vec3 axis{ Vec3{ 1.0, 2.0, 3.0 }.normalised() };
	double angle{ std::numbers::pi / 3.0 };

	Quaternion q{ Quaternion::fromAxisAngle(axis, angle) };
	Mat3 R{ q.toMat3() };

	Vec3 v{ 4.0, -2.5, 1.5 };
	Vec3 rotatedByQuat{ q.rotate(v) };
	Vec3 rotatedByMat{ R * v };

	CHECK(Math::equal(rotatedByQuat.x, rotatedByMat.x, 1e-12));
	CHECK(Math::equal(rotatedByQuat.y, rotatedByMat.y, 1e-12));
	CHECK(Math::equal(rotatedByQuat.z, rotatedByMat.z, 1e-12));
	
	std::cout << "[PASS] Quaternion and Mat3 rotation equivalence\n";
}

void testVacuumEnergyConservation()
{
	constexpr double g0{ 9.80665 };
	constexpr double R_earth{ 6371000.0 };
	const std::vector<AtmosphericLayer> emptyLayers{};

	Planet vacuumEarth{ g0, R_earth, 287.05, 0.0, Vec3{}, 1.4, emptyLayers };
	PhysicsWorld world{ vacuumEarth };

	double mass{ 100.0 };
	double startAlt{ 50000.0 };
	Vec3 startPos{ 0.0, startAlt, 0.0 };
	Vec3 startVel{ 500.0, 200.0, -300.0 };

	PhysicsObject obj{ PhysicsObject::createSphere(mass, 0.5, startPos, startVel, Quaternion{}, Vec3{}) };
	world.addObject(obj);

	auto computeTotalEnergy = [&](const PhysicsObject& o) 
		{
			double vSq{ o.getVelocity().magnitudeSquared() };
			double h{ o.getPosition().y };
			double potential{ -(g0 * R_earth * R_earth) / (R_earth + h) };
			return mass * (0.5 * vSq + potential);
		};

	double initialEnergy{ computeTotalEnergy(world.getObjects()[0]) };

	double dt{ 0.01 };
	for (int i{ 0 }; i < 500; ++i)
	{
		world.step(dt);
	}

	double finalEnergy{ computeTotalEnergy(world.getObjects()[0]) };
	double relativeError{ std::abs((finalEnergy - initialEnergy) / initialEnergy) };

	CHECK(relativeError < 1e-9);
	std::cout << "[PASS] Vacuum mechanical energy conserved (rel error: " << relativeError << ")\n";
}


void testAnalyticalTerminalVelocity()
{
	constexpr double g{ 9.80665 };
	constexpr double temp{ 288.15 };
	constexpr double R_gas{ 1e12 };
	constexpr double targetRho{ 1.225 };
	constexpr double pressure{ targetRho * R_gas * temp };

	const std::vector<AtmosphericLayer> layers{ { 0.0, temp, 0.0, pressure } };
	Planet uniformPlanet{ g, 1e12, R_gas, 100000.0, Vec3{}, 1.4, layers };

	PhysicsWorld world{ uniformPlanet };

	double mass{ 10.0 };
	double radius{ 0.2 };
	PhysicsObject sphere{ PhysicsObject::createSphere(mass, radius, Vec3{ 0.0, 5000.0, 0.0 }, Vec3{}, Quaternion{}, Vec3{}) };
	world.addObject(sphere);

	double dt{ 0.01 };
	for (int i{ 0 }; i < 600; ++i)
	{
		world.step(dt);
	}

	const PhysicsObject& finalSphere{ world.getObjects()[0] };
	double simulatedSpeed{ finalSphere.getVelocity().magnitude() };

	double finalAlt{ finalSphere.getPosition().y };
	double localRho{ uniformPlanet.getAirDensity(finalAlt) };
	double speedOfSound{ uniformPlanet.getSpeedOfSound(finalAlt) };
	double cd{ finalSphere.getEffectiveDragCoefficient(simulatedSpeed / speedOfSound) };
	double area{ finalSphere.getBaseArea() };

	double analyticalTerminalVel{ std::sqrt((2.0 * mass * g) / (localRho * cd * area)) };
	double percentError{ std::abs(simulatedSpeed - analyticalTerminalVel) / analyticalTerminalVel };

	//std::cout << analyticalTerminalVel << ' ' << simulatedSpeed << ' ' << percentError;

	CHECK(percentError < 1e-4);

	std::cout << "[PASS] Analytical terminal velocity matched (" << simulatedSpeed << " m/s vs " << analyticalTerminalVel << " m/s)\n";
}



void testEarthSpeedOfSound()
{
	Planet earth{ Planet::createEarth() };
	double a0{ earth.getSpeedOfSound(0.0) };

	CHECK(Math::equal(a0, 340.294, 0.01));
	std::cout << "[PASS] Earth sea-level speed of sound (" << a0 << " m/s)\n";
}

int main()
{
	testQuaternionAndMat3Consistency();
	testVacuumEnergyConservation();
	testAnalyticalTerminalVelocity();
	testEarthSpeedOfSound();

	std::cout << "\nAll verification tests passed!\n";
	return 0;
}