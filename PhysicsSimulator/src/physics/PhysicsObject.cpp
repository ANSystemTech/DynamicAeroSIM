#include "physics/PhysicsObject.h"
#include <cassert>
#include <algorithm>
#include <cmath>
#include <numbers>

Vec3 PhysicsObject::getForwardDirection() const noexcept
{
	return orientation.rotate(Vec3{ 0.0, 1.0, 0.0 });
}

double PhysicsObject::getEffectiveArea(const Vec3& airDirection, const Quaternion& currentOrientation) const noexcept
{
	if (isSphere || airDirection.equals(Vec3{}))
	{
		return baseArea;
	}

	Vec3 localWindDir{ currentOrientation.conjugate().rotate(airDirection.normalised()) };

	double axialExposure{ std::abs(localWindDir.y) };
	double sideExposure{ std::sqrt((localWindDir.x * localWindDir.x) + (localWindDir.z * localWindDir.z)) };

	return (baseArea * axialExposure) + (sideExposure * sideArea);
}


void PhysicsObject::zeroOut() noexcept
{
	velocity = Vec3{};
	angularVelocity = Vec3{};
	acceleration = Vec3{};
}

State PhysicsObject::getState() const noexcept
{
	return State{ position, velocity, orientation, angularVelocity };
}

void PhysicsObject::applyState(const State& newState, const Vec3& finalAcceleration) noexcept
{
	position = newState.position;
	velocity = newState.velocity;
	orientation = newState.orientation;
	angularVelocity = newState.angularVelocity;
	acceleration = finalAcceleration;
}	

double PhysicsObject::getEffectiveDragCoefficient(double mach) const noexcept
{
	double m{ std::max(0.0, mach) };

	double deltaPeak{ m - 1.15 };

	double wavebump{ waveDragBoost * std::exp(-(deltaPeak * deltaPeak) / 0.125) };
	double hypersonicStep{ hypersonicBoost / (1.0 + std::exp(-5.0 * (m - 1.0))) };

	return dragCoefficient * (1.0 + wavebump + hypersonicStep);
}

PhysicsObject PhysicsObject::createSphere
(
	double mass, double radius, const Vec3& pos,
	const Vec3& vel, const Quaternion& ori, const Vec3& angVel
) noexcept
{
	double I{ (2.0 / 5.0) * mass * (radius * radius) };

	Mat3 inertiaBody{ Mat3::diagonal(I, I, I) };
	double dragCoefficient{ 0.47 };
	double baseArea{ std::numbers::pi * (radius * radius) };
	double waveDragBoost{ 0.30 };
	double hypersonicBoost{ 0.95 };
	double liftCoefficient{ 0.0 };
	double sideArea{ std::numbers::pi * (radius * radius) };

	return PhysicsObject
	(
		pos, vel, mass, ori, angVel, inertiaBody, dragCoefficient, baseArea,
		true, waveDragBoost, hypersonicBoost, liftCoefficient, sideArea
	);
}

PhysicsObject PhysicsObject::createFlatPlane
(
	double mass, double sideLength, const Vec3& pos,
	const Vec3& vel, const Quaternion& ori, const Vec3& angVel
) noexcept
{
	double Iyy{ (1.0 / 6.0) * mass * (sideLength * sideLength) };
	double Ixx{ (1.0 / 12.0) * mass * (sideLength * sideLength) };
	double Izz{ (1.0 / 12.0) * mass * (sideLength * sideLength) };

	Mat3 inertiaBody{ Mat3::diagonal(Ixx, Iyy, Izz) };
	double dragCoefficient{ 1.28 };
	double baseArea{ (sideLength * sideLength) };
	double waveDragBoost{ 0.15 };
	double hypersonicBoost{ 0.40 };
	double liftCoefficient{ 1.15 };
	double sideArea{ sideLength * 0.05 };

	return PhysicsObject
	(
		pos, vel, mass, ori, angVel, inertiaBody, dragCoefficient, baseArea,
		false, waveDragBoost, hypersonicBoost, liftCoefficient, sideArea
	);
}

PhysicsObject PhysicsObject::createCylinder
(
	double mass, double radius, double height, const Vec3& pos,
	const Vec3& vel, const Quaternion& ori, const Vec3& angVel
) noexcept
{
	double Iyy{ (1.0 / 2.0) * mass * (radius * radius) };
	double Ixx{ (1.0 / 12.0) * mass * (3 * (radius * radius) + (height * height)) };
	double Izz{ (1.0 / 12.0) * mass * (3 * (radius * radius) + (height * height)) };

	Mat3 inertiaBody{ Mat3::diagonal(Ixx, Iyy, Izz) };
	double dragCoefficient{ 0.82 };
	double baseArea{ std::numbers::pi * (radius * radius) };
	double waveDragBoost{ 0.25 };
	double hypersonicBoost{ 0.80 };
	double liftCoefficient{ 0.45 };
	double sideArea{ 2.0 * radius * height };

	return PhysicsObject
	(
		pos, vel, mass, ori, angVel, inertiaBody, dragCoefficient, baseArea,
		false, waveDragBoost, hypersonicBoost, liftCoefficient, sideArea
	);
}

PhysicsObject PhysicsObject::createCube
(
	double mass, double sideLength, const Vec3& pos,
	const Vec3& vel, const Quaternion& ori, const Vec3& angVel
) noexcept
{
	double I{ (1.0 / 6.0) * mass * (sideLength * sideLength) };

	Mat3 inertiaBody{ Mat3::diagonal(I, I, I) };
	double dragCoefficient{ 1.05 };
	double baseArea{ (sideLength * sideLength) };
	double waveDragBoost{ 0.20 };
	double hypersonicBoost{ 0.50 };
	double liftCoefficient{ 0.30 };
	double sideArea{ sideLength * sideLength };

	return PhysicsObject
	(
		pos, vel, mass, ori, angVel, inertiaBody, dragCoefficient, baseArea,
		false, waveDragBoost, hypersonicBoost, liftCoefficient, sideArea
	);
}

PhysicsObject PhysicsObject::createCylinderWithCone
(
	double mass, double radius, double height, double coneHeight, const Vec3& pos,
	const Vec3& vel, const Quaternion& ori, const Vec3& angVel
) noexcept
{
	double cylVolume{ std::numbers::pi * (radius * radius) * height };
	double coneVolume{ std::numbers::pi * (1.0 / 3.0) * (radius * radius) * coneHeight };
	double totalVolume{ cylVolume + coneVolume };

	double massOfCyl{ mass * (cylVolume / totalVolume) };
	double massOfCone{ mass - massOfCyl };


	double Iyy{ 0.5 * massOfCyl * (radius * radius) + (3.0 / 10.0) * massOfCone * (radius * radius) };
	double Ixx{};
	double Izz{};

	double cylCm{ height * 0.5 };
	double coneCm{ height + (coneHeight / 4.0) };

	double totalCm{ (massOfCyl * cylCm + massOfCone * coneCm) / (mass) };

	double Icyl{ (1.0 / 12.0) * massOfCyl * (3 * (radius * radius) + (height * height)) + massOfCyl * ((cylCm - totalCm) * (cylCm - totalCm)) };
	double Icone{ massOfCone * ((3.0 / 20.0) * (radius * radius) + (3.0 / 80.0) * (coneHeight * coneHeight)) + massOfCone * ((coneCm - totalCm) * (coneCm - totalCm)) };

	Ixx = Icyl + Icone;
	Izz = Icyl + Icone;

	Mat3 inertiaBody{ Mat3::diagonal(Ixx, Iyy, Izz) };
	double dragCoefficient{ 0.25 };
	double baseArea{ std::numbers::pi * radius * radius };
	double waveDragBoost{ 0.65 };
	double hypersonicBoost{ 1.10 };
	double liftCoefficient{ 0.65 };
	double sideArea{ (2.0 * radius * height) + (radius * coneHeight) };

	return PhysicsObject
	(
		pos, vel, mass, ori, angVel, inertiaBody, dragCoefficient, baseArea,
		false, waveDragBoost, hypersonicBoost, liftCoefficient, sideArea
	);
}