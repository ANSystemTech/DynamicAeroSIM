#include "physics/PhysicsObject.h"
#include <cassert>
#include <algorithm>
#include <cmath>
#include <numbers>

Vec3 PhysicsObject::getForwardDirection() const noexcept
{
	return orientation.rotate(Vec3{ 0.0, 1.0, 0.0 });
}

double PhysicsObject::getEffectiveArea(const Vec3& airDirection) const noexcept
{
	if (isSphere || airDirection.equals(Vec3{}))
	{
		return baseArea;
	}

	Vec3 forwardWorld{ getForwardDirection() };
	return baseArea * std::max(0.05, std::abs(forwardWorld.dot(airDirection.normalised())));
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