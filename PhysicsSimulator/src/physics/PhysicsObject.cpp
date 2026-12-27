#include "../../include/physics/PhysicsObject.h"
#include <cassert>
#include <algorithm>
#include <cmath>

double PhysicsObject::getEffectiveArea(const Vec3& airDirection) const noexcept
{
	if (isSphere)
	{
		return baseArea;
	}

	if (airDirection.equals(Vec3{}))
	{
		return baseArea;
	}

	return baseArea * std::max(0.05, std::abs((orientation.dot(airDirection.normalised()))));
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