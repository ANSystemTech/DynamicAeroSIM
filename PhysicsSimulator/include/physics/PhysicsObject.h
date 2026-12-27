#pragma once
#include "../math/Vec3.h"
#include <cassert>

struct State
{
	Vec3 position{};
	Vec3 velocity{};
	Vec3 orientation{};
	Vec3 angularVelocity{};
};

struct Derivative
{
	Vec3 dPosition{};
	Vec3 dVelocity{};
	Vec3 dOrientation{};
	Vec3 dAngularVelocity{};
};

class PhysicsObject
{
private:
	//linear state

	Vec3 position{};
	Vec3 velocity{};

	Vec3 acceleration{};

	double mass{ 1.0 };

	//angular state

	Vec3 orientation{ 0.0, 1.0, 0.0 };

	Vec3 angularVelocity{};

	double momentOfInertia{ 1.0 };

	double dragCoefficient{ 0.47 };
	double baseArea{ 1.0 };

	bool isSphere{};

public:

	PhysicsObject() noexcept =  default;

	PhysicsObject(double massT, double momentOfInertiaT, double dragCoefficientT, double baseAreaT, bool isSphereT) noexcept
		: mass{ massT }
		, momentOfInertia{ momentOfInertiaT }
		, dragCoefficient{ dragCoefficientT }
		, baseArea{ baseAreaT }
		, isSphere{ isSphereT }
	{
		assert(mass > 0.0 && momentOfInertia > 0.0);
	}

	PhysicsObject
	(
		const Vec3& positionT, const Vec3& velocityT, double massT, 
		const Vec3& orientationT, const Vec3& angularVelocityT, double momentOfInertiaT,
		double dragCoefficientT, double baseAreaT, bool isSphereT
	) noexcept
		: position{ positionT }
		, velocity{ velocityT }
		, mass{ massT }
		, orientation{ orientationT.normalised() }
		, angularVelocity{ angularVelocityT }
		, momentOfInertia{ momentOfInertiaT }
		, dragCoefficient{ dragCoefficientT }
		, baseArea{ baseAreaT }
		, isSphere{ isSphereT }
	{
		assert(mass > 0.0 && momentOfInertia > 0.0);
	}

	[[nodiscard]] const Vec3& getPosition() const noexcept { return position; }
	[[nodiscard]] const Vec3& getVelocity() const noexcept { return velocity; }
	[[nodiscard]] const Vec3& getOrientation() const noexcept { return orientation; }
	[[nodiscard]] const Vec3& getAngularVelocity() const noexcept { return angularVelocity; }
	[[nodiscard]] const Vec3& getAcceleration() const noexcept { return acceleration; }
	[[nodiscard]] double getMass() const noexcept { return mass; }
	[[nodiscard]] double getMomentOfInertia() const noexcept { return momentOfInertia; }
	[[nodiscard]] double getDragCoefficient() const noexcept { return dragCoefficient; }
	[[nodiscard]] double getBaseArea() const noexcept { return baseArea; }
	[[nodiscard]] bool getIsSphere() const noexcept { return isSphere; }

	void setPosition(const Vec3& newPosition) { position = newPosition; }
	void setVelocity(const Vec3& newVelocity) { velocity = newVelocity; }
	void setAcceleration(const Vec3& newAcceleration) { acceleration = newAcceleration; }
	
	[[nodiscard]] double getEffectiveArea(const Vec3& airDirection) const noexcept;
	void zeroOut() noexcept;

	[[nodiscard]] State getState() const noexcept;
	void applyState(const State& newState, const Vec3& finalAcceleration) noexcept;
};