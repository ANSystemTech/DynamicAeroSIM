#pragma once
#include "math/Vec3.h"
#include "math/Quaternion.h"
#include "math/Mat3.h"
#include <cassert>

struct State
{
	Vec3 position{};
	Vec3 velocity{};
	Quaternion orientation{};
	Vec3 angularVelocity{};
};

struct Derivative
{
	Vec3 dPosition{};
	Vec3 dVelocity{};
	Quaternion dOrientation{ 0.0, 0.0, 0.0, 0.0 };
	Vec3 dAngularVelocity{};

	[[nodiscard]] constexpr friend Derivative operator+(const Derivative& a, const Derivative& b)
	{
		return
		{
			a.dPosition + b.dPosition,
			a.dVelocity + b.dVelocity,
			a.dOrientation + b.dOrientation,
			a.dAngularVelocity + b.dAngularVelocity
		};
	}

	[[nodiscard]] constexpr friend Derivative operator*(const Derivative& d, double scalar)
	{
		return
		{
			d.dPosition * scalar,
			d.dVelocity * scalar,
			d.dOrientation * scalar,
			d.dAngularVelocity * scalar
		};
	}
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

	Quaternion orientation{};

	Vec3 angularVelocity{};

	Mat3 inertiaBody{};
	Mat3 inverseInertiaBody{};

	double dragCoefficient{ 0.47 };
	double baseArea{ 1.0 };

	bool isSphere{};

	double waveDragBoost{};
	double hypersonicBoost{};

	double liftCoefficient{ 0.0 };

	double sideArea{ 1.0 };
public:

	PhysicsObject() noexcept =  default;

	PhysicsObject(double massT, const Mat3& inertiaBodyT, double dragCoefficientT, double baseAreaT,
		bool isSphereT, double waveDragBoostT, double hypersonicBoostT, double liftCoefficientT, double sideAreaT) noexcept
		: mass{ massT }
		, inertiaBody{ inertiaBodyT }
		, dragCoefficient{ dragCoefficientT }
		, baseArea{ baseAreaT }
		, isSphere{ isSphereT }
		, waveDragBoost{ waveDragBoostT }
		, hypersonicBoost{ hypersonicBoostT }
		, liftCoefficient{ liftCoefficientT }
		, sideArea{ sideAreaT }
	{
		assert(mass > 0.0);
		inverseInertiaBody = inertiaBody.inverseDiagonal();
	}

	PhysicsObject
	(
		const Vec3& positionT, const Vec3& velocityT, double massT, 
		const Quaternion& orientationT, const Vec3& angularVelocityT, const Mat3& inertiaBodyT,
		double dragCoefficientT, double baseAreaT, bool isSphereT, double waveDragBoostT, double hypersonicBoostT,
		double liftCoefficientT, double sideAreaT
	) noexcept
		: position{ positionT }
		, velocity{ velocityT }
		, mass{ massT }
		, orientation{ orientationT.normalised() }
		, angularVelocity{ angularVelocityT }
		, inertiaBody{ inertiaBodyT }
		, dragCoefficient{ dragCoefficientT }
		, baseArea{ baseAreaT }
		, isSphere{ isSphereT }
		, waveDragBoost{ waveDragBoostT }
		, hypersonicBoost{ hypersonicBoostT }
		, liftCoefficient{ liftCoefficientT }
		, sideArea{ sideAreaT }
	{
		assert(mass > 0.0);
		inverseInertiaBody = inertiaBody.inverseDiagonal();
	}

	[[nodiscard]] const Vec3& getPosition() const noexcept { return position; }
	[[nodiscard]] const Vec3& getVelocity() const noexcept { return velocity; }
	[[nodiscard]] const Quaternion& getOrientation() const noexcept { return orientation; }
	[[nodiscard]] const Vec3& getAngularVelocity() const noexcept { return angularVelocity; }
	[[nodiscard]] const Vec3& getAcceleration() const noexcept { return acceleration; }
	[[nodiscard]] const Mat3& getInertiaBody() const noexcept { return inertiaBody; }
	[[nodiscard]] const Mat3& getInverseInertiaBody() const noexcept { return inverseInertiaBody; }
	[[nodiscard]] double getMass() const noexcept { return mass; }
	[[nodiscard]] double getDragCoefficient() const noexcept { return dragCoefficient; }
	[[nodiscard]] double getBaseArea() const noexcept { return baseArea; }
	[[nodiscard]] bool getIsSphere() const noexcept { return isSphere; }
	[[nodiscard]] double getLiftCoefficient() const noexcept { return liftCoefficient; }

	void setPosition(const Vec3& newPosition) { position = newPosition; }
	void setVelocity(const Vec3& newVelocity) { velocity = newVelocity; }
	void setAcceleration(const Vec3& newAcceleration) { acceleration = newAcceleration; }
	
	[[nodiscard]] double getEffectiveArea(const Vec3& airDirection, const Quaternion& currentOrientation) const noexcept;
	[[nodiscard]] double getEffectiveDragCoefficient(double mach) const noexcept;
	void zeroOut() noexcept;
	[[nodiscard]] Vec3 getForwardDirection() const noexcept;
	[[nodiscard]] State getState() const noexcept;
	void applyState(const State& newState, const Vec3& finalAcceleration) noexcept;

	[[nodiscard]] PhysicsObject static createSphere
	(
		double mass, double radius, const Vec3& pos,
		const Vec3& vel, const Quaternion& ori, const Vec3& angVel
	) noexcept;

	[[nodiscard]] PhysicsObject static createFlatPlane
	(
		double mass, double sideLength, const Vec3& pos,
		const Vec3& vel, const Quaternion& ori, const Vec3& angVel
	) noexcept;

	[[nodiscard]] PhysicsObject static createCylinder
	(
		double mass, double radius, double height, const Vec3& pos,
		const Vec3& vel, const Quaternion& ori, const Vec3& angVel
	) noexcept;

	[[nodiscard]] PhysicsObject static createCube
	(
		double mass, double sideLength, const Vec3& pos,
		const Vec3& vel, const Quaternion& ori, const Vec3& angVel
	) noexcept;

	[[nodiscard]] PhysicsObject static createCylinderWithCone
	(
		double mass, double radius, double height, double coneHeight, const Vec3& pos,
		const Vec3& vel, const Quaternion& ori, const Vec3& angVel
	) noexcept;


};