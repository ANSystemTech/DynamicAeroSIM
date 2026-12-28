#include "physics/PhysicsWorld.h"
#include "math/Math.h"
#include <algorithm>
#include <cmath>

void PhysicsWorld::addObject(const PhysicsObject& object)
{
	objects.push_back(object);
}

Derivative PhysicsWorld::evaluate(const PhysicsObject& obj, const State& initialState, double stepDt, const Derivative& previous) const noexcept
{
	State s{ initialState };

	s.position += previous.dPosition * stepDt;
	s.velocity += previous.dVelocity * stepDt;
	s.orientation = (s.orientation + previous.dOrientation * stepDt).normalised();
	s.angularVelocity += previous.dAngularVelocity * stepDt;

	double h{ s.position.y };

	Vec3 totalForce{ planet.getGravity(h) * obj.getMass() };
	Vec3 totalTorque{};

	Vec3 forwardWorld{ s.orientation.rotate(Vec3{ 0.0, 1.0, 0.0 }) };

	Vec3 relativeVel{ s.velocity - planet.getWind(h) };

	double speedSq{ relativeVel.magnitudeSquared() };
	double rho{ planet.getAirDensity(h) };

	double speedOfSound{ planet.getSpeedOfSound(h) };
	double mach{ 0.0 };

	if (speedOfSound > 0.0)
	{
		mach = std::sqrt(speedSq) / speedOfSound;
	}

	double C_d{ obj.getEffectiveDragCoefficient(mach) };

	if (speedSq > 0.0)
	{
		double area{ obj.getBaseArea() * std::max(0.05, std::abs(forwardWorld.dot(relativeVel.normalised()))) };
		
		if (obj.getIsSphere())
		{
			area = obj.getBaseArea();
		}

		double dragMag{ 0.5 * rho * speedSq * C_d * area };
		Vec3 dragForce{ -relativeVel.normalised() * dragMag };
		totalForce += dragForce;

		Vec3 centerOfPressureOffset{};

		if (!obj.getIsSphere())
		{
			centerOfPressureOffset = forwardWorld * 0.05;
		}

		totalTorque += centerOfPressureOffset.cross(dragForce);
	}

	Vec3 dampingTorque{ -s.angularVelocity * (0.02 * rho) };
	totalTorque += dampingTorque;

	Mat3 R{ s.orientation.toMat3() };
	Mat3 Rt{ R.transposed() };

	Mat3 inertiaWorld{ R * obj.getInertiaBody() * Rt };
	Mat3 invInertiaWorld{ R * obj.getInverseInertiaBody() * Rt };

	Vec3 gyroscopicTorque{ s.angularVelocity.cross(inertiaWorld * s.angularVelocity) };

	Derivative output{};
	output.dPosition = s.velocity;
	output.dVelocity = totalForce / obj.getMass();
	output.dOrientation = s.orientation.derivative(s.angularVelocity);
	output.dAngularVelocity = invInertiaWorld * (totalTorque - gyroscopicTorque);

	return output;
}

void PhysicsWorld::step(double dt) noexcept
{
	for (PhysicsObject& obj : objects)
	{
		double h{ obj.getPosition().y };

		if (h <= 0.0 && obj.getVelocity().y <= 0.0)
		{
			obj.setPosition(Vec3{ obj.getPosition().x, 0.0, obj.getPosition().z });
			obj.zeroOut();
			
			continue;
		}

		State initial{ obj.getState() };

		Derivative k1{ evaluate(obj, initial, 0.0, Derivative{}) };
		Derivative k2{ evaluate(obj, initial, dt * 0.5, k1) };
		Derivative k3{ evaluate(obj, initial, dt * 0.5, k2) };
		Derivative k4{ evaluate(obj, initial, dt, k3) };

		Vec3 dPos{ (k1.dPosition + (2.0 * k2.dPosition) + (2.0 * k3.dPosition) + k4.dPosition) / 6.0 };
		Vec3 dVel{ (k1.dVelocity + (2.0 * k2.dVelocity) + (2.0 * k3.dVelocity) + k4.dVelocity) / 6.0 };
		Quaternion dOri{ (k1.dOrientation + (2.0 * k2.dOrientation) + (2.0 * k3.dOrientation) + k4.dOrientation) / 6.0 };
		Vec3 dAng{ (k1.dAngularVelocity + (2.0 * k2.dAngularVelocity) + (2.0 * k3.dAngularVelocity) + k4.dAngularVelocity) / 6.0 };

		State next{};

		next.position = initial.position + dPos * dt;
		next.velocity = initial.velocity + dVel * dt;
		next.orientation = (initial.orientation + dOri * dt).normalised();
		next.angularVelocity = initial.angularVelocity + dAng * dt;

		obj.applyState(next, dVel);
	}
}