#include "../../include/physics/PhysicsWorld.h"
#include "../../include/math/Math.h"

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

	Vec3 relativeVel{ s.velocity - planet.getWind(h) };

	double speedSq{ relativeVel.magnitudeSquared() };
	double rho{ planet.getAirDensity(h) };

	if (speedSq > 0.0)
	{
		double area{ obj.getBaseArea() };
		if (!obj.getIsSphere() && !relativeVel.equals(Vec3{}))
		{
			area *= std::max(0.05, std::abs(s.orientation.dot(relativeVel.normalised())));
		}

		double dragMag{ 0.5 * rho * speedSq * obj.getDragCoefficient() * area };
		Vec3 dragForce{ -relativeVel.normalised() * dragMag };
		totalForce += dragForce;

		Vec3 centerOfPressureOffset{};

		if (!obj.getIsSphere())
		{
			centerOfPressureOffset = s.orientation * 0.05;
		}

		totalTorque += centerOfPressureOffset.cross(dragForce);
	}

	Vec3 dampingTorque{ -s.angularVelocity * (0.02 * rho) };
	totalTorque += dampingTorque;

	Derivative output{};
	output.dPosition = s.velocity;
	output.dVelocity = totalForce / obj.getMass();
	output.dOrientation = s.angularVelocity.cross(s.orientation);
	output.dAngularVelocity = totalTorque / obj.getMomentOfInertia();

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
		Vec3 dOri{ (k1.dOrientation + (2.0 * k2.dOrientation) + (2.0 * k3.dOrientation) + k4.dOrientation) / 6.0 };
		Vec3 dAng{ (k1.dAngularVelocity + (2.0 * k2.dAngularVelocity) + (2.0 * k3.dAngularVelocity) + k4.dAngularVelocity) / 6.0 };

		State next{};

		next.position = initial.position + dPos * dt;
		next.velocity = initial.velocity + dVel * dt;
		next.orientation = (initial.orientation + dOri * dt).normalised();
		next.angularVelocity = initial.angularVelocity + dAng * dt;

		obj.applyState(next, dVel);
	}
}