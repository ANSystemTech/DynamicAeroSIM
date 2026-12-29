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

	double area{ obj.getEffectiveArea(relativeVel, s.orientation) };

	if (speedSq > 0.0)
	{
		
		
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
			centerOfPressureOffset = -forwardWorld * 0.05;
		}

		totalTorque += centerOfPressureOffset.cross(dragForce);

		if (!obj.getIsSphere() && obj.getLiftCoefficient() > 0.0)
		{
			Vec3 velDir{ relativeVel.normalised() };
			Vec3 oncomingWindDir{ -velDir };

			double cosAlpha{ std::clamp(forwardWorld.dot(oncomingWindDir), -1.0, 1.0) };
			double alpha{ std::acos(cosAlpha) };

			Vec3 sideAxis{ velDir.cross(forwardWorld) };
			if (!sideAxis.equals(Vec3{}))
			{
				Vec3 liftDir{ sideAxis.normalised().cross(velDir).normalised() };
				double cl{ obj.getLiftCoefficient() * std::sin(2.0 * alpha) };
				double liftMag{ 0.5 * rho * speedSq * cl * obj.getBaseArea() };

				Vec3 liftForce{ liftDir * liftMag };
				totalForce += liftForce;
				totalTorque += centerOfPressureOffset.cross(liftForce);
			}
		}
	}

	double airspeed{ std::sqrt(speedSq) };
	Vec3 dampingTorque{ -s.angularVelocity * (5.0 * rho * airspeed * area) };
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

double PhysicsWorld::step(double& dt) noexcept
{
	constexpr double minDt{ 1e-6 };
	constexpr double maxDt{ 0.05 };
	constexpr double absTol{ 1e-6 };
	constexpr double relTol{ 1e-6 };

	for (PhysicsObject& obj : objects)
	{
		double h{ obj.getPosition().y };

		if (h <= 0.0 && obj.getVelocity().y <= 0.0)
		{
			obj.setPosition(Vec3{ obj.getPosition().x, 0.0, obj.getPosition().z });
			obj.zeroOut();
			
			continue;
		}

		while (true)
		{
			State initial{ obj.getState() };

			Derivative k1{ evaluate(obj, initial, 0.0, Derivative{}) };
			Derivative k2{ evaluate(obj, initial, dt, k1 * (1.0 / 5.0)) };
			Derivative k3{ evaluate(obj, initial, dt, k1 * (3.0 / 40.0) + k2 * (9.0 / 40.0)) };
			Derivative k4{ evaluate(obj, initial, dt, k1 * (44.0 / 45.0) + k2 * (-56.0 / 15.0)
				+ k3 * (32.0 / 9.0)) };
			Derivative k5{ evaluate(obj, initial, dt, k1 * (19372.0 / 6561.0) + k2 * (-25360.0 / 2187.0)
				+ k3 * (64448.0 / 6561.0) + k4 * (-212.0 / 729.0)) };
			Derivative k6{ evaluate(obj, initial, dt, k1 * (9017.0 / 3168.0) + k2 * (-355.0 / 33.0)
				+ k3 * (46732.0 / 5247.0) + k4 * (49.0 / 176.0) + k5 * (-5103.0 / 18656.0)) };


			Derivative d5{ k1 * (35.0 / 384.0) + k3 * (500.0 / 1113.0) + k4 * (125.0 / 192.0)
				+ k5 * (-2187.0 / 6784.0) + k6 * (11.0 / 84.0) };

			State next5{};

			next5.position = initial.position + d5.dPosition * dt;
			next5.velocity = initial.velocity + d5.dVelocity * dt;
			next5.orientation = (initial.orientation + d5.dOrientation * dt).normalised();
			next5.angularVelocity = initial.angularVelocity + d5.dAngularVelocity * dt;

			Derivative k7{ evaluate(obj, initial, dt, d5) };

			Derivative d4{ k1 * (5179.0 / 57600.0) + k3 * (7571.0 / 16695.0)
				+ k4 * (393.0 / 640.0) + k5 * (-92097.0 / 339200.0)
				+ k6 * (187.0 / 2100.0) + k7 * (1.0 / 40.0) };

			Vec3 errorPos{ (d5.dPosition - d4.dPosition) * dt };
			Vec3 errorVel{ (d5.dVelocity - d4.dVelocity) * dt };

			double scalePos{ absTol + relTol * std::max(initial.position.magnitude(), next5.position.magnitude()) };
			double scaleVel{ absTol + relTol * std::max(initial.velocity.magnitude(), next5.velocity.magnitude()) };

			double errRatio{ std::max((errorPos.magnitude() / scalePos), (errorVel.magnitude() / scaleVel)) };

			double factor{ 2.0 };

			if (errRatio > 0.0)
			{
				factor = std::clamp(0.9 * std::pow(errRatio, -0.2), 0.2, 2.5);
			}

			if (errRatio <= 1.0 || dt <= minDt)
			{
				double acceptedDt{ dt };
				dt = std::clamp(dt * factor, minDt, maxDt);
				obj.applyState(next5, d5.dVelocity);
				return acceptedDt;
			}
			else
			{
				dt = std::max(minDt, dt * factor);
			}
		}
	}

	return dt;
}