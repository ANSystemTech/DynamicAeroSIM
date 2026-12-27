#pragma once
#include "../physics/Planet.h"
#include "../physics/PhysicsObject.h"
#include "../math/Vec3.h"
#include <vector>

class PhysicsWorld
{
private:
	Planet planet;

	std::vector<PhysicsObject> objects{};

	[[nodiscard]] Derivative evaluate(const PhysicsObject& obj, const State& initialState, double stepDt, const Derivative& previous) const noexcept;
public:

	explicit PhysicsWorld(const Planet& planetT) noexcept
		: planet{ planetT }
	{ }

	void addObject(const PhysicsObject& object);
	void step(double dt) noexcept;

	[[nodiscard]] const std::vector<PhysicsObject>& getObjects() const noexcept { return objects; }
	[[nodiscard]] const Planet& getPlanet() const noexcept { return planet; }
};