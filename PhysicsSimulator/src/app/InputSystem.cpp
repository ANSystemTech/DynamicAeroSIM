#include "app/InputSystem.h"

Vec3 InputSystem::promptVector(const std::string& messageEnd)
{
	double x{}, y{}, z{};

	getInput(x, "Input initial X " + messageEnd, -10000.0, 10000000.0);
	getInput(y, "Input initial Y " + messageEnd, -10000.0, 10000000.0);
	getInput(z, "Input initial Z " + messageEnd, -10000.0, 10000000.0);

	return Vec3(x, y, z);
}

Quaternion InputSystem::promptOrientation()
{
	double pitchDeg{}, yawDeg{}, rollDeg{};

	getInput(pitchDeg, "Input initial pitch angle: ", -180.0, 180.0);
	getInput(yawDeg, "Input initial yaw angle: ", -180.0, 180.0);
	getInput(rollDeg, "Input initial roll angle: ", -180.0, 180.0);

	constexpr double degToRad{ std::numbers::pi / 180.0 };
	double pitchRad{ pitchDeg * degToRad };
	double yawRad{ yawDeg * degToRad };
	double rollRad{ rollDeg * degToRad };

	Quaternion qPitch{ Quaternion::fromAxisAngle(Vec3{ 0.0, 0.0, 1.0 }, pitchRad) };
	Quaternion qYaw{ Quaternion::fromAxisAngle(Vec3{ 0.0, 1.0, 0.0 }, yawRad) };
	Quaternion qRoll{ Quaternion::fromAxisAngle(Vec3{ 1.0, 0.0, 0.0 }, rollRad) };

	Quaternion orientation{ (qYaw * qRoll * qPitch).normalised() };

	return orientation;
}

Planet InputSystem::promptCustomPlanet()
{
	double surfaceGravity{};
	double radius{};
	double gasConstant{};
	double maxAtmosphericAltitude{};
	double adiabaticIndex{};

	int layersAmount{};

	std::vector<AtmosphericLayer> layers{};

	getInput(surfaceGravity, "Input planet gravity: ", 0.0, 250.0);
	getInput(radius, "Input planet radius: ", 1000.0, 699110000.0);
	getInput(gasConstant, "Input specific gas constant: ", 0.1, 10000.0);
	getInput(maxAtmosphericAltitude, "Input maximum atmospheric altitude: ", 0.0, 1000000.0);
	getInput(adiabaticIndex, "Input adiabatic index: ", 0.01, 10000.0);

	Vec3 wind{ promptVector("wind: ") };

	getInput(layersAmount, "Input amount of atmospheric layers: ", 1, 20);

	for (int i{ 1 }; i <= layersAmount; ++i)
	{
		double baseAltitude{};
		double baseTemperature{};
		double lapseRate{};
		double basePressure{};

		double prevMinAlt{ 0.0 };

		if (i != 1)
		{
			prevMinAlt = layers[i - 2].baseAltitude;
		}

		getInput(baseAltitude, std::string("Input starting altitude of layer ") + std::to_string(i) + " : ", prevMinAlt, 2500000.0);
		getInput(baseTemperature, std::string("Input temperature of layer ") + std::to_string(i) + " : ", 0.1, 25000.0);
		getInput(lapseRate, std::string("Input lapse rate of layer ") + std::to_string(i) + " : ", -25000.0, 25000.0);
		getInput(basePressure, std::string("Input pressure of layer ") + std::to_string(i) + " : ", 0.0, 2500000.0);

		layers.push_back({ baseAltitude, baseTemperature, lapseRate, basePressure });
	}

	return Planet{ surfaceGravity, radius, gasConstant, maxAtmosphericAltitude, wind, adiabaticIndex, layers };
}

std::pair<Planet, PhysicsObject> InputSystem::promptCustomInput()
{
	Planet planet{ Planet::createEarth() };
	PhysicsObject object{};

	int userChoice{};

	getInput(userChoice, "Select a preset 1. Earth 2. Mars 3. Custom : ", 1, 3);

	if (userChoice == 1)
	{
		Vec3 wind{ promptVector("wind: ") };

		planet = Planet::createEarth(wind);
	}
	else if (userChoice == 2)
	{
		Vec3 wind{ promptVector("wind: ") };

		planet = Planet::createMars(wind);
	}
	else
	{
		planet = promptCustomPlanet();
	}

	int shapeChoice{};
	std::string message{ "Select an object  1. Solid sphere  2. Flat plane  3. Solid cylinder  4. Cube  5. Cylinder with cone  6. custom: " };
	getInput(shapeChoice, message, 1, 6);

	Vec3 position{ promptVector("position: ") };

	Vec3 velocity{ promptVector("velocity: ") };

	Quaternion orientation{ promptOrientation() };

	Vec3 angularVelocity{ 0.0, 0.0, 0.0 };

	double mass{};
	getInput(mass, "Input mass: ", 0.01, 10000000.0);

	if (shapeChoice == 1)
	{
		double radius{};
		
		getInput(radius, "Input radius: ", 0.001, 100000.0);

		object = PhysicsObject::createSphere(mass, radius, position, velocity, orientation, angularVelocity);
	}
	else if (shapeChoice == 2)
	{
		double sideLength{};

		getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

		object = PhysicsObject::createFlatPlane(mass, sideLength, position, velocity, orientation, angularVelocity);
	}
	else if (shapeChoice == 3)
	{
		double radius{};
		double height{};

		getInput(radius, "Input radius: ", 0.001, 100000.0);
		getInput(height, "Input height of cylinder: ", 0.001, 100000.0);

		object = PhysicsObject::createCylinder(mass, radius, height, position, velocity, orientation, angularVelocity);
	}
	else if (shapeChoice == 4)
	{
		double sideLength{};

		getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

		object = PhysicsObject::createCube(mass, sideLength, position, velocity, orientation, angularVelocity);
	}
	else if (shapeChoice == 5)
	{
		double radius{};
		double cylHeight{};
		double coneHeight{};

		getInput(radius, "Input radius: ", 0.001, 100000.0);
		getInput(cylHeight, "Input height of cylinder: ", 0.001, 100000.0);
		getInput(coneHeight, "Input height of cone: ", 0.001, 100000.0);

		object = PhysicsObject::createCylinderWithCone(mass, radius, cylHeight, coneHeight, position, velocity, orientation, angularVelocity);
	}
	else
	{
		double dragCoefficient{};
		double baseArea{};

		double Ixx{};
		double Iyy{};
		double Izz{};

		double waveDragBoost{};
		double hyperSonicBoost{};
		double liftCoefficient{};

		double sideArea{};

		getInput(Ixx, "Input moment of inertia around X axis: ", 0.001, 100000000.0);
		getInput(Iyy, "Input moment of inertia around Y axis: ", 0.001, 100000000.0);
		getInput(Izz, "Input moment of inertia around Z axis: ", 0.001, 100000000.0);
		getInput(dragCoefficient, "Input drag coefficient: ", 0.000001, 10000.0);
		getInput(baseArea, "Input base area facing the airflow: ", 0.001, 10000.0);
		getInput(waveDragBoost, "Input wave drag boost: ", 0.0, 1000.0);
		getInput(hyperSonicBoost, "Input hypersonic drag boost: ", 0.0, 1000.0);
		getInput(liftCoefficient, "Input lift coefficient: ", 0.0, 50.0);
		getInput(sideArea, "Input side area: ", 0.0001, 1000000.0);

		object = PhysicsObject{ position, velocity, mass, orientation, angularVelocity, Mat3::diagonal(Ixx, Iyy, Izz), dragCoefficient, baseArea, false, waveDragBoost, hyperSonicBoost, liftCoefficient, sideArea };

	}

	return { planet, object };
}

std::pair<Planet, PhysicsObject> InputSystem::prompUserInput()
{
	Planet planet{ Planet::createEarth() };
	PhysicsObject object{};

	int choice{};
	getInput(choice, "Input simulation  1. Tungsten rod from Mach 10  2. Mars Rentry  3. Flat Plane  4. Sphere high altitude drop  5. Custom: ", 1, 5);

	if (choice == 1)
	{
		planet = Planet::createEarth(Vec3{ 7.0, 0.0, -3.0 });

		Vec3 position{ 0.0, 42000.0, 0.0 };
		Vec3 velocity{ 3430.0, 0.0, 0.0 };

		constexpr double degToRad{ std::numbers::pi / 180.0 };
		double pitchRad{ -90.0 * degToRad };
		double yawRad{ 0.0 };
		double rollRad{ 0.0 };

		Quaternion qPitch{ Quaternion::fromAxisAngle(Vec3{ 0.0, 0.0, 1.0 }, pitchRad) };
		Quaternion qYaw{ Quaternion::fromAxisAngle(Vec3{ 0.0, 1.0, 0.0 }, yawRad) };
		Quaternion qRoll{ Quaternion::fromAxisAngle(Vec3{ 1.0, 0.0, 0.0 }, rollRad) };

		Quaternion orientation{ (qYaw * qRoll * qPitch).normalised() };

		Vec3 angularVel{ 15.0, 0.00, 0.0 };

		object = PhysicsObject::createCylinderWithCone(7756.0, 0.15, 5.6, 0.6, position, velocity, orientation, angularVel);
	}
	else if (choice == 2)
	{
		planet = Planet::createMars(Vec3{ 7.0, 0.0, -9.0 });

		Vec3 position{ 0.0, 60000.0, 0.0 };
		Vec3 velocity{ 1800.0, -900.0, 0.0 };

		constexpr double degToRad{ std::numbers::pi / 180.0 };
		double pitchRad{ -95.0 * degToRad };
		double yawRad{ 0.0 };
		double rollRad{ 0.0 };

		Quaternion qPitch{ Quaternion::fromAxisAngle(Vec3{ 0.0, 0.0, 1.0 }, pitchRad) };
		Quaternion qYaw{ Quaternion::fromAxisAngle(Vec3{ 0.0, 1.0, 0.0 }, yawRad) };
		Quaternion qRoll{ Quaternion::fromAxisAngle(Vec3{ 1.0, 0.0, 0.0 }, rollRad) };

		Quaternion orientation{ (qYaw * qRoll * qPitch).normalised() };

		Vec3 angularVel{ 2.0, 0.0, 0.0 };

		object = PhysicsObject::createCylinderWithCone(1200.0, 1.3, 0.8, 1.2, position, velocity, orientation, angularVel);
	}
	else if (choice == 3)
	{
		planet = Planet::createEarth(Vec3{ 25.0, 0.0, -17.0 });

		Vec3 position{ 0.0, 15000.0, 0.0 };
		Vec3 velocity{ 0.0, -50.0, 0.0 };

		constexpr double degToRad{ std::numbers::pi / 180.0 };
		double pitchRad{ 25.0 * degToRad };
		double yawRad{ 0.0 };
		double rollRad{ 15.0 * degToRad };

		Quaternion qPitch{ Quaternion::fromAxisAngle(Vec3{ 0.0, 0.0, 1.0 }, pitchRad) };
		Quaternion qYaw{ Quaternion::fromAxisAngle(Vec3{ 0.0, 1.0, 0.0 }, yawRad) };
		Quaternion qRoll{ Quaternion::fromAxisAngle(Vec3{ 1.0, 0.0, 0.0 }, rollRad) };

		Quaternion orientation{ (qYaw * qRoll * qPitch).normalised() };

		Vec3 angularVel{ 1.5, 4.0, -2.0 };

		object = PhysicsObject::createFlatPlane(15.0, 1.2, position, velocity, orientation, angularVel);
	}
	else if (choice == 4)
	{
		planet = Planet::createEarth(Vec3{ 0.0, 0.0, 0.0 });

		Vec3 position{ 0.0, 75000.0, 0.0 };
		Vec3 velocity{ 0.0, 0.0, 0.0 };

		Quaternion orientation{};

		Vec3 angularVel{ 0.0, 0.0, 0.0 };

		object = PhysicsObject::createSphere(50.0, 0.12, position, velocity, orientation, angularVel);
	}
	else
	{
		auto userInput{ promptCustomInput() };

		planet = userInput.first;
		object = userInput.second;
	}

	return { planet, object };
}