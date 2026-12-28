#pragma once
#include "math/Vec3.h"
#include "physics/PhysicsObject.h"
#include "physics/Planet.h"
#include "math/Quaternion.h"
#include "math/Mat3.h"
#include <string>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <iostream>
#include <vector>

class InputSystem
{
private:
	template <typename T>
	void getInput(T& value, const std::string& message, T minValidValue, T maxValidValue)
	{
		std::string input{};

		while (true)
		{
			std::cout << message;
			std::getline(std::cin, input);

			try
			{
				std::size_t pos{ 0 };

				if constexpr (std::is_same_v<T, int>)
				{
					value = std::stoi(input, &pos);
				}
				else if constexpr (std::is_same_v<T, long>)
				{
					value = std::stol(input, &pos);
				}
				else if constexpr (std::is_same_v<T, long long>)
				{
					value = std::stoll(input, &pos);
				}
				else if constexpr (std::is_same_v<T, double>)
				{
					value = std::stod(input, &pos);
				}

				if (pos != input.length())
				{
					throw std::invalid_argument("Invalid characters detected");
				}

				if (value < minValidValue || value > maxValidValue)
				{
					throw std::out_of_range("Choice out of range");
				}

				break;
			}
			catch (const std::invalid_argument&)
			{
				std::cout << "Invalid input.\n";
			}
			catch (const std::out_of_range&)
			{
				std::cout << "Invalid input.\n";
			}
		}
	}

	Planet getPlanetFromUser()
	{

		int userChoice{};

		getInput(userChoice, "Select a preset 1. Earth 2. Mars 3. Custom : ", 1, 3);

		if (userChoice == 1)
		{
			double x{}, y{}, z{};

			getInput(x, "Input Wind Speed X velocity: ", -1000.0, 1000.0);
			getInput(y, "Input Wind Speed Y velocity: ", -1000.0, 1000.0);
			getInput(z, "Input Wind Speed Z velocity: ", -1000.0, 1000.0);

			Vec3 wind{ x, y, z };

			return Planet::createEarth(wind);
		}
		else if (userChoice == 2)
		{
			double x{}, y{}, z{};

			getInput(x, "Input Wind Speed X velocity: ", -1000.0, 1000.0);
			getInput(y, "Input Wind Speed Y velocity: ", -1000.0, 1000.0);
			getInput(z, "Input Wind Speed Z velocity: ", -1000.0, 1000.0);

			Vec3 wind{ x, y, z };

			return Planet::createMars(wind);
		}
		else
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

			double x{}, y{}, z{};

			getInput(x, "Input Wind Speed X velocity: ", -1000.0, 1000.0);
			getInput(y, "Input Wind Speed Y velocity: ", -1000.0, 1000.0);
			getInput(z, "Input Wind Speed Z velocity: ", -1000.0, 1000.0);

			Vec3 wind{ x, y, z };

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
	}

	PhysicsObject getObject()
	{
		std::string message{ "Select an object  1. Solid sphere  2. Flat plane  3. Solid cylinder  4. Cube  5. Cylinder with cone  6. custom: " };
		int choice{};

		double mass{};
		Mat3 inertiaBody{};
		double dragCoefficient{};
		double baseArea{};

		double waveDragBoost{};
		double hypersonicBoost{};

		getInput(choice, message, 1, 6);

		if (choice == 1)
		{
			double massT{};
			double radius{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(radius, "Input radius: ", 0.001, 100000.0);

			double I{ (2.0 / 5.0) * massT * (radius * radius) };

			mass = massT;
			inertiaBody = Mat3::diagonal(I, I, I);
			dragCoefficient = 0.47;
			baseArea = std::numbers::pi * (radius * radius);
			waveDragBoost = 0.30;
			hypersonicBoost = 0.95;
		}
		else if (choice == 2)
		{
			double massT{};
			double sideLength{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

			double Iyy{ (1.0 / 6.0) * massT * (sideLength * sideLength) };
			double Ixx{ (1.0 / 12.0) * massT * (sideLength * sideLength) };
			double Izz{ (1.0 / 12.0) * massT * (sideLength * sideLength) };

			mass = massT;
			inertiaBody = Mat3::diagonal(Ixx, Iyy, Izz);
			dragCoefficient = 1.28;
			baseArea = (sideLength * sideLength);
			waveDragBoost = 0.15;
			hypersonicBoost = 0.40;
		}
		else if (choice == 3)
		{
			double massT{};
			double radius{};
			double height{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(radius, "Input radius: ", 0.001, 100000.0);
			getInput(height, "Input height of cylinder: ", 0.001, 100000.0);

			double Iyy{ (1.0 / 2.0) * massT * (radius * radius) };
			double Ixx{ (1.0 / 12.0) * massT * (3 * (radius * radius) + (height * height)) };
			double Izz{ (1.0 / 12.0) * massT * (3 * (radius * radius) + (height * height)) };

			mass = massT;
			inertiaBody = Mat3::diagonal(Ixx, Iyy, Izz);
			dragCoefficient = 0.82;
			baseArea = std::numbers::pi * (radius * radius);
			waveDragBoost = 0.25;
			hypersonicBoost = 0.80;
		}
		else if (choice == 4)
		{
			double massT{};
			double sideLength{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

			double I{ (1.0 / 6.0) * massT * (sideLength * sideLength) };

			mass = massT;
			inertiaBody = Mat3::diagonal(I, I, I);
			dragCoefficient = 1.05;
			baseArea = (sideLength * sideLength);
			waveDragBoost = 0.20;
			hypersonicBoost = 0.50;
		}
		else if (choice == 5)
		{
			double massT{};
			double radius{};
			double cylHeight{};
			double coneHeight{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(radius, "Input radius: ", 0.001, 100000.0);
			getInput(cylHeight, "Input height of cylinder: ", 0.001, 100000.0);
			getInput(coneHeight, "Input height of cone: ", 0.001, 100000.0);

			double cylVolume{ std::numbers::pi * (radius * radius) * cylHeight };
			double coneVolume{ std::numbers::pi * (1.0 / 3.0) * (radius * radius) * coneHeight };
			double totalVolume{ cylVolume + coneVolume };

			double massOfCyl{ massT * (cylVolume / totalVolume) };
			double massOfCone{ massT - massOfCyl };


			double Iyy{ 0.5 * massOfCyl * (radius * radius) + (3.0 / 10.0) * massOfCone * (radius * radius) };
			double Ixx{};
			double Izz{};

			double cylCm{ cylHeight * 0.5 };
			double coneCm{ cylHeight + (coneHeight / 4.0) };

			double totalCm{ (massOfCyl * cylCm + massOfCone * coneCm) / (massT) };

			double Icyl{ (1.0 / 12.0) * massOfCyl * (3 * (radius * radius) + (cylHeight * cylHeight)) + massOfCyl * ((cylCm - totalCm) * (cylCm - totalCm)) };
			double Icone{ massOfCone * ((3.0 / 20.0) * (radius * radius) + (3.0 / 80.0) * (coneHeight * coneHeight)) + massOfCone * ((coneCm - totalCm) * (coneCm - totalCm)) };

			Ixx = Icyl + Icone;
			Izz = Icyl + Icone;

			mass = massT;
			inertiaBody = Mat3::diagonal(Ixx, Iyy, Izz);
			dragCoefficient = 0.25;
			baseArea = std::numbers::pi * radius * radius;
			waveDragBoost = 0.65;
			hypersonicBoost = 1.10;
		}
		else
		{
			double massT{};
			double dragCoefficientT{};
			double baseAreaT{};

			double Ixx{};
			double Iyy{};
			double Izz{};

			double waveDragBoostT{};
			double hyperSonicBoostT{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(Ixx, "Input moment of inertia around X axis: ", 0.001, 100000000.0);
			getInput(Iyy, "Input moment of inertia around Y axis: ", 0.001, 100000000.0);
			getInput(Izz, "Input moment of inertia around Z axis: ", 0.001, 100000000.0);
			getInput(dragCoefficientT, "Input drag coefficient: ", 0.000001, 10000.0);
			getInput(baseAreaT, "Input base area facing the airflow: ", 0.001, 10000.0);
			getInput(waveDragBoostT, "Input wave drag boost: ", 0.0, 1000.0);
			getInput(hyperSonicBoostT, "Input hypersonic drag boost: ", 0.0, 1000.0);

			mass = massT;
			inertiaBody = Mat3::diagonal(Ixx, Iyy, Izz);
			dragCoefficient = dragCoefficientT;
			baseArea = baseAreaT;
			waveDragBoost = waveDragBoostT;
			hypersonicBoost = hyperSonicBoostT;
		}

		double altitude{};

		getInput(altitude, "Input starting altitude: ", 0.01, 1000000.0);

		Vec3 position{ 0.0, altitude, 0.0 };


		double vx{}, vy{}, vz{};

		getInput(vx, "Input initial X velocity: ", -10000.0, 10000.0);
		getInput(vy, "Input initial Y velocity: ", -10000.0, 10000.0);
		getInput(vz, "Input initial Z velocity: ", -10000.0, 10000.0);

		Vec3 velocity{ vx, vy, vz };

		Quaternion orientation{};

		Vec3 angularVelocity{ 0.0, 0.0, 0.0 };

		bool isSphere{ false };

		if (choice == 1)
		{
			isSphere = true;
		}

		return PhysicsObject(position, velocity, mass, orientation, angularVelocity, inertiaBody,
			dragCoefficient, baseArea, isSphere, waveDragBoost, hypersonicBoost);
	}
public:

	PhysicsObject getPhysicsObject()
	{
		return getObject();
	}

	Planet getPlanet()
	{
		return getPlanetFromUser();
	}
};