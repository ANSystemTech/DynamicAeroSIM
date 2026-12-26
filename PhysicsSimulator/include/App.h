#pragma once
#include "PhysicsWorld.h"
#include "Vec3.h"
#include "DataFrame.h"
#include <iostream>
#include <string>
#include <stdexcept>
#include <type_traits>
#include <vector>
#include <numbers>
#include <fstream>
#include <iomanip>
#include <filesystem>

class App
{
private:
	double dt{ 0.001 };

	double printInterval{ 1.0 };
	double recordInterval{ 0.01 };

	double printCounter{ 0.000 };
	double recordCounter{ 0.000 };

	Planet selection{ Planet::createEarth() };

	std::vector<DataFrame> history{};

	double timeElapsed{};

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

		getInput(userChoice, "Select a preset 1. Earth 2. Custom : ", 1, 2);
		
		if (userChoice == 1)
		{
			double x{}, y{}, z{};

			getInput(x, "Input Wind Speed X velocity: ", -1000.0, 1000.0);
			getInput(y, "Input Wind Speed Y velocity: ", -1000.0, 1000.0);
			getInput(z, "Input Wind Speed Z velocity: ", -1000.0, 1000.0);

			Vec3 wind{ x, y, z };

			return Planet::createEarth(wind);
		}
		else
		{
			double surfaceGravity{};
			double radius{};
			double gasConstant{};
			double maxAtmosphericAltitude{};

			int layersAmount{};

			std::vector<AtmosphericLayer> layers{};

			getInput(surfaceGravity, "Input planet gravity: ", 0.0, 250.0);
			getInput(radius, "Input planet radius: ", 1000.0, 699110000.0);
			getInput(gasConstant, "Input specific gas constant: ", 0.1, 10000.0);
			getInput(maxAtmosphericAltitude, "Input maximum atmospheric altitude: ", 0.0, 1000000.0);

			double x{}, y{}, z{};

			getInput(x, "Input Wind Speed X velocity: ", -1000.0, 1000.0);
			getInput(y, "Input Wind Speed Y velocity: ", -1000.0, 1000.0);
			getInput(z, "Input Wind Speed Z velocity: ", -1000.0, 1000.0);

			Vec3 wind{ x, y, z };

			getInput(layersAmount, "Input amount of atmospheric layers: ", 0, 20);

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

			return Planet{ surfaceGravity, radius, gasConstant, maxAtmosphericAltitude, wind, layers };
		}
	}

	PhysicsObject getObject()
	{
		std::string message{ "Select an object  1. Solid sphere  2. Flat plane  3. Solid cylinder  4. Cube  5. Custom: " };
		int choice{};

		double mass{};
		double momentOfInertia{};
		double dragCoefficient{};
		double baseArea{};

		getInput(choice, message, 1, 5);

		if (choice == 1)
		{
			double massT{};
			double radius{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(radius, "Input radius: ", 0.001, 100000.0);

			mass = massT;
			momentOfInertia = (2.0 / 5.0) * massT * (radius * radius);
			dragCoefficient = 0.47;
			baseArea = std::numbers::pi * (radius * radius);
		}
		else if (choice == 2)
		{
			double massT{};
			double sideLength{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

			mass = massT;
			momentOfInertia = (1.0 / 12.0) * massT * (sideLength * sideLength);
			dragCoefficient = 1.28;
			baseArea = (sideLength * sideLength);
		}
		else if (choice == 3)
		{
			double massT{};
			double radius{};
			double height{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(radius, "Input radius: ", 0.001, 100000.0);
			getInput(height, "Input height of cylinder: ", 0.001, 100000.0);

			mass = massT;
			momentOfInertia = (1.0 / 12.0) * massT * (3 * (radius * radius) + (height * height));
			dragCoefficient = 0.82;
			baseArea = std::numbers::pi * (radius * radius);
		}
		else if (choice == 4)
		{
			double massT{};
			double sideLength{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(sideLength, "Input length of side: ", 0.001, 100000.0);

			mass = massT;
			momentOfInertia = (1.0 / 6.0) * massT * (sideLength * sideLength);
			dragCoefficient = 1.05;
			baseArea = (sideLength * sideLength);
		}
		else if (choice == 5)
		{
			double massT{};
			double momentOfInertiaT{};
			double dragCoefficientT{};
			double baseAreaT{};

			getInput(massT, "Input mass: ", 0.01, 10000000.0);
			getInput(momentOfInertiaT, "Input moment of inertia: ", 0.001, 100000000.0);
			getInput(dragCoefficientT, "Input drag coefficient: ", 0.000001, 10000.0);
			getInput(baseAreaT, "Input base area facing the airflow: ", 0.001, 10000.0);

			mass = massT;
			momentOfInertia = momentOfInertiaT;
			dragCoefficient = dragCoefficientT;
			baseArea = baseAreaT;
		}

		double altitude{};

		getInput(altitude, "Input starting altitude: ", 0.01, 1000000.0);

		Vec3 position{ 0.0, altitude, 0.0 };


		double vx{}, vy{}, vz{};

		getInput(vx, "Input initial X velocity: ", -10000.0, 10000.0);
		getInput(vy, "Input initial Y velocity: ", -10000.0, 10000.0);
		getInput(vz, "Input initial Z velocity: ", -10000.0, 10000.0);

		Vec3 velocity{ vx, vy, vz };

		Vec3 orientation{ 0.0, 1.0, 0.0 };

		Vec3 angularVelocity{ 0.0, 0.0, 0.0 };

		bool isSphere{ false };

		if (choice == 1)
		{
			isSphere = true;
		}

		return PhysicsObject(position, velocity, mass, orientation, angularVelocity, momentOfInertia, dragCoefficient, baseArea, isSphere);
	}

	void exportToCSV() const
	{
		if (history.empty())
		{
			std::cout << "No data to export!";
			return;
		}

		int fileIndex{ 1 };
		std::string fileName{};
		do
		{
			fileName = "sim_" + std::to_string(fileIndex) + ".csv";
			++fileIndex;

		} while (std::filesystem::exists(fileName));

		std::ofstream outFile{ fileName };
		if (!outFile.is_open())
		{
			std::cout << "Error: could not open!";
			return;
		}

		outFile << "time_s,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,speed_ms,"
			<< "acc_x,acc_y,acc_z,g_force,orient_x,orient_y,orient_z,"
			<< "ang_vel_x,ang_vel_y,ang_vel_z,ang_speed,air_density,temp_k,pressure_pa\n";

		outFile << std::fixed << std::setprecision(6);

		for (const DataFrame& row : history)
		{
			outFile << row.time << ','
				<< row.position.x << ',' << row.position.y << ',' << row.position.z << ','
				<< row.velocity.x << ',' << row.velocity.y << ',' << row.velocity.z << ','
				<< row.speed << ','
				<< row.acceleration.x << ',' << row.acceleration.y << ',' << row.acceleration.z << ','
				<< row.gForce << ','
				<< row.orientation.x << ',' << row.orientation.y << ',' << row.orientation.z << ','
				<< row.angularVelocity.x << ',' << row.angularVelocity.y << ',' << row.angularVelocity.z << ','
				<< row.angularSpeed << ','
				<< row.airDensity << ','
				<< row.temperature << ','
				<< row.pressure << '\n';
		}

		outFile.close();

		std::cout << "Exported " << history.size() << " data points to " << std::filesystem::absolute(fileName).string() << '\n';
	}

public:

	App() = default;

	void run()
	{
		PhysicsObject tempObject{};

		selection = getPlanetFromUser();

		tempObject = getObject();

		PhysicsWorld world{ selection };

		tempObject.setAcceleration(-world.getPlanet().getGravity(tempObject.getPosition().y));

		world.addObject(tempObject);

		const PhysicsObject& object{ world.getObjects()[0] };

		while (true)
		{
			if (object.getPosition().y <= 0.0 && object.getVelocity().y <= 0)
			{
				std::cout << "Object landed!\n";
				break;
			}

			if (printCounter >= printInterval)
			{
				std::cout << "Object at altitude " << object.getPosition().y << "m flying at " << object.getVelocity().magnitude() << "ms having flown for " << timeElapsed << " seconds\n";
				printCounter -= printInterval;
			}

			if (recordCounter >= recordInterval)
			{

				double time{timeElapsed};

				Vec3 position{ object.getPosition() };

				Vec3 velocity{ object.getVelocity() };

				double speed{ object.getVelocity().magnitude() };

				Vec3 acceleration{ object.getAcceleration() };

				double gForce{ (acceleration - world.getPlanet().getGravity(object.getPosition().y)).magnitude() / 9.80665 };

				Vec3 orientation{ object.getOrientation() };
				Vec3 angularVelocity{ object.getAngularVelocity() };

				double angularSpeed{ object.getAngularVelocity().magnitude() };

				double airDensity{ world.getPlanet().getAirDensity(object.getPosition().y) };
				double temperature{ world.getPlanet().getTemperature(object.getPosition().y) };
				double pressure{world.getPlanet().getPressure(object.getPosition().y) };

				history.push_back({ time, position, velocity, speed, acceleration, gForce, orientation, angularVelocity, angularSpeed, airDensity, temperature, pressure });

				recordCounter -= recordInterval;
			}

			printCounter += dt;
			recordCounter += dt;
			timeElapsed += dt;


			world.step(dt);
		}

		exportToCSV();
	}
};