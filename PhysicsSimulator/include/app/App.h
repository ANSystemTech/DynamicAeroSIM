#pragma once
#include "physics/PhysicsWorld.h"
#include "math/Vec3.h"
#include "DataFrame.h"
#include "InputSystem.h"
#include <iostream>
#include <string>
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
			<< "acc_x,acc_y,acc_z,g_force,quat_w,quat_x,quat_y,quat_z,"
			<< "ang_vel_x,ang_vel_y,ang_vel_z,ang_speed,air_density,temp_k,pressure_pa,mach_m,effect_cd,dt\n";

		outFile << std::fixed << std::setprecision(6);

		for (const DataFrame& row : history)
		{
			outFile << row.time << ','
				<< row.position.x << ',' << row.position.y << ',' << row.position.z << ','
				<< row.velocity.x << ',' << row.velocity.y << ',' << row.velocity.z << ','
				<< row.speed << ','
				<< row.acceleration.x << ',' << row.acceleration.y << ',' << row.acceleration.z << ','
				<< row.gForce << ',' << row.orientation.w << ','
				<< row.orientation.x << ',' << row.orientation.y << ',' << row.orientation.z << ','
				<< row.angularVelocity.x << ',' << row.angularVelocity.y << ',' << row.angularVelocity.z << ','
				<< row.angularSpeed << ','
				<< row.airDensity << ','
				<< row.temperature << ','
				<< row.pressure << ',' << row.mach << ',' << row.effectiveC_d << ',' << row.dt << '\n';
		}

		outFile.close();

		std::cout << "Exported " << history.size() << " data points to " << std::filesystem::absolute(fileName).string() << '\n';
	}

	void recordData(const PhysicsObject& object, const PhysicsWorld& world, double realDt)
	{
		double h{ object.getPosition().y };

		double time{ timeElapsed };

		Vec3 position{ object.getPosition() };

		Vec3 velocity{ object.getVelocity() };

		double speed{ object.getVelocity().magnitude() };

		Vec3 acceleration{ object.getAcceleration() };

		double gForce{ (acceleration - world.getPlanet().getGravity(h)).magnitude() / 9.80665 };

		Quaternion orientation{ object.getOrientation() };
		Vec3 angularVelocity{ object.getAngularVelocity() };

		double angularSpeed{ object.getAngularVelocity().magnitude() };

		double airDensity{ world.getPlanet().getAirDensity(h) };
		double temperature{ world.getPlanet().getTemperature(h) };
		double pressure{ world.getPlanet().getPressure(h) };

		double speedOfSound{ world.getPlanet().getSpeedOfSound(h) };

		double airSpeed{ (velocity - world.getPlanet().getWind(h)).magnitude() };

		double mach{ 0.0 };

		if (speedOfSound > 0.0)
		{
			mach = airSpeed / speedOfSound;
		}

		double cd{ object.getEffectiveDragCoefficient(mach) };

		history.push_back({ time, position, velocity, speed, acceleration, gForce, orientation, angularVelocity,
			angularSpeed, airDensity, temperature, pressure, mach, cd, realDt });
	}

public:

	App() = default;

	void run()
	{
		InputSystem system{};

		PhysicsObject tempObject{};

		auto userInput{ system.getInput() };

		selection = userInput.first;

		tempObject = userInput.second;

		PhysicsWorld world{ selection };

		tempObject.setAcceleration(world.getPlanet().getGravity(tempObject.getPosition().y));

		world.addObject(tempObject);

		const PhysicsObject& object{ world.getObjects()[0] };

		recordData(object, world, dt);

		while (true)
		{
			if (object.getPosition().y <= 0.0 && object.getVelocity().y <= 0)
			{
				break;
			}

			if (printCounter >= printInterval)
			{
				double speedofSound{ world.getPlanet().getSpeedOfSound(object.getPosition().y) };

				double mach{0.0};

				if (speedofSound > 0.0)
				{
					mach = object.getVelocity().magnitude() / speedofSound;
				}

				std::cout << "Object at altitude " << object.getPosition().y <<
					"m flying at " << object.getVelocity().magnitude() << "ms (Mach " <<  mach 
					<< ") having flown for " << timeElapsed << " seconds\n";

				printCounter = 0.0;
			}

			

			if (object.getPosition().y <= 50.0)
			{
				dt = std::min(0.001, dt);
			}

			double realDt{ world.step(dt) };

			printCounter += realDt;
			recordCounter += realDt;
			timeElapsed += realDt;

			if (recordCounter >= recordInterval)
			{
				recordData(object, world, realDt);

				recordCounter = 0.0;
			}
		}

		world.step(dt);

		recordData(object, world, dt);

		DataFrame final{};

		for (std::size_t i{ history.size() - 1 }; i != 0; --i)
		{
			if (history[i].velocity.magnitude() != 0.0)
			{
				final = history[i];
				break;
			}
		}

		double speed{ final.velocity.magnitude() };
		double mass{ object.getMass() };

		double energy{ 0.5 * mass * (speed * speed) };

		std::cout << "Object landed at " << timeElapsed << " while moving at " << speed << " ms releasing " << energy << " joules of energy!";

		

		exportToCSV();
	}
};