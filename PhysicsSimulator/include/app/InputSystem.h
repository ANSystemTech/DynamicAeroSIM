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
#include <utility>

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

	Vec3 promptVector(const std::string& messageEnd);
	Quaternion promptOrientation();

	Planet promptCustomPlanet();

	std::pair<Planet, PhysicsObject> promptCustomInput();
	std::pair<Planet, PhysicsObject> prompUserInput();

public:

	std::pair<Planet, PhysicsObject> getInput()
	{
		return prompUserInput();
	}
};