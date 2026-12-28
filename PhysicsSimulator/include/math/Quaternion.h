#pragma once
#include "Math.h"
#include "Vec3.h"
#include "Mat3.h"
#include <cmath>
#include <cassert>
#include <ostream>

struct Quaternion
{
	double w{ 1.0 };
	double x{ 0.0 };
	double y{ 0.0 };
	double z{ 0.0 };

	constexpr Quaternion() noexcept = default;

	constexpr Quaternion(double wT, double xT, double yT, double zT) noexcept
		: w{ wT }
		, x{ xT }
		, y{ yT }
		, z{ zT }
	{ }

	[[nodiscard]] static Quaternion fromAxisAngle(const Vec3& axis, double angleRadians) noexcept
	{
		if (Math::equal(axis.magnitudeSquared(), 0.0))
		{
			return Quaternion(1.0, 0.0, 0.0, 0.0);
		}

		Vec3 unitAxis{ axis.normalised() };

		double halfAngle{angleRadians * 0.5};
		double s{ std::sin(halfAngle) };
		double c{ std::cos(halfAngle) };

		double w{ c };
		double x{ unitAxis.x * s };
		double y{ unitAxis.y * s };
		double z{ unitAxis.z * s };

		return Quaternion(w, x, y, z);
	}


	[[nodiscard]] constexpr friend Quaternion operator+(const Quaternion& q1, const Quaternion& q2) noexcept
	{
		return Quaternion(q1.w + q2.w, q1.x + q2.x, q1.y + q2.y, q1.z + q2.z);
	}

	[[nodiscard]] constexpr friend Quaternion operator-(const Quaternion& q1, const Quaternion& q2) noexcept
	{
		return Quaternion(q1.w - q2.w, q1.x - q2.x, q1.y - q2.y, q1.z - q2.z);
	}

	[[nodiscard]] constexpr friend Quaternion operator*(const Quaternion& other, double scalar) noexcept
	{
		return Quaternion(other.w * scalar, other.x * scalar, other.y * scalar, other.z * scalar);
	}

	[[nodiscard]] constexpr friend Quaternion operator*(double scalar, const Quaternion& other) noexcept
	{
		return Quaternion(other.w * scalar, other.x * scalar, other.y * scalar, other.z * scalar);
	}

	[[nodiscard]] constexpr friend Quaternion operator/(const Quaternion& other, double scalar) noexcept
	{
		assert(!Math::equal(scalar, 0.0));

		return Quaternion(other.w / scalar, other.x / scalar, other.y / scalar, other.z / scalar);
	}


	constexpr Quaternion& operator+=(const Quaternion& other) noexcept
	{
		w += other.w;
		x += other.x;
		y += other.y;
		z += other.z;
		return *this;
	}

	constexpr Quaternion& operator-=(const Quaternion& other) noexcept
	{
		w -= other.w;
		x -= other.x;
		y -= other.y;
		z -= other.z;
		return *this;
	}

	[[nodiscard]] constexpr friend Quaternion operator*(const Quaternion& q1, const Quaternion& q2) noexcept
	{
		double w{ (q1.w * q2.w) - (q1.x * q2.x) - (q1.y * q2.y) - (q1.z * q2.z) };
		double x{ (q1.w * q2.x) + (q1.x * q2.w) + (q1.y * q2.z) - (q1.z * q2.y) };
		double y{ (q1.w * q2.y) - (q1.x * q2.z) + (q1.y * q2.w) + (q1.z * q2.x) };
		double z{ (q1.w * q2.z) + (q1.x * q2.y) - (q1.y * q2.x) + (q1.z * q2.w) };

		return Quaternion(w, x, y, z);
	}

	

	[[nodiscard]] constexpr bool operator==(const Quaternion& other) const noexcept = default;


	[[nodiscard]] bool equals(const Quaternion& other, double epsilon = 1e-9) const noexcept
	{
		return (Math::equal(w, other.w, epsilon) && Math::equal(x, other.x, epsilon) && Math::equal(y, other.y, epsilon) && Math::equal(z, other.z, epsilon));
	}

	[[nodiscard]] constexpr double magnitudeSquared() const noexcept
	{
		return ((w * w) + (x * x) + (y * y) + (z * z));
	}

	[[nodiscard]] double magnitude() const noexcept
	{
		return std::sqrt(magnitudeSquared());
	}

	[[nodiscard]] Quaternion normalised() const noexcept
	{
		double mag{ magnitude() };

		if (Math::equal(mag, 0.0))
		{
			return { 1.0, 0.0, 0.0, 0.0 };
		}

		return Quaternion(w / mag, x / mag, y / mag, z / mag);
	}

	[[nodiscard]] constexpr Quaternion conjugate() const noexcept
	{
		return Quaternion(w, -x, -y, -z);
	}

	[[nodiscard]] constexpr Vec3 rotate(const Vec3& v) const noexcept
	{
		Vec3 u{ x, y, z };

		Vec3 t{ 2 * (u.cross(v)) };

		return Vec3(v + (w * t) + (u.cross(t)));
	}

	[[nodiscard]] Quaternion derivative(const Vec3& angularVelocityWorld) const noexcept
	{
		Quaternion omegaQ{ 0.0, angularVelocityWorld.x, angularVelocityWorld.y, angularVelocityWorld.z };

		return (omegaQ * (*this)) * 0.5;
	}

	[[nodiscard]] constexpr Mat3 toMat3() const noexcept
	{
		double xx{ x * x };
		double yy{ y * y };
		double zz{ z * z };
		double xy{ x * y };
		double xz{ x * z };
		double yz{ y * z };
		double wx{ w * x };
		double wy{ w * y };
		double wz{ w * z };

		return Mat3
		(
			1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
			2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
			2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)
		);
	}

	friend std::ostream& operator<<(std::ostream& os, const Quaternion& q)
	{
		return os << "(" << q.w << ", " << q.x << ", " << q.y << ", " << q.z << ")";
	}
};