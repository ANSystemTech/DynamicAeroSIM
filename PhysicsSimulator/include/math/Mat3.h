#pragma once
#include "Vec3.h"
#include "Math.h"
#include <array>
#include <cassert>
#include <ostream>

struct Mat3
{
	std::array<double, 9> m{};

	constexpr Mat3() noexcept
	{
		m[0] = 1.0;
		m[4] = 1.0;
		m[8] = 1.0;
	}

	constexpr Mat3 
	(
		double m00, double m01, double m02,
		double m10, double m11, double m12,
		double m20, double m21, double m22
	) noexcept
	{
		m[0] = m00;
		m[1] = m01;
		m[2] = m02;
		m[3] = m10;
		m[4] = m11;
		m[5] = m12;
		m[6] = m20;
		m[7] = m21;
		m[8] = m22;
	}

	[[nodiscard]] constexpr static Mat3 diagonal(double x, double y, double z) noexcept
	{
		return Mat3(x, 0.0, 0.0, 0.0, y, 0.0, 0.0, 0.0, z);
	}

	[[nodiscard]] constexpr double operator()(std::size_t r, std::size_t c) const noexcept
	{
		assert(r < 3 && c < 3);

		return m[r * 3 + c];
	}

	constexpr double& operator()(std::size_t r, std::size_t c) noexcept
	{
		assert(r < 3 && c < 3);

		return m[r * 3 + c];
	}

	[[nodiscard]] friend constexpr Vec3 operator*(const Mat3& mat, const Vec3& v) noexcept
	{
		double x{ mat(0, 0) * v.x + mat(0, 1) * v.y + mat(0, 2) * v.z };
		double y{ mat(1, 0) * v.x + mat(1, 1) * v.y + mat(1, 2) * v.z };
		double z{ mat(2, 0) * v.x + mat(2, 1) * v.y + mat(2, 2) * v.z };
		return Vec3(x, y, z);
	}

	[[nodiscard]] friend constexpr Mat3 operator*(const Mat3& a, const Mat3& b) noexcept
	{
		Mat3 result{ Mat3::diagonal(0.0, 0.0, 0.0) };

		for (std::size_t r{ 0 }; r < 3; ++r)
		{
			for (std::size_t c{ 0 }; c < 3; ++c)
			{
				result(r, c) = a(r, 0) * b(0, c) + a(r, 1) * b(1, c) + a(r, 2) * b(2, c);
			}
		}

		return result;
	}

	[[nodiscard]] constexpr Mat3 transposed() const noexcept
	{
		Mat3 result{ Mat3::diagonal(0.0, 0.0, 0.0) };

		for (std::size_t r{ 0 }; r < 3; ++r)
		{
			for (std::size_t c{ 0 }; c < 3; ++c)
			{
				result(r, c) = (*this)(c, r);
			}
		}

		return result;
	}

	[[nodiscard]] constexpr Mat3 inverseDiagonal() const noexcept
	{
		assert(!Math::equal(m[0], 0.0) && !Math::equal(m[4], 0.0) && !Math::equal(m[8], 0.0));

		return Mat3::diagonal(1.0 / m[0], 1.0 / m[4], 1.0 / m[8]);
	}

	[[nodiscard]] constexpr bool operator==(const Mat3& other) const noexcept = default;


	[[nodiscard]] bool equals(const Mat3& other, double epsilon = 1e-9) const noexcept
	{
		for (std::size_t r{ 0 }; r < 3; ++r)
		{
			for (std::size_t c{ 0 }; c < 3; ++c)
			{
				if (!Math::equal((*this)(r, c), other(r, c), epsilon))
				{
					return false;
				}
			}
		}

		return true;
	}

	friend std::ostream& operator<<(std::ostream& os, const Mat3& q)
	{
		for (std::size_t r{ 0 }; r < 3; ++r)
		{
			for (std::size_t c{ 0 }; c < 3; ++c)
			{
				os << q(r, c) << ' ';
			}

			os << '\n';
		}

		return os;
	}
};