// SPDX-License-Identifier: GPL-3.0-or-later
// sin, cos, exp2, log2 and pow that give the same bits on every machine.
//
// The C library's versions are accurate to about one unit in the last place but not the same one: glibc, the Windows UCRT and musl round some
// arguments differently, so a texture level, a light, a VFPU result or an ATRAC3plus window table computed with them can differ between a Linux and
// a Windows build. These use only + - * / and exactly rounded operations (fmod-free range reduction with nearbyint, ldexp, frexp) in double
// precision, so the compiler's `-ffp-contract=off` (psprt's PUBLIC compile option) makes every result a pure function of the argument. Accuracy is
// about 1e-16 relative, far finer than the float the callers round to, so the results equal the correctly rounded ones in all but a few
// arguments in 10^9.
#pragma once
#include <cmath>
#include <limits>

namespace psprt::detmath {

namespace detail {

constexpr int kTerms = 14;

struct Series {
  double inv_fact[2 * kTerms + 4];
  constexpr Series() : inv_fact() {
    double f = 1.0;
    for (int i = 0; i < 2 * kTerms + 4; ++i) {
      if (i > 0) f *= i;
      inv_fact[i] = 1.0 / f;
    }
  }
};
inline constexpr Series kSeries{};

// sin(r) and cos(r) for |r| <= pi/4 (a little more is fine): Taylor series, Horner order.
inline double sin_poly(double r) {
  const double r2 = r * r;
  double p = kSeries.inv_fact[2 * kTerms + 1] * (((kTerms & 1) ? -1.0 : 1.0));
  for (int k = kTerms - 1; k >= 0; --k) p = p * r2 + (((k & 1) ? -1.0 : 1.0) * kSeries.inv_fact[2 * k + 1]);
  return r * p;
}
inline double cos_poly(double r) {
  const double r2 = r * r;
  double p = ((kTerms & 1) ? -1.0 : 1.0) * kSeries.inv_fact[2 * kTerms];
  for (int k = kTerms - 1; k >= 0; --k) p = p * r2 + (((k & 1) ? -1.0 : 1.0) * kSeries.inv_fact[2 * k]);
  return p;
}

// x = q * pi/2 + r with |r| <= pi/4; q mod 4 is returned. Three-part pi/2 (fdlibm): exact products for |q| < 2^20.
inline double reduce(double x, int& quadrant) {
  constexpr double kTwoOverPi = 6.36619772367581382433e-01, kP1 = 1.57079632673412561417e+00, kP2 = 6.07710050630396597660e-11,
                   kP3 = 2.02226624879595063154e-21;
  const double q = std::nearbyint(x * kTwoOverPi);
  double r = x - q * kP1;
  r = r - q * kP2;
  r = r - q * kP3;
  quadrant = static_cast<int>(std::fmod(q, 4.0));
  if (quadrant < 0) quadrant += 4;
  return r;
}

}  // namespace detail

inline double sin(double x) {
  if (!std::isfinite(x)) return std::numeric_limits<double>::quiet_NaN();
  int q;
  const double r = detail::reduce(x, q);
  switch (q) {
    case 0: return detail::sin_poly(r);
    case 1: return detail::cos_poly(r);
    case 2: return -detail::sin_poly(r);
    default: return -detail::cos_poly(r);
  }
}

inline double cos(double x) {
  if (!std::isfinite(x)) return std::numeric_limits<double>::quiet_NaN();
  int q;
  const double r = detail::reduce(x, q);
  switch (q) {
    case 0: return detail::cos_poly(r);
    case 1: return -detail::sin_poly(r);
    case 2: return -detail::cos_poly(r);
    default: return detail::sin_poly(r);
  }
}

inline double exp2(double x) {
  if (std::isnan(x)) return x;
  if (x >= 1024.0) return std::numeric_limits<double>::infinity();
  if (x <= -1100.0) return 0.0;
  constexpr double kLn2 = 6.93147180559945286227e-01;
  const double n = std::nearbyint(x);
  const double t = (x - n) * kLn2;  // |t| <= 0.35
  double p = 1.0 / 20922789888000.0;  // 1/16!
  for (int k = 15; k >= 0; --k) p = p * t + detail::kSeries.inv_fact[k];
  return std::ldexp(p, static_cast<int>(n));
}

inline double log2(double x) {
  if (std::isnan(x) || x < 0.0) return std::numeric_limits<double>::quiet_NaN();
  if (x == 0.0) return -std::numeric_limits<double>::infinity();
  if (std::isinf(x)) return x;
  int e;
  double m = std::frexp(x, &e);  // [0.5, 1)
  if (m < 0.70710678118654752440) {
    m *= 2.0;
    --e;
  }
  const double s = (m - 1.0) / (m + 1.0), s2 = s * s;
  double p = 1.0 / 27.0;  // 2 s (1 + s2/3 + s2^2/5 + ...) = ln(m)
  for (int k = 12; k >= 0; --k) p = p * s2 + 1.0 / (2 * k + 1);
  constexpr double kInvLn2 = 1.44269504088896338700e+00;
  return static_cast<double>(e) + 2.0 * s * p * kInvLn2;
}

// x^y for the arguments the callers use (finite; a negative x only with an integral y).
inline double pow(double x, double y) {
  if (y == 0.0 || x == 1.0) return 1.0;
  if (std::isnan(x) || std::isnan(y)) return std::numeric_limits<double>::quiet_NaN();
  if (x == 0.0) return y > 0.0 ? 0.0 : std::numeric_limits<double>::infinity();
  bool negate = false;
  if (x < 0.0) {
    if (y != std::nearbyint(y)) return std::numeric_limits<double>::quiet_NaN();
    negate = std::fmod(y, 2.0) != 0.0;
    x = -x;
  }
  const double v = exp2(y * log2(x));
  return negate ? -v : v;
}

inline double atan(double x) {
  if (std::isnan(x)) return x;
  constexpr double kHalfPi = 1.57079632679489655800e+00;
  const bool neg = x < 0.0;
  double a = neg ? -x : x;
  if (std::isinf(a)) return neg ? -kHalfPi : kHalfPi;
  const bool inv = a > 1.0;
  if (inv) a = 1.0 / a;
  // atan(a) = 2 atan(a / (1 + sqrt(1 + a^2))): three halvings bring a <= 1 below 0.1
  for (int i = 0; i < 3; ++i) a = a / (1.0 + std::sqrt(1.0 + a * a));
  const double a2 = a * a;
  double p = 0.0;  // a (1 - a2/3 + a2^2/5 - ...)
  for (int k = 14; k >= 0; --k) p = p * -a2 + 1.0 / (2 * k + 1);
  double v = 8.0 * a * p;
  if (inv) v = kHalfPi - v;
  return neg ? -v : v;
}

inline double asin(double x) {
  constexpr double kHalfPi = 1.57079632679489655800e+00;
  if (std::isnan(x) || x > 1.0 || x < -1.0) return std::numeric_limits<double>::quiet_NaN();
  if (x == 1.0) return kHalfPi;
  if (x == -1.0) return -kHalfPi;
  return atan(x / std::sqrt((1.0 - x) * (1.0 + x)));
}

inline float sinf(float x) { return static_cast<float>(sin(static_cast<double>(x))); }
inline float cosf(float x) { return static_cast<float>(cos(static_cast<double>(x))); }
inline float exp2f(float x) { return static_cast<float>(exp2(static_cast<double>(x))); }
inline float log2f(float x) { return static_cast<float>(log2(static_cast<double>(x))); }
inline float asinf(float x) { return static_cast<float>(asin(static_cast<double>(x))); }
inline float powf(float x, float y) { return static_cast<float>(pow(static_cast<double>(x), static_cast<double>(y))); }

}  // namespace psprt::detmath
