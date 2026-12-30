#pragma once

#include <algorithm>

namespace hopstan {

struct Blend {
  double value;  // 0..1
  double rate;   // d(value)/ds
};

// Fifth-order polynomial from 0 to 1 with zero speed and acceleration at both
// ends; s is clamped to [0, 1].
inline Blend quintic(double s) {
  const double x = std::clamp(s, 0.0, 1.0);
  return {x * x * x * (10.0 + x * (-15.0 + 6.0 * x)), 30.0 * x * x * (1.0 - x) * (1.0 - x)};
}

}  // namespace hopstan
