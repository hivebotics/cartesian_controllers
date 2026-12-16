#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cartesian_compliance_controller {
// Advance once per hardware update, independent of internal solver iterations.
class AirborneHandover {
public:
  void reset(double duration) {
    if (!std::isfinite(duration) || duration < 0.05 || duration > 2.0)
      throw std::invalid_argument("Invalid airborne handover duration");
    duration_ = duration;
    elapsed_ = 0.0;
  }
  double weight() const {
    const double u = std::clamp(elapsed_ / duration_, 0.0, 1.0);
    return u*u*(3.0-2.0*u);
  }
  void advance(double period) {
    if (std::isfinite(period) && period > 0.0) elapsed_ += period;
  }
private:
  double elapsed_{0.0};
  double duration_{0.3};
};
}
