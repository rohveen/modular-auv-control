#include "auv/heading_filter.hpp"

#include "auv/frames.hpp"

namespace auv {

HeadingRefFilter::HeadingRefFilter(double max_rate) : max_rate_(max_rate) {}

void HeadingRefFilter::reset() { psi_f_.reset(); }

double HeadingRefFilter::update(double psi_target, double psi_meas, double dt) {
  if (!psi_f_) psi_f_ = wrap(psi_meas);

  // shortest way round
  const double err = wrap(psi_target - *psi_f_);
  const double max_step = max_rate_ * dt;

  // limit the step to +/- max_step (written out rather than std::clamp, which is undefined
  // behaviour when its limits are in the wrong order, i.e. for a negative dt)
  double step = err;
  if (step > max_step) {
    step = max_step;
  } else if (step < -max_step) {
    step = -max_step;
  }

  psi_f_ = wrap(*psi_f_ + step);
  return *psi_f_;
}

}  // namespace auv
