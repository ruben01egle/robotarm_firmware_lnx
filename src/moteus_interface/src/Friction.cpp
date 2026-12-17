#include "moteus_interface/Friction.hpp"

#include <algorithm>
#include <cmath>

namespace moteus_interface
{

bool Friction::valid(const FrictionParams& params)
{
    return std::isfinite(params.coulomb) && params.coulomb >= 0.0 &&
           std::isfinite(params.viscous) && params.viscous >= 0.0 &&
           std::isfinite(params.smoothing_velocity) && params.smoothing_velocity > 0.0 &&
           std::isfinite(params.max) && params.max >= 0.0;
}

bool Friction::configure(const FrictionParams& params)
{
    if (!valid(params)) return false;
    params_ = params;
    return true;
}

double Friction::compensate(double velocity) const
{
    if (!std::isfinite(velocity)) return 0.0;
    const double torque = params_.coulomb * std::tanh(velocity / params_.smoothing_velocity)
                        + params_.viscous * velocity;
    return std::clamp(torque, -params_.max, params_.max);
}

}
