#ifndef MOTEUS_INTERFACE_FRICTION_HPP
#define MOTEUS_INTERFACE_FRICTION_HPP

namespace moteus_interface
{

struct FrictionParams
{
    double coulomb = 0.0;               // Nm
    double viscous = 0.0;               // Nm·s/rad
    double smoothing_velocity = 1.0;    // rad/s, v_s of tanh(v/v_s)
    double max = 0.0;                   // Nm, clamp of the compensation
};

class Friction
{
public:
    Friction() = default;

    // rejects invalid params and keeps the previous ones
    bool configure(const FrictionParams& params);
    static bool valid(const FrictionParams& params);

    // torque that compensates the friction at the given velocity, 0 for a non-finite velocity
    double compensate(double velocity) const;

    const FrictionParams& params() const { return params_; }

private:
    FrictionParams params_;
};

}

#endif
