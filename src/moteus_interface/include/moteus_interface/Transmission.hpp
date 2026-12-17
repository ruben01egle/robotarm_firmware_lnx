#ifndef MOTEUS_INTERFACE_TRANSMISSION_HPP
#define MOTEUS_INTERFACE_TRANSMISSION_HPP

#include <vector>
#include <cstddef>

#include "moteus_interface/CommandMode.hpp"
#include "moteus_interface/Friction.hpp"

namespace moteus_interface::transmission
{

struct Handle
{
    double* position = nullptr;
    double* velocity = nullptr;
    double* effort = nullptr;
};

inline Handle make_handle(std::vector<double>& pos, std::vector<double>& vel,
                           std::vector<double>& eff, size_t idx)
{
    return Handle{&pos[idx], &vel[idx], &eff[idx]};
}

struct JointPort
{
    Handle command;
    Handle state;
    CommandMode* mode = nullptr;
    ActiveInterfaces* interfaces = nullptr;
    Friction* friction = nullptr;
    const double* effort_limit = nullptr;
};

struct ActuatorPort
{
    Handle command;
    Handle state;
    CommandMode* mode = nullptr;
    // Homing-only scratch: raw kEncoder1Position reading in,
    // corrected/combined actuator-space home command out
    double* home = nullptr;
    Friction* friction = nullptr;
    double* effort_limit = nullptr;
};

class Transmission
{
public:
    Transmission() = default;
    virtual ~Transmission() = default;

    // convert physical values only, the mode decides which command interface fills them and what is sent
    virtual void actuator_to_joint() = 0;
    virtual void joint_to_actuator() = 0;

    virtual bool validate_mode_switch() const = 0;
    virtual bool perform_mode_switch() = 0;
    virtual void joint_to_actuator_friction() = 0;
    virtual void joint_to_actuator_effort_limit() = 0;

    // reads the raw, uncorrected absolute encoder reading(s)
    // staged in ActuatorPort::home, offset-corrects them using per-joint calibration data
    // supplied at construction, and overwrites ActuatorPort::home in place with the
    // resulting absolute actuator-space command(s).
    virtual void home() = 0;
};

}

#endif