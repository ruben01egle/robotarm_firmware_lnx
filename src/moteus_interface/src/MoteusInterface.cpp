#include "moteus_interface/MoteusInterface.hpp"

#include "moteus_interface/TransportUSB.hpp"
#include "moteus_interface/IdentityTransmission.hpp"
#include "moteus_interface/DifferentialTransmission.hpp"

#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <numeric>
#include <sstream>
#include <optional>

// set via CMake option MOTEUS_TRANSPORT_DEBUG
#ifndef MOTEUS_TRANSPORT_DEBUG
#define MOTEUS_TRANSPORT_DEBUG 0
#endif

PLUGINLIB_EXPORT_CLASS(
  moteus_interface::MoteusInterface, 
  hardware_interface::SystemInterface
)

namespace moteus_interface
{

// Not a real wait budget: in PIPELINED mode replies should already be
// buffered by the time read() runs. This only absorbs scheduling jitter
// between arrival and this call
constexpr uint32_t pipelined_read_timeout_us = 200;

constexpr bool kTransportDebug = MOTEUS_TRANSPORT_DEBUG;

// fault register values >= 96 are no faults: the controller keeps running and only reports
// which limit is currently active (e.g. 99 = servo.max_current_A). Clears itself once the
// limit is no longer hit. Mirrors moteus::errc::kLimitMaxVelocity in moteus fw/error.h,
// which is firmware-only and not part of the client library
constexpr int8_t kFirstLimitCode = 96;

// yaml float without exponent and always with a decimal point, so ROS never reads it as an integer
static std::string yaml_double(double x)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9f", x);
    std::string s(buf);
    while (s.size() > 1 && s.back() == '0' && s[s.size() - 2] != '.') s.pop_back();
    return s;
}

// everything the coefficients depend on: a change makes the learned state meaningless
static std::string ripple_config_hash(const RippleParams& p)
{
    std::string key;
    for (const int r : p.orders) key += std::to_string(r) + ",";
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%d;%.9g;%.9g;%.9g", p.hats, p.spread, p.gear_ratio, p.limit);
    key += buf;
    uint64_t h = 1469598103934665603ull;    // FNV-1a
    for (const unsigned char c : key) { h ^= c; h *= 1099511628211ull; }
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return buf;
}


// Parse static parameters from the URDF here.
// Dynamic/ROS parameters from the YAML configuration require 'get_node()' 
// and are therefore parsed later in on_configure().
hardware_interface::CallbackReturn MoteusInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params)
{
    if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    is_active_ = false;
    transport_timing_ = false;

    // read here and not in read_ros_parameters(): state interfaces are exported before on_configure()
    hw_diagnostics_ = false;
    if (auto node = get_node())
    {
        hw_diagnostics_ = node->has_parameter("hw_diagnostics")
            ? node->get_parameter("hw_diagnostics").as_bool()
            : node->declare_parameter("hw_diagnostics", false);
    }
    else
    {
        RCLCPP_WARN(rclcpp::get_logger("MoteusInterface"), "Node not available in on_init, hw_diagnostics disabled");
    }
    RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "HW diagnostics: %s", hw_diagnostics_ ? "true" : "false");

    // Joint space
    size_t num_joints = info_.joints.size();
    if (num_joints == 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("MoteusInterface"), "No joints found in URDF!");
        return hardware_interface::CallbackReturn::ERROR;
    }
    
    hw_commands_position_.assign(num_joints, std::numeric_limits<double>::quiet_NaN());
    hw_commands_velocity_.assign(num_joints, 0.0);
    hw_commands_torque_ff_.assign(num_joints, 0.0);
    hw_commands_effort_.assign(num_joints, 0.0);
    hw_commands_friction_velocity_.assign(num_joints, 0.0);

    joint_commands_position_.assign(num_joints, std::numeric_limits<double>::quiet_NaN());
    joint_commands_velocity_.assign(num_joints, 0.0);
    joint_commands_torque_.assign(num_joints, 0.0);
    
    hw_states_position_.assign(num_joints, std::numeric_limits<double>::quiet_NaN());
    hw_states_velocity_.assign(num_joints, 0.0);
    hw_states_effort_.assign(num_joints, 0.0);

    // friction compensation settings, only needed once a joint declares friction
    std::optional<double> friction_smoothing_velocity;
    std::optional<double> friction_max_fraction;
    for (const auto& [name, value] : {std::pair<std::string, std::optional<double>*>{"friction_smoothing_velocity", &friction_smoothing_velocity},
                                      {"friction_max_fraction", &friction_max_fraction}})
    {
        auto param_it = info_.hardware_parameters.find(name);
        if (param_it == info_.hardware_parameters.end()) continue;
        try
        {
            *value = std::stod(param_it->second);
        }
        catch (const std::exception&)
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Hardware parameter '%s' is not a number: '%s'",
                name.c_str(), param_it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    if (friction_max_fraction && !(*friction_max_fraction >= 0.0 && *friction_max_fraction <= 1.0))
    {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Hardware parameter 'friction_max_fraction' must be in [0, 1], got %f",
            *friction_max_fraction);
        return hardware_interface::CallbackReturn::ERROR;
    }

    const urdf::ModelInterfaceSharedPtr urdf_model = urdf::parseURDF(info_.original_xml);
    if (!urdf_model)
    {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Failed to parse the URDF for the joint friction!");
        return hardware_interface::CallbackReturn::ERROR;
    }

    joints_.resize(num_joints);

    for (size_t i = 0; i < num_joints; ++i)
    {
        if (!check_joint_interface(info_.joints[i])) return hardware_interface::CallbackReturn::ERROR;

        joints_[i].name_ = info_.joints[i].name;
        joints_[i].command_handle_ = transmission::make_handle(joint_commands_position_, joint_commands_velocity_, joint_commands_torque_, i);
        joints_[i].state_handle_ = transmission::make_handle(hw_states_position_, hw_states_velocity_, hw_states_effort_, i);

        joint_name_to_idx_[joints_[i].name_] = i;

        auto param_it_enc = info_.joints[i].parameters.find("encoder_offset");
        if (param_it_enc != info_.joints[i].parameters.end())
        {
            joints_[i].encoder_offset_ = std::stod(param_it_enc->second);
        }
        else
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Joint %s missing 'encoder_offset' parameter!", info_.joints[i].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        auto limit_it = info_.limits.find(info_.joints[i].name);
        if (limit_it == info_.limits.end() || !limit_it->second.has_effort_limits || !(limit_it->second.max_effort > 0.0))
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Joint %s has no positive effort limit in the URDF, needed to clamp custom torque interface!", info_.joints[i].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        joints_[i].limits_ = limit_it->second;

        // a joint without <dynamics> has no friction
        const urdf::JointConstSharedPtr urdf_joint = urdf_model->getJoint(joints_[i].name_);
        if (!urdf_joint || !urdf_joint->dynamics ||
            (urdf_joint->dynamics->friction == 0.0 && urdf_joint->dynamics->damping == 0.0))
        {
            continue;
        }
        if (!friction_smoothing_velocity || !friction_max_fraction)
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                "Joint %s has friction, hardware parameters 'friction_smoothing_velocity' and 'friction_max_fraction' are needed!",
                joints_[i].name_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        FrictionParams friction;
        friction.coulomb = urdf_joint->dynamics->friction;
        friction.viscous = urdf_joint->dynamics->damping;
        friction.smoothing_velocity = *friction_smoothing_velocity;
        friction.max = *friction_max_fraction * joints_[i].limits_.max_effort;
        if (!joints_[i].friction_.configure(friction))
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                "Joint %s has invalid friction: coulomb %f, viscous %f, smoothing velocity %f, max %f",
                joints_[i].name_.c_str(), friction.coulomb, friction.viscous, friction.smoothing_velocity, friction.max);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    // Actuator space
    if (info_.transmissions.empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("MoteusInterface"), "No transmissions found in URDF!");
        return hardware_interface::CallbackReturn::ERROR;
    }

    size_t num_actuators = 0;
    for (const auto& t_info : info_.transmissions)
    {
        num_actuators += t_info.actuators.size();
    }

    actuator_commands_position_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_commands_velocity_.assign(num_actuators, 0.0);
    actuator_commands_torque_.assign(num_actuators, 0.0);
    
    actuator_states_position_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_states_velocity_.assign(num_actuators, 0.0);
    actuator_states_torque_.assign(num_actuators, 0.0);

    actuator_states_rotor_position_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_states_pid_p_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_states_pid_i_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_states_pid_d_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());
    actuator_states_torque_ff_.assign(num_actuators, std::numeric_limits<double>::quiet_NaN());

    actuators_.resize(num_actuators);
    actuators_updated_.assign(num_actuators, false);
    command_frames_.resize(num_actuators);
    send_order_.resize(num_actuators);
    std::iota(send_order_.begin(), send_order_.end(), 0);
    replies_frames_.reserve(num_actuators*2);            // reserve instead of resize for clear/pushback in transport cycle, some headroom to avoid heap alloc
    actuator_results_.resize(num_actuators);

    size_t next_actuator_idx = 0;
    for (const auto& t_info : info_.transmissions)
    {
        for (const auto& act_info : t_info.actuators)
        {
            auto param_it_can = t_info.parameters.find(act_info.name + ".can_id");
            if (param_it_can == t_info.parameters.end())
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Actuator %s (transmission %s) missing '%s.can_id' parameter!",
                    act_info.name.c_str(), t_info.name.c_str(), act_info.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            auto param_it_ratio = t_info.parameters.find(act_info.name + ".gear_ratio");
            double gear_ratio = std::numeric_limits<double>::quiet_NaN();
            if (param_it_ratio != t_info.parameters.end())
            {
                try { gear_ratio = std::stod(param_it_ratio->second); } catch (const std::exception&) {}
            }
            if (!(std::isfinite(gear_ratio) && gear_ratio != 0.0))
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Actuator %s (transmission %s) needs a non-zero '%s.gear_ratio' parameter!",
                    act_info.name.c_str(), t_info.name.c_str(), act_info.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            size_t idx = next_actuator_idx++;
            actuators_[idx].name_ = act_info.name;
            actuators_[idx].can_id_ = std::stoi(param_it_can->second);
            actuators_[idx].gear_ratio_ = gear_ratio;
            actuators_[idx].command_handle_ = transmission::make_handle(actuator_commands_position_, actuator_commands_velocity_, actuator_commands_torque_, idx);
            actuators_[idx].state_handle_= transmission::make_handle(actuator_states_position_, actuator_states_velocity_, actuator_states_torque_, idx);

            actuator_name_to_idx_[act_info.name] = idx;

            RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"),
                "Actuator %s using CAN-ID: %d registered", act_info.name.c_str(), actuators_[idx].can_id_);
        }
    }

    // Transmission
    transmissions_.reserve(info_.transmissions.size());
    for (const auto& t_info : info_.transmissions)
    {
        std::unique_ptr<transmission::Transmission> t;

        auto claim_transmission = [&](auto& owner, const char* kind, transmission::Transmission* t_ptr) -> bool
        {
            if (owner.transmission_ != nullptr)
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "%s %s is already claimed by another transmission (attempted claim by '%s')!",
                    kind, owner.name_.c_str(), t_info.name.c_str());
                return false;
            }
            owner.transmission_ = t_ptr;
            return true;
        };

        if (t_info.type == "identity") {
            if (t_info.joints.size() != 1 || t_info.actuators.size() != 1)
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Transmission %s: 'identity' needs exactly 1 joint and 1 actuator!", t_info.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            size_t joint_idx = joint_name_to_idx_.at(t_info.joints[0].name);
            size_t actuator_idx = actuator_name_to_idx_.at(t_info.actuators[0].name);
            auto& joint = joints_[joint_idx];
            auto& actuator = actuators_[actuator_idx];

            t = std::make_unique<transmission::IdentityTransmission>(
                transmission::JointPort{joint.command_handle_,
                                        joint.state_handle_,
                                        &joint.cmd_mode_,
                                        &joint.interfaces_,
                                        &joint.friction_,
                                        &joint.limits_.max_effort
                                    },
                transmission::ActuatorPort{actuator.command_handle_,
                                           actuator.state_handle_,
                                           &actuator.cmd_mode_,
                                           &actuator.home_position_,
                                           &actuator.friction_,
                                           &actuator.effort_limit_
                                        },
                joint.encoder_offset_);

            if (!claim_transmission(joint, "Joint", t.get())) return hardware_interface::CallbackReturn::ERROR;
            if (!claim_transmission(actuator, "Actuator", t.get())) return hardware_interface::CallbackReturn::ERROR;
        }

        else if (t_info.type == "differential") {
            if (t_info.joints.size() != 2 || t_info.actuators.size() != 2)
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Transmission %s: 'differential' needs exactly 2 joints and 2 actuators!", t_info.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            size_t joint_1_idx = joint_name_to_idx_.at(t_info.joints[0].name);
            size_t joint_2_idx = joint_name_to_idx_.at(t_info.joints[1].name);
            size_t actuator_a_idx = actuator_name_to_idx_.at(t_info.actuators[0].name);
            size_t actuator_b_idx = actuator_name_to_idx_.at(t_info.actuators[1].name);
            auto& joint_1 = joints_[joint_1_idx];
            auto& joint_2 = joints_[joint_2_idx];
            auto& actuator_a = actuators_[actuator_a_idx];
            auto& actuator_b = actuators_[actuator_b_idx];

            // Only a differential pair is actually ambiguous about which actuator's CAN board
            // carries which joint's dedicated absolute encoder -- an identity transmission has
            // just one actuator, so it needs no such param at all.
            auto param_it_j1_enc_act = t_info.parameters.find("joint1_encoder_actuator");
            auto param_it_j2_enc_act = t_info.parameters.find("joint2_encoder_actuator");
            if (param_it_j1_enc_act == t_info.parameters.end() || param_it_j2_enc_act == t_info.parameters.end())
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Transmission %s: 'differential' needs both 'joint1_encoder_actuator' and 'joint2_encoder_actuator' parameters!",
                    t_info.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
            const std::string& joint1_encoder_actuator_name = param_it_j1_enc_act->second;
            const std::string& joint2_encoder_actuator_name = param_it_j2_enc_act->second;

            bool joint1_uses_actuator_a;
            if (joint1_encoder_actuator_name == actuator_a.name_ && joint2_encoder_actuator_name == actuator_b.name_)
            {
                joint1_uses_actuator_a = true;
            }
            else if (joint1_encoder_actuator_name == actuator_b.name_ && joint2_encoder_actuator_name == actuator_a.name_)
            {
                joint1_uses_actuator_a = false;
            }
            else
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Transmission %s: 'joint1_encoder_actuator'/'joint2_encoder_actuator' must name this transmission's two actuators ('%s', '%s') between them, one each!",
                    t_info.name.c_str(), actuator_a.name_.c_str(), actuator_b.name_.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            t = std::make_unique<transmission::DifferentialTransmission>(
                transmission::JointPort{joint_1.command_handle_,
                                        joint_1.state_handle_,
                                        &joint_1.cmd_mode_,
                                        &joint_1.interfaces_,
                                        &joint_1.friction_,
                                        &joint_1.limits_.max_effort
                                    },
                transmission::JointPort{joint_2.command_handle_,
                                        joint_2.state_handle_,
                                        &joint_2.cmd_mode_,
                                        &joint_2.interfaces_,
                                        &joint_2.friction_,
                                        &joint_2.limits_.max_effort
                                    },
                transmission::ActuatorPort{actuator_a.command_handle_,
                                           actuator_a.state_handle_,
                                           &actuator_a.cmd_mode_,
                                           &actuator_a.home_position_,
                                           &actuator_a.friction_,
                                           &actuator_a.effort_limit_
                                        },
                transmission::ActuatorPort{actuator_b.command_handle_,
                                           actuator_b.state_handle_,
                                           &actuator_b.cmd_mode_,
                                           &actuator_b.home_position_,
                                           &actuator_b.friction_,
                                           &actuator_b.effort_limit_
                                        },
                joint_1.encoder_offset_, joint_2.encoder_offset_, joint1_uses_actuator_a);

            if (!claim_transmission(joint_1, "Joint", t.get())) return hardware_interface::CallbackReturn::ERROR;
            if (!claim_transmission(joint_2, "Joint", t.get())) return hardware_interface::CallbackReturn::ERROR;
            if (!claim_transmission(actuator_a, "Actuator", t.get())) return hardware_interface::CallbackReturn::ERROR;
            if (!claim_transmission(actuator_b, "Actuator", t.get())) return hardware_interface::CallbackReturn::ERROR;
        }

        else {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                "Transmission %s: unknown type '%s'!", t_info.name.c_str(), t_info.type.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        t->joint_to_actuator_friction();
        t->joint_to_actuator_effort_limit();
        transmissions_.push_back(std::move(t));
    }

    for (const auto& j : joints_)
    {
        if (j.transmission_ == nullptr)
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Joint %s has no assigned transmission!", j.name_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    for (const auto& a : actuators_)
    {
        if (a.transmission_ == nullptr)
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Actuator %s has no assigned transmission!", a.name_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        const FrictionParams& f = a.friction_.params();
        RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"),
            "Actuator %s friction: coulomb %.3f Nm, viscous %.3f Nm·s/rad, smoothing velocity %.3f rad/s, max %.3f Nm",
            a.name_.c_str(), f.coulomb, f.viscous, f.smoothing_velocity, f.max);
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MoteusInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (size_t i = 0; i < info_.joints.size(); ++i)
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &hw_states_position_[i]
        ));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &hw_states_velocity_[i]
        ));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_EFFORT,
            &hw_states_effort_[i]
        ));
    }

    // actuator space, not part of the URDF: JointState ignores them, they only show up in
    // dynamic_joint_states of a broadcaster without an interface filter
    if (hw_diagnostics_)
    {
        for (size_t i = 0; i < actuators_.size(); ++i)
        {
            const auto& name = actuators_[i].name_;
            state_interfaces.emplace_back(hardware_interface::StateInterface(name, HW_IF_ROTOR_POSITION, &actuator_states_rotor_position_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(name, HW_IF_PID_P, &actuator_states_pid_p_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(name, HW_IF_PID_I, &actuator_states_pid_i_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(name, HW_IF_PID_D, &actuator_states_pid_d_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(name, HW_IF_TORQUE_FF, &actuator_states_torque_ff_[i]));
        }
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> MoteusInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (size_t i = 0; i < info_.joints.size(); ++i)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &hw_commands_position_[i]
        ));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &hw_commands_velocity_[i]
        ));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name,
            HW_IF_TORQUE_FF,
            &hw_commands_torque_ff_[i]
        ));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name,
            hardware_interface::HW_IF_EFFORT,
            &hw_commands_effort_[i]
        ));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name,
            HW_IF_FRICTION_VELOCITY,
            &hw_commands_friction_velocity_[i]
        ));
    }
    return command_interfaces;
}

// prepare/perform are knowingly not RT-safe (allocations, logging). Accepted: mode switches are
// rare (mostly startup/shutdown), so at worst one loop overrun.
hardware_interface::return_type MoteusInterface::prepare_command_mode_switch(const std::vector<std::string> &start_interfaces, const std::vector<std::string> &stop_interfaces)
{
    std::vector<bool> modifiedJoint(joints_.size(), false);

    for (const auto* interfaces : {&start_interfaces, &stop_interfaces}) {
        for (const auto& interface : *interfaces) {
            std::string joint_name = interface.substr(0, interface.rfind('/'));
            auto it = joint_name_to_idx_.find(joint_name);
            // not one of our joints: belongs to another hardware component, not ours to validate.
            // No warning: the resource manager already rejects non-existing interfaces (typos)
            // before calling us, and only forwards the ones exported by this component.
            if (it == joint_name_to_idx_.end()) continue;
            modifiedJoint[it->second] = true;
        }
    }

    struct ModeSnapshot
    {
        Joint* joint = nullptr;
        ActiveInterfaces interfaces;
    };
    std::vector<ModeSnapshot> snapshots;

    for (size_t i = 0; i < joints_.size(); ++i) {
        if (modifiedJoint.at(i)) {
            ModeSnapshot snapshot;
            snapshot.joint = &joints_[i];
            snapshot.interfaces = joints_[i].interfaces_;
            snapshots.push_back(snapshot);
        }
    }

    apply_interfaces_to_joint_flags(start_interfaces, stop_interfaces);

    auto ret = hardware_interface::return_type::OK;
    for (auto& snapshot : snapshots) {
        const auto* transmission = snapshot.joint->transmission_;
        if (!transmission->validate_mode_switch()) {
            // the transmission only says no, so report every joint it owns with its requested set
            for (const auto& joint : joints_) {
                if (joint.transmission_ != transmission) continue;
                RCLCPP_ERROR(rclcpp::get_logger("MoteusInterface"),
                    "Rejecting mode switch on joint [%s]: target {%s%s%s%s%s } %s",
                    joint.name_.c_str(),
                    joint.interfaces_.position  ? " position"  : "",
                    joint.interfaces_.velocity  ? " velocity"  : "",
                    joint.interfaces_.torque_ff ? " torque_ff" : "",
                    joint.interfaces_.effort    ? " effort"    : "",
                    joint.interfaces_.friction_velocity ? " friction_velocity" : "",
                    joint.interfaces_.valid()
                        ? "differs from the other joint(s) of its transmission, which must claim identical interfaces"
                        : "mixes interface groups or claims friction_velocity without effort");
            }
            ret = hardware_interface::return_type::ERROR;
            break;
        }
    }

    for (auto& recover : snapshots) {
        recover.joint->interfaces_ = recover.interfaces;
    }

    return ret;
}

hardware_interface::return_type MoteusInterface::perform_command_mode_switch(const std::vector<std::string> &start_interfaces, const std::vector<std::string> &stop_interfaces)
{
    // apply changes to joint space
    apply_interfaces_to_joint_flags(start_interfaces, stop_interfaces);

    // reset newly claimed interfaces to safe defaults
    for (size_t i = 0; i < joints_.size(); ++i) {
        for (const auto& interface : start_interfaces) {
            if (interface == joints_[i].name_ + "/position")                hw_commands_position_[i]  = std::numeric_limits<double>::quiet_NaN();
            if (interface == joints_[i].name_ + "/velocity")                hw_commands_velocity_[i]  = 0;
            if (interface == joints_[i].name_ + "/" + HW_IF_TORQUE_FF)      hw_commands_torque_ff_[i] = 0;
            if (interface == joints_[i].name_ + "/effort")                  hw_commands_effort_[i]    = 0;
            if (interface == joints_[i].name_ + "/" + HW_IF_FRICTION_VELOCITY) hw_commands_friction_velocity_[i] = 0;
        }
    }

    for (auto& joint : joints_) {
        if (!mode_of_active_interfaces(joint.interfaces_, joint.cmd_mode_)) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Perform command mode failed unexpectedly after validate passed");
                return hardware_interface::return_type::ERROR;
        }
    }

    // apply changes to actuator space and flag out of date setpoint
    for (auto& t : transmissions_) {
        if (t->perform_mode_switch()) {
            for (auto& a : actuators_)
                if (a.transmission_ == t.get()) a.setpoint_sync_ = Actuator::SetpointSync::PENDING;
        }
    }


    for (const auto& joint : joints_) {
        RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"),
            "Joint [%s] mode: %s | interfaces: Pos=%s, Vel=%s, TorqueFF=%s, Eff=%s, FrictionVel=%s",
            joint.name_.c_str(),
            to_string(joint.cmd_mode_),
            joint.interfaces_.position  ? "ON" : "OFF",
            joint.interfaces_.velocity  ? "ON" : "OFF",
            joint.interfaces_.torque_ff ? "ON" : "OFF",
            joint.interfaces_.effort    ? "ON" : "OFF",
            joint.interfaces_.friction_velocity ? "ON" : "OFF");
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type MoteusInterface::read(const rclcpp::Time &/*time*/, const rclcpp::Duration& /*period*/)
{
    using namespace mjbots;
    const size_t num_joints = actuators_.size();

    // for our case this is always true, for more flexibility this could be computed based on the last sent commands
    uint32_t expected_replies = num_joints;

    // STRICT_SEQUENTIAL while active: a full transport_->cycle() (write + blocking read)
    // was called prior and populated replies_frames_
    // PIPELINED while active: collect replies from previous cycle and dispatch new commands here 
    if (execution_mode_ == ExecutionMode::PIPELINED) {
        // first ever call expects at least one previous transport::write or transport::cycle call
        // small timeout to tolerate overrun instead of crashing over small latency
        if (!transport_->read(replies_frames_, expected_replies, pipelined_read_timeout_us)) {
            return hardware_interface::return_type::ERROR;
        }
    }
    parse_result_frames();
    if (!watchdog()) return hardware_interface::return_type::ERROR;

    for (size_t i = 0; i < actuators_.size(); ++i) 
    {
        const auto& result = actuator_results_[i];
        if (result.fault >= kFirstLimitCode)
        {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("MoteusInterface"), *get_clock(), 1000,
                            "Limit active on Actuator %s (CAN-ID: %d)! Limit Code: %d",
                            actuators_[i].name_.c_str(), actuators_[i].can_id_, result.fault);
        }
        else if (result.fault != 0)
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                            "HARDWARE FAULT on Actuator %s (CAN-ID: %d)! Error Code: %d",
                            actuators_[i].name_.c_str(), actuators_[i].can_id_, result.fault);
            return hardware_interface::return_type::ERROR;
        }

        // a reply confirms the resync frame arrived, without one it is resent with the next frame
        if (actuators_[i].setpoint_sync_ == Actuator::SetpointSync::SENT) {
            actuators_[i].setpoint_sync_ = actuators_updated_[i] ? Actuator::SetpointSync::VALID
                                                                 : Actuator::SetpointSync::PENDING;
        }
        
        actuator_states_position_[i] = result.position * 2.0 * M_PI;
        actuator_states_velocity_[i] = result.velocity * 2.0 * M_PI;
        actuator_states_torque_[i]   = result.torque;
        actuator_states_rotor_position_[i] = get_extra_register_value(result, moteus::Register::kEncoder0Position).value_or(std::numeric_limits<double>::quiet_NaN()) * 2.0 * M_PI;

        if (hw_diagnostics_)
        {
            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            actuator_states_pid_p_[i]     = get_extra_register_value(result, moteus::Register::kPositionKp).value_or(nan);
            actuator_states_pid_i_[i]     = get_extra_register_value(result, moteus::Register::kPositionKi).value_or(nan);
            actuator_states_pid_d_[i]     = get_extra_register_value(result, moteus::Register::kPositionKd).value_or(nan);
            actuator_states_torque_ff_[i] = get_extra_register_value(result, moteus::Register::kPositionFeedforward).value_or(nan);
        }
    }

    for (const auto& transmission : transmissions_) {
        transmission->actuator_to_joint();
    }

    for (size_t i = 0; i < actuators_.size(); ++i) {
        RippleInput input;
        input.rotor_position = actuator_states_rotor_position_[i];
        input.effort = *actuators_[i].state_handle_.effort;
        input.feedforward = actuators_[i].commanded_torque_;
        input.output_velocity_ref = *actuators_[i].command_handle_.velocity;
        input.learn = actuators_[i].cmd_mode_ == CommandMode::PVC
           && actuators_[i].is_updated_
           && actuators_[i].setpoint_sync_ == Actuator::SetpointSync::VALID
           && actuator_results_[i].fault == 0;
        actuators_[i].ripple_.update(input);
    }

    // In inactive only read is called -> read needs query new data
    // In active this is done by read() or write() depending on mode
    if (!is_active_)
    {
        std::rotate(send_order_.begin(), send_order_.begin() + 1, send_order_.end());
        for (size_t i = 0; i < num_joints; ++i)
        {
            command_frames_[send_order_[i]] = actuators_[i].controller_->MakeStop();
        }

        if (execution_mode_ == ExecutionMode::PIPELINED) {
            if (!transport_->write(&command_frames_[0], command_frames_.size())) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport write failed");
                return hardware_interface::return_type::ERROR;
            }
        }
        else {
            uint32_t expected_replies = actuators_.size();
            if (!transport_->cycle(&command_frames_[0], command_frames_.size(), replies_frames_, expected_replies, timeout_us_)) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport cycle failed");
                return hardware_interface::return_type::ERROR;
            }
        }
    }
    else {
        if (execution_mode_ == ExecutionMode::PIPELINED) {
            if (!make_cyclic_commands()) {
                return hardware_interface::return_type::ERROR;
            }
            // PIPELINED: fire-and-forget
            if (!transport_->write(&command_frames_[0], command_frames_.size())) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport write failed");
                return hardware_interface::return_type::ERROR;
            }
        }
    }
    
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type MoteusInterface::write(const rclcpp::Time &/*time*/, const rclcpp::Duration& /*period*/)
{
    // Older ROS versions call write in state inactive -> include this if to ensure backwards compatability
    if (!is_active_) return hardware_interface::return_type::OK;
    
    if (execution_mode_ == ExecutionMode::STRICT_SEQUENTIAL) {
        if (!make_cyclic_commands()) {
            return hardware_interface::return_type::ERROR;
        }

        uint32_t expected_replies = actuators_.size();
        if (!transport_->cycle(&command_frames_[0], command_frames_.size(), replies_frames_, expected_replies, timeout_us_)) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport cycle failed");
            return hardware_interface::return_type::ERROR;
        }
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn MoteusInterface::on_configure(const rclcpp_lifecycle::State &/*previous_state*/)
{
    RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "Configuring moteus interface...");

    if (!read_ros_parameters()) { return hardware_interface::CallbackReturn::ERROR; }
    if (!configure_ripple()) { return hardware_interface::CallbackReturn::ERROR; }

    try {
        using namespace mjbots;
        transport_ = std::make_shared<moteus_interface::transport::TransportUSB>();
        if (!transport_->declare_and_read_parameters(get_node()->get_node_parameters_interface()))
        {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport parameter setup failed");
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (!transport_->initialize()) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                         "Moteus-Transport not initialized!");
            return hardware_interface::CallbackReturn::ERROR;
        }

        moteus::PositionMode::Format write_format;
        write_format.position = moteus::kFloat;
        write_format.velocity = moteus::kFloat;
        write_format.feedforward_torque = moteus::kFloat;
        write_format.kp_scale =  moteus::kIgnore;
        write_format.kd_scale =  moteus::kIgnore;
        write_format.maximum_torque =  moteus::kIgnore;
        write_format.stop_position =  moteus::kIgnore;
        write_format.watchdog_timeout =  moteus::kIgnore;
        write_format.velocity_limit =  moteus::kIgnore;
        write_format.accel_limit =  moteus::kIgnore;
        write_format.fixed_voltage_override =  moteus::kIgnore;
        write_format.ilimit_scale =  moteus::kIgnore;
        write_format.fixed_current_override =  moteus::kIgnore;
        write_format.ignore_position_bounds =  moteus::kIgnore;

        moteus::Query::Format read_format;
        read_format.mode = moteus::Resolution::kIgnore;
        read_format.position = moteus::Resolution::kInt16;
        read_format.velocity = moteus::Resolution::kInt16;
        read_format.torque = moteus::Resolution::kInt16;
        read_format.q_current = moteus::Resolution::kIgnore;
        read_format.d_current = moteus::Resolution::kIgnore;
        read_format.abs_position = moteus::Resolution::kIgnore;
        read_format.power = moteus::Resolution::kIgnore;
        read_format.motor_temperature = moteus::Resolution::kIgnore;
        read_format.trajectory_complete = moteus::Resolution::kIgnore;
        read_format.home_state = moteus::Resolution::kIgnore;
        read_format.voltage = moteus::Resolution::kIgnore;
        read_format.temperature = moteus::Resolution::kIgnore;
        read_format.fault = moteus::Resolution::kInt8;
        read_format.aux1_gpio = moteus::Resolution::kIgnore;
        read_format.aux2_gpio = moteus::Resolution::kIgnore;
        read_format.aux1_pwm_input_period_us = moteus::Resolution::kIgnore;
        read_format.aux1_pwm_input_duty_cycle = moteus::Resolution::kIgnore;
        read_format.aux2_pwm_input_period_us = moteus::Resolution::kIgnore;
        read_format.aux2_pwm_input_duty_cycle = moteus::Resolution::kIgnore;
        moteus::Query::ItemFormat encoder0;                 // extra field for secondary encoder
        encoder0.register_number = moteus::Register::kEncoder0Position;
        encoder0.resolution = moteus::Resolution::kInt16;
        read_format.extra[0] = encoder0;

        moteus::Query::Format read_override = read_format;
        moteus::Query::ItemFormat encoder1;                 // extra field for secondary encoder
        encoder1.register_number = moteus::Register::kEncoder1Position;
        encoder1.resolution = moteus::Resolution::kInt16;
        read_override.extra[1] = encoder1;

        // cyclic query with hw_diagnostics: rotor angle and the drive's position loop terms.
        // Extras must be in ascending register order (the library encodes them as one range)
        moteus::Query::Format diagnostics_format = read_format;
        const moteus::Register diagnostic_registers[] = {
            moteus::Register::kPositionKp,
            moteus::Register::kPositionKi,
            moteus::Register::kPositionKd,
            moteus::Register::kPositionFeedforward,
        };
        for (size_t j = 0; j < std::size(diagnostic_registers); ++j)
        {
            diagnostics_format.extra[j].register_number = diagnostic_registers[j];
            diagnostics_format.extra[j].resolution = moteus::Resolution::kInt16;
        }

        size_t num_joints = actuators_.size();
        for (size_t i = 0; i < num_joints; ++i)
        {
            moteus::Controller::Options options;
            options.id = actuators_[i].can_id_;
            options.query_format = hw_diagnostics_ ? diagnostics_format : read_format;
            options.position_format = write_format;
            // options.transport left unset: controller_ is only used to build/parse frames (Make*),
            // never to send them, so Controller::transport() is never invoked. Do not call
            // Set*/Async*/Execute* on controller_ -- that would lazily spin up moteus's own
            // auto-detected transport alongside our custom transport_.
            actuators_[i].controller_ = std::make_shared<moteus::Controller>(options);
            command_frames_[i] = actuators_[i].controller_->MakeStop(&read_override);
        }
        // Startup cycles go out one frame at a time: with all frames batched,
        // the first cycle after opening the port regularly loses replies
        // (suspected fdcanusb overload). The final stop cycle below stays
        // batched as a comparison.
        auto cycle_one_by_one = [this](uint32_t timeout_us) {
            for (size_t i = 0; i < command_frames_.size(); ++i) {
                if (!transport_->cycle(&command_frames_[i], 1, replies_frames_, 1, timeout_us)) {
                    return false;
                }
            }
            return true;
        };

        // reset controller to ensure defined state on startup
        // for our case this is always true, for more flexibility this could be computed based on the last sent commands
        uint32_t expected_replies = num_joints;
        if (!cycle_one_by_one(10000)) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                            "Cycle commands failed");
            return hardware_interface::CallbackReturn::ERROR;
        }
        parse_result_frames();
        if (!watchdog(true)) return hardware_interface::CallbackReturn::ERROR;
        for (size_t i = 0; i < actuators_.size(); ++i)
        {
            const auto& result = actuator_results_[i];
            auto output_position_raw = get_extra_register_value(result, moteus::Register::kEncoder1Position);

            if (!output_position_raw.has_value())
            {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                            "Actuator %s (CAN-ID: %d): Required register kEncoder1Position was not found in the extra array! "
                            "Check your query configuration.",
                            actuators_[i].name_.c_str(), actuators_[i].can_id_);
                return hardware_interface::CallbackReturn::ERROR;
            }

            // Stage the raw reading here; each transmission's home() reads it back via
            // ActuatorPort::home and overwrites it in place with the corrected value
            // (see the dual-use comment on Actuator::home_position_).
            actuators_[i].home_position_ = *output_position_raw;
        }

        for (const auto& transmission : transmissions_) {
            transmission->home();
        }

        for (size_t i = 0; i < actuators_.size(); ++i)
        {
            moteus::OutputExact::Command cmd;
            // No wrap here: home() already wraps in joint space. Wrapping a differential's
            // actuators independently would shift both joints by half a revolution.
            cmd.position = actuators_[i].home_position_;
            command_frames_[i] = actuators_[i].controller_->MakeOutputExact(cmd);
        }

        // Set internal encoder to absolute position
        if (!cycle_one_by_one(10000)) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                            "Cycle commands failed");
            return hardware_interface::CallbackReturn::ERROR;
        }
            
        parse_result_frames();
        if (!watchdog(true)) return hardware_interface::CallbackReturn::ERROR;

        for (size_t i = 0; i < actuators_.size(); ++i)
        {
            command_frames_[i] = actuators_[i].controller_->MakeStop();
        }

        // guarante that transport layer replies before first read() call
        if (execution_mode_ == ExecutionMode::PIPELINED) {
            if (!transport_->write(&command_frames_[0], command_frames_.size())) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport write failed");
                return hardware_interface::CallbackReturn::ERROR;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        else {
            if (!transport_->cycle(&command_frames_[0], command_frames_.size(), replies_frames_, expected_replies, 5000)) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport cycle failed");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        
        RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), 
                    "Moteus-Interface configured: %zu controller ready.", num_joints);

    }
    catch (const std::exception & e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                     "Exception occured during configuration: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoteusInterface::on_activate(const rclcpp_lifecycle::State &/*previous_state*/)
{
    RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "Activating Hardware...");
    for (size_t i = 0; i < joints_.size(); ++i)
    {
        hw_commands_position_[i] = std::numeric_limits<double>::quiet_NaN();
        hw_commands_velocity_[i] = 0;
        hw_commands_torque_ff_[i] = 0;
        hw_commands_effort_[i] = 0;
    }

    if (transport_timing_) {
        transport_->set_timing_enabled(true);
        RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "Transport timing enabled.");
    }

    is_active_ = true;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoteusInterface::on_deactivate(const rclcpp_lifecycle::State &/*previous_state*/)
{
    if (!is_active_) {
        // Already deactivated (e.g. on_shutdown after on_deactivate). Nothing to do.
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "Deactivating Hardware...");
    for (size_t i = 0; i < actuators_.size(); ++i)
    {
        command_frames_[i] = actuators_[i].controller_->MakeStop();
    }
    if (!transport_->write(&command_frames_[0], command_frames_.size())) {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport write failed");
        return hardware_interface::CallbackReturn::ERROR;
    }

    is_active_ = false;
    dump_transport_timing();
    save_ripple();

    return hardware_interface::CallbackReturn::SUCCESS;
}

void MoteusInterface::dump_transport_timing()
{
    // Dump timing log after the hardware is safe
    if (transport_timing_) {
        std::time_t now = std::time(nullptr);
        char ts[32];
        std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", std::localtime(&now));
        const std::string path = std::string("transport_timing_") + ts + ".csv";
        transport_->dump_timing_log(path);
        transport_->set_timing_enabled(false);
    }
}

hardware_interface::CallbackReturn MoteusInterface::on_cleanup(const rclcpp_lifecycle::State &/*previous_state*/)
{
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoteusInterface::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
    RCLCPP_INFO(rclcpp::get_logger("MoteusInterface"), "Shutdown requested, stopping hardware...");
    return on_deactivate(previous_state);
}

// Brake instead of stop: a stopped drive lets the arm fall, brake shorts the phases and damps it.
// Brake mode never runs into the drive watchdog (fw: only position and stay within time out), so
// the drives keep braking after this last frame until the next configure stops them. A drive in
// fault ignores it (only stop leaves fault), an unreachable one ends in its servo.timeout_mode.
//
// ros2_control (jazzy) moves the component to UNCONFIGURED on SUCCESS: no read/write, no mode
// switch anymore. Clearing is_active_ keeps the following on_shutdown (EMERGENCY_OFF, Ctrl-C) from
// sending stop, only on_configure does, i.e. a deliberate restart.
hardware_interface::CallbackReturn MoteusInterface::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Hardware interface encountered an error, braking all drives!");
    if (!transport_) return hardware_interface::CallbackReturn::SUCCESS;

    for (size_t i = 0; i < actuators_.size(); ++i)
    {
        command_frames_[i] = actuators_[i].controller_->MakeBrake();
    }
    if (!transport_->write(&command_frames_[0], command_frames_.size())) {
        // nothing left to try, the drives end in their watchdog
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Transport write failed, brake not sent");
    }

    is_active_ = false;
    dump_transport_timing();

    // also on a failed write: ERROR would finalize the component, which reads as EMERGENCY_OFF
    return hardware_interface::CallbackReturn::SUCCESS;
}

void MoteusInterface::joint_interface_to_joint_physical()
{
    for (size_t i=0; i<joints_.size(); ++i) {
        switch (joints_[i].cmd_mode_)
        {
        case CommandMode::PVC:
            if (joints_[i].interfaces_.position) {
                joint_commands_position_[i] = hw_commands_position_[i];
            }
            else {
                joint_commands_position_[i] = std::numeric_limits<double>::quiet_NaN();
            }

            if (joints_[i].interfaces_.velocity) {
                joint_commands_velocity_[i] = hw_commands_velocity_[i];
            }
            else {
                joint_commands_velocity_[i] = 0;
            }

            if (joints_[i].interfaces_.torque_ff) {
                // NaN passes through std::clamp unchanged and is zeroed on the actuator side
                const double max_effort = joints_[i].limits_.max_effort;
                joint_commands_torque_[i] = std::clamp(hw_commands_torque_ff_[i], -max_effort, max_effort);
            }
            else {
                joint_commands_torque_[i] = 0;
            }
            break;

        case CommandMode::TC:
            joint_commands_position_[i] = std::numeric_limits<double>::quiet_NaN();
            // not sent in TC, only for the friction compensation
            if (joints_[i].interfaces_.friction_velocity && std::isfinite(hw_commands_friction_velocity_[i])) {
                joint_commands_velocity_[i] = hw_commands_friction_velocity_[i];
            }
            else {
                joint_commands_velocity_[i] = 0;
            }
            if (joints_[i].interfaces_.effort) {
                joint_commands_torque_[i] = hw_commands_effort_[i];
            }
            else {
                joint_commands_torque_[i] = 0;
            }
            break;
        
        case CommandMode::IDLE:
            joint_commands_position_[i] = std::numeric_limits<double>::quiet_NaN();
            joint_commands_velocity_[i] = 0;
            joint_commands_torque_[i] = 0;
            break;
        }
    }
}

void MoteusInterface::apply_interfaces_to_joint_flags(
    const std::vector<std::string> &start_interfaces, const std::vector<std::string> &stop_interfaces)
{
    for (size_t i = 0; i < joints_.size(); ++i) {

        for (const auto& interface : start_interfaces) {
            if (interface == joints_[i].name_ + "/position")        joints_[i].interfaces_.position  = true;
            if (interface == joints_[i].name_ + "/velocity")        joints_[i].interfaces_.velocity  = true;
            if (interface == joints_[i].name_ + "/" + HW_IF_TORQUE_FF)  joints_[i].interfaces_.torque_ff = true;
            if (interface == joints_[i].name_ + "/effort")          joints_[i].interfaces_.effort    = true;
            if (interface == joints_[i].name_ + "/" + HW_IF_FRICTION_VELOCITY) joints_[i].interfaces_.friction_velocity = true;
        }

        for (const auto& interface : stop_interfaces) {
            if (interface == joints_[i].name_ + "/position")        joints_[i].interfaces_.position  = false;
            if (interface == joints_[i].name_ + "/velocity")        joints_[i].interfaces_.velocity  = false;
            if (interface == joints_[i].name_ + "/" + HW_IF_TORQUE_FF)  joints_[i].interfaces_.torque_ff = false;
            if (interface == joints_[i].name_ + "/effort")          joints_[i].interfaces_.effort    = false;
            if (interface == joints_[i].name_ + "/" + HW_IF_FRICTION_VELOCITY) joints_[i].interfaces_.friction_velocity = false;
        }
    }
}

bool MoteusInterface::make_cyclic_commands()
{
    using namespace mjbots;
    const size_t num_actuators = actuators_.size();

    std::rotate(send_order_.begin(), send_order_.begin() + 1, send_order_.end());

    // convert joint interfaces to joint physical layer
    joint_interface_to_joint_physical();

    // convert joint physical to actuator physical layer
    for (const auto& transmission : transmissions_) {
        transmission->joint_to_actuator();
    }

    for (size_t i = 0; i < num_actuators; ++i)
    {
        auto& actuator = actuators_[i];
        size_t send_idx = send_order_[i];

        if (actuator.cmd_mode_ == CommandMode::PVC) {
            // standard mode: pos + vel + torque_ff
            // Inactive interfaces are not handled here: joint_interface_to_joint_physical() already
            // replaced them with their defaults (position NaN, velocity 0, torque 0) in the joint
            // physical layer, and the transmission propagates those onto the actuator values.
            moteus::PositionMode::Command cmd;
            if (actuator.setpoint_sync_ == Actuator::SetpointSync::PENDING) {
                cmd.position = actuator_states_position_[i] / (2.0 * M_PI);
                actuator.setpoint_sync_ = Actuator::SetpointSync::SENT;
            } else {
                cmd.position = actuator_commands_position_[i] / (2.0 * M_PI);
            }
            if (std::isnan(actuator_commands_velocity_[i])) {
                cmd.velocity = 0;
            } else {
                cmd.velocity = actuator_commands_velocity_[i] / (2.0 * M_PI);
            }
            if (std::isnan(actuator_commands_torque_[i])) {
                cmd.feedforward_torque = 0;
            } else {
                cmd.feedforward_torque = actuator_commands_torque_[i];
            }

            // friction compensation
            cmd.feedforward_torque += actuator.friction_.compensate(cmd.velocity * (2.0 * M_PI));
            // ripple compensation
            cmd.feedforward_torque += actuator.ripple_.compensate(
                            actuator_states_rotor_position_[i],
                            *actuator.state_handle_.velocity,
                            actuator.ripple_.load());

            actuator.commanded_torque_ = cmd.feedforward_torque;

            command_frames_[send_idx] = actuator.controller_->MakePosition(cmd);
        }
        else if (actuator.cmd_mode_ == CommandMode::TC) {
            moteus::PositionMode::Format write_format_override;
            write_format_override.position = moteus::kIgnore;
            write_format_override.velocity = moteus::kIgnore;
            write_format_override.feedforward_torque = moteus::kFloat;
            write_format_override.kp_scale = moteus::kInt8;
            write_format_override.kd_scale = moteus::kInt8;
            write_format_override.maximum_torque = moteus::kIgnore;
            write_format_override.stop_position = moteus::kIgnore;
            write_format_override.watchdog_timeout = moteus::kIgnore;
            write_format_override.velocity_limit = moteus::kIgnore;
            write_format_override.accel_limit = moteus::kIgnore;
            write_format_override.fixed_voltage_override = moteus::kIgnore;
            write_format_override.ilimit_scale = moteus::kInt8;
            write_format_override.fixed_current_override = moteus::kIgnore;
            write_format_override.ignore_position_bounds = moteus::kIgnore;

            moteus::PositionMode::Command cmd;
            cmd.position = std::numeric_limits<double>::quiet_NaN();
            cmd.velocity = 0;
            if (std::isnan(actuator_commands_torque_[i])) {
                cmd.feedforward_torque = 0;
            } else {
                cmd.feedforward_torque = actuator_commands_torque_[i];
            }
            // friction compensation
            double friction_velocity = actuator_commands_velocity_[i];
            cmd.feedforward_torque += actuator.friction_.compensate(friction_velocity);
            // ripple compensation
            cmd.feedforward_torque += actuator.ripple_.compensate(
                            actuator_states_rotor_position_[i],
                            *actuator.state_handle_.velocity,
                            actuator.ripple_.load());
                            
            actuator.commanded_torque_ = cmd.feedforward_torque;

            cmd.kp_scale = 0;
            cmd.kd_scale = 0;
            cmd.ilimit_scale = 0;

            command_frames_[send_idx] = actuator.controller_->MakePosition(cmd, &write_format_override);
        }
        else if (actuator.cmd_mode_ == CommandMode::IDLE) {
            // in idle hold current position
            moteus::PositionMode::Command cmd;
            if (actuator.setpoint_sync_ == Actuator::SetpointSync::PENDING) {
                cmd.position = actuator_states_position_[i] / (2.0 * M_PI);
                actuator.setpoint_sync_ = Actuator::SetpointSync::SENT;
            }
            else {
                cmd.position = std::numeric_limits<double>::quiet_NaN();
            }
            cmd.velocity = 0;
            cmd.feedforward_torque = 0;
            actuator.commanded_torque_ = cmd.feedforward_torque;

            command_frames_[send_idx] = actuator.controller_->MakePosition(cmd);
        }
        else {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), "Unknown control type");
            return false;
        }
    }

    return true;
}

void MoteusInterface::parse_result_frames()
{
    using namespace mjbots;
    std::fill(actuators_updated_.begin(), actuators_updated_.end(), false);

    for (const auto& frame : replies_frames_)
    {
        auto it = std::find_if(actuators_.begin(), actuators_.end(),
            [&frame](const Actuator& j) { 
                return j.can_id_ == frame.source; 
            }
        );
        if (it != actuators_.end()) 
        {
            size_t actuator_index = std::distance(actuators_.begin(), it);
            
            actuator_results_[actuator_index] = moteus::Query::Parse(frame.data, frame.size);

            actuators_updated_[actuator_index] = true;
        }
    }
    replies_frames_.clear();
}

bool MoteusInterface::watchdog(bool strict)
{
    size_t num_joints = actuators_.size();
    bool ret = true;
    for (size_t i = 0; i < num_joints; ++i) {
        auto& joint = actuators_[i];
        joint.update_status(actuators_updated_[i]);
        
        if (!actuators_updated_[i]) {
            if (strict) {
                RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                         "Actuator %s (CAN-ID: %d) did not respond when requested!", actuators_[i].name_.c_str(), actuators_[i].can_id_);
                ret = false;
            }
            else if (kTransportDebug) {
                // normal builds: the transport's throttled summary already lists missing IDs
                RCLCPP_WARN(rclcpp::get_logger("MoteusInterface"),
                         "Actuator %s (CAN-ID: %d) did not respond", actuators_[i].name_.c_str(), actuators_[i].can_id_);
            }
        }

        if (joint.in_error_state()) {
            RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                         "Actuator %s (CAN-ID: %d) communication error!", actuators_[i].name_.c_str(), actuators_[i].can_id_);
            ret = false;
        }
    }
    return ret;
}

bool MoteusInterface::check_joint_interface(hardware_interface::ComponentInfo joint)
{
    if (joint.command_interfaces.size() != 5){
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Joint %s needs 5 Command-Interfaces!", joint.name.c_str());
        return false;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
        joint.command_interfaces[1].name != hardware_interface::HW_IF_VELOCITY ||
        joint.command_interfaces[2].name != HW_IF_TORQUE_FF                    ||
        joint.command_interfaces[3].name != hardware_interface::HW_IF_EFFORT   ||
        joint.command_interfaces[4].name != HW_IF_FRICTION_VELOCITY)
    {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"),
                    "Joint %s invalid command interface! Expected: position, velocity, torque_ff, effort, friction_velocity.", joint.name.c_str());
        return false;
    }

    if (joint.state_interfaces.size() != 3){
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                    "Joint %s needs 3 state-Interfaces!", joint.name.c_str());
        return false;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
        joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY ||
        joint.state_interfaces[2].name != hardware_interface::HW_IF_EFFORT)
    {
        RCLCPP_FATAL(rclcpp::get_logger("MoteusInterface"), 
                    "Joint %s invalid state interface! Expected: position, velocity, effort.", joint.name.c_str());
        return false;
    }
    return true;
}

bool MoteusInterface::read_ros_parameters()
{
    auto node = get_node();
    if (!node)
    {
        RCLCPP_ERROR(get_logger(), "Framework-managed node not available");
        return false;
    }

    // declare only once; on subsequent on_configure() calls, just re-read the current value
    auto declare_or_get = [&node](const std::string & name, auto default_value)
    {
        if (!node->has_parameter(name))
        {
            return node->declare_parameter(name, default_value);
        }
        return node->get_parameter(name).get_value<decltype(default_value)>();
    };

    std::string execution_mode_str;

    try
    {
        execution_mode_str = declare_or_get("execution_mode", std::string("auto"));
        transport_timing_ = declare_or_get("time_transport", false);
        timeout_us_ = static_cast<uint32_t>(
            declare_or_get("timeout_transport_us", 0));
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "Error reading parameters: %s", e.what());
        return false;
    }

    if (execution_mode_str == "auto") {
        execution_mode_ = ExecutionMode::STRICT_SEQUENTIAL;
        RCLCPP_INFO(get_logger(), "No execution_mode specified. Using default: STRICT_SEQUENTIAL");
    }
    else if (execution_mode_str == "pipelined") {
        execution_mode_ = ExecutionMode::PIPELINED;
        RCLCPP_INFO(get_logger(), "Execution Mode: pipelined");
    }
    else if (execution_mode_str == "strict_sequential") {
        execution_mode_ = ExecutionMode::STRICT_SEQUENTIAL;
        RCLCPP_INFO(get_logger(), "Execution Mode: strict_sequential");
    }
    else {
        RCLCPP_ERROR(get_logger(),
            "execution_mode must be 'pipelined' or 'strict_sequential', got '%s'", execution_mode_str.c_str());
        return false;
    }

    if (timeout_us_ == 0) {
        if (execution_mode_ == ExecutionMode::STRICT_SEQUENTIAL)
        {
            RCLCPP_ERROR(get_logger(),
                "'timeout_transport_us' must be explicitly set in STRICT_SEQUENTIAL mode.");
            return false;
        }
        else // PIPELINED
        {
            RCLCPP_WARN(get_logger(),
                "'timeout_transport_us' not set — defaulting to 0. This might be problematic "
                "depending on the used transport layer! Check the specific behavior!");
        }
    }

    RCLCPP_INFO(get_logger(), "Transport Timing: %s", transport_timing_ ? "true" : "false");

    return true;
}

bool MoteusInterface::configure_ripple()
{
    auto node = get_node();
    if (!node)
    {
        RCLCPP_ERROR(get_logger(), "Framework-managed node not available");
        return false;
    }
    const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    auto present = [&](const std::string& name) { return node->has_parameter(name) || overrides.count(name) > 0; };
    auto declare_or_get = [&node](const std::string& name, auto default_value)
    {
        if (!node->has_parameter(name))
        {
            return node->declare_parameter(name, default_value);
        }
        return node->get_parameter(name).get_value<decltype(default_value)>();
    };

    try
    {
        RippleParams common;
        common.sample_time = info_.rw_rate > 0 ? 1.0 / info_.rw_rate : 0.0;
        common.learning_enabled = declare_or_get("ripple.learning_enabled", true);
        common.hats = static_cast<int>(declare_or_get("ripple.hats", int64_t{15}));
        common.spread = declare_or_get("ripple.spread", 3.0);
        common.time_constant = declare_or_get("ripple.time_constant", 30.0);
        common.bias_time_constant = declare_or_get("ripple.bias_time_constant", 0.5);
        common.load_cutoff = declare_or_get("ripple.load_cutoff", 0.5);
        common.f_lo = declare_or_get("ripple.f_lo", 1.0);
        common.f_fade_start = declare_or_get("ripple.f_fade_start", 25.0);
        common.f_fade_end = declare_or_get("ripple.f_fade_end", 50.0);
        common.lead_time = declare_or_get("ripple.lead_time", 0.0);
        const double max_fraction = declare_or_get("ripple.max_fraction", 0.05);
        ripple_common_ = common;
        ripple_max_fraction_ = max_fraction;
        ripple_state_file_ = declare_or_get("ripple.state_file", std::string{});
        if (ripple_state_file_.empty())
        {
            RCLCPP_WARN(get_logger(), "No 'ripple.state_file': the learned ripple state is not saved");
        }

        for (auto& a : actuators_)
        {
            const std::string prefix = "ripple." + a.name_ + ".";
            // an actuator without orders gets no ripple compensation
            if (!present(prefix + "orders"))
            {
                RCLCPP_INFO(get_logger(), "Actuator %s: no ripple compensation", a.name_.c_str());
                a.ripple_ = Ripple();
                continue;
            }

            const int64_t can_id = declare_or_get(prefix + "can_id", int64_t{a.can_id_});
            if (can_id != a.can_id_)
            {
                RCLCPP_ERROR(get_logger(), "Actuator %s: ripple state is for CAN-ID %ld, actuator has %d",
                    a.name_.c_str(), static_cast<long>(can_id), a.can_id_);
                return false;
            }

            RippleParams p = common;
            for (const int64_t r : declare_or_get(prefix + "orders", std::vector<int64_t>{}))
            {
                p.orders.push_back(static_cast<int>(r));
            }
            p.f_hi = declare_or_get(prefix + "f_hi", 10.0);
            p.gear_ratio = a.gear_ratio_;
            p.limit = a.effort_limit_;
            p.max = max_fraction * a.effort_limit_;
            if (present(prefix + "coefficients"))
            {
                p.coefficients = declare_or_get(prefix + "coefficients", std::vector<double>{});
            }
            p.learned_time = declare_or_get(prefix + "learned_time", 0.0);
            const std::string hash = declare_or_get(prefix + "config_hash", std::string{});
            if (!hash.empty() && hash != ripple_config_hash(p))
            {
                RCLCPP_WARN(get_logger(), "Actuator %s: ripple structure changed since the state was saved, starting from zero",
                    a.name_.c_str());
                p.coefficients.clear();
                p.learned_time = 0.0;
            }

            if (!(max_fraction >= 0.0 && max_fraction <= 1.0) || !a.ripple_.configure(p))
            {
                RCLCPP_ERROR(get_logger(),
                    "Actuator %s: invalid ripple parameters (sample time %f s, %zu orders, %zu coefficients, "
                    "expected 0 or hats * 2 * orders)",
                    a.name_.c_str(), p.sample_time, p.orders.size(), p.coefficients.size());
                return false;
            }
            RCLCPP_INFO(get_logger(),
                "Actuator %s ripple: %zu orders, gear ratio %.3f, load grid +-%.2f Nm, max %.3f Nm, learned %.0f s%s",
                a.name_.c_str(), p.orders.size(), p.gear_ratio, p.limit, p.max, p.learned_time,
                p.learning_enabled ? "" : ", learning off");
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(get_logger(), "Error reading ripple parameters: %s", e.what());
        return false;
    }
    return true;
}

void MoteusInterface::save_ripple() const
{
    if (ripple_state_file_.empty()) return;

    bool learned = false;
    for (const auto& a : actuators_)
    {
        if (!a.ripple_.params().orders.empty() && a.ripple_.learned_time() != a.ripple_.params().learned_time) learned = true;
    }
    if (!learned) return;

    const RippleParams& c = ripple_common_;
    std::ostringstream out;
    out << "# Ripple learner of moteus_interface: structure and learned state. Not installed, loaded and written back from the\n"
        << "# source tree by robotarm.launch.py (ripple.state_file). Commit it after a good session.\n"
        << get_node()->get_name() << ":\n"
        << "  ros__parameters:\n"
        << "    ripple:\n"
        << "      learning_enabled: " << (c.learning_enabled ? "true" : "false") << "\n"
        << "      hats: " << c.hats << "\n"
        << "      spread: " << yaml_double(c.spread) << "\n"
        << "      time_constant: " << yaml_double(c.time_constant) << "  # s of learning time\n"
        << "      bias_time_constant: " << yaml_double(c.bias_time_constant) << "  # s, tracker of the slow, non-periodic part of the error\n"
        << "      f_lo: " << yaml_double(c.f_lo) << "  # Hz\n"
        << "      load_cutoff: " << yaml_double(c.load_cutoff) << "  # Hz, 2nd order low pass of the effort for the load table\n"
        << "      f_fade_start: " << yaml_double(c.f_fade_start) << "  # Hz ripple frequency, compensation faded out from here\n"
        << "      f_fade_end: " << yaml_double(c.f_fade_end) << "  # Hz, fully off\n"
        << "      max_fraction: " << yaml_double(ripple_max_fraction_) << "  # clamp of the compensation, fraction of the actuator effort limit\n"
        << "      lead_time: " << yaml_double(c.lead_time) << "  # s, rotor angle lead for the command delay\n"
        << "\n"
        << "      # per actuator: can_id is a check, not a key. coefficients/learned_time/config_hash are written by the learner\n";

    for (const auto& a : actuators_)
    {
        const RippleParams& p = a.ripple_.params();
        if (p.orders.empty()) continue;
        out << "      " << a.name_ << ":\n"
            << "        can_id: " << a.can_id_ << "\n"
            << "        orders: [";
        for (size_t k = 0; k < p.orders.size(); ++k) out << (k ? ", " : "") << p.orders[k];
        out << "]\n"
            << "        f_hi: " << yaml_double(p.f_hi) << "\n"
            << "        config_hash: \"" << ripple_config_hash(p) << "\"\n"
            << "        learned_time: " << yaml_double(a.ripple_.learned_time()) << "\n"
            << "        coefficients: [  # [hat][order][sin, cos], Nm\n";
        const auto& theta = a.ripple_.coefficients();
        const size_t row = 2 * p.orders.size();
        for (size_t i = 0; i < theta.size(); ++i)
        {
            out << (i % row == 0 ? "          " : " ") << yaml_double(theta[i])
                << (i + 1 == theta.size() ? "]\n" : (i % row == row - 1 ? ",\n" : ","));
        }
    }

    // atomic: a crash while writing never leaves a half written file
    const std::string tmp = ripple_state_file_ + ".tmp";
    {
        std::ofstream f(tmp, std::ios::trunc);
        f << out.str();
        f.close();
        if (!f)
        {
            RCLCPP_ERROR(get_logger(), "Could not write the ripple state to %s", tmp.c_str());
            std::remove(tmp.c_str());
            return;
        }
    }
    if (std::rename(tmp.c_str(), ripple_state_file_.c_str()) != 0)
    {
        RCLCPP_ERROR(get_logger(), "Could not replace %s with the new ripple state", ripple_state_file_.c_str());
        std::remove(tmp.c_str());
        return;
    }
    RCLCPP_INFO(get_logger(), "Saved the ripple state to %s", ripple_state_file_.c_str());
}

}