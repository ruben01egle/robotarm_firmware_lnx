#include <gtest/gtest.h>

#include "moteus_interface/CommandMode.hpp"

using moteus_interface::ActiveInterfaces;
using moteus_interface::CommandMode;
using moteus_interface::mode_of_active_interfaces;

namespace
{

ActiveInterfaces make(bool position, bool velocity, bool torque_ff, bool effort, bool friction_velocity = false)
{
    ActiveInterfaces a;
    a.position = position;
    a.velocity = velocity;
    a.torque_ff = torque_ff;
    a.effort = effort;
    a.friction_velocity = friction_velocity;
    return a;
}

}

TEST(CommandMode, EmptySetIsIdle)
{
    CommandMode mode = CommandMode::TC;
    ASSERT_TRUE(mode_of_active_interfaces(ActiveInterfaces{}, mode));
    EXPECT_EQ(mode, CommandMode::IDLE);
}

TEST(CommandMode, EffortAloneIsTorqueControl)
{
    CommandMode mode = CommandMode::IDLE;
    ASSERT_TRUE(mode_of_active_interfaces(make(false, false, false, true), mode));
    EXPECT_EQ(mode, CommandMode::TC);
}

TEST(CommandMode, EffortWithFrictionVelocityIsTorqueControl)
{
    CommandMode mode = CommandMode::IDLE;
    ASSERT_TRUE(mode_of_active_interfaces(make(false, false, false, true, true), mode));
    EXPECT_EQ(mode, CommandMode::TC);
}

TEST(CommandMode, FrictionVelocityAloneIsInvalid)
{
    CommandMode mode = CommandMode::IDLE;
    EXPECT_FALSE(mode_of_active_interfaces(make(false, false, false, false, true), mode));
    EXPECT_EQ(mode, CommandMode::IDLE);
}

// all 32 combinations: any non-empty subset of {position, velocity, torque_ff} is PVC,
// anything that combines one of them with a torque group interface is invalid,
// friction_velocity needs effort
TEST(CommandMode, AllCombinations)
{
    for (int bits = 0; bits < 32; ++bits) {
        const bool pos = bits & 1, vel = bits & 2, ff = bits & 4, eff = bits & 8, fv = bits & 16;
        const ActiveInterfaces a = make(pos, vel, ff, eff, fv);
        const bool any_pv = pos || vel || ff;
        const bool any_tc = eff || fv;
        const bool invalid = (any_pv && any_tc) || (fv && !eff);

        SCOPED_TRACE(testing::Message() << "pos=" << pos << " vel=" << vel << " ff=" << ff << " eff=" << eff
                                        << " fv=" << fv);

        EXPECT_EQ(a.valid(), !invalid);

        CommandMode mode = CommandMode::IDLE;
        const bool ok = mode_of_active_interfaces(a, mode);
        if (invalid) {
            EXPECT_FALSE(ok);
        } else if (any_pv) {
            ASSERT_TRUE(ok);
            EXPECT_EQ(mode, CommandMode::PVC);
        } else if (eff) {
            ASSERT_TRUE(ok);
            EXPECT_EQ(mode, CommandMode::TC);
        } else {
            ASSERT_TRUE(ok);
            EXPECT_EQ(mode, CommandMode::IDLE);
        }
    }
}

TEST(CommandMode, InvalidSetLeavesModeUntouched)
{
    CommandMode mode = CommandMode::PVC;
    EXPECT_FALSE(mode_of_active_interfaces(make(true, false, false, true), mode));
    EXPECT_EQ(mode, CommandMode::PVC);
}

TEST(CommandMode, Equality)
{
    EXPECT_EQ(make(true, true, false, false), make(true, true, false, false));
    EXPECT_NE(make(true, true, false, false), make(true, false, false, false));
    EXPECT_NE(make(false, false, true, false), make(false, false, false, true));
    EXPECT_NE(make(false, false, false, true, true), make(false, false, false, true));
}
