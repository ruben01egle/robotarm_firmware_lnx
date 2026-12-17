#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "moteus_interface/Friction.hpp"

using moteus_interface::Friction;
using moteus_interface::FrictionParams;

namespace
{

constexpr double EPS = 1e-12;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

FrictionParams params(double coulomb, double viscous, double smoothing_velocity, double max)
{
    FrictionParams p;
    p.coulomb = coulomb;
    p.viscous = viscous;
    p.smoothing_velocity = smoothing_velocity;
    p.max = max;
    return p;
}

Friction make(const FrictionParams& p)
{
    Friction f;
    EXPECT_TRUE(f.configure(p));
    return f;
}

}

TEST(Friction, DefaultCompensatesNothing)
{
    const Friction f;
    for (const double v : {-1.0, 0.0, 1.0}) {
        EXPECT_EQ(f.compensate(v), 0.0) << v;
    }
}

TEST(Friction, CoulombAndViscous)
{
    const Friction f = make(params(1.8, 3.0, 0.02, 100.0));
    const double v = 0.3;
    EXPECT_NEAR(f.compensate(v), 1.8 * std::tanh(v / 0.02) + 3.0 * v, EPS);
    EXPECT_NEAR(f.compensate(-v), -f.compensate(v), EPS);
}

TEST(Friction, ZeroAtStandstill)
{
    const Friction f = make(params(1.8, 3.0, 0.02, 100.0));
    EXPECT_EQ(f.compensate(0.0), 0.0);
}

TEST(Friction, SmoothingAroundZero)
{
    const Friction f = make(params(1.0, 0.0, 0.02, 100.0));
    EXPECT_NEAR(f.compensate(0.02), std::tanh(1.0), EPS);
    EXPECT_GT(f.compensate(0.2), 0.999);
    EXPECT_LT(std::abs(f.compensate(0.001)), 0.06);
}

TEST(Friction, ClampedToMax)
{
    const Friction f = make(params(1.8, 3.0, 0.02, 3.5));
    EXPECT_EQ(f.compensate(2.5), 3.5);
    EXPECT_EQ(f.compensate(-2.5), -3.5);
    EXPECT_LT(f.compensate(0.3), 3.5);
}

TEST(Friction, ZeroMaxCompensatesNothing)
{
    const Friction f = make(params(1.8, 3.0, 0.02, 0.0));
    EXPECT_EQ(f.compensate(1.0), 0.0);
}

TEST(Friction, NonFiniteVelocityGivesZero)
{
    const Friction f = make(params(1.8, 3.0, 0.02, 3.5));
    EXPECT_EQ(f.compensate(kNaN), 0.0);
    EXPECT_EQ(f.compensate(kInf), 0.0);
    EXPECT_EQ(f.compensate(-kInf), 0.0);
}

TEST(Friction, RejectsInvalidParamsAndKeepsPrevious)
{
    Friction f = make(params(1.0, 1.0, 0.02, 2.0));
    const double before = f.compensate(0.5);

    for (const auto& p : {params(-1.0, 1.0, 0.02, 2.0), params(1.0, -1.0, 0.02, 2.0),
                          params(1.0, 1.0, 0.0, 2.0), params(1.0, 1.0, -0.02, 2.0),
                          params(1.0, 1.0, 0.02, -2.0), params(kNaN, 1.0, 0.02, 2.0),
                          params(1.0, kInf, 0.02, 2.0), params(1.0, 1.0, kNaN, 2.0),
                          params(1.0, 1.0, 0.02, kInf)}) {
        EXPECT_FALSE(Friction::valid(p));
        EXPECT_FALSE(f.configure(p));
    }
    EXPECT_EQ(f.compensate(0.5), before);
}
