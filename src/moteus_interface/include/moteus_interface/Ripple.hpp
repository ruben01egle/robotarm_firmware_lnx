#ifndef MOTEUS_INTERFACE_RIPPLE_HPP
#define MOTEUS_INTERFACE_RIPPLE_HPP

#include <cstddef>
#include <vector>

namespace moteus_interface
{

// load grid: hats + 2 points at limit * sinh(spread * u) / sinh(spread), u linear in [-1, 1], outer two dropped
std::vector<double> ripple_knots(int hats, double spread, double limit);

struct HatWeights
{
    std::size_t g = 0;  // phi_g = h, phi_g+1 = 1 - h, all other hats 0
    double h = 1.0;
};

// held outside the grid: g is clamped to [0, n - 2]
HatWeights hat_weights(const std::vector<double>& knots, double load);

struct RippleParams
{
    std::vector<int> orders;            // per mechanical rotor revolution
    double gear_ratio = 1.0;            // rotor revolutions per output revolution, negative if encoder0 turns opposite
    int hats = 15;
    double spread = 3.0;
    double limit = 0.0;                 // Nm, load grid spans +-limit
    double max = 0.0;                   // Nm, clamp of the compensation
    double sample_time = 0.002;         // s
    double time_constant = 30.0;        // s of learning time
    double bias_time_constant = 0.5;    // s
    double load_cutoff = 0.5;           // Hz
    double f_lo = 1.0;                  // Hz ripple frequency, learning band
    double f_hi = 10.0;                 // Hz
    double f_fade_start = 25.0;         // Hz, compensation faded out from here
    double f_fade_end = 50.0;           // Hz, fully off
    double lead_time = 0.0;             // s, command to torque delay
    bool learning_enabled = true;
    std::vector<double> coefficients;   // [hat][order][sin, cos], empty = zeros
    double learned_time = 0.0;          // s, restored with the coefficients
};

struct RippleInput
{
    double rotor_position = 0.0;            // rad, measured
    double effort = 0.0;                    // Nm, reported by the drive
    double feedforward = 0.0;               // Nm, sent feedforward with all compensations
    double output_velocity_ref = 0.0;       // rad/s, output side, sent with the matching frame
    bool learn = false;                     // position mode and drive not saturated
};

class Ripple
{
public:
    Ripple() = default;

    // rejects invalid params and keeps the previous ones
    bool configure(const RippleParams& params);
    static bool valid(const RippleParams& params);

    void set_learning(bool learning) { learning_ = learning; }
    bool learning() const { return learning_; }

    // read path, every sample: load filter always, learning only when gated
    void update(const RippleInput& input);

    // write path: model at the predicted rotor angle and the given (low-passed) load
    double compensate(double rotor_position, double output_velocity, double load) const;

    // clears load filter, reference history and bias, keeps the coefficients
    void reset();

    const RippleParams& params() const { return params_; }
    const std::vector<double>& knots() const { return knots_; }
    const std::vector<double>& coefficients() const { return theta_; }
    double load() const { return load_; }
    double bias() const { return bias_; }
    double learned_time() const { return learned_time_; }

private:
    RippleParams params_;
    std::vector<double> knots_;
    std::vector<double> theta_;
    std::size_t n_b_ = 0;
    double mu_ = 0.0;
    double w_b_ = 0.0;

    double b0_ = 1.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0;
    double z1_ = 0.0, z2_ = 0.0;
    bool filter_init_ = false;
    double load_ = 0.0;

    double rotor_velocity_ref_prev_ = 0.0;
    bool ref_init_ = false;

    double bias_ = 0.0;
    double learned_time_ = 0.0;
    bool learning_ = false;

    std::vector<double> sin_, cos_;
    std::vector<char> open_;
};

}

#endif
