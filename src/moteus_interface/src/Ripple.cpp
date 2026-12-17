#include "moteus_interface/Ripple.hpp"

#include <algorithm>
#include <cmath>

namespace moteus_interface
{

namespace
{

constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kAccelRatio = 0.5;     // learn only while |a_ref| <= kAccelRatio * |v_ref|
constexpr double kEpsilon = 1e-6;

double fade(double f, double start, double end)
{
    if (f <= start) return 1.0;
    if (f >= end) return 0.0;
    return (end - f) / (end - start);
}

bool is_finite(double x) { return std::isfinite(x); }

}

std::vector<double> ripple_knots(int hats, double spread, double limit)
{
    std::vector<double> knots;
    if (hats < 2) return knots;
    knots.reserve(hats);
    for (int i = 1; i <= hats; ++i) {
        const double u = -1.0 + 2.0 * i / (hats + 1);
        knots.push_back(limit * std::sinh(spread * u) / std::sinh(spread));
    }
    return knots;
}

HatWeights hat_weights(const std::vector<double>& knots, double load)
{
    const std::size_t n = knots.size();
    if (n < 2 || !(load > knots.front())) return {0, 1.0};
    if (load >= knots.back()) return {n - 2, 0.0};
    const std::size_t g = static_cast<std::size_t>(std::upper_bound(knots.begin(), knots.end(), load) - knots.begin()) - 1;
    return {g, (knots[g + 1] - load) / (knots[g + 1] - knots[g])};
}

bool Ripple::valid(const RippleParams& p)
{
    if (p.orders.empty() || p.hats < 2 || !(is_finite(p.gear_ratio) && p.gear_ratio != 0.0)) return false;
    for (const int r : p.orders) {
        if (r <= 0) return false;
    }
    if (!(is_finite(p.spread) && p.spread > 0.0 && is_finite(p.limit) && p.limit > 0.0 && is_finite(p.max) && p.max >= 0.0))
        return false;
    if (!(is_finite(p.sample_time) && p.sample_time > 0.0 &&
          is_finite(p.time_constant) && p.time_constant > 0.0 &&
          is_finite(p.bias_time_constant) && p.bias_time_constant > 0.0))
        return false;
    if (!(is_finite(p.load_cutoff) && p.load_cutoff > 0.0 && p.load_cutoff < 0.5 / p.sample_time)) return false;
    if (!(is_finite(p.f_lo) && is_finite(p.f_hi) && p.f_lo > 0.0 && p.f_lo < p.f_hi)) return false;
    if (!(is_finite(p.f_fade_start) && is_finite(p.f_fade_end) && p.f_fade_start >= 0.0 && p.f_fade_start < p.f_fade_end))
        return false;
    if (!(is_finite(p.lead_time) && p.lead_time >= 0.0 && is_finite(p.learned_time) && p.learned_time >= 0.0)) return false;
    const std::size_t size = static_cast<std::size_t>(p.hats) * 2 * p.orders.size();
    if (!p.coefficients.empty() && p.coefficients.size() != size) return false;
    return std::all_of(p.coefficients.begin(), p.coefficients.end(), is_finite);
}

bool Ripple::configure(const RippleParams& params)
{
    if (!valid(params)) return false;
    params_ = params;
    knots_ = ripple_knots(params.hats, params.spread, params.limit);
    n_b_ = 2 * params.orders.size();
    theta_ = params.coefficients.empty() ? std::vector<double>(params.hats * n_b_, 0.0) : params.coefficients;
    learned_time_ = params.learned_time;
    learning_ = params.learning_enabled;

    // per order the weights settle with ~time_constant of learning time, at the mean h^2 + (1 - h)^2 = 2/3
    mu_ = 16.0 * params.orders.size() / (3.0 * params.time_constant / params.sample_time);
    w_b_ = params.sample_time / params.bias_time_constant;

    // 2nd order Butterworth, bilinear with prewarp
    const double k = std::tan(M_PI * params.load_cutoff * params.sample_time);
    const double norm = 1.0 / (1.0 + M_SQRT2 * k + k * k);
    b0_ = k * k * norm;
    b1_ = 2.0 * b0_;
    b2_ = b0_;
    a1_ = 2.0 * (k * k - 1.0) * norm;
    a2_ = (1.0 - M_SQRT2 * k + k * k) * norm;

    sin_.assign(params.orders.size(), 0.0);
    cos_.assign(params.orders.size(), 0.0);
    open_.assign(params.orders.size(), 0);
    reset();
    return true;
}

void Ripple::reset()
{
    z1_ = z2_ = 0.0;
    filter_init_ = false;
    load_ = 0.0;
    rotor_velocity_ref_prev_ = 0.0;
    ref_init_ = false;
    bias_ = 0.0;
}

void Ripple::update(const RippleInput& in)
{
    if (theta_.empty()) return;

    // rotor reference speed and its derivative, tracked every sample
    const double v_ref = params_.gear_ratio * in.output_velocity_ref;
    double a_ref = 0.0;
    bool a_valid = false;
    if (is_finite(v_ref)) {
        if (ref_init_) {
            a_ref = (v_ref - rotor_velocity_ref_prev_) / params_.sample_time;
            a_valid = true;
        }
        rotor_velocity_ref_prev_ = v_ref;
        ref_init_ = true;
    } else {
        ref_init_ = false;
    }

    if (!is_finite(in.effort)) return;
    if (!filter_init_) {
        // steady state at the first sample
        z2_ = (b2_ - a2_) * in.effort;
        z1_ = (b1_ - a1_) * in.effort + z2_;
        filter_init_ = true;
    }
    load_ = b0_ * in.effort + z1_;
    z1_ = b1_ * in.effort - a1_ * load_ + z2_;
    z2_ = b2_ * in.effort - a2_ * load_;

    if (!learning_ || !in.learn || !a_valid) return;
    if (!(is_finite(in.rotor_position) && is_finite(in.feedforward))) return;
    const double v = std::abs(v_ref);
    if (std::abs(a_ref) > kAccelRatio * v) return;

    const std::size_t n_orders = params_.orders.size();
    std::size_t n_open = 0;
    for (std::size_t k = 0; k < n_orders; ++k) {
        const double f = params_.orders[k] * v / kTwoPi;
        open_[k] = f >= params_.f_lo && f <= params_.f_hi;
        n_open += open_[k];
    }
    if (n_open == 0) return;

    const auto [g, h] = hat_weights(knots_, load_);
    const double q = in.rotor_position;
    const double* lo = &theta_[g * n_b_];
    const double* hi = &theta_[(g + 1) * n_b_];

    // y_hat = U theta with U = [phi_i(load) g_b(q)]_(i,b): only hats g, g+1 are non-zero
    double y_hat = 0.0;
    for (std::size_t k = 0; k < n_orders; ++k) {
        const double phase = params_.orders[k] * q;
        sin_[k] = std::sin(phase);
        cos_[k] = std::cos(phase);
        y_hat += sin_[k] * (h * lo[2 * k] + (1.0 - h) * hi[2 * k])
               + cos_[k] * (h * lo[2 * k + 1] + (1.0 - h) * hi[2 * k + 1]);
    }
    if (std::abs(y_hat) > params_.max) return;

    // e = y - U_bar theta_bar with U_bar = [U 1], theta_bar = [theta; b]: the applied U theta is in the sent feedforward
    const double e = in.effort - in.feedforward - bias_;

    // w = mu / (eps + U Gamma U^T), U Gamma U^T = n_open (h^2 + (1 - h)^2)
    const double w = mu_ / (kEpsilon + n_open * (h * h + (1.0 - h) * (1.0 - h)));

    // theta += Gamma U^T w e: U^T is zero outside hats g, g+1, Gamma drops the closed orders
    double* lo_w = &theta_[g * n_b_];
    double* hi_w = &theta_[(g + 1) * n_b_];
    for (std::size_t k = 0; k < n_orders; ++k) {
        if (!open_[k]) continue;
        lo_w[2 * k] += w * e * h * sin_[k];
        lo_w[2 * k + 1] += w * e * h * cos_[k];
        hi_w[2 * k] += w * e * (1.0 - h) * sin_[k];
        hi_w[2 * k + 1] += w * e * (1.0 - h) * cos_[k];
    }

    // bias: the entry of theta_bar with regressor 1, own step w_b
    bias_ += w_b_ * e;
    learned_time_ += params_.sample_time;
}

double Ripple::compensate(double rotor_position, double output_velocity, double load) const
{
    if (theta_.empty() || !is_finite(rotor_position) || !is_finite(output_velocity) || !is_finite(load)) return 0.0;

    const double rotor_velocity = params_.gear_ratio * output_velocity;
    const auto [g, h] = hat_weights(knots_, load);
    const double q = rotor_position + rotor_velocity * params_.lead_time;
    const double f_rot = std::abs(rotor_velocity) / kTwoPi;
    const double* lo = &theta_[g * n_b_];
    const double* hi = &theta_[(g + 1) * n_b_];

    // y_hat = sum_r alpha_r U_r theta_r at the predicted angle, U as in update()
    double y_hat = 0.0;
    for (std::size_t k = 0; k < params_.orders.size(); ++k) {
        const double alpha = fade(params_.orders[k] * f_rot, params_.f_fade_start, params_.f_fade_end);
        if (alpha == 0.0) continue;
        const double phase = params_.orders[k] * q;
        y_hat += alpha * (std::sin(phase) * (h * lo[2 * k] + (1.0 - h) * hi[2 * k])
                        + std::cos(phase) * (h * lo[2 * k + 1] + (1.0 - h) * hi[2 * k + 1]));
    }
    return std::clamp(y_hat, -params_.max, params_.max);
}

}
