#pragma once

#include <array>
#include <cstdint>

namespace controller
{
enum class support_mode : std::uint8_t { disabled, shadow, active };
enum class mpc_status : std::uint8_t { idle, solved, iteration_limit, deadline, invalid, infeasible_bounds };

struct support_config
{
    support_mode mode = support_mode::disabled;
    bool mpc_enabled = true;
    bool leso_enabled = true;
    // Frozen h=0.24 m posture, from tests/artifacts/support_verification.json.
    float mass = 15.5189162f;
    float roll_inertia = 0.50854391f;
    float half_track = 0.22455f;
    float gravity = 9.81f;
    float period = 0.01f;
    float force_max = 180.0f;         // per side total vertical force, N
    float force_rate = 1500.0f;       // per side N/s
    float roll_limit = 0.30f;
    float bandwidth = 18.0f;          // continuous LESO poles at -bandwidth, rad/s
    float height_disturbance_max = 3.0f; // m/s^2
    float roll_disturbance_max = 8.0f;   // rad/s^2
    float activation_time = 0.25f;
    int max_iterations = 120;
    float deadline_ms = 0.75f;        // 0 disables wall clock deadline for deterministic tests
    float tolerance = 0.002f;         // dimensionless ADMM primal/dual residual
};

struct support_sample
{
    float x[4] = {}; // h, dh, roll, droll; h is mean vertical hip-to-wheel distance
    float reference = 0.2f;
    float hmin = 0.16f, hmax = 0.36f;
    float lower[2] = {}, upper[2] = {180, 180};
    float baseline[2] = {}; // existing controller's total vertical support request
    bool eligible = false; // NORMAL, dual contact, valid geometry, small angles/rates
};

struct support_result
{
    float force[2] = {};
    float disturbance[2] = {};
    float blend = 0.0f;
    float primal = 0.0f, dual = 0.0f, solve_us = 0.0f;
    int iterations = 0;
    mpc_status status = mpc_status::idle;
    bool applied = false;
    bool rate_override = false; // current hard force box no longer intersects slew box
};

class axis_leso
{
public:
    void reset(float position, float velocity);
    void update(float measurement, float known_acceleration, float dt, float bandwidth, float disturbance_limit);
    float disturbance() const { return state_[2]; }
private:
    float state_[3] = {};
};

// Fixed-size condensed QP: 15 stages, 2 inputs, exact-ZOH double integrators.
// Constraints cover per-side total force, force slew, predicted height and roll.
class support_mpc
{
public:
    static constexpr int horizon = 15;
    bool configure(const support_config& cfg);
    void reset();
    support_result solve(const support_sample& sample, const float disturbance[2], const float previous_force[2]);
private:
    static constexpr int nv = 2*horizon, nc = 6*horizon;
    support_config cfg_{};
    bool configured_ = false;
    double scale_ = 1;
    std::array<double, 4*horizon*nv> prediction_{};
    std::array<double, nv*nv> hessian_{}, factor_{};
    std::array<double, nc*nv> constraints_{};
    std::array<double, nv> warm_{};
};

class support_controller
{
public:
    bool configure(const support_config& cfg);
    void reset();
    support_result update(const support_sample& sample, float dt);
    // Call once after final VMC allocation, using the same geometry and spring convention.
    void applied_force(float left, float right);
    const support_result& diagnostics() const { return result_; }
private:
    support_config cfg_{};
    support_mpc mpc_{};
    axis_leso height_observer_{}, roll_observer_{};
    support_result result_{};
    float previous_[2] = {};
    float elapsed_ = 0, healthy_time_ = 0;
    float planned_[2] = {};
    bool initialized_ = false, applied_valid_ = false, configured_ = false;
};
}
