#include "wbr_control/controller/support_control.hpp"
#include "wbr_control/controller/math.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace controller
{
namespace
{
constexpr double rho = 2.0, input_weight = 0.05, slew_weight = 0.10;
constexpr double weights[4] = {1600, 16, 400, 4};
bool valid_config(const support_config& c)
{
    for (float v : {c.mass, c.roll_inertia, c.half_track, c.gravity, c.period, c.force_max,
                    c.force_rate, c.roll_limit, c.bandwidth, c.height_disturbance_max,
                    c.roll_disturbance_max, c.activation_time, c.tolerance})
        if (!std::isfinite(v) || v <= 0) return false;
    return c.period >= .002f && c.period <= .02f && c.bandwidth <= 80 &&
           c.max_iterations > 0 && c.max_iterations <= 1000 &&
           std::isfinite(c.deadline_ms) && c.deadline_ms >= 0 && c.tolerance <= .02f;
}
bool valid_sample(const support_sample& s)
{
    for (float v : s.x) if (!std::isfinite(v)) return false;
    if (!std::isfinite(s.reference) || !std::isfinite(s.hmin) || !std::isfinite(s.hmax) || s.hmin >= s.hmax) return false;
    for (int i = 0; i < 2; ++i)
        if (!std::isfinite(s.lower[i]) || !std::isfinite(s.upper[i]) || !std::isfinite(s.baseline[i]) ||
            s.lower[i] < 0 || s.lower[i] > s.upper[i]) return false;
    return true;
}
}

void axis_leso::reset(float position, float velocity)
{ state_[0] = position; state_[1] = velocity; state_[2] = 0; }

void axis_leso::update(float measurement, float known_acceleration, float dt, float w, float limit)
{
    // Forward Euler continuous LESO. The public integration path enforces w*dt <= .1.
    const float e = measurement - state_[0];
    const float position = state_[0] + dt * (state_[1] + 3*w*e);
    const float velocity = state_[1] + dt * (known_acceleration + state_[2] + 3*w*w*e);
    state_[2] = clamp(state_[2] + dt*w*w*w*e, -limit, limit);
    state_[0] = position; state_[1] = velocity;
}

bool support_mpc::configure(const support_config& cfg)
{
    configured_ = false;
    if (!valid_config(cfg)) return false;
    cfg_ = cfg;
    scale_ = cfg.mass * cfg.gravity * .5;
    prediction_.fill(0); hessian_.fill(0); constraints_.fill(0);
    for (int k = 0; k < horizon; ++k)
    {
        for (int j = 0; j <= k; ++j)
            for (int side = 0; side < 2; ++side)
            {
                const int col = 2*j+side;
                const double bz = scale_/cfg.mass;
                const double br = scale_*cfg.half_track/cfg.roll_inertia*(side == 0 ? 1 : -1);
                prediction_[(4*k+0)*nv+col] = (k-j+.5)*cfg.period*cfg.period*bz;
                prediction_[(4*k+1)*nv+col] = cfg.period*bz;
                prediction_[(4*k+2)*nv+col] = (k-j+.5)*cfg.period*cfg.period*br;
                prediction_[(4*k+3)*nv+col] = cfg.period*br;
            }
        for (int state = 0; state < 4; ++state)
        {
            const double weight = weights[state]*(k == horizon-1 ? 5 : 1);
            const double* row = &prediction_[(4*k+state)*nv];
            for (int i = 0; i < nv; ++i)
                for (int j = 0; j < nv; ++j) hessian_[i*nv+j] += 2*weight*row[i]*row[j];
        }
        for (int side = 0; side < 2; ++side)
        {
            const int i = 2*k+side;
            hessian_[i*nv+i] += 2*input_weight;
            constraints_[i*nv+i] = 1;
            constraints_[(nv+i)*nv+i] = 1;
            hessian_[i*nv+i] += 2*slew_weight;
            if (k > 0)
            {
                constraints_[(nv+i)*nv+i-2] = -1;
                hessian_[(i-2)*nv+i-2] += 2*slew_weight;
                hessian_[i*nv+i-2] -= 2*slew_weight;
                hessian_[(i-2)*nv+i] -= 2*slew_weight;
            }
        }
        for (int j = 0; j < nv; ++j)
        {
            constraints_[(2*nv+2*k)*nv+j] = prediction_[(4*k)*nv+j]/.2;
            constraints_[(2*nv+2*k+1)*nv+j] = prediction_[(4*k+2)*nv+j]/.3;
        }
    }
    factor_ = hessian_;
    for (int i = 0; i < nv; ++i)
        for (int j = 0; j < nv; ++j)
            for (int r = 0; r < nc; ++r) factor_[i*nv+j] += rho*constraints_[r*nv+i]*constraints_[r*nv+j];
    // In-place Cholesky factor; this runs only on configuration/reset of the robot.
    for (int i = 0; i < nv; ++i)
        for (int j = 0; j <= i; ++j)
        {
            double value = factor_[i*nv+j];
            for (int k = 0; k < j; ++k) value -= factor_[i*nv+k]*factor_[j*nv+k];
            if (i == j)
            {
                if (!(value > 1e-12) || !std::isfinite(value)) return false;
                factor_[i*nv+j] = std::sqrt(value);
            }
            else factor_[i*nv+j] = value/factor_[j*nv+j];
        }
    configured_ = true; reset(); return true;
}

void support_mpc::reset() { warm_.fill(1); }

support_result support_mpc::solve(const support_sample& s, const float disturbance[2], const float previous[2])
{
    support_result result;
    result.status = mpc_status::invalid;
    if (!configured_ || !valid_sample(s)) return result;
    for (int i = 0; i < 2; ++i)
        if (!std::isfinite(disturbance[i]) || !std::isfinite(previous[i])) return result;
    const auto start = std::chrono::steady_clock::now();
    std::array<double, nv> linear{}, u{}, rhs{};
    std::array<double, nc> lower{}, upper{}, z{}, dual{}, cu{}, old_z{};
    for (int i = 0; i < nv; ++i) { linear[i] = -2*input_weight; u[i] = warm_[std::min(i+2,nv-2+i%2)]; }
    const double delta = cfg_.force_rate*cfg_.period/scale_;
    for (int k = 0; k < horizon; ++k)
    {
        const double time = (k+1)*cfg_.period;
        const double free[4] = {s.x[0]+time*s.x[1]+.5*time*time*(disturbance[0]-cfg_.gravity),
                               s.x[1]+time*(disturbance[0]-cfg_.gravity),
                               s.x[2]+time*s.x[3]+.5*time*time*disturbance[1], s.x[3]+time*disturbance[1]};
        for (int state = 0; state < 4; ++state)
        {
            const double error = free[state]-(state == 0 ? s.reference : 0);
            const double weight = weights[state]*(k == horizon-1 ? 5 : 1);
            for (int i = 0; i < nv; ++i) linear[i] += 2*weight*prediction_[(4*k+state)*nv+i]*error;
        }
        for (int side = 0; side < 2; ++side)
        {
            const int i = 2*k+side;
            lower[i] = s.lower[side]/scale_;
            upper[i] = std::min(s.upper[side],cfg_.force_max)/scale_;
            lower[nv+i] = -delta; upper[nv+i] = delta;
            if (k == 0)
            {
                lower[nv+i] += previous[side]/scale_; upper[nv+i] += previous[side]/scale_;
                linear[i] -= 2*slew_weight*previous[side]/scale_;
                if (std::max(lower[i], lower[nv+i]) > std::min(upper[i],upper[nv+i]))
                { result.status = mpc_status::infeasible_bounds; return result; }
            }
        }
        lower[2*nv+2*k] = (s.hmin-free[0])/.2;
        upper[2*nv+2*k] = (s.hmax-free[0])/.2;
        lower[2*nv+2*k+1] = (-cfg_.roll_limit-free[2])/.3;
        upper[2*nv+2*k+1] = (cfg_.roll_limit-free[2])/.3;
    }
    for (int r = 0; r < nc; ++r)
    {
        if (lower[r] > upper[r]) { result.status = mpc_status::infeasible_bounds; return result; }
        for (int j = 0; j < nv; ++j) z[r] += constraints_[r*nv+j]*u[j];
        z[r] = std::clamp(z[r],lower[r],upper[r]);
    }
    result.status = mpc_status::iteration_limit;
    for (int iteration = 0; iteration < cfg_.max_iterations; ++iteration)
    {
        for (int i = 0; i < nv; ++i)
        {
            rhs[i] = -linear[i];
            for (int r = 0; r < nc; ++r) rhs[i] += rho*constraints_[r*nv+i]*(z[r]-dual[r]);
        }
        for (int i = 0; i < nv; ++i)
        {
            for (int j = 0; j < i; ++j) rhs[i] -= factor_[i*nv+j]*rhs[j];
            rhs[i] /= factor_[i*nv+i];
        }
        for (int i = nv-1; i >= 0; --i)
        {
            u[i] = rhs[i];
            for (int j = i+1; j < nv; ++j) u[i] -= factor_[j*nv+i]*u[j];
            u[i] /= factor_[i*nv+i];
        }
        bool finite = true;
        for (double value : u) finite = finite && std::isfinite(value);
        if (!finite) { result.status = mpc_status::invalid; break; }
        double primal = 0, dual_residual = 0;
        old_z = z;
        for (int r = 0; r < nc; ++r)
        {
            cu[r] = 0;
            for (int j = 0; j < nv; ++j) cu[r] += constraints_[r*nv+j]*u[j];
            finite = finite && std::isfinite(cu[r]);
            z[r] = std::clamp(cu[r]+dual[r],lower[r],upper[r]);
            dual[r] += cu[r]-z[r];
            primal = std::max(primal,std::fabs(cu[r]-z[r]));
        }
        for (int i = 0; i < nv; ++i)
        {
            double residual = 0;
            for (int r = 0; r < nc; ++r) residual += rho*constraints_[r*nv+i]*(z[r]-old_z[r]);
            finite = finite && std::isfinite(residual);
            dual_residual = std::max(dual_residual,std::fabs(residual));
        }
        result.iterations = iteration+1;
        result.primal = static_cast<float>(primal); result.dual = static_cast<float>(dual_residual);
        result.solve_us = std::chrono::duration<float,std::micro>(std::chrono::steady_clock::now()-start).count();
        if (!finite || !std::isfinite(primal) || !std::isfinite(dual_residual)) { result.status = mpc_status::invalid; break; }
        if (cfg_.deadline_ms > 0 && result.solve_us > 1000*cfg_.deadline_ms)
        { result.status = mpc_status::deadline; break; }
        if (primal < cfg_.tolerance && dual_residual < cfg_.tolerance)
        { result.status = mpc_status::solved; break; }
    }
    if (result.status == mpc_status::solved)
    {
        warm_ = u;
        for (int i = 0; i < 2; ++i) result.force[i] = clamp(static_cast<float>(u[i]*scale_),s.lower[i],std::min(s.upper[i],cfg_.force_max));
    }
    else reset();
    return result;
}

bool support_controller::configure(const support_config& cfg)
{
    cfg_ = cfg; configured_ = mpc_.configure(cfg); reset(); return configured_;
}
void support_controller::reset()
{
    result_ = {}; previous_[0] = previous_[1] = planned_[0] = planned_[1] = 0;
    initialized_ = applied_valid_ = false; elapsed_ = healthy_time_ = 0; mpc_.reset();
}
void support_controller::applied_force(float left, float right)
{
    applied_valid_ = std::isfinite(left) && std::isfinite(right);
    if (applied_valid_) { previous_[0] = left; previous_[1] = right; }
}

support_result support_controller::update(const support_sample& s, float dt)
{
    if (!configured_ || cfg_.mode == support_mode::disabled || !s.eligible || !valid_sample(s) ||
        !applied_valid_ || !std::isfinite(dt) || dt <= 0 || cfg_.bandwidth*dt > .1f ||
        s.lower[0] > cfg_.force_max || s.lower[1] > cfg_.force_max)
    { reset(); return result_; }
    if (!initialized_)
    {
        height_observer_.reset(s.x[0],s.x[1]); roll_observer_.reset(s.x[2],s.x[3]);
        planned_[0] = previous_[0]; planned_[1] = previous_[1];
        initialized_ = true; elapsed_ = cfg_.period;
    }
    else if (cfg_.leso_enabled)
    {
        height_observer_.update(s.x[0],(previous_[0]+previous_[1])/cfg_.mass-cfg_.gravity,
                                dt,cfg_.bandwidth,cfg_.height_disturbance_max);
        roll_observer_.update(s.x[2],cfg_.half_track*(previous_[0]-previous_[1])/cfg_.roll_inertia,
                              dt,cfg_.bandwidth,cfg_.roll_disturbance_max);
    }
    healthy_time_ += dt; elapsed_ += dt;
    const float blend = clamp(healthy_time_/cfg_.activation_time,0,1);
    const float disturbances[2] = {cfg_.leso_enabled ? height_observer_.disturbance() : 0,
                                  cfg_.leso_enabled ? roll_observer_.disturbance() : 0};
    float compensation[2] = {blend*disturbances[0],blend*disturbances[1]};
    if (cfg_.mpc_enabled && elapsed_ >= cfg_.period)
    {
        elapsed_ = 0;
        result_ = mpc_.solve(s,compensation,previous_);
        if (result_.status == mpc_status::solved)
        { planned_[0] = result_.force[0]; planned_[1] = result_.force[1]; }
    }
    result_.blend = blend;
    result_.disturbance[0] = disturbances[0]; result_.disturbance[1] = disturbances[1];
    result_.applied = cfg_.mode == support_mode::active;
    result_.rate_override = false;
    for (int i = 0; i < 2; ++i)
    {
        float desired = s.baseline[i];
        if (cfg_.mpc_enabled && result_.status == mpc_status::solved)
            desired += blend*(planned_[i]-desired);
        else if (!cfg_.mpc_enabled && cfg_.leso_enabled)
            desired -= .5f*cfg_.mass*compensation[0] + (i == 0 ? 1 : -1)*.5f*cfg_.roll_inertia/cfg_.half_track*compensation[1];
        // Fast-loop force feasibility is checked even between MPC solutions.
        const float hard_upper = std::min(s.upper[i],cfg_.force_max);
        const float lo = std::max(s.lower[i],previous_[i]-cfg_.force_rate*dt);
        const float hi = std::min(hard_upper,previous_[i]+cfg_.force_rate*dt);
        result_.force[i] = lo <= hi ? clamp(desired,lo,hi) : clamp(desired,s.lower[i],hard_upper);
        result_.rate_override = result_.rate_override || lo > hi;
    }
    applied_valid_ = false; // No prediction with an invented or stale applied input.
    return result_;
}
}
