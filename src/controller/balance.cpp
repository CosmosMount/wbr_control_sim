#include "wbr_control/controller/balance.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace controller
{

void lqr_solver::update(float llen, float rlen, const float ref_x[10], const float obs_x[10], const chassis_config& cfg)
{
        std::memset(tout, 0, sizeof(tout));
        if (!std::isfinite(llen) || !std::isfinite(rlen)) return;
        for (int i = 0; i < 10; ++i)
            if (!std::isfinite(ref_x[i]) || !std::isfinite(obs_x[i])) return;
        llen = clamp(llen, cfg.lmin, cfg.lmax);
        rlen = clamp(rlen, cfg.lmin, cfg.lmax);

        const float (*table)[6] = k_lqr_low;
        if (mode == lqr_mode::high)
        {
            table = k_lqr_high;
        }
        else if (mode == lqr_mode::spin)
        {
            table = k_lqr_spin;
        }

        const float width = cfg.lqr_blend_width;
        const float mix = width > 0.0f ? clamp(((llen + rlen) * 0.5f - cfg.lswitch) / width + 0.5f, 0.0f, 1.0f) : 0.0f;
        float kbuf[40] = {};
        for (int i = 0; i < 40; ++i)
        {
            float blended[6];
            const float* row = table[i];
            if (width > 0.0f && mode != lqr_mode::spin)
            {
                for (int j = 0; j < 6; ++j)
                    blended[j] = k_lqr_low[i][j] + mix * (k_lqr_high[i][j] - k_lqr_low[i][j]);
                row = blended;
            }
            kbuf[i] = row[0] + row[1] * llen + row[2] * rlen + row[3] * llen * llen +
                      row[4] * llen * rlen + row[5] * rlen * rlen;
        }

        float err[10] = {};
        for (int i = 0; i < 10; ++i)
        {
            err[i] = obs_x[i] - ref_x[i];
        }

        for (int i = 0; i < 4; ++i)
        {
            float temp = 0.0f;
            for (int j = 0; j < 10; ++j)
            {
                temp += kbuf[i * 10 + j] * err[j];
            }
            tout[i] = temp;
        }

        tout[0] = clamp(tout[0], -cfg.twheel_max, cfg.twheel_max);
        tout[1] = clamp(tout[1], -cfg.twheel_max, cfg.twheel_max);
        tout[2] = clamp(tout[2], -cfg.thip_max, cfg.thip_max);
        tout[3] = clamp(tout[3], -cfg.thip_max, cfg.thip_max);
    }

void odometry::reset()
{
        x = 0.0f;
        v = 0.0f;
        az = 0.0f;
        std::memset(x_hat_, 0, sizeof(x_hat_));
        std::memcpy(p_, p_init_, sizeof(p_));
    }

void odometry::update(const float quaternion[4], const float acc[3], float vel_meas, float yaw, float dt,
                      bool wheel_valid)
{
    if (!std::isfinite(dt) || dt <= 0.0f || dt > 0.02f) return;
    float a_world[3] = {};
    quat_rotate_vec(quaternion, acc, a_world);
    az = a_world[2]; // World vertical specific force, includes gravity.
    const float a_raw = a_world[0] * std::cos(yaw) + a_world[1] * std::sin(yaw);
    const float dt2 = dt * dt;
    const float f[9] = {1, dt, 0.5f * dt2, 0, 1, dt, 0, 0, 1};
    float predicted[3] = {}, fp[9] = {}, pp[9] = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            predicted[i] += f[i * 3 + j] * x_hat_[j];
            for (int k = 0; k < 3; ++k) fp[i * 3 + j] += f[i * 3 + k] * p_[k * 3 + j];
        }
    // Continuous white jerk discretization. PSD at every supported dt;
    // acceleration variance grows by 0.5 per nominal 1 ms, as in the baseline.
    const float dt3 = dt2 * dt, dt4 = dt3 * dt, dt5 = dt4 * dt;
    const float q[9] = {dt5/20, dt4/8, dt3/6, dt4/8, dt3/3, dt2/2, dt3/6, dt2/2, dt};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            for (int k = 0; k < 3; ++k) pp[i * 3 + j] += fp[i * 3 + k] * f[j * 3 + k];
            pp[i * 3 + j] += 500.0f * q[i * 3 + j];
        }
    std::memcpy(x_hat_, predicted, sizeof(predicted));
    std::memcpy(p_, pp, sizeof(pp));
    auto correct = [&](int index, float measurement, float variance, float innovation_limit) {
        const float innovation = clamp(measurement - x_hat_[index], -innovation_limit, innovation_limit);
        const float s = p_[index * 3 + index] + variance;
        float gain[3], m[9] = {}, mp[9] = {}, posterior[9] = {};
        for (int i = 0; i < 3; ++i)
        {
            gain[i] = p_[i * 3 + index] / s;
            x_hat_[i] += gain[i] * innovation;
            m[i * 3 + i] = 1.0f;
            m[i * 3 + index] -= gain[i];
        }
        // Joseph covariance update; a missing sensor performs no correction.
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k) mp[i * 3 + j] += m[i * 3 + k] * p_[k * 3 + j];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
            {
                for (int k = 0; k < 3; ++k) posterior[i * 3 + j] += mp[i * 3 + k] * m[j * 3 + k];
                posterior[i * 3 + j] += gain[i] * variance * gain[j];
            }
        std::memcpy(p_, posterior, sizeof(posterior));
    };
    if (wheel_valid && std::isfinite(vel_meas)) correct(1, vel_meas, 0.1f, k_max_velocity_innovation);
    if (std::isfinite(a_raw)) correct(2, clamp(a_raw, -k_max_forward_accel, k_max_forward_accel), 50.0f, k_max_accel_innovation);
    x = x_hat_[0];
    v = x_hat_[1];
}

void command_fusion::reset(const chassis_config& cfg)
{
        msg_ = {};
        msg_.len = cfg.lmin;
        move_enabled_ = false;
        space_prev_ = false;
        space_armed_ = false;
        enter_prev_ = false;
        enter_armed_ = false;
        jump_prev_ = false;
        stair_prev_ = false;
        yaw_slope_.set_default(0.0f);
        yaw_slope_.set_path(0.006f);
        len_target_ = cfg.lmin;
        yaw_ref_initialized_ = false;
        yaw_active_prev_ = false;
        planar_valid_prev_ = false;
    }

void command_fusion::update(const input_snapshot_t& input, const msg_pendulum_t& pendulum, const msg_ins_t& ins,
                const chassis_config& cfg, float dt)
{
        if (!std::isfinite(dt) || dt <= 0.0f || dt > 0.02f) return;
        const float previous_v = msg_.v;
        float target_v = 0.0f;
        const float max_velocity = std::fabs(cfg.max_cmd_velocity);
        if (input.w && !input.s)
        {
            target_v = max_velocity;
        }
        else if (input.s && !input.w)
        {
            target_v = -max_velocity;
        }
        else
        {
            target_v = 0.0f;
        }
        const bool braking = target_v == 0.0f || target_v * previous_v < 0.0f || std::fabs(target_v) < std::fabs(previous_v);
        const float rate = braking ? cfg.max_cmd_decel : cfg.max_cmd_accel;
        msg_.v = previous_v + clamp(target_v - previous_v, -rate * dt, rate * dt);
        msg_.a = (msg_.v - previous_v) / dt;

        const bool yaw_active = input.a != input.d;
        if (!yaw_ref_initialized_)
        {
            msg_.yaw = ins.total_yaw;
            yaw_ref_initialized_ = true;
        }

        const float max_yaw_rate = std::fabs(cfg.max_cmd_yaw_rate);
        const float target_yaw_rate = input.a == input.d ? 0.0f : (input.a ? max_yaw_rate : -max_yaw_rate);
        yaw_slope_.set_path(cfg.max_cmd_yaw_accel * dt);
        yaw_slope_.update_val(target_yaw_rate);
        if (input.q)
        {
            len_target_ = cfg.lmin;
        }
        if (input.e)
        {
            len_target_ = cfg.lmid;
        }
        if (input.f)
        {
            len_target_ = cfg.lmax;
        }

        msg_.stop = false;
        if (!enter_armed_)
        {
            if (!input.enter)
            {
                enter_armed_ = true;
            }
        }
        else if (input.enter && !enter_prev_)
        {
            move_enabled_ = !move_enabled_;
            msg_.stop = !move_enabled_;
        }
        enter_prev_ = input.enter;

        // Space is a direct, edge-triggered jump command.  It is intentionally
        // independent of the normal walking enable latch.
        msg_.jump = input.jump && !jump_prev_;
        // The FSM treats stair as a command edge and owns the persistent
        // stair-climbing state, matching the wbr_2026 controller.
        msg_.stair = input.stair && !stair_prev_;
        // Shift is a level command: hold it to use the spin LQR and release it
        // to return to the normal controller.
        msg_.spin = input.shift;
        jump_prev_ = input.jump;
        stair_prev_ = input.stair;

        msg_.move = move_enabled_;
        msg_.dyaw = yaw_slope_.value();
        msg_.len = len_target_;

        const bool planar = pendulum.planar_valid && move_enabled_;
        if (!planar || !planar_valid_prev_)
        {
            msg_.x = pendulum.x;
            msg_.yaw = ins.total_yaw;
            yaw_slope_.set_default(0.0f);
            msg_.dyaw = 0.0f;
            if (!move_enabled_) msg_.v = msg_.a = 0.0f;
        }
        else
        {
            msg_.x = clamp(msg_.x + msg_.v * dt, pendulum.x - cfg.max_position_error,
                           pendulum.x + cfg.max_position_error);
            msg_.yaw += msg_.dyaw * dt;
        }
        planar_valid_prev_ = planar;
        yaw_active_prev_ = yaw_active;
    }

const msg_cmd_t& command_fusion::msg() const
{ return msg_; }

}  // namespace controller
