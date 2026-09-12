#include "wbr_control/controller/leg.hpp"

#include <cmath>
#include <limits>

namespace controller
{

pid::pid(const pid_params& params)
    : pid(params.kp, params.ki, params.kd, params.max_out, params.max_i_out, params.mode)
{
    }

pid::pid(float kp, float ki, float kd, float max_out, float max_i_out, pid_mode mode)
    : kp_(kp), ki_(ki), kd_(kd), max_out_(max_out), max_i_out_(max_i_out), mode_(mode)
{
    }

void pid::tuning(float kp, float ki, float kd)
{
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }

void pid::clear()
{
        i_term_ = 0.0f;
        last_fdb_ = 0.0f;
        result_ = 0.0f;
    }

void pid::update_result(float vel)
{
        const float err = ref - fdb;
        p_result_ = kp_ * err;
        if (mode_ == pid_mode::dvel)
        {
            d_result_ = kd_ * vel;
        }
        else
        {
            d_result_ = kd_ * (fdb - last_fdb_);
        }
        i_term_ += ki_ * err;
        i_term_ = clamp(i_term_, -max_i_out_, max_i_out_);
        result_ = clamp(p_result_ + i_term_ + d_result_, -max_out_, max_out_);
        last_fdb_ = fdb;
    }

slope::slope(float val, float path)
    : val_(val), inc_path_(path), dec_path_(path)
{}

void slope::set_default(float val)
{ val_ = val; }

void slope::set_path(float path)
{
        inc_path_ = path;
        dec_path_ = path;
    }

void slope::set_asymmetric(float inc, float dec)
{
        inc_path_ = inc;
        dec_path_ = dec;
    }

float slope::update_val(float target)
{
        const float delta = target - val_;
        if ((delta >= 0.0f && delta < inc_path_) || (delta < 0.0f && delta > -dec_path_))
        {
            val_ = target;
        }
        else if (target < val_)
        {
            val_ -= dec_path_;
        }
        else
        {
            val_ += inc_path_;
        }
        return val_;
    }

float slope::value() const
{ return val_; }

link_solver::link_solver(bool reverse, int j1_motor_idx, int j4_motor_idx, const chassis_config& cfg)
    : reverse_(reverse), j1_motor_idx_(j1_motor_idx), j4_motor_idx_(j4_motor_idx), cfg_(cfg)
{
    }

void link_solver::solve(float pitch, float dpitch, float az, const motor_feedback& j1, const motor_feedback& j4)
{
        valid_ = false;
        const float inputs[] = {pitch, dpitch, az, j1.q, j1.dq, j1.tau, j4.q, j4.dq, j4.tau};
        for (float value : inputs)
            if (!std::isfinite(value)) { reset_tracking(); return; }
        const float j1_q = j1.q - cfg_.motor_zero_rad[j1_motor_idx_];
        const float j4_q = j4.q - cfg_.motor_zero_rad[j4_motor_idx_];

        const float phi1 = reverse_ ? (k_pi - j1_q) : (k_pi + j1_q);
        const float phi4 = reverse_ ? (-j4_q) : j4_q;
        const float dphi1 = reverse_ ? (-j1.dq) : j1.dq;
        const float dphi4 = reverse_ ? (-j4.dq) : j4.dq;
        const float joint1_tor = reverse_ ? (-j1.tau) : j1.tau;
        const float joint4_tor = reverse_ ? (-j4.tau) : j4.tau;

        resolve(phi1, phi4);
        if (!valid_) { reset_tracking(); return; }

        const float qdot[2] = {dphi1, dphi4};
        float xdot[2] = {};
        vmc_vel_cal(qdot, xdot);
        calc_spring_force(dphi1, dphi4);

        len_ = len_kin_;
        dlen_ = xdot[0];
        phi_ = phi_kin_;
        dphi_ = xdot[1];

        if (!phi_init_)
        {
            total_phi_ = phi_;
            last_phi_ = phi_;
            phi_init_ = true;
        }
        else
        {
            total_phi_ += loop_clamp(phi_ - last_phi_, -k_pi, k_pi);
            last_phi_ = phi_;
        }

        alpha_ = loop_clamp(phi_ - 0.5f * k_pi + pitch, -k_pi, k_pi);
        dalpha_ = dphi_ + dpitch;
        alpha_eq_ = cfg_.alpha_eq_coeff[0] + cfg_.alpha_eq_coeff[1] * len_ +
                    cfg_.alpha_eq_coeff[2] * len_ * len_;

        const float treal[2] = {joint1_tor, joint4_tor};
        float trev[2] = {};
        vmc_rev_cal(trev, treal);
        freal_ = trev[0];
        treal_hip_ = trev[1];

        const float cos_alpha = std::cos(alpha_);
        const float sin_alpha = std::sin(alpha_);
        const float p = (trev[0] + fs_) * cos_alpha;
        const float ddlen = dlen_ - prev_dlen_;
        const float ddalpha = dalpha_ - prev_dalpha_;
        const float zw = (az - k_gravity) - ddlen * cos_alpha + 2.0f * dlen_ * dalpha_ * sin_alpha +
                         len_ * ddalpha * sin_alpha + len_ * dalpha_ * dalpha_ * cos_alpha;
        n_ = p + cfg_.mwheel * k_gravity + cfg_.mwheel * zw;
        const float dt = cfg_.control_dt;
        if (derivative_init_)
        {
            const float gain = dt / (cfg_.contact_filter_tau + dt);
            ddlen_filtered_ += gain * (ddlen / dt - ddlen_filtered_);
            ddalpha_filtered_ += gain * (ddalpha / dt - ddalpha_filtered_);
        }
        derivative_init_ = true;
        const float zw_corrected = (az - k_gravity) - ddlen_filtered_ * cos_alpha +
            2.0f * dlen_ * dalpha_ * sin_alpha + len_ * ddalpha_filtered_ * sin_alpha +
            len_ * dalpha_ * dalpha_ * cos_alpha;
        n_corrected_ = p + cfg_.mwheel * (k_gravity + zw_corrected);
        const float solved[] = {len_, dlen_, phi_, dphi_, alpha_, dalpha_, fs_, n_, n_corrected_, freal_, treal_hip_};
        for (float value : solved) valid_ = valid_ && std::isfinite(value);

        neutral_ = std::fabs(alpha_) < 0.5f;
        flat_ = (phi_ >= 2.5f && phi_ <= 3.1f);
        prev_dlen_ = dlen_;
        prev_dalpha_ = dalpha_;
    }

void link_solver::reset_tracking()
{
        prev_dlen_ = 0.0f;
        prev_dalpha_ = 0.0f;
        last_phi_ = phi_kin_;
        total_phi_ = phi_kin_;
        phi_init_ = false;
        fs_ = 0.0f;
        n_ = 0.0f;
        n_corrected_ = 0.0f;
        derivative_init_ = false;
        ddlen_filtered_ = ddalpha_filtered_ = 0.0f;
        flat_ = false;
        neutral_ = false;
    }

void link_solver::vmc_cal(const float f[2], float t[2]) const
{
        if (!valid_ || !std::isfinite(f[0]) || !std::isfinite(f[1])) { t[0] = t[1] = 0.0f; return; }
        t[0] = jt_mat_[0] * f[0] + jt_mat_[1] * f[1];
        t[1] = jt_mat_[2] * f[0] + jt_mat_[3] * f[1];
    }

void link_solver::resolve(float phi1, float phi4)
{
        valid_ = false;
        if (!std::isfinite(cfg_.control_dt) || cfg_.control_dt <= 0.0f || cfg_.control_dt > 0.02f ||
            cfg_.l1 <= 0.0f || cfg_.l2 <= 0.0f) return;
        phi1_ = phi1;
        phi4_ = phi4;

        const float sin1 = std::sin(phi1_);
        const float cos1 = std::cos(phi1_);
        const float sin4 = std::sin(phi4_);
        const float cos4 = std::cos(phi4_);

        const float xdb = cfg_.l1 * (cos4 - cos1);
        const float ydb = cfg_.l1 * (sin4 - sin1);
        const float a0 = 2.0f * cfg_.l2 * xdb;
        const float b0 = 2.0f * cfg_.l2 * ydb;
        const float c0 = xdb * xdb + ydb * ydb;

        const float radicand = a0 * a0 + b0 * b0 - c0 * c0;
        if (!std::isfinite(radicand) || radicand <= 1e-10f) return;
        u2_ = 2.0f * std::atan2(b0 + std::sqrt(radicand), a0 + c0);

        coor_b_[0] = cfg_.l1 * cos1;
        coor_b_[1] = cfg_.l1 * sin1;
        coor_c_[0] = coor_b_[0] + cfg_.l2 * std::cos(u2_);
        coor_c_[1] = coor_b_[1] + cfg_.l2 * std::sin(u2_);
        coor_d_[0] = cfg_.l1 * cos4;
        coor_d_[1] = cfg_.l1 * sin4;
        u3_ = k_pi + std::atan2(coor_d_[1] - coor_c_[1], coor_d_[0] - coor_c_[0]);

        phi_kin_ = std::atan2(coor_c_[1], coor_c_[0]);
        len_kin_ = std::sqrt(coor_c_[0] * coor_c_[0] + coor_c_[1] * coor_c_[1]);

        const float sin32 = std::sin(u3_ - u2_);
        const float sin12 = std::sin(phi1_ - u2_);
        const float sin34 = std::sin(u3_ - phi4_);
        const float cos03 = std::cos(phi_kin_ - u3_);
        const float cos02 = std::cos(phi_kin_ - u2_);
        const float sin03 = std::sin(phi_kin_ - u3_);
        const float sin02 = std::sin(phi_kin_ - u2_);
        if (len_kin_ < 1e-4f || std::fabs(sin32) < 0.01f ||
            std::fabs(sin12) < 0.01f || std::fabs(sin34) < 0.01f) return;

        j_mat_[0] = cfg_.l1 * sin03 * sin12 / sin32;
        j_mat_[1] = cfg_.l1 * sin02 * sin34 / sin32;
        j_mat_[2] = cfg_.l1 * cos03 * sin12 / (sin32 * len_kin_);
        j_mat_[3] = cfg_.l1 * cos02 * sin34 / (sin32 * len_kin_);

        jt_mat_[0] = j_mat_[0];
        jt_mat_[1] = j_mat_[2];
        jt_mat_[2] = j_mat_[1];
        jt_mat_[3] = j_mat_[3];

        jt_inv_mat_[0] = -cos02 / (sin12 * cfg_.l1);
        jt_inv_mat_[1] = cos03 / (sin34 * cfg_.l1);
        jt_inv_mat_[2] = sin02 * len_kin_ / (sin12 * cfg_.l1);
        jt_inv_mat_[3] = -sin03 * len_kin_ / (sin34 * cfg_.l1);
        valid_ = true;
        for (int i = 0; i < 4; ++i)
            valid_ = valid_ && std::isfinite(j_mat_[i]) && std::isfinite(jt_inv_mat_[i]);

    }

void link_solver::calc_spring_force(float dphi1, float dphi4)
{
        const float cos1 = std::cos(phi1_);
        const float sin1 = std::sin(phi1_);
        const float cos2 = std::cos(u2_);
        const float sin2 = std::sin(u2_);
        const float px = cos1 * cfg_.spring_p1[0] - sin1 * cfg_.spring_p1[1];
        const float py = sin1 * cfg_.spring_p1[0] + cos1 * cfg_.spring_p1[1];
        const float qx_rel = cos2 * cfg_.spring_p2[0] - sin2 * cfg_.spring_p2[1];
        const float qy_rel = sin2 * cfg_.spring_p2[0] + cos2 * cfg_.spring_p2[1];
        const float qx = cfg_.l1 * cos1 + qx_rel;
        const float qy = cfg_.l1 * sin1 + qy_rel;

        const float dpqx = qx - px;
        const float dpqy = qy - py;
        const float ls = std::sqrt(dpqx * dpqx + dpqy * dpqy + cfg_.spring_transverse_span*cfg_.spring_transverse_span);
        if (ls < 1e-5f)
        {
            fs_ = 0.0f;
            return;
        }

        const float s23 = std::sin(u2_ - u3_);
        if (std::fabs(s23) < 0.05f)
        {
            fs_ = 0.0f;
            return;
        }

        const float inv_l2s23 = 1.0f / (cfg_.l2 * s23);
        const float dphi2_dphi1 = cfg_.l1 * std::sin(u3_ - phi1_) * inv_l2s23;
        const float dphi2_dphi4 = cfg_.l1 * std::sin(phi4_ - u3_) * inv_l2s23;

        const float dpx_d1 = -py;
        const float dpy_d1 = px;
        const float dqx_d1 = -cfg_.l1 * sin1 - qy_rel * dphi2_dphi1;
        const float dqy_d1 = cfg_.l1 * cos1 + qx_rel * dphi2_dphi1;
        const float dqx_d4 = -qy_rel * dphi2_dphi4;
        const float dqy_d4 = qx_rel * dphi2_dphi4;

        const float ddx_d1 = dqx_d1 - dpx_d1;
        const float ddy_d1 = dqy_d1 - dpy_d1;
        const float ddx_d4 = dqx_d4;
        const float ddy_d4 = dqy_d4;
        const float dls = (dpqx * (ddx_d1 * dphi1 + ddx_d4 * dphi4) +
                           dpqy * (ddy_d1 * dphi1 + ddy_d4 * dphi4)) / ls;
        const float spring_force = clamp(cfg_.spring_force_min +
                                             cfg_.spring_stiffness * (ls - cfg_.spring_length_min) -
                                             cfg_.spring_damping * dls,
                                         cfg_.spring_force_min, cfg_.spring_force_max);
        const float fsx = spring_force * dpqx / ls;
        const float fsy = spring_force * dpqy / ls;
        const float tau_s1 = fsx * ddx_d1 + fsy * ddy_d1;
        const float tau_s4 = fsx * ddx_d4 + fsy * ddy_d4;

        fs_ = jt_inv_mat_[0] * tau_s1 + jt_inv_mat_[1] * tau_s4;
    }

void link_solver::vmc_rev_cal(float f[2], const float t[2]) const
{
        f[0] = jt_inv_mat_[0] * t[0] + jt_inv_mat_[1] * t[1];
        f[1] = jt_inv_mat_[2] * t[0] + jt_inv_mat_[3] * t[1];
    }

void link_solver::vmc_vel_cal(const float phi_dot[2], float v_dot[2]) const
{
        v_dot[0] = j_mat_[0] * phi_dot[0] + j_mat_[1] * phi_dot[1];
        v_dot[1] = j_mat_[2] * phi_dot[0] + j_mat_[3] * phi_dot[1];
    }

leg_controller::leg_controller(bool reverse, int j1_motor_idx, int j4_motor_idx, const chassis_config& cfg)
    : reverse_(reverse),
          cfg_(cfg),
          link_(reverse, j1_motor_idx, j4_motor_idx, cfg),
          len_pd_(cfg.leg_pid.len),
          phi_pd_(cfg.leg_pid.phi)
{
    }

bool leg_controller::reverse() const
{ return reverse_; }

float leg_controller::hip_sign() const
{ return reverse_ ? -1.0f : 1.0f; }

float leg_controller::wheel_sign() const
{ return reverse_ ? -1.0f : 1.0f; }

link_solver& leg_controller::link()
{ return link_; }

const link_solver& leg_controller::link() const
{ return link_; }

void leg_controller::relax()
{
        delta_init_ = false;
        link_.reset_tracking();
        len_pd_.clear();
        phi_pd_.clear();
    }

float leg_controller::phi_control(float target_phi, float kp, float kd, float slope_path, bool positive)
{
        if (!delta_init_)
        {
            phi_updater_.set_default(link_.total_phi_);
            phi_updater_.set_path(slope_path);
            target_phi_ = target_phi;
            while (target_phi_ - link_.total_phi_ > k_pi)
            {
                target_phi_ -= k_pi * 2.0f;
            }
            while (target_phi_ - link_.total_phi_ < -k_pi)
            {
                target_phi_ += k_pi * 2.0f;
            }
            if (positive && target_phi_ < link_.total_phi_)
            {
                target_phi_ += k_pi * 2.0f;
            }
            else if (!positive && target_phi_ > link_.total_phi_)
            {
                target_phi_ -= k_pi * 2.0f;
            }
            delta_init_ = true;
        }

        phi_pd_.tuning(kp, 0.0f, kd);
        phi_pd_.ref = phi_updater_.update_val(target_phi_);
        phi_pd_.fdb = link_.total_phi_;
        phi_pd_.update_result(link_.dphi_);
        return phi_pd_.result_;
    }

float leg_controller::len_control(float ref)
{
        len_pd_.ref = ref;
        len_pd_.fdb = link_.len_;
        len_pd_.update_result(link_.dlen_);
        return len_pd_.result_;
    }

void leg_controller::apply_torque(const float f[2], float tw, float& j1_tau, float& j4_tau, float& wheel_tau) const
{
        float t[2] = {}, applied[2] = {};
        if (!std::isfinite(tw) || !link_.allocate(f, cfg_.thip_max, t, applied))
        { j1_tau = j4_tau = wheel_tau = 0.0f; return; }
        j1_tau = clamp(t[0], -cfg_.thip_max, cfg_.thip_max) * hip_sign();
        j4_tau = clamp(t[1], -cfg_.thip_max, cfg_.thip_max) * hip_sign();
        wheel_tau = clamp(tw, -cfg_.twheel_max, cfg_.twheel_max) * wheel_sign();
}

bool link_solver::allocate(const float requested[2], float limit, float torque[2], float applied[2]) const
{
    torque[0] = torque[1] = applied[0] = applied[1] = 0.0f;
    if (!valid_ || !std::isfinite(requested[0]) || !std::isfinite(requested[1]) ||
        !std::isfinite(limit) || limit <= 0.0f) return false;
    // Keep the requested hip torque whenever any axial force can realize it.
    // Otherwise find the largest feasible hip fraction; the feasible set is convex.
    auto interval = [&](float hip, float& lo, float& hi) {
        lo = -std::numeric_limits<float>::max();
        hi = std::numeric_limits<float>::max();
        for (int i = 0; i < 2; ++i)
        {
            const float a = jt_mat_[2*i], b = jt_mat_[2*i+1] * hip;
            if (std::fabs(a) < 1e-7f) { if (std::fabs(b) > limit) return false; continue; }
            float low = (-limit - b) / a, high = (limit - b) / a;
            if (low > high) std::swap(low, high);
            lo = std::max(lo, low); hi = std::min(hi, high);
        }
        return lo <= hi;
    };
    float lo, hi;
    applied[1] = requested[1];
    if (!interval(applied[1], lo, hi))
    {
        float lower = 0.0f, upper = 1.0f;
        for (int i = 0; i < 20; ++i)
        {
            const float mid = (lower + upper) * 0.5f;
            if (interval(requested[1] * mid, lo, hi)) lower = mid; else upper = mid;
        }
        applied[1] = requested[1] * lower;
        if (!interval(applied[1], lo, hi)) return false;
    }

    applied[0] = clamp(requested[0], lo, hi);
    vmc_cal(applied, torque);
    for (int i = 0; i < 2; ++i)
        if (!std::isfinite(torque[i])) { torque[0] = torque[1] = 0.0f; return false; }
    return true;
}

void link_solver::generalized_from_torque(const float torque[2], float force[2]) const
{
    force[0] = force[1] = 0.0f;
    if (valid_ && std::isfinite(torque[0]) && std::isfinite(torque[1])) vmc_rev_cal(force, torque);
}

void leg_controller::tune_len_pd(float kp, float ki, float kd)
{ len_pd_.tuning(kp, ki, kd); }

bool link_solver::axis_force_limits(float hip, float limit, float& lower, float& upper) const
{
    lower = -std::numeric_limits<float>::max(); upper = std::numeric_limits<float>::max();
    if (!valid_ || !std::isfinite(hip) || !std::isfinite(limit) || limit <= 0) return false;
    for (int i = 0; i < 2; ++i)
    {
        const float a = jt_mat_[2*i], b = jt_mat_[2*i+1]*hip;
        if (std::fabs(a) < 1e-7f) { if (std::fabs(b) > limit) return false; continue; }
        float lo = (-limit-b)/a, hi = (limit-b)/a;
        if (lo > hi) std::swap(lo,hi);
        lower = std::max(lower,lo); upper = std::min(upper,hi);
    }
    return lower <= upper;
}

}  // namespace controller
