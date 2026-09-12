#include "wbr_control/controller/chassis_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace controller
{

void chassis_fsm::init(const chassis_config& cfg)
{
        cfg_ = cfg;
        support_.configure(cfg.advanced_support);
        reset();
    }

void chassis_fsm::reset()
{
        support_.reset();
        state_ = chassis_state::relax;
        air_protect_cnt_ = 0;
        flipover_cnt_ = 0;
        landing_cnt_ = 0;
        normal_enter_cnt_ = 0;
        normal_exit_cnt_ = 0;
        flying_ = false;
        going_stair_ = false;
        jump_ticks_ = 0;
        jump_air_ticks_ = 0;
        jump_yaw_ = 0.0f;
        jump_x_ = jump_v_ = 0.0f;
        jump_retracting_ = false;
        state_seconds_ = 0.0f;
        fault_latched_ = false;
        target_len_ = cfg_.lmin;
        len_slope_.set_default(cfg_.lmin);
        len_slope_.set_asymmetric(0.2f * cfg_.control_dt, 0.7f * cfg_.control_dt);
        roll_pd_ = pid(cfg_.fsm_pid.roll);
        std::memset(ref_x_, 0, sizeof(ref_x_));
    }

chassis_state chassis_fsm::state() const
{ return state_; }

std::uint32_t chassis_fsm::ticks(float milliseconds) const
{ return std::max(1U, static_cast<std::uint32_t>(std::ceil(milliseconds * 0.001f / cfg_.control_dt))); }

bool chassis_fsm::wheel_observation_valid() const
{
    return state_ == chassis_state::normal || state_ == chassis_state::spin ||
           (state_ == chassis_state::jump && !jump_retracting_);
}

void chassis_fsm::step(const fsm_inputs& in, fsm_outputs& out)
{
        const auto& ll = in.left.link();
        const auto& rl = in.right.link();

        out = {};
        out.next_state = state_;
        out.pendulum.x = in.odom.x;

        const float pitch = in.ins.pitch;
        const chassis_state previous_state = state_;
        if (fault_latched_)
        {
            if (!in.cmd.move && !in.cmd.jump) fault_latched_ = false;
            return;
        }
        state_seconds_ += cfg_.control_dt;
        bool finite = true;
        for (float value : in.observed_x) finite = finite && std::isfinite(value);
        const float scalars[] = {in.ins.roll, pitch, in.ins.gyro_r, in.ins.gyro_p, in.ins.accel[2],
            in.cmd.x, in.cmd.v, in.cmd.len, in.cmd.yaw, in.cmd.dyaw, in.n_total};
        for (float value : scalars) finite = finite && std::isfinite(value);
        const bool action_timeout = (state_ == chassis_state::recover || state_ == chassis_state::flatten ||
            state_ == chassis_state::neutral || state_ == chassis_state::gostair) && state_seconds_ > 5.0f;
        if (cfg_.force_relax || in.chassis_dead || !finite || !ll.valid() || !rl.valid() ||
            in.cmd.stop || action_timeout || (state_ == chassis_state::offground && state_seconds_ > 2.0f))
        {
            reset(); in.left.relax(); in.right.relax();
            fault_latched_ = true;
            out.next_state = state_;
            return;
        }

        if (cfg_.force_relax ||
            (!in.cmd.move && !in.cmd.jump && state_ != chassis_state::jump &&
             state_ != chassis_state::offground))
        {
            state_ = chassis_state::relax;
        }
        else if (in.ins.accel[2] < 0.0f && state_ != chassis_state::recover)
        {
            if (++flipover_cnt_ > ticks(1000))
            {
                reset(); in.left.relax(); in.right.relax();
                fault_latched_ = true;
                out.next_state = state_;
                return;
            }
        }
        else
        {
            flipover_cnt_ = 0;
            const bool supported = ll.n_ > 10.0f && rl.n_ > 10.0f;
            const bool upright = std::fabs(pitch) < 0.35f && std::fabs(in.ins.roll) < 0.35f &&
                std::fabs(ll.alpha_) < 0.5f && std::fabs(rl.alpha_) < 0.5f;
            if (in.cmd.jump && supported && upright &&
                (state_ == chassis_state::normal || state_ == chassis_state::neutral || state_ == chassis_state::relax))
            {
                state_ = chassis_state::jump;
                jump_ticks_ = 0;
                jump_air_ticks_ = 0;
                jump_retracting_ = false;
                landing_cnt_ = 0;
                jump_yaw_ = in.ins.total_yaw;
                jump_x_ = in.observed_x[0];
                jump_v_ = in.observed_x[1];
                in.left.delta_init_ = false;
                in.right.delta_init_ = false;
            }
        }

        // Losing support and excessive leg angle outrank requests for spin/stairs/jump.
        if (state_ == chassis_state::normal || state_ == chassis_state::spin || state_ == chassis_state::offground)
        {
            if (std::fabs(ll.alpha_) >= cfg_.fsm.exit_relax_alpha || std::fabs(rl.alpha_) >= cfg_.fsm.exit_relax_alpha)
            {
                if (++normal_exit_cnt_ >= cfg_.fsm.exit_relax_ticks)
                { reset(); in.left.relax(); in.right.relax(); fault_latched_ = true; out.next_state = state_; return; }
            }
            else normal_exit_cnt_ = 0;
            if (state_ != chassis_state::offground && in.n_total < 0.0f && ll.dlen_ > 0.05f && rl.dlen_ > 0.05f &&
                air_protect_cnt_ > cfg_.fsm.offground_min_air_ticks)
            { state_ = chassis_state::offground; landing_cnt_ = 0; }
        }

        float fl[2] = {};
        float fr[2] = {};
        float twl = 0.0f;
        float twr = 0.0f;

        if (state_ != chassis_state::normal) support_.reset();
        switch (state_)
        {
        case chassis_state::relax:
            step_relax(in, out, pitch, fl, fr, twl, twr);
            break;
        case chassis_state::recover:
            step_recover(in, pitch, fl, fr, twl, twr);
            break;
        case chassis_state::flatten:
            step_flatten(in, out, fl, fr, twl, twr);
            break;
        case chassis_state::neutral:
            step_neutral(in, fl, fr, twl, twr);
            break;
        case chassis_state::normal:
            step_normal(in, out, pitch, fl, fr, twl, twr);
            break;
        case chassis_state::offground:
            step_offground(in, pitch, fl, fr, twl, twr);
            break;
        case chassis_state::spin:
            step_spin(in, fl, fr, twl, twr);
            break;
        case chassis_state::jump:
            step_jump(in, fl, fr, twl, twr);
            break;
        case chassis_state::gostair:
            step_gostair(in, fl, fr, twl, twr);
            break;
        default:
            in.left.relax();
            in.right.relax();
            break;
        }

        const float requests[] = {fl[0], fl[1], fr[0], fr[1], twl, twr};
        for (float value : requests) finite = finite && std::isfinite(value);
        if (state_ == chassis_state::relax || !finite)
        {
            reset(); in.left.relax(); in.right.relax();
            fault_latched_ = !finite;
            out.next_state = state_; return;
        }
        if (state_ != previous_state) state_seconds_ = 0.0f;
        out.pendulum.planar_valid = state_ == previous_state &&
            (state_ == chassis_state::normal || state_ == chassis_state::spin);
        out.ctrl.Tl[0] = fl[0];
        out.ctrl.Tl[1] = fl[1];
        out.ctrl.Tr[0] = fr[0];
        out.ctrl.Tr[1] = fr[1];
        out.ctrl.Twl = twl;
        out.ctrl.Twr = twr;
        in.left.apply_torque(fl, twl, out.motor.tau[0], out.motor.tau[1], out.motor.tau[2]);
        in.right.apply_torque(fr, twr, out.motor.tau[3], out.motor.tau[4], out.motor.tau[5]);
        if (state_ == chassis_state::normal && in.cmd.move)
        {
            const float lt[2] = {out.motor.tau[0]*in.left.hip_sign(), out.motor.tau[1]*in.left.hip_sign()};
            const float rt[2] = {out.motor.tau[3]*in.right.hip_sign(), out.motor.tau[4]*in.right.hip_sign()};
            float lf[2], rf[2];
            ll.generalized_from_torque(lt,lf); rl.generalized_from_torque(rt,rf);
            support_.applied_force((lf[0]+ll.fs_)*std::cos(ll.alpha_), (rf[0]+rl.fs_)*std::cos(rl.alpha_));
        }
        out.next_state = state_;
    }

void chassis_fsm::step_relax(const fsm_inputs& in, fsm_outputs& out, float pitch, float fl[2], float fr[2], float& twl,
                    float& twr)
{
        air_protect_cnt_ = landing_cnt_ = normal_enter_cnt_ = normal_exit_cnt_ = 0;
        going_stair_ = flying_ = false;
        jump_retracting_ = false;
        roll_pd_.clear();
        in.left.relax();
        in.right.relax();
        in.left.tune_len_pd(cfg_.leg_pid.len.kp, cfg_.leg_pid.len.ki, cfg_.leg_pid.len.kd);
        in.right.tune_len_pd(cfg_.leg_pid.len.kp, cfg_.leg_pid.len.ki, cfg_.leg_pid.len.kd);
        in.left.delta_init_ = false;
        in.right.delta_init_ = false;
        target_len_ = cfg_.lmin;
        len_slope_.set_default(in.left.link().len_);
        if (!cfg_.force_relax && in.cmd.move && !in.chassis_dead)
        {
            state_ = in.ins.accel[2] < 0.0f ? chassis_state::recover : chassis_state::flatten;
        }
        (void)pitch;
        (void)fl;
        (void)fr;
        twl = 0.0f;
        twr = 0.0f;
    }

void chassis_fsm::step_recover(const fsm_inputs& in, float pitch, float fl[2], float fr[2], float& twl, float& twr)
{
        auto& l = in.left;
        auto& r = in.right;
        const bool upright = in.ins.accel[2] > 5.0f;
        const bool pitch_ok = std::fabs(pitch) < 0.35f && std::fabs(in.ins.gyro_p) < 1.0f;
        if (upright && pitch_ok)
        {
            l.relax();
            r.relax();
            state_ = chassis_state::flatten;
            return;
        }

        const auto& rp = cfg_.fsm_pid.recover;
        if (pitch > 0.0f)
        {
            fl[1] = l.phi_control(0.0f, rp.kp, rp.kd, rp.slope, true);
            fr[1] = r.phi_control(0.0f, rp.kp, rp.kd, rp.slope, true);
            if (std::fabs(l.link().phi_) < 0.1f && std::fabs(r.link().phi_) < 0.1f)
            {
                fl[1] = -cfg_.fsm_pid.recover_kick_torque;
                fr[1] = cfg_.fsm_pid.recover_kick_torque;
            }
        }
        else
        {
            fl[1] = l.phi_control(k_pi, rp.kp, rp.kd, rp.slope, false);
            fr[1] = r.phi_control(k_pi, rp.kp, rp.kd, rp.slope, false);
            if (std::fabs(l.link().phi_ - k_pi) < 0.1f && std::fabs(r.link().phi_ - k_pi) < 0.1f)
            {
                fl[1] = cfg_.fsm_pid.recover_kick_torque;
                fr[1] = -cfg_.fsm_pid.recover_kick_torque;
            }
        }
        twl = 0.0f;
        twr = 0.0f;
    }

void chassis_fsm::step_flatten(const fsm_inputs& in, fsm_outputs& out, float fl[2], float fr[2], float& twl, float& twr)
{
        auto& l = in.left;
        auto& r = in.right;

        const auto& fh = cfg_.fsm_pid.flatten_high;
        const auto& flw = cfg_.fsm_pid.flatten_low;
        const bool left_flat = l.link().flat_;
        const bool right_flat = r.link().flat_;

        // Firmware transition: once both legs are in the upright phi window,
        // move directly to NEUTRAL before applying the leg-length loop.
        if (l.link().phi_ >= 0.7f && l.link().phi_ <= 1.4f &&
            r.link().phi_ >= 0.7f && r.link().phi_ <= 1.4f)
        {
            state_ = chassis_state::neutral;
            return;
        }

        if (left_flat)
        {
            fl[0] = fl[1] = 0.0f;
            l.relax();
            l.delta_init_ = false;
        }
        else if (l.link().phi_ >= k_pi * 0.4f)
        {
            fl[1] = l.phi_control(k_pi, fh.kp, fh.kd, fh.slope, true);
        }
        else
        {
            fl[1] = l.phi_control(k_pi, flw.kp, flw.kd, flw.slope, false);
        }

        if (right_flat)
        {
            fr[0] = fr[1] = 0.0f;
            r.relax();
            r.delta_init_ = false;
        }
        else if (r.link().phi_ >= k_pi * 0.4f)
        {
            fr[1] = r.phi_control(k_pi, fh.kp, fh.kd, fh.slope, true);
        }
        else
        {
            fr[1] = r.phi_control(k_pi, flw.kp, flw.kd, flw.slope, false);
        }

        fl[0] = fr[0] = 0.0f;
        twl = twr = in.cmd.v > 0.0f ? 1.5f : 0.0f;
        // relax() clears link_.flat_, so use the state sampled before the
        // per-leg reset above when deciding whether to enter neutral.
        if (left_flat && right_flat)
        {
            state_ = chassis_state::neutral;
        }
    }

void chassis_fsm::step_neutral(const fsm_inputs& in, float fl[2], float fr[2], float& twl, float& twr)
{
        auto& l = in.left;
        auto& r = in.right;
        const auto& ll = l.link();
        const auto& rl = r.link();
        const auto& np = cfg_.fsm_pid.neutral;
        fl[0] = l.len_control(ll.len_ + (cfg_.lmin - ll.len_) * 0.6f) - ll.fs_;
        fr[0] = r.len_control(rl.len_ + (cfg_.lmin - rl.len_) * 0.6f) - rl.fs_;
        fl[1] = l.phi_control(k_pi * 0.5f, np.kp, np.kd, np.slope, ll.phi_ < k_pi * 0.45f);
        fr[1] = r.phi_control(k_pi * 0.5f, np.kp, np.kd, np.slope, rl.phi_ < k_pi * 0.45f);
        if (in.cmd.v > 0.005f)
        {
            twl = twr = 1.5f;
        }
        else if (in.cmd.v < -0.005f)
        {
            twl = twr = -1.5f;
        }
        if (std::fabs(ll.alpha_) < cfg_.fsm.enter_normal_alpha &&
            std::fabs(rl.alpha_) < cfg_.fsm.enter_normal_alpha)
        {
            if (++normal_enter_cnt_ >= cfg_.fsm.enter_normal_ticks)
            {
                state_ = chassis_state::normal;
                l.delta_init_ = false;
                r.delta_init_ = false;
                target_len_ = cfg_.lmin;
                len_slope_.set_default(ll.len_);
                normal_enter_cnt_ = 0;
                normal_exit_cnt_ = 0;
            }
        }
        else
        {
            normal_enter_cnt_ = 0;
        }
    }

void chassis_fsm::step_normal(const fsm_inputs& in, fsm_outputs& out, float pitch, float fl[2], float fr[2], float& twl,
                     float& twr)
{
        auto& l = in.left;
        auto& r = in.right;
        const auto& ll = l.link();
        const auto& rl = r.link();

        ref_x_[0] = in.cmd.x;
        ref_x_[1] = in.cmd.v;
        ref_x_[2] = in.cmd.yaw;
        ref_x_[3] = in.cmd.dyaw;
        ref_x_[4] = ll.alpha_eq_ - 0.02f;
        ref_x_[5] = 0.0f;
        ref_x_[6] = rl.alpha_eq_ - 0.02f;
        ref_x_[7] = 0.0f;
        ref_x_[8] = 0.0f;
        ref_x_[9] = 0.0f;

        lqr_.mode = ((ll.len_ + rl.len_) * 0.5f > cfg_.lswitch) ? lqr_mode::high : lqr_mode::low;
        lqr_.update(ll.len_, rl.len_, ref_x_, in.observed_x, cfg_);
        twl = lqr_.tout[0];
        twr = lqr_.tout[1];
        fl[1] = lqr_.tout[2];
        fr[1] = lqr_.tout[3];

        roll_pd_.ref = 0.0f;
        roll_pd_.fdb = in.ins.roll;
        roll_pd_.update_result(in.ins.gyro_r);

        if (in.cmd.stair)
        {
            going_stair_ = !going_stair_;
            if (!going_stair_)
            {
                target_len_ = cfg_.lmin;
            }
        }
        if (!going_stair_ && !flying_)
        {
            target_len_ = clamp(in.cmd.len, cfg_.lmin, cfg_.lmax);
        }
        else if (going_stair_ && !flying_)
        {
            target_len_ = cfg_.lmax;
            if (air_protect_cnt_ >= ticks(75) &&
                ll.alpha_ - ll.alpha_eq_ > 0.2f && rl.alpha_ - rl.alpha_eq_ > 0.2f)
            {
                in.left.delta_init_ = false;
                in.right.delta_init_ = false;
                state_ = chassis_state::gostair;
                air_protect_cnt_ = 0;
            }
        }

        const float cmd_len = len_slope_.update_val(target_len_);
        support(in, cmd_len, fl, fr);

        if (++air_protect_cnt_ >= ticks(500))
        {
            len_slope_.set_asymmetric(0.35f * cfg_.control_dt, 0.7f * cfg_.control_dt);
        }

        if (state_ == chassis_state::normal && in.cmd.spin) state_ = chassis_state::spin;
        (void)pitch;
    }

void chassis_fsm::step_offground(const fsm_inputs& in, float pitch, float fl[2], float fr[2], float& twl, float& twr)
{
        auto& l = in.left;
        auto& r = in.right;
        const auto& ll = l.link();
        const auto& rl = r.link();

        ref_x_[0] = in.observed_x[0];
        ref_x_[1] = in.observed_x[1];
        ref_x_[2] = in.observed_x[2];
        ref_x_[3] = in.observed_x[3];
        ref_x_[4] = pitch;
        ref_x_[5] = 0.0f;
        ref_x_[6] = pitch;
        ref_x_[7] = 0.0f;
        ref_x_[8] = in.observed_x[8];
        ref_x_[9] = in.observed_x[9];

        lqr_.mode = lqr_mode::low;
        lqr_.update(ll.len_, rl.len_, ref_x_, in.observed_x, cfg_);
        twl = twr = 0.0f;
        fl[1] = lqr_.tout[2] * 0.4f;
        fr[1] = lqr_.tout[3] * 0.4f;
        fl[0] = fr[0] = 0.0f;

        const bool contact = ll.n_ > 10.0f && rl.n_ > 10.0f &&
                             std::fabs(ll.dlen_) < 0.3f && std::fabs(rl.dlen_) < 0.3f;
        landing_cnt_ = contact ? landing_cnt_ + 1 : 0;
        if (landing_cnt_ >= ticks(20))
        {
            landing_cnt_ = 0;
            air_protect_cnt_ = 0;
            state_ = chassis_state::normal;
            target_len_ = cfg_.lmin;
            len_slope_.set_default((ll.len_ + rl.len_) * 0.5f);
            len_slope_.set_path(0.0006f * cfg_.control_dt / 0.001f);
            flying_ = false;
        }
    }

void chassis_fsm::step_spin(const fsm_inputs& in, float fl[2], float fr[2], float& twl, float& twr)
{
        auto& l = in.left;
        auto& r = in.right;
        const auto& ll = l.link();
        const auto& rl = r.link();

        ref_x_[0] = in.cmd.x;
        ref_x_[1] = in.cmd.v;
        ref_x_[2] = in.cmd.yaw;
        ref_x_[3] = in.cmd.dyaw;
        ref_x_[4] = ll.alpha_eq_ - 0.03f;
        ref_x_[5] = 0.0f;
        ref_x_[6] = rl.alpha_eq_ - 0.03f;
        ref_x_[7] = 0.0f;
        ref_x_[8] = 0.0f;
        ref_x_[9] = 0.0f;

        lqr_.mode = lqr_mode::spin;
        lqr_.update(ll.len_, rl.len_, ref_x_, in.observed_x, cfg_);
        twl = lqr_.tout[0];
        twr = lqr_.tout[1];
        fl[1] = lqr_.tout[2];
        fr[1] = lqr_.tout[3];

        roll_pd_.ref = 0.0f;
        roll_pd_.fdb = in.ins.roll;
        roll_pd_.update_result(in.ins.gyro_r);

        const float cmd_len = len_slope_.update_val(in.cmd.len);
        support(in, cmd_len, fl, fr);

        if (!in.cmd.spin)
        {
            state_ = chassis_state::normal;
        }


}

void chassis_fsm::support(const fsm_inputs& in, float common, float fl[2], float fr[2])
{
    const auto& lb = cfg_.fsm_pid.len_balance;
    in.left.tune_len_pd(lb.kp, lb.ki, lb.kd);
    in.right.tune_len_pd(lb.kp, lb.ki, lb.kd);
    // A single common/differential reference prevents independent clipping from
    // silently changing the requested roll correction at either travel limit.
    const float differential = clamp(roll_pd_.result_, -(cfg_.lmax - cfg_.lmin) * 0.5f,
                                                       (cfg_.lmax - cfg_.lmin) * 0.5f);
    float left_ref, right_ref;
    if (cfg_.height_projection)
    {
        const float cl = std::max(0.5f, std::cos(in.left.link().alpha_));
        const float cr = std::max(0.5f, std::cos(in.right.link().alpha_));
        // Both targets share one attainable height. Reduce differential first
        // only when no common height exists for the requested roll correction.
        const float d = clamp(differential, (cfg_.lmin*cl - cfg_.lmax*cr)*0.5f,
                                           (cfg_.lmax*cl - cfg_.lmin*cr)*0.5f);
        const float h = clamp(common, std::max(cfg_.lmin*cl-d, cfg_.lmin*cr+d),
                                      std::min(cfg_.lmax*cl-d, cfg_.lmax*cr+d));
        left_ref = (h+d)/cl;
        right_ref = (h-d)/cr;
    }
    else
    {
        common = clamp(common, cfg_.lmin + std::fabs(differential), cfg_.lmax - std::fabs(differential));
        left_ref = common + differential;
        right_ref = common - differential;
    }
    fl[0] = in.left.len_control(left_ref) + cfg_.gff - in.left.link().fs_;
    fr[0] = in.right.len_control(right_ref) + cfg_.gff - in.right.link().fs_;
    if (cfg_.advanced_support.mode == support_mode::disabled) return;
    const auto& ll = in.left.link(); const auto& rl = in.right.link();
    const float cl = std::cos(ll.alpha_), cr = std::cos(rl.alpha_);
    support_sample sample;
    sample.x[0] = .5f*(ll.len_*cl+rl.len_*cr);
    sample.x[1] = .5f*(ll.dlen_*cl-ll.len_*ll.dalpha_*std::sin(ll.alpha_) +
                       rl.dlen_*cr-rl.len_*rl.dalpha_*std::sin(rl.alpha_));
    sample.x[2] = in.ins.roll; sample.x[3] = in.ins.gyro_r;
    sample.reference = cfg_.height_projection ? common : common*.5f*(cl+cr);
    sample.hmin = cfg_.lmin*std::max(cl,cr);
    sample.hmax = cfg_.lmax*std::min(cl,cr);
    sample.baseline[0] = (fl[0]+ll.fs_)*cl;
    sample.baseline[1] = (fr[0]+rl.fs_)*cr;
    float lower_l, upper_l, lower_r, upper_r;
    const bool feasible = ll.axis_force_limits(fl[1],cfg_.thip_max,lower_l,upper_l) &&
                          rl.axis_force_limits(fr[1],cfg_.thip_max,lower_r,upper_r);
    if (feasible)
    {
        sample.lower[0] = std::max(0.0f,(lower_l+ll.fs_)*cl);
        sample.upper[0] = std::min(cfg_.advanced_support.force_max,(upper_l+ll.fs_)*cl);
        sample.lower[1] = std::max(0.0f,(lower_r+rl.fs_)*cr);
        sample.upper[1] = std::min(cfg_.advanced_support.force_max,(upper_r+rl.fs_)*cr);
    }
    sample.eligible = feasible && state_ == chassis_state::normal && in.cmd.move && !in.cmd.spin &&
        ll.n_ > 10 && rl.n_ > 10 && std::fabs(in.ins.roll) < .25f && std::fabs(in.ins.pitch) < .25f &&
        std::fabs(ll.alpha_) < .5f && std::fabs(rl.alpha_) < .5f &&
        std::fabs(ll.dlen_) < .4f && std::fabs(rl.dlen_) < .4f;
    const auto result = support_.update(sample,cfg_.control_dt);
    if (result.applied)
    {
        fl[0] = result.force[0]/cl-ll.fs_;
        fr[0] = result.force[1]/cr-rl.fs_;
    }
}

void chassis_fsm::step_jump(const fsm_inputs& in, float fl[2], float fr[2], float& twl, float& twr)
{
    auto& l = in.left;
    auto& r = in.right;
    const auto& ll = l.link();
    const auto& rl = r.link();

    // The reference controller uses the leg-length threshold.  Keep that
    // behavior, but add a bounded fallback so a noisy/stalled length estimate
    // cannot hold the FSM in EXTENDING forever and prevent leg retraction.
    if ((ll.len_ >= 0.32f && rl.len_ >= 0.32f) || jump_ticks_ >= ticks(350)) jump_retracting_ = true;
    const bool extending = !jump_retracting_;
    float ref[10] = {};
    if (jump_ticks_ < 1U)
    {
        jump_ticks_ = 1U;
    }

    if (extending)
    {
        ref[0] = jump_x_;
        ref[1] = jump_v_;
        jump_x_ += jump_v_ * cfg_.control_dt;
        ref[2] = jump_yaw_;
    }
    else
    {
        ref[0] = in.observed_x[0];
        ref[1] = in.observed_x[1];
        ref[2] = in.observed_x[2];
        ref[3] = in.observed_x[3];
        ref[8] = in.observed_x[8];
        ref[9] = in.observed_x[9];
    }
    ref[4] = ll.alpha_eq_;
    ref[6] = rl.alpha_eq_;
    lqr_.mode = lqr_mode::low;
    lqr_.update(ll.len_, rl.len_, ref, in.observed_x, cfg_);
    twl = lqr_.tout[0];
    twr = lqr_.tout[1];
    fl[1] = extending ? lqr_.tout[2] : lqr_.tout[2] * 0.4f;
    fr[1] = extending ? lqr_.tout[3] : lqr_.tout[3] * 0.4f;

    // Match wbr_2026: extend with a strong generalized leg force until the
    // legs reach the launch length, then hold the compact in-air posture.
    if (extending)
    {
        fl[0] = 700.0f;
        fr[0] = 700.0f;
        ++jump_ticks_;
    }
    else
    {
        fl[0] = l.len_control(cfg_.lmin) - ll.fs_;
        fr[0] = r.len_control(cfg_.lmin) - rl.fs_;
        ++jump_air_ticks_;
        const bool landed = jump_air_ticks_ > ticks(100) && ll.n_ > 10.0f && rl.n_ > 10.0f &&
                            std::fabs(ll.dlen_) < 0.3f && std::fabs(rl.dlen_) < 0.3f;
        landing_cnt_ = landed ? landing_cnt_ + 1 : 0;
        if (landing_cnt_ >= ticks(20) || jump_air_ticks_ > ticks(1200))
        {
            target_len_ = cfg_.lmin;
            len_slope_.set_default(ll.len_);
            state_ = landing_cnt_ >= ticks(20) ? chassis_state::normal : chassis_state::offground;
            landing_cnt_ = 0;
            air_protect_cnt_ = 0;
            flying_ = false;
            jump_ticks_ = 0;
            jump_air_ticks_ = 0;
        }
    }
    if (!extending)
    {
        twl = twr = 0.0f;
    }
}

void chassis_fsm::step_gostair(const fsm_inputs& in, float fl[2], float fr[2], float& twl, float& twr)
{
    auto& l = in.left;
    auto& r = in.right;
    fl[0] = 0.0f;
    fr[0] = 0.0f;
    fl[1] = l.phi_control(k_pi, cfg_.fsm_pid.flatten_high.kp,
                          cfg_.fsm_pid.flatten_high.kd,
                          cfg_.fsm_pid.flatten_high.slope, true);
    fr[1] = r.phi_control(k_pi, cfg_.fsm_pid.flatten_high.kp,
                          cfg_.fsm_pid.flatten_high.kd,
                          cfg_.fsm_pid.flatten_high.slope, true);
    twl = twr = 0.0f;

    if (l.link().flat_ && r.link().flat_)
    {
        state_ = chassis_state::neutral;
        going_stair_ = false;
        in.left.delta_init_ = false;
        in.right.delta_init_ = false;
    }
}

}  // namespace controller
