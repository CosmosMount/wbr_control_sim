#include "wbr_control/config.hpp"

#include <yaml-cpp/yaml.h>
#include <cmath>
#include <stdexcept>

namespace wbr_control
{
namespace
{
void pid(const YAML::Node& n, controller::pid_params& p)
{
    if (!n) return;
    p.kp = n["kp"].as<float>(p.kp); p.ki = n["ki"].as<float>(p.ki); p.kd = n["kd"].as<float>(p.kd);
    p.max_out = n["max_out"].as<float>(p.max_out); p.max_i_out = n["max_i"].as<float>(p.max_i_out);
    if (n["mode"])
    {
        const auto mode = n["mode"].as<std::string>();
        if (mode != "dvel" && mode != "position") throw std::runtime_error("PID mode must be position or dvel");
        p.mode = mode == "dvel" ? controller::pid_mode::dvel : controller::pid_mode::position;
    }
    for (float value : {p.kp, p.ki, p.kd, p.max_out, p.max_i_out})
        if (!std::isfinite(value)) throw std::runtime_error("PID parameters must be finite");
    if (p.max_out < 0 || p.max_i_out < 0) throw std::runtime_error("PID limits must be nonnegative");
}
void phi_pid(const YAML::Node& n, controller::phi_state_pid& p)
{
    if (!n) return;
    p.kp = n["kp"].as<float>(p.kp); p.kd = n["kd"].as<float>(p.kd); p.slope = n["slope"].as<float>(p.slope);
    if (!std::isfinite(p.kp) || !std::isfinite(p.kd) || !std::isfinite(p.slope) || p.slope <= 0)
        throw std::runtime_error("Invalid phi PID parameters");
}
}

bool load_config(const std::string& path, config& out, std::string& error)
{
    try
    {
        const auto root = YAML::LoadFile(path);
        out = {};
        out.ipc_prefix = root["ipc_prefix"].as<std::string>(out.ipc_prefix);
        if (root["timestep"])
            out.control_hz = 1.0f / root["timestep"].as<float>();
        const auto control = root["control"];
        if (control)
        {
            out.chassis.force_relax = control["force_relax"].as<bool>(false);
            out.chassis.imu_offset_x = control["imu_offset_x"].as<float>(out.chassis.imu_offset_x);
            const auto physical = control["physical"];
            if (physical)
            {
                out.chassis.l1 = physical["link_length_1"].as<float>(out.chassis.l1);
                out.chassis.l2 = physical["link_length_2"].as<float>(out.chassis.l2);
                out.chassis.thip_max = physical["hip_torque_max"].as<float>(out.chassis.thip_max);
                out.chassis.twheel_max = physical["wheel_torque_max"].as<float>(out.chassis.twheel_max);
                out.chassis.mwheel = physical["wheel_mass"].as<float>(out.chassis.mwheel);
                out.chassis.gff = physical["support_feedforward"].as<float>(out.chassis.gff);
                out.chassis.spring_force_min = physical["spring_force_min"].as<float>(out.chassis.spring_force_min);
                out.chassis.spring_force_max = physical["spring_force_max"].as<float>(out.chassis.spring_force_max);
                out.chassis.spring_damping = physical["spring_damping"].as<float>(out.chassis.spring_damping);
                out.chassis.spring_transverse_span = physical["spring_transverse_span"].as<float>(out.chassis.spring_transverse_span);
                for (int i = 0; i < 2; ++i)
                {
                    if (physical["spring_p1"]) out.chassis.spring_p1[i] = physical["spring_p1"][i].as<float>();
                    if (physical["spring_p2"]) out.chassis.spring_p2[i] = physical["spring_p2"][i].as<float>();
                }
            }
            const auto advanced = control["advanced_support"];
            if (advanced)
            {
                auto& s = out.chassis.advanced_support;
                const auto mode = advanced["mode"].as<std::string>("disabled");
                if (mode != "disabled" && mode != "shadow" && mode != "active")
                    throw std::runtime_error("advanced_support.mode must be disabled, shadow or active");
                s.mode = mode == "active" ? controller::support_mode::active :
                         mode == "shadow" ? controller::support_mode::shadow : controller::support_mode::disabled;
                s.mpc_enabled = advanced["mpc_enabled"].as<bool>(s.mpc_enabled);
                s.leso_enabled = advanced["leso_enabled"].as<bool>(s.leso_enabled);
                s.mass = advanced["mass"].as<float>(s.mass);
                s.roll_inertia = advanced["roll_inertia"].as<float>(s.roll_inertia);
                s.half_track = advanced["half_track"].as<float>(s.half_track);
                s.gravity = advanced["gravity"].as<float>(s.gravity);
                s.period = advanced["period"].as<float>(s.period);
                s.force_max = advanced["force_max"].as<float>(s.force_max);
                s.force_rate = advanced["force_rate"].as<float>(s.force_rate);
                s.roll_limit = advanced["roll_limit"].as<float>(s.roll_limit);
                s.bandwidth = advanced["bandwidth"].as<float>(s.bandwidth);
                s.height_disturbance_max = advanced["height_disturbance_max"].as<float>(s.height_disturbance_max);
                s.roll_disturbance_max = advanced["roll_disturbance_max"].as<float>(s.roll_disturbance_max);
                s.activation_time = advanced["activation_time"].as<float>(s.activation_time);
                s.max_iterations = advanced["max_iterations"].as<int>(s.max_iterations);
                s.deadline_ms = advanced["deadline_ms"].as<float>(s.deadline_ms);
                s.tolerance = advanced["tolerance"].as<float>(s.tolerance);
                controller::support_mpc validator;
                if (!validator.configure(s)) throw std::runtime_error("Invalid advanced_support model or solver parameters");
            }
            if (control["command"])
            {
                out.chassis.max_cmd_velocity = control["command"]["max_velocity"].as<float>(out.chassis.max_cmd_velocity);
                out.chassis.max_cmd_yaw_rate = control["command"]["max_yaw_rate"].as<float>(out.chassis.max_cmd_yaw_rate);
                out.chassis.max_cmd_accel = control["command"]["max_accel"].as<float>(out.chassis.max_cmd_accel);
                out.chassis.max_cmd_decel = control["command"]["max_decel"].as<float>(out.chassis.max_cmd_decel);
                out.chassis.max_cmd_yaw_accel = control["command"]["max_yaw_accel"].as<float>(out.chassis.max_cmd_yaw_accel);
                out.chassis.max_position_error = control["command"]["max_position_error"].as<float>(out.chassis.max_position_error);
            }
            const auto experiments = control["experiments"];
            if (experiments)
            {
                out.chassis.lqr_blend_width = experiments["lqr_blend_width"].as<float>(0.0f);
                out.chassis.height_projection = experiments["height_projection"].as<bool>(false);
            }
            if (control["motor_zero_rad"])
                for (std::size_t i = 0; i < 6 && i < control["motor_zero_rad"].size(); ++i)
                    out.chassis.motor_zero_rad[i] = control["motor_zero_rad"][i].as<float>();
            const auto p = control["pid"];
            if (p)
            {
                pid(p["leg"]["len"], out.chassis.leg_pid.len); pid(p["leg"]["phi"], out.chassis.leg_pid.phi);
                pid(p["roll"], out.chassis.fsm_pid.roll); pid(p["len_balance"], out.chassis.fsm_pid.len_balance);
                phi_pid(p["recover"], out.chassis.fsm_pid.recover); phi_pid(p["flatten"]["high_phi"], out.chassis.fsm_pid.flatten_high);
                phi_pid(p["flatten"]["low_phi"], out.chassis.fsm_pid.flatten_low); phi_pid(p["neutral"], out.chassis.fsm_pid.neutral);
                out.chassis.fsm_pid.recover_kick_torque = p["recover"]["kick_torque"].as<float>(out.chassis.fsm_pid.recover_kick_torque);
            }
            const auto fsm = control["fsm"];
            if (fsm)
            {
                out.chassis.fsm.enter_normal_alpha = fsm["enter_normal_alpha"].as<float>(out.chassis.fsm.enter_normal_alpha);
                out.chassis.fsm.enter_normal_ticks = fsm["enter_normal_ticks"].as<std::uint32_t>(out.chassis.fsm.enter_normal_ticks);
                out.chassis.fsm.exit_relax_alpha = fsm["exit_relax_alpha"].as<float>(out.chassis.fsm.exit_relax_alpha);
                out.chassis.fsm.exit_relax_ticks = fsm["exit_relax_ticks"].as<std::uint32_t>(out.chassis.fsm.exit_relax_ticks);
                out.chassis.fsm.offground_min_air_ticks = fsm["offground_min_air_ticks"].as<std::uint32_t>(out.chassis.fsm.offground_min_air_ticks);
            }
        }
        out.chassis.control_dt = 1.0f / out.control_hz;
        const auto& c = out.chassis;
        // Existing LQR tables and legacy discrete PID gains are a 1 kHz baseline.
        if (!std::isfinite(c.control_dt) || std::fabs(c.control_dt - 0.001f) > 1e-7f)
            throw std::runtime_error("This gain set requires timestep=0.001; regenerate/validate gains before changing rate");
        for (float value : {c.max_cmd_velocity, c.max_cmd_yaw_rate, c.max_cmd_accel, c.max_cmd_decel,
                            c.max_cmd_yaw_accel, c.max_position_error})
            if (!std::isfinite(value) || value <= 0.0f) throw std::runtime_error("Command limits must be finite and positive");
        if (!std::isfinite(c.imu_offset_x) || !std::isfinite(c.lqr_blend_width) || c.lqr_blend_width < 0.0f ||
            c.lqr_blend_width > c.lmax-c.lmin || !std::isfinite(c.fsm_pid.recover_kick_torque))
            throw std::runtime_error("Invalid control parameters");
        for (float value : c.motor_zero_rad)
            if (!std::isfinite(value)) throw std::runtime_error("Motor offsets must be finite");
        for (float value : {c.l1, c.l2, c.thip_max, c.twheel_max, c.mwheel, c.gff, c.spring_force_min, c.spring_force_max})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Invalid physical force/mass parameter");
        if (c.spring_force_max < c.spring_force_min || !std::isfinite(c.spring_damping) || c.spring_damping < 0)
            throw std::runtime_error("Invalid spring parameters");
        for (float value : {c.spring_p1[0], c.spring_p1[1], c.spring_p2[0], c.spring_p2[1], c.spring_transverse_span})
            if (!std::isfinite(value)) throw std::runtime_error("Invalid spring geometry");
        if (!std::isfinite(c.fsm.enter_normal_alpha) || !std::isfinite(c.fsm.exit_relax_alpha) ||
            c.fsm.enter_normal_alpha <= 0 || c.fsm.exit_relax_alpha <= c.fsm.enter_normal_alpha ||
            c.fsm.enter_normal_ticks == 0 || c.fsm.exit_relax_ticks == 0)
            throw std::runtime_error("Invalid FSM guards");
        return true;
    }
    catch (const std::exception& ex) { error = ex.what(); return false; }
}
}  // namespace wbr_control
