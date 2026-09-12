#pragma once

#include "wbr_control/controller/msgs.hpp"
#include "wbr_control/controller/support_control.hpp"

#include <cstdint>

namespace controller
{

enum class pid_mode : std::uint8_t
{
    position = 0x01,
    dvel = 0x02
};

struct pid_params
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float max_out = 0.0f;
    float max_i_out = 0.0f;
    pid_mode mode = pid_mode::position;
};

struct phi_state_pid
{
    float kp = 0.0f;
    float kd = 0.0f;
    float slope = 0.01f;
};

struct leg_pid_config
{
    pid_params len{5000.0f, 0.0f, -1500.0f, 125.0f, 0.0f, pid_mode::dvel};
    pid_params phi{0.7f, 0.0f, 1.4f, 40.0f, 0.005f};
};

struct fsm_pid_config
{
    pid_params roll{0.7f, 0.0001f, 1.4f, 0.05f, 0.005f};
    pid_params len_balance{2000.0f, 0.0f, -400.0f, 125.0f, 0.0f};
    phi_state_pid recover{20.0f, 10.0f, 0.005f};
    float recover_kick_torque = 35.0f;
    phi_state_pid flatten_high{10.0f, 5.0f, 0.01f};
    phi_state_pid flatten_low{5.0f, 10.0f, 0.002f};
    phi_state_pid neutral{30.0f, 10.0f, 0.003f};
};

struct fsm_guards
{
    // Match the firmware: neutral legs enter NORMAL immediately.
    float enter_normal_alpha = 0.5f;
    std::uint32_t enter_normal_ticks = 1;
    // Match the firmware: either alpha >= 0.8 immediately returns to RELAX.
    float exit_relax_alpha = 0.8f;
    std::uint32_t exit_relax_ticks = 1;
    // Off-ground detection only after this many NORMAL ticks (startup grace)
    std::uint32_t offground_min_air_ticks = 500;
};

struct chassis_config
{
    float l1 = 0.220f;
    float l2 = 0.260f;
    float lmin = 0.16f;
    float lmid = 0.24f;
    float lmax = 0.36f;
    float lfly = 0.22f;
    float lswitch = 0.24f;
    float rwheel = 0.06f;
    float mwheel = 0.21f;
    float tk_wheel = 1400.0f;
    float thip_max = 40.0f;
    float twheel_max = 10.0f;
    float gff = 67.865f;
    // MJCF gas-spring model: F(L) = 450 + 1800 * (L - 0.120) - 40 * Ldot,
    // clamped to the actuator's 450..585 N working range.
    float spring_force_min = 450.0f;
    float spring_force_max = 585.0f;
    float spring_stiffness = 1800.0f;
    float spring_damping = 40.0f;
    float spring_length_min = 0.120f;
    float spring_length_max = 0.195f;
    // Sagittal-plane coordinates of the MJCF spring sites in local link
    // frames: (x, z), metres.
    float spring_p1[2] = {-0.0124237864f, -0.0458464778f};
    float spring_p2[2] = {0.04321618f, -0.02514666f};
    float spring_transverse_span = 0.0f;
    float alpha_eq_coeff[3] = {0.280918f, -1.101757f, 1.232768f};
    // Centrifugal acceleration compensation used by the target STM32 controller.
    float imu_offset_x = 0.2f;
    float control_dt = 0.001f;
    float max_cmd_velocity = 0.8f;
    float max_cmd_yaw_rate = 1.5f;
    float max_cmd_accel = 1.0f;       // m/s^2
    float max_cmd_decel = 1.5f;       // m/s^2, also used on reversal
    float max_cmd_yaw_accel = 0.6f;   // rad/s^2
    float max_position_error = 0.25f; // m, bounds blocked-motion windup
    // Optional experiments; require closed-loop validation on this robot.
    float lqr_blend_width = 0.0f;    // m; zero retains LOW/HIGH mode selection
    bool height_projection = false;
    float contact_filter_tau = 0.02f; // s; corrected force is telemetry only initially
    bool force_relax = false;
    leg_pid_config leg_pid{};
    fsm_pid_config fsm_pid{};
    fsm_guards fsm{};
    support_config advanced_support{};

    // Motor mechanical zero offsets (rad), indexed like msg_raw_state_t::motors[]
    // Order: 0 ljoint1, 1 ljoint4, 2 lwheel, 3 rjoint1, 4 rjoint4, 5 rwheel
    float motor_zero_rad[6] = {};
};

inline constexpr chassis_config k_default_chassis{};

enum class imu_mode : std::uint8_t
{
    bypass = 0,
    mahony
};

struct imu_sim_config
{
    float gyro_noise_std = 0.0f;
    float accel_noise_std = 0.0f;
    float gyro_bias[3] = {};
    float lever_arm_x = 0.0f;
};

}  // namespace controller
