#pragma once

#include "config.hpp"
#include "wbr_control/controller/balance.hpp"
#include "wbr_control/controller/chassis_fsm.hpp"
#include "wbr_control/controller/imu_fusion.hpp"
#include "wbr_control/controller/leg.hpp"

#include <robot_sdk/types.hpp>

#include <array>

namespace wbr_control
{

struct telemetry
{
    double time = 0.0;
    float pitch = 0.0f;
    float gyro_p = 0.0f;
    float x = 0.0f;
    float v = 0.0f;
    float az = 0.0f;
    float velocity_variance = 0.0f;
    float cmd_a = 0.0f;
    float l_n_corrected = 0.0f;
    float r_n_corrected = 0.0f;
    float applied_l_force = 0.0f;
    float applied_r_force = 0.0f;
    bool data_valid = true;
    bool wheel_observation = false;
    controller::support_result support{};
    float cmd_x = 0.0f;
    float cmd_v = 0.0f;
    float cmd_len = 0.0f;
    float l_len = 0.0f;
    float r_len = 0.0f;
    float l_dlen = 0.0f;
    float r_dlen = 0.0f;
    float l_alpha = 0.0f;
    float r_alpha = 0.0f;
    float l_phi = 0.0f;
    float r_phi = 0.0f;
    float l_n = 0.0f;
    float r_n = 0.0f;
    float n_total = 0.0f;
    float l_fs = 0.0f;
    float r_fs = 0.0f;
    float Tl0 = 0.0f;
    float Tl1 = 0.0f;
    float Tr0 = 0.0f;
    float Tr1 = 0.0f;
    float Twl = 0.0f;
    float Twr = 0.0f;
    std::array<float, 6> motor_tau{};
    std::array<float, 6> motor_cmd_tau{};
    std::uint8_t fsm = 0;
    bool cmd_move = false;
};

robot_sdk::low_command run_controller(
    const robot_sdk::low_state& state,
    const robot_sdk::keyboard_state& keyboard,
    const config& cfg,
    controller::mahony_filter& mahony,
    controller::command_fusion& fusion,
    controller::msg_pendulum_t& pendulum,
    controller::leg_controller& left,
    controller::leg_controller& right,
    controller::odometry& odometry,
    controller::chassis_fsm& fsm,
    telemetry* trace = nullptr,
    bool data_valid = true);

}  // namespace wbr_control
