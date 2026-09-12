#include "wbr_control/control_loop.hpp"
#include "wbr_control/input_mapper.hpp"

#include <cstring>

namespace wbr_control
{
namespace
{
controller::msg_ins_t make_ins(const robot_sdk::low_state& state, const controller::imu_attitude_t& attitude)
{
    controller::msg_ins_t ins{};
    std::memcpy(ins.quaternion, attitude.q, sizeof(ins.quaternion));
    ins.roll = attitude.roll;
    ins.pitch = attitude.pitch;
    ins.yaw = attitude.yaw;
    ins.total_yaw = attitude.total_yaw;
    ins.gyro_r = state.imu.gyro[0];
    ins.gyro_p = state.imu.gyro[1];
    ins.gyro_y = state.imu.gyro[2];
    std::memcpy(ins.accel, state.imu.accel, sizeof(ins.accel));
    return ins;
}
}

robot_sdk::low_command run_controller(const robot_sdk::low_state& state, const robot_sdk::keyboard_state& keyboard,
                                      const config& cfg, controller::mahony_filter& mahony,
                                      controller::command_fusion& fusion, controller::msg_pendulum_t& pendulum,
                                      controller::leg_controller& left, controller::leg_controller& right,
                                      controller::odometry& odometry, controller::chassis_fsm& fsm,
                                      telemetry* trace, bool data_valid)
{
    const float dt = cfg.chassis.control_dt;
    for (int i = 0; i < 3; ++i)
        data_valid = data_valid && std::isfinite(state.imu.accel[i]) && std::isfinite(state.imu.gyro[i]);
    for (int i = 0; i < 6; ++i)
        data_valid = data_valid && std::isfinite(state.motors[i].q) && std::isfinite(state.motors[i].dq) &&
                     std::isfinite(state.motors[i].tau_est);
    if (!data_valid || !std::isfinite(dt) || dt <= 0.0f || dt > 0.02f)
    {
        mahony.reset(); fusion.reset(cfg.chassis); odometry.reset(); fsm.reset();
        left.relax(); right.relax(); pendulum = {};
        robot_sdk::low_command stopped{};
        stopped.num_motors = 6;
        if (trace) { *trace = {}; trace->data_valid = false; trace->time = std::isfinite(state.time) ? state.time : 0.0; }
        return stopped;
    }
    float accel[3] = {state.imu.accel[0], state.imu.accel[1], state.imu.accel[2]};
    accel[0] += cfg.chassis.imu_offset_x * state.imu.gyro[2] * state.imu.gyro[2];
    mahony.update(state.imu.gyro[0], state.imu.gyro[1], state.imu.gyro[2], accel[0], accel[1], accel[2], dt);
    auto ins = make_ins(state, mahony.attitude);
    std::memcpy(ins.accel, accel, sizeof(ins.accel));
    fusion.update(map_keyboard(keyboard), pendulum, ins, cfg.chassis, dt);
    const auto& command = fusion.msg();

    const float vl = state.motors[2].dq * cfg.chassis.rwheel * left.wheel_sign();
    const float vr = state.motors[5].dq * cfg.chassis.rwheel * right.wheel_sign();
    if (fsm.state() == controller::chassis_state::relax) odometry.reset();
    const bool wheel_observation = fsm.wheel_observation_valid();
    odometry.update(ins.quaternion, ins.accel, (vl + vr) * 0.5f, ins.total_yaw, dt, wheel_observation);

    auto feedback = [&state](int i) {
        return controller::motor_feedback{state.motors[i].q, state.motors[i].dq, state.motors[i].tau_est};
    };
    left.link().solve(ins.pitch, ins.gyro_p, odometry.az, feedback(0), feedback(1));
    right.link().solve(ins.pitch, ins.gyro_p, odometry.az, feedback(3), feedback(4));

    float observed[10] = {odometry.x, odometry.v, ins.total_yaw, ins.gyro_y, left.link().alpha_, left.link().dalpha_,
                          right.link().alpha_, right.link().dalpha_, ins.pitch, ins.gyro_p};
    controller::msg_odometry_t odom{};
    odom.x = odometry.x;
    odom.v = odometry.v;
    odom.a_z = odometry.az;
    controller::fsm_inputs inputs{ins, command, odom, left, right};
    std::memcpy(inputs.observed_x, observed, sizeof(observed));
    inputs.n_total = left.link().n_ + right.link().n_;
    inputs.chassis_dead = !left.link().valid() || !right.link().valid();

    controller::fsm_outputs output{};
    const auto previous_state = fsm.state();
    fsm.step(inputs, output);
    pendulum = output.pendulum;
    if (inputs.chassis_dead || (previous_state != controller::chassis_state::relax &&
                               fsm.state() == controller::chassis_state::relax)) fusion.reset(cfg.chassis);

    robot_sdk::low_command result{};
    result.num_motors = 6;
    const bool jump_active = fsm.state() == controller::chassis_state::jump ||
                             fsm.state() == controller::chassis_state::offground;
    if ((command.move || jump_active) && !cfg.chassis.force_relax)
        for (std::size_t i = 0; i < 6; ++i) result.motors[i].tau = output.motor.tau[i];

    if (trace)
    {
        trace->data_valid = !inputs.chassis_dead;
        trace->support = fsm.support_diagnostics();
        trace->wheel_observation = wheel_observation;
        trace->velocity_variance = odometry.velocity_variance();
        trace->cmd_a = command.a;
        trace->l_n_corrected = left.link().n_corrected_;
        trace->r_n_corrected = right.link().n_corrected_;
        const float left_t[2] = {result.motors[0].tau * left.hip_sign(), result.motors[1].tau * left.hip_sign()};
        const float right_t[2] = {result.motors[3].tau * right.hip_sign(), result.motors[4].tau * right.hip_sign()};
        float allocated_f[2] = {};
        left.link().generalized_from_torque(left_t, allocated_f);
        trace->applied_l_force = allocated_f[0];
        right.link().generalized_from_torque(right_t, allocated_f);
        trace->applied_r_force = allocated_f[0];
        trace->time = state.time;
        trace->pitch = ins.pitch;
        trace->gyro_p = ins.gyro_p;
        trace->x = odometry.x;
        trace->v = odometry.v;
        trace->az = odometry.az;
        trace->cmd_x = command.x;
        trace->cmd_v = command.v;
        trace->cmd_len = command.len;
        trace->l_len = left.link().len_;
        trace->r_len = right.link().len_;
        trace->l_dlen = left.link().dlen_;
        trace->r_dlen = right.link().dlen_;
        trace->l_alpha = left.link().alpha_;
        trace->r_alpha = right.link().alpha_;
        trace->l_phi = left.link().phi_;
        trace->r_phi = right.link().phi_;
        trace->l_n = left.link().n_;
        trace->r_n = right.link().n_;
        trace->n_total = inputs.n_total;
        trace->l_fs = left.link().fs_;
        trace->r_fs = right.link().fs_;
        trace->Tl0 = output.ctrl.Tl[0];
        trace->Tl1 = output.ctrl.Tl[1];
        trace->Tr0 = output.ctrl.Tr[0];
        trace->Tr1 = output.ctrl.Tr[1];
        trace->Twl = output.ctrl.Twl;
        trace->Twr = output.ctrl.Twr;
        trace->fsm = static_cast<std::uint8_t>(fsm.state());
        trace->cmd_move = command.move;
        for (std::size_t i = 0; i < 6; ++i)
        {
            trace->motor_tau[i] = state.motors[i].tau_est;
            trace->motor_cmd_tau[i] = result.motors[i].tau;
        }
    }
    return result;
}

}  // namespace wbr_control
