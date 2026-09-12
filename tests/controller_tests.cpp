#include "wbr_control/controller/balance.hpp"
#include "wbr_control/controller/chassis_fsm.hpp"
#include "wbr_control/controller/sample_clock.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

using namespace controller;
namespace
{
int checks = 0;
void check(bool condition, const char* message)
{
    ++checks;
    if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
bool near(float a, float b, float tolerance = 1e-4f) { return std::fabs(a-b) <= tolerance; }
bool zero(const msg_motor_cmd_t& output)
{
    for (float t : output.tau) if (t != 0.0f) return false;
    return true;
}

void clock_tests()
{
    sample_clock clock;
    check(clock.accept(0, .001f), "first timestamp accepted");
    check(clock.accept(.001, .001f), "advancing zero-content frame accepted");
    check(!clock.accept(.001, .001f), "duplicate state rejected");
    check(!clock.accept(0, .001f), "backward time rejected");
    check(!clock.accept(.020, .001f), "missed fixed-step samples rejected");
    check(clock.accept(.021, .001f), "clock resynchronizes after gap");
    check(!clock.accept(std::numeric_limits<double>::infinity(), .001f), "invalid time rejected");
    clock.reset();
    check(clock.accept(0, .001f), "explicit epoch reset accepted");
}

void trajectory_tests()
{
    chassis_config cfg;
    command_fusion fusion;
    fusion.reset(cfg);
    input_snapshot_t keys;
    msg_ins_t ins;
    msg_pendulum_t pendulum;
    pendulum.planar_valid = true;
    fusion.update(keys, pendulum, ins, cfg, .001f);
    keys.enter = true;
    fusion.update(keys, pendulum, ins, cfg, .001f);
    check(fusion.msg().move, "enable edge accepted after release");
    keys.enter = false; keys.w = true;
    float previous = 0;
    for (int i = 0; i < 1500; ++i)
    {
        fusion.update(keys, pendulum, ins, cfg, .001f);
        check(std::fabs(fusion.msg().v - previous) <= .00101f, "bounded acceleration");
        check(std::fabs(fusion.msg().x - pendulum.x) <= cfg.max_position_error + 1e-5f, "blocked robot reference bounded");
        previous = fusion.msg().v;
    }
    check(near(previous, cfg.max_cmd_velocity), "speed target reached");
    keys.w = false;
    fusion.update(keys, pendulum, ins, cfg, .001f);
    check(fusion.msg().v > .79f && fusion.msg().a < 0, "release brakes without a velocity step");
    keys.s = true;
    for (int i = 0; i < 1600; ++i) fusion.update(keys, pendulum, ins, cfg, .001f);
    check(near(fusion.msg().v, -cfg.max_cmd_velocity), "reverse command never locks waiting for feedback");
    keys.enter = true;
    fusion.update(keys, pendulum, ins, cfg, .001f);
    check(fusion.msg().stop && !fusion.msg().move && fusion.msg().v == 0, "disable edge stops motion");
    fusion.update(keys, pendulum, ins, cfg, .001f);
    check(!fusion.msg().stop, "stop is an edge");

    command_fusion a, b;
    a.reset(cfg); b.reset(cfg);
    keys = {};
    a.update(keys, pendulum, ins, cfg, .001f); b.update(keys, pendulum, ins, cfg, .002f);
    keys.enter = true;
    a.update(keys, pendulum, ins, cfg, .001f); b.update(keys, pendulum, ins, cfg, .002f);
    keys.enter = false; keys.w = true; keys.a = true;
    for (int i = 0; i < 400; ++i) a.update(keys, pendulum, ins, cfg, .001f);
    for (int i = 0; i < 200; ++i) b.update(keys, pendulum, ins, cfg, .002f);
    check(near(a.msg().v, b.msg().v), "trajectory acceleration uses seconds");
    check(near(a.msg().dyaw, b.msg().dyaw), "yaw acceleration uses seconds");
}

void odometry_tests()
{
    odometry grounded;
    const float q[4] = {1,0,0,0}, acc[3] = {0,0,k_gravity};
    grounded.update(q, acc, 0, 0, .001f);
    check(grounded.velocity_variance() < .1f, "measurement reduces covariance");
    for (int i = 0; i < 3000; ++i) grounded.update(q, acc, 1, 0, .001f);
    check(near(grounded.v, 1, .01f), "constant wheel velocity converges");
    odometry airborne = grounded, other = grounded;
    const float before = airborne.velocity_variance();
    for (int i = 0; i < 500; ++i)
    {
        airborne.update(q, acc, 1000, 0, .001f, false);
        other.update(q, acc, -1000, 0, .001f, false);
        grounded.update(q, acc, 1, 0, .001f, true);
    }
    check(near(airborne.v, other.v), "airborne spinning wheels have no influence");
    check(airborne.v > .9f, "airborne velocity preserved");
    check(airborne.velocity_variance() > before && airborne.velocity_variance() > grounded.velocity_variance(),
          "missing wheel observation retains uncertainty");
    for (int i = 0; i < 5000; ++i)
    {
        grounded.update(q, acc, 1, 0, .001f);
        check(std::isfinite(grounded.velocity_variance()) && grounded.velocity_variance() > 0, "covariance remains positive and finite");
    }
}

void gain_tests()
{
    chassis_config cfg;
    lqr_solver lqr;
    float ref[10] = {}, obs[10] = {};
    obs[8] = .001f;
    lqr.update(.204999f, .204999f, ref, obs, cfg);
    float before = lqr.tout[2];
    lqr.update(.205001f, .205001f, ref, obs, cfg);
    check(std::fabs(before-lqr.tout[2]) < 1e-4f, "no centimetre quantization jump");
    cfg.lqr_blend_width = .02f;
    lqr.mode = lqr_mode::low;
    lqr.update(.239999f, .239999f, ref, obs, cfg);
    before = lqr.tout[2];
    lqr.mode = lqr_mode::high;
    lqr.update(.240001f, .240001f, ref, obs, cfg);
    check(std::fabs(before-lqr.tout[2]) < 1e-4f, "optional LOW/HIGH blend continuous");
}

void geometry_tests()
{
    chassis_config cfg;
    link_solver link(false, 0, 1, cfg);
    int valid_count = 0, invalid_count = 0;
    for (int a = -12; a <= 12; ++a)
        for (int b = -12; b <= 12; ++b)
        {
            motor_feedback j1{a*.1f,0,0}, j4{b*.1f,0,0};
            link.solve(0,0,k_gravity,j1,j4);
            if (!link.valid()) { ++invalid_count; continue; }
            ++valid_count;
            check(std::isfinite(link.n_corrected_), "finite corrected force over valid geometry");
            for (float hip : {-60.0f, -10.0f, 0.0f, 10.0f, 60.0f})
                for (float force : {-1000.0f,0.0f,1000.0f})
                {
                    const float request[2] = {force,hip};
                    float torque[2], applied[2], remapped[2];
                    check(link.allocate(request, cfg.thip_max, torque, applied), "valid geometry allocation succeeds");
                    check(std::fabs(torque[0]) <= cfg.thip_max + .001f && std::fabs(torque[1]) <= cfg.thip_max + .001f,
                          "allocated torques respect both joint limits");
                    link.vmc_cal(applied, remapped);
                    check(near(torque[0],remapped[0]) && near(torque[1],remapped[1]), "applied force maps to actual joint output");
                    float inverse[2]; link.generalized_from_torque(torque, inverse);
                    check(near(inverse[0],applied[0], .01f) && near(inverse[1],applied[1], .01f),
                          "telemetry inverse agrees with final force allocation");
                    float hip_only[2] = {0,hip}, ht[2]; link.vmc_cal(hip_only, ht);
                    if (std::fabs(ht[0]) <= cfg.thip_max && std::fabs(ht[1]) <= cfg.thip_max)
                        check(near(applied[1],hip), "feasible balance hip torque preserved under force saturation");
                }
        }
    link.solve(0,0,k_gravity, motor_feedback{-k_pi,0,0}, motor_feedback{});
    if (!link.valid()) ++invalid_count;
    check(valid_count > 100 && invalid_count > 0, "geometry sweep includes valid and singular configurations");
    motor_feedback j1{}, j4{};
    j1.q = std::numeric_limits<float>::quiet_NaN();
    link.solve(0,0,k_gravity,j1,j4);
    float request[2] = {100,10}, t[2], applied[2];
    check(!link.valid() && !link.allocate(request,40,t,applied), "NaN geometry rejected");
    check(t[0] == 0 && t[1] == 0, "invalid geometry produces zero allocation");
    j1 = {}; j4 = {};
    link.solve(0,0,k_gravity,j1,j4);
    check(link.valid(), "geometry recovers on valid sample");
    check(near(link.n_corrected_, link.n_, .001f), "first derivative sample has no kick");
}

struct fixture
{
    chassis_config cfg;
    leg_controller left{true,0,1,cfg}, right{false,3,4,cfg};
    chassis_fsm fsm;
    msg_ins_t ins;
    msg_cmd_t cmd;
    msg_odometry_t odom;
    fsm_outputs out;
    explicit fixture(chassis_config settings = {}) : cfg(settings)
    { ins.accel[2] = k_gravity; fsm.init(cfg); sensors(); }
    void sensors(float length = .2f, float contact = 60)
    {
        motor_feedback j{};
        left.link().solve(0,0,k_gravity,j,j); right.link().solve(0,0,k_gravity,j,j);
        for (auto* l : {&left.link(), &right.link()})
        { l->len_ = length; l->n_ = contact; l->alpha_ = 0; l->phi_ = 1.1f; l->dlen_ = 0; }
    }
    void step(bool dead = false)
    {
        fsm_inputs in{ins,cmd,odom,left,right};
        in.observed_x[0] = odom.x;
        in.observed_x[1] = odom.v;
        in.n_total = left.link().n_+right.link().n_;
        in.chassis_dead = dead;
        fsm.step(in,out);
    }
    void normal()
    {
        cmd.move = true;
        for (int i = 0; i < 4; ++i) { sensors(); step(); }
        check(fsm.state() == chassis_state::normal, "fixture enters normal through public FSM");
    }
};

void fsm_tests()
{
    fixture f; f.normal();
    check(f.out.pendulum.planar_valid, "normal reports planar references valid");
    f.cmd.spin = true; f.sensors(); f.step(); f.sensors(); f.step();
    check(f.fsm.state() == chassis_state::spin && f.out.pendulum.planar_valid, "spin retains planar estimate");
    f.step(true);
    check(f.fsm.state() == chassis_state::relax && zero(f.out.motor), "fault cuts all outputs in same cycle");
    f.sensors(); f.step(true);
    check(f.fsm.state() == chassis_state::relax && zero(f.out.motor), "persistent fault cannot re-enable");
    f.sensors(); f.step(false);
    check(f.fsm.state() == chassis_state::relax && zero(f.out.motor), "fault latch requires enable release");

    fixture tilted; tilted.normal(); tilted.left.link().alpha_ = -.9f; tilted.step();
    check(tilted.fsm.state() == chassis_state::relax && zero(tilted.out.motor), "negative excessive angle also stops same cycle");
    fixture no_contact; no_contact.normal(); no_contact.cmd.jump = true; no_contact.sensors(.2f,0); no_contact.step();
    check(no_contact.fsm.state() != chassis_state::jump, "unsupported jump request discarded");

    fixture jump;
    jump.cmd.jump = true; jump.sensors(); jump.step();
    check(jump.fsm.state() == chassis_state::jump, "supported standalone jump works");
    fixture translated;
    translated.odom.x = 10.0f; translated.cmd.jump = true; translated.step();
    check(near(translated.out.ctrl.Twl, jump.out.ctrl.Twl) && near(translated.out.ctrl.Tl[1], jump.out.ctrl.Tl[1]),
          "jump references are invariant to accumulated odometry origin");
    jump.cmd.jump = false; jump.sensors(.33f,0); jump.step();
    check(!jump.fsm.wheel_observation_valid() && jump.out.ctrl.Twl == 0, "retraction disables wheel feedback and wheel torque");
    jump.sensors(.16f,0); jump.step();
    check(jump.out.ctrl.Tl[0] != 700.0f && !jump.fsm.wheel_observation_valid(), "shortening cannot restart extension");
    for (int i = 0; i < 1300; ++i) { jump.sensors(.16f,0); jump.step(); }
    check(jump.fsm.state() == chassis_state::offground, "air timeout never invents landing");
    for (int i = 0; i < 25; ++i) { jump.sensors(.16f,60); jump.step(); }
    check(jump.fsm.state() != chassis_state::offground, "debounced support permits landing exit");

    fixture stop; stop.cmd.jump = true; stop.step(); stop.cmd.jump = false; stop.cmd.stop = true; stop.step();
    check(stop.fsm.state() == chassis_state::relax && zero(stop.out.motor), "explicit stop interrupts standalone jump");

    fixture bad; bad.normal(); bad.cmd.v = std::numeric_limits<float>::quiet_NaN(); bad.step();
    check(bad.fsm.state() == chassis_state::relax && zero(bad.out.motor), "invalid reference fails closed");
}

void advanced_support_integration_tests()
{
    chassis_config cfg;
    cfg.advanced_support.deadline_ms = 0;
    cfg.spring_force_min = 250; cfg.spring_force_max = 385; cfg.spring_damping = 4;
    cfg.gff = cfg.advanced_support.mass*cfg.advanced_support.gravity*.5f;
    fixture baseline(cfg);
    cfg.advanced_support.mode = support_mode::shadow;
    fixture shadow(cfg);
    cfg.advanced_support.mode = support_mode::active;
    fixture active(cfg);
    baseline.normal(); shadow.normal(); active.normal();
    bool selected = false, changed = false, solved = false;
    for (int i = 0; i < 350; ++i)
    {
        for (auto* f : {&baseline,&shadow,&active})
        { f->cmd.len = .24f; f->sensors(); f->step(); }
        for (int motor = 0; motor < 6; ++motor)
            check(baseline.out.motor.tau[motor] == shadow.out.motor.tau[motor],
                  "shadow has bit-identical motor output to disabled support");
        const auto& diagnostic = active.fsm.support_diagnostics();
        selected = selected || diagnostic.applied;
        solved = solved || diagnostic.status == mpc_status::solved;
        changed = changed || std::fabs(active.out.ctrl.Tl[0]-baseline.out.ctrl.Tl[0]) > .1f;
        check(near(active.out.ctrl.Tl[1],baseline.out.ctrl.Tl[1]) &&
              near(active.out.ctrl.Tr[1],baseline.out.ctrl.Tr[1]) &&
              near(active.out.ctrl.Twl,baseline.out.ctrl.Twl) && near(active.out.ctrl.Twr,baseline.out.ctrl.Twr),
              "support replacement preserves longitudinal LQR hip and wheel requests");
    }
    check(selected && changed && solved,"active support solves and replaces axial force through public FSM");
    active.sensors(.2f,0); active.step();
    check(!active.fsm.support_diagnostics().applied && active.fsm.support_diagnostics().disturbance[0] == 0,
          "loss of contact resets support during FSM startup grace");
    active.sensors(); active.step(); active.step(true);
    check(zero(active.out.motor) && !active.fsm.support_diagnostics().applied,
          "fault removes advanced support and all motor outputs in same cycle");
}

void support_tests()
{
    for (bool projection : {false, true})
    {
        fixture f;
        f.cfg.height_projection = projection;
        f.cfg.fsm_pid.len_balance.kp = 100.0f;
        f.cfg.fsm_pid.len_balance.kd = 0.0f;
        f.fsm.init(f.cfg);
        f.ins.roll = .12f;
        f.normal();
        for (float target : {f.cfg.lmin, f.cfg.lmax})
        {
            f.cmd.len = target;
            for (int i = 0; i < 1600; ++i)
            {
                f.sensors(.2f,60);
                f.left.link().alpha_ = .4f;
                f.right.link().alpha_ = -.2f;
                f.step();
                const float lr = .2f + (f.out.ctrl.Tl[0]-f.cfg.gff+f.left.link().fs_)/100.0f;
                const float rr = .2f + (f.out.ctrl.Tr[0]-f.cfg.gff+f.right.link().fs_)/100.0f;
                check(lr >= f.cfg.lmin-.0001f && lr <= f.cfg.lmax+.0001f &&
                      rr >= f.cfg.lmin-.0001f && rr <= f.cfg.lmax+.0001f,
                      "coordinated support references stay within both leg limits");
                if (projection)
                    check(near(lr*std::cos(.4f)-rr*std::cos(-.2f), -.1f, .001f),
                          "projection preserves attainable differential height at travel limits");
                else check(near(lr-rr, -.1f, .001f), "common reference preserves roll correction at travel limits");
            }
        }
    }
}
}

int main()
{
    clock_tests(); trajectory_tests(); odometry_tests(); gain_tests(); geometry_tests(); fsm_tests(); support_tests();
    advanced_support_integration_tests();
    std::printf("PASS: %d control checks\n", checks);
}
