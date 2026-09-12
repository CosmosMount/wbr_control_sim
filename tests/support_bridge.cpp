// Optional C ABI for independent Python/SciPy and MJCF verification. Not a runtime backend.
#include "wbr_control/controller/support_control.hpp"
#include "wbr_control/controller/leg.hpp"

extern "C" int wbr_support_solve(const double* state, double reference, const double* disturbance,
                                 const double* previous, const double* bounds, double* output)
{
    controller::support_config cfg;
    cfg.deadline_ms = 0; cfg.max_iterations = 1000; cfg.tolerance = 0.00001f;
    controller::support_mpc mpc;
    if (!mpc.configure(cfg)) return -1;
    controller::support_sample sample;
    for (int i = 0; i < 4; ++i) sample.x[i] = static_cast<float>(state[i]);
    sample.reference = static_cast<float>(reference);
    float d[2], prev[2];
    for (int i = 0; i < 2; ++i)
    {
        d[i] = static_cast<float>(disturbance[i]); prev[i] = static_cast<float>(previous[i]);
        sample.lower[i] = static_cast<float>(bounds[i]); sample.upper[i] = static_cast<float>(bounds[i+2]);
    }
    const auto r = mpc.solve(sample,d,prev);
    output[0] = r.force[0]; output[1] = r.force[1]; output[2] = r.primal; output[3] = r.dual;
    output[4] = r.iterations; output[5] = r.solve_us;
    return static_cast<int>(r.status);
}

extern "C" void wbr_geometry_parameters(const double* joints, const double* parameters, double* output)
{
    controller::chassis_config cfg;
    cfg.l1 = static_cast<float>(parameters[0]); cfg.l2 = static_cast<float>(parameters[1]);
    for (int i = 0; i < 2; ++i)
    { cfg.spring_p1[i] = static_cast<float>(parameters[6+i]); cfg.spring_p2[i] = static_cast<float>(parameters[8+i]); }
    cfg.spring_transverse_span = static_cast<float>(parameters[10]);
    const float offsets[6] = {static_cast<float>(parameters[2]),static_cast<float>(parameters[3]),0,
                             static_cast<float>(parameters[4]),static_cast<float>(parameters[5]),0};
    for (int i = 0; i < 6; ++i) cfg.motor_zero_rad[i] = offsets[i];
    cfg.spring_force_min = 250; cfg.spring_force_max = 385; cfg.spring_damping = 4;
    for (int side = 0; side < 2; ++side)
    {
        const int first = side*3;
        controller::leg_controller leg(side == 0,first,first+1,cfg);
        leg.link().solve(0,0,controller::k_gravity,{static_cast<float>(joints[first]),0,0},
                                               {static_cast<float>(joints[first+1]),0,0});
        const auto& l = leg.link();
        double* out = output+8*side;
        out[0] = l.valid(); out[1] = l.len_; out[2] = l.alpha_; out[7] = l.fs_;
        const float axis[2] = {1,0}, hip[2] = {0,1}; float ta[2], th[2];
        l.vmc_cal(axis,ta); l.vmc_cal(hip,th);
        out[3] = ta[0]*leg.hip_sign(); out[4] = th[0]*leg.hip_sign();
        out[5] = ta[1]*leg.hip_sign(); out[6] = th[1]*leg.hip_sign();
    }
}

extern "C" void wbr_geometry(const double* joints, double* output)
{
    const double parameters[] = {.22,.26,-.06,-.20,.06,.20,-.0124237864,-.0458464778,.04321618,-.02514666,0};
    wbr_geometry_parameters(joints,parameters,output);
}

namespace
{
controller::chassis_config rig_config(const double* p)
{
    controller::chassis_config c;
    c.l1 = static_cast<float>(p[0]); c.l2 = static_cast<float>(p[1]);
    c.motor_zero_rad[0] = static_cast<float>(p[2]); c.motor_zero_rad[1] = static_cast<float>(p[3]);
    c.motor_zero_rad[3] = static_cast<float>(p[4]); c.motor_zero_rad[4] = static_cast<float>(p[5]);
    for (int i = 0; i < 2; ++i) { c.spring_p1[i] = static_cast<float>(p[6+i]); c.spring_p2[i] = static_cast<float>(p[8+i]); }
    c.spring_transverse_span = static_cast<float>(p[10]);
    c.spring_force_min = 250; c.spring_force_max = 385; c.spring_damping = 4;
    c.thip_max = 20; c.twheel_max = 5.2f;
    return c;
}
struct rig_controller
{
    controller::chassis_config cfg;
    controller::leg_controller left, right;
    controller::support_controller support;
    int mode;
    rig_controller(int selected, const double* p) : cfg(rig_config(p)),left(true,0,1,cfg),right(false,3,4,cfg),mode(selected)
    {
        cfg.advanced_support.mode = selected == 0 ? controller::support_mode::disabled : controller::support_mode::active;
        cfg.advanced_support.leso_enabled = selected == 2;
        cfg.advanced_support.deadline_ms = 0;
        support.configure(cfg.advanced_support);
    }
};
}

extern "C" void* wbr_rig_create(int mode,const double* parameters) { return new rig_controller(mode,parameters); }
extern "C" void wbr_rig_destroy(void* object) { delete static_cast<rig_controller*>(object); }
extern "C" void wbr_rig_step(void* object,const double* position,const double* velocity,const double* torque,
                             const double* state,double reference,int contact,double* output)
{
    auto& c = *static_cast<rig_controller*>(object);
    auto feedback = [&](int i) { return controller::motor_feedback{static_cast<float>(position[i]),static_cast<float>(velocity[i]),static_cast<float>(torque[i])}; };
    c.left.link().solve(0,0,controller::k_gravity,feedback(0),feedback(1));
    c.right.link().solve(0,0,controller::k_gravity,feedback(3),feedback(4));
    controller::support_sample sample;
    for (int i = 0; i < 4; ++i) sample.x[i] = static_cast<float>(state[i]);
    sample.reference = static_cast<float>(reference);
    sample.eligible = contact != 0;
    const auto& cfg = c.cfg.advanced_support;
    const float total = cfg.mass*(cfg.gravity+80*(sample.reference-sample.x[0])-12*sample.x[1]);
    const float moment = cfg.roll_inertia*(-60*sample.x[2]-10*sample.x[3]);
    sample.baseline[0] = .5f*(total+moment/cfg.half_track);
    sample.baseline[1] = .5f*(total-moment/cfg.half_track);
    float hip[2], actual[2];
    controller::leg_controller* legs[] = {&c.left,&c.right};
    for (int side = 0; side < 2; ++side)
    {
        const auto& link = legs[side]->link();
        hip[side] = -30*link.alpha_-3*link.dalpha_;
        float lo = 0, hi = 0;
        const bool feasible = link.axis_force_limits(hip[side],20,lo,hi);
        sample.eligible = sample.eligible && feasible;
        sample.lower[side] = std::max(0.0f,(lo+link.fs_)*std::cos(link.alpha_));
        sample.upper[side] = std::min(cfg.force_max,(hi+link.fs_)*std::cos(link.alpha_));
        actual[side] = (link.freal_+link.fs_)*std::cos(link.alpha_);
    }
    c.support.applied_force(actual[0],actual[1]);
    const auto result = c.support.update(sample,.001f);
    for (int side = 0; side < 2; ++side)
    {
        const auto& link = legs[side]->link();
        const float n = result.applied ? result.force[side] : sample.baseline[side];
        const float f[] = {n/std::cos(link.alpha_)-link.fs_,hip[side]};
        float a,b,w;legs[side]->apply_torque(f,0,a,b,w);
        output[side*3] = a; output[side*3+1] = b; output[side*3+2] = w;
    }
    output[6] = static_cast<int>(result.status); output[7] = result.disturbance[0]; output[8] = result.disturbance[1];
}
