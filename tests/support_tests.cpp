#include "wbr_control/controller/support_control.hpp"
#include "wbr_control/controller/math.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

using namespace controller;
namespace
{
void check(bool ok, const char* text)
{ if (!ok) { std::fprintf(stderr,"FAIL: %s\n",text); std::exit(1); } }

void observer_test()
{
    axis_leso observer;
    observer.reset(0,0);
    double p = 0, v = 0;
    for (int i = 0; i < 3000; ++i)
    {
        // A constant unknown acceleration with a known, time-varying input.
        const double known = .3*std::sin(i*.001);
        observer.update(static_cast<float>(p),static_cast<float>(known),.001f,18,3);
        p += .001*v + .5e-6*(known+.8); v += .001*(known+.8);
    }
    check(std::fabs(observer.disturbance()-.8f) < .03f,"LESO estimates matching acceleration residual");
    observer.reset(1,0);
    check(observer.disturbance() == 0,"LESO reset removes old disturbance");
}

void optimizer_test()
{
    support_config cfg;
    cfg.deadline_ms = 0;
    support_mpc mpc;
    check(mpc.configure(cfg),"MPC model configuration");
    support_sample s;
    s.x[0] = s.reference = .24f;
    float previous[2] = {cfg.mass*cfg.gravity/2,cfg.mass*cfg.gravity/2}, disturbance[2] = {};
    auto result = mpc.solve(s,disturbance,previous);
    std::printf("equilibrium status=%d it=%d residual=(%.5g,%.5g) us=%.0f\n",int(result.status),result.iterations,result.primal,result.dual,result.solve_us);
    check(result.status == mpc_status::solved,"equilibrium QP converges");
    check(std::fabs(result.force[0]-previous[0]) < .2f && std::fabs(result.force[1]-previous[1]) < .2f,
          "gravity enters total support exactly once");
    s.reference = .28f;
    result = mpc.solve(s,disturbance,previous);
    std::printf("step status=%d it=%d residual=(%.5g,%.5g) us=%.0f F=%.3f\n",int(result.status),result.iterations,result.primal,result.dual,result.solve_us,result.force[0]);
    check(result.status == mpc_status::solved,"height step QP converges");
    check(result.force[0] > previous[0] && result.force[0]-previous[0] <= cfg.force_rate*cfg.period+.2f,
          "height step respects force slew");
    s.lower[0] = 120; s.upper[0] = 100;
    check(mpc.solve(s,disturbance,previous).status != mpc_status::solved,"empty force set rejected");
    s.lower[0] = 0; s.upper[0] = 180; s.x[0] = .6f;
    check(mpc.solve(s,disturbance,previous).status != mpc_status::solved,"unreachable first-step height is not reported solved");
    s.x[0] = .24f; s.x[2] = .1f;
    cfg.max_iterations = 1; mpc.configure(cfg);
    check(mpc.solve(s,disturbance,previous).status == mpc_status::iteration_limit,"solver iteration budget enforced");
    cfg.max_iterations = 120; cfg.deadline_ms = .000001f; mpc.configure(cfg);
    check(mpc.solve(s,disturbance,previous).status == mpc_status::deadline,"solver deadline enforced");
}

struct rollout_result { double error; double roll_error; int solved; int failed; float max_us; };
rollout_result rollout(bool leso, bool mpc = true)
{
    support_config cfg;
    cfg.mode = support_mode::active; cfg.leso_enabled = leso; cfg.mpc_enabled = mpc; cfg.deadline_ms = 0;
    support_controller control;
    check(control.configure(cfg),"support controller configured");
    support_sample s;
    s.eligible = true; s.x[0] = .22f; s.reference = .25f;
    const float eq = cfg.mass*cfg.gravity/2;
    float previous[2] = {eq,eq};
    int solved = 0, failed = 0;
    double error = 0, roll_error = 0;
    float max_us = 0;
    for (int i = 0; i < 4000; ++i)
    {
        const float total = cfg.mass*(cfg.gravity + 80*(s.reference-s.x[0])-12*s.x[1]);
        const float moment = cfg.roll_inertia*(-60*s.x[2]-10*s.x[3]);
        s.baseline[0] = .5f*(total+moment/cfg.half_track);
        s.baseline[1] = .5f*(total-moment/cfg.half_track);
        control.applied_force(previous[0],previous[1]);
        auto r = control.update(s,.001f);
        if (i%10 == 0) { if (r.status == mpc_status::solved) ++solved; else ++failed; }
        max_us = std::max(max_us,r.solve_us);
        check(r.applied,"active eligible output selected");
        for (int side = 0; side < 2; ++side)
        {
            check(std::isfinite(r.force[side]) && r.force[side] >= 0 && r.force[side] <= 180,"force bounded in rollout");
            check(std::fabs(r.force[side]-previous[side]) <= cfg.force_rate*.001f+.001f,"fast-loop slew respected");
            previous[side] = r.force[side];
        }
        const float az = (r.force[0]+r.force[1])/cfg.mass-cfg.gravity + (i > 1000 ? .8f : 0);
        const float ar = cfg.half_track*(r.force[0]-r.force[1])/cfg.roll_inertia + (i > 1000 ? 1.0f : 0);
        s.x[0] += .001f*s.x[1]+.5e-6f*az; s.x[1] += .001f*az;
        s.x[2] += .001f*s.x[3]+.5e-6f*ar; s.x[3] += .001f*ar;
        check(s.x[0] > .16f && s.x[0] < .36f && std::fabs(s.x[2]) < .3f,"rollout stays inside state bounds");
        if (i >= 3000) { error += std::fabs(s.x[0]-s.reference)/1000; roll_error += std::fabs(s.x[2])/1000; }
    }
    const auto d = control.diagnostics();
    std::printf("MPC=%d LESO=%d height_error=%.6f roll_error=%.6f d=(%.3f,%.3f) solved=%d non_solved=%d max_us=%.0f\n",
                mpc,leso,error,roll_error,d.disturbance[0],d.disturbance[1],solved,failed,max_us);
    s.eligible = false;
    auto stopped = control.update(s,.001f);
    check(!stopped.applied && stopped.disturbance[0] == 0,"contact loss resets compensation");
    return {error,roll_error,solved,failed,max_us};
}

void gating_test()
{
    support_config cfg; cfg.mode = support_mode::shadow; cfg.deadline_ms = 0;
    support_controller control; check(control.configure(cfg),"shadow configuration");
    support_sample s; s.eligible = true; s.x[0] = .22f; s.reference = .25f;
    s.baseline[0] = s.baseline[1] = cfg.mass*cfg.gravity*.5f;
    control.applied_force(s.baseline[0],s.baseline[1]);
    check(!control.update(s,.001f).applied,"shadow never selects candidate force");
    check(!control.update(s,.001f).applied && control.diagnostics().status == mpc_status::idle,
          "missing final applied force resets observer and planner");
    s.x[0] = std::numeric_limits<float>::quiet_NaN();
    check(!control.update(s,.001f).applied,"invalid measurement disables controller");
    cfg.mass = 0;
    check(!control.configure(cfg),"invalid model rejected");
}

void fallback_test()
{
    support_config cfg; cfg.mode = support_mode::active; cfg.deadline_ms = .000001f;
    support_controller control; check(control.configure(cfg),"fallback configuration");
    support_sample s; s.eligible = true; s.x[0] = .24f; s.reference = .26f;
    s.baseline[0] = s.baseline[1] = cfg.mass*cfg.gravity*.5f;
    control.applied_force(s.baseline[0],s.baseline[1]);
    const auto r = control.update(s,.001f);
    check(r.status == mpc_status::deadline && r.applied,"deadline selects constrained fallback");
    check(std::fabs(r.force[0]-s.baseline[0]) < 1e-5f && std::fabs(r.force[1]-s.baseline[1]) < 1e-5f,
          "deadline never applies an unfinished optimizer candidate");
    // A shrinking feasible set outranks continuity when there is no intersection.
    s.upper[0] = s.upper[1] = 20;
    control.applied_force(r.force[0],r.force[1]);
    const auto limited = control.update(s,.001f);
    check(limited.rate_override && limited.force[0] <= 20 && limited.force[1] <= 20,
          "hard current feasibility wins over slew if force boxes become disjoint");
}
}

int main()
{
    observer_test(); optimizer_test(); gating_test(); fallback_test();
    const auto baseline = rollout(false), observed = rollout(true);
    check(observed.solved > 350,"MPC solves most nominal requests");
    check(observed.error < baseline.error*.6 && observed.roll_error < baseline.roll_error*.6,
          "LESO reduces steady disturbance error in the reduced model");
    const auto pd = rollout(false,false), leso_only = rollout(true,false);
    check(leso_only.error < pd.error*.6 && leso_only.roll_error < pd.roll_error*.6,
          "LESO-only compensation works independently of the QP");
    std::puts("PASS: support MPC/LESO tests");
}
