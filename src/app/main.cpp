#include "wbr_control/config.hpp"
#include "wbr_control/control_loop.hpp"
#include "wbr_control/transport.hpp"
#include "wbr_control/visualizer.hpp"

#include <wbr_control/controller/balance.hpp>
#include <wbr_control/controller/chassis_fsm.hpp>
#include <wbr_control/controller/imu_fusion.hpp>
#include <wbr_control/controller/leg.hpp>
#include <wbr_control/controller/sample_clock.hpp>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>

namespace
{
std::string config_path(int argc, char** argv)
{
    for (int i = 1; i + 1 < argc; ++i)
        if (std::strcmp(argv[i], "-c") == 0 || std::strcmp(argv[i], "--config") == 0) return argv[i + 1];

    const char* candidates[] = {
        "config/robots/wbr.yaml",
        "../config/robots/wbr.yaml",
        "../../wbr_control/config/robots/wbr.yaml",
        "wbr_control/config/robots/wbr.yaml",
        "../wbr_control/config/robots/wbr.yaml",
    };
    for (const char* candidate : candidates)
        if (std::filesystem::exists(candidate)) return candidate;
    return candidates[0];
}
}

int main(int argc, char** argv)
{
    wbr_control::config cfg{};
    std::string error;
    const auto path = config_path(argc, argv);
    if (!wbr_control::load_config(path, cfg, error))
    {
        std::fprintf(stderr, "wbr_control: config error (%s): %s\n", path.c_str(), error.c_str());
        return 1;
    }

    wbr_control::transport transport;
    if (!transport.start(cfg.ipc_prefix)) return 1;
    wbr_control::visualizer visualizer;
    visualizer.start();
    const int visualizer_divider_limit = std::max(1, static_cast<int>(cfg.control_hz / 50.0f + 0.5f));
    int visualizer_divider = 0;

    controller::mahony_filter mahony;
    controller::command_fusion fusion;
    controller::msg_pendulum_t pendulum{};
    controller::leg_controller left(true, 0, 1, cfg.chassis);
    controller::leg_controller right(false, 3, 4, cfg.chassis);
    controller::odometry odometry;
    controller::chassis_fsm fsm;
    controller::sample_clock sample_clock;
    mahony.reset();
    fusion.reset(cfg.chassis);
    fsm.init(cfg.chassis);

    std::printf("wbr_control started (config=%s, topic_ns=%s, control_hz=%.1f)\n",
                path.c_str(), cfg.ipc_prefix.c_str(), cfg.control_hz);
    while (true)
    {
        robot_sdk::low_state state{};
        robot_sdk::keyboard_state keyboard{};
        robot_sdk::tick_message tick{};
        bool reset = false;
        if (!transport.wait(state, keyboard, tick, reset)) continue;
        if (reset)
        {
            sample_clock.reset();
            mahony.reset();
            fusion.reset(cfg.chassis);
            pendulum = {};
            odometry.reset();
            fsm.init(cfg.chassis);
            left = controller::leg_controller(true, 0, 1, cfg.chassis);
            right = controller::leg_controller(false, 3, 4, cfg.chassis);
        }
        wbr_control::telemetry sample{};
        const auto command = wbr_control::run_controller(state, keyboard, cfg, mahony, fusion, pendulum,
                                                          left, right, odometry, fsm, &sample,
                                                          sample_clock.accept(state.time, cfg.chassis.control_dt));
        if (++visualizer_divider >= visualizer_divider_limit)
        {
            visualizer_divider = 0;
            visualizer.publish(sample);
        }
        transport.send(tick, command);
    }
}
