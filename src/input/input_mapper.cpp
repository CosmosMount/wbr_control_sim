#include "wbr_control/input_mapper.hpp"

namespace wbr_control
{

controller::input_snapshot_t map_keyboard(const robot_sdk::keyboard_state& keyboard)
{
    // GLFW key codes are used by the simulator input bridge.  robot_sdk does
    // not yet expose modifier keys in key_code, so accept either Shift key.
    constexpr int left_shift = 340;
    constexpr int right_shift = 344;
    constexpr int enter = 257;
    constexpr int g = 71;
    controller::input_snapshot_t out{};
    out.w = keyboard.is_down(robot_sdk::key_code::w);
    out.s = keyboard.is_down(robot_sdk::key_code::s);
    out.a = keyboard.is_down(robot_sdk::key_code::a);
    out.d = keyboard.is_down(robot_sdk::key_code::d);
    out.q = keyboard.is_down(robot_sdk::key_code::q);
    out.e = keyboard.is_down(robot_sdk::key_code::e);
    out.f = keyboard.is_down(robot_sdk::key_code::f);
    out.enter = keyboard.is_down(enter);
    out.jump = keyboard.is_down(robot_sdk::key_code::space);
    out.stair = keyboard.is_down(g);
    out.shift = keyboard.is_down(left_shift) || keyboard.is_down(right_shift);
    return out;
}

}  // namespace wbr_control
