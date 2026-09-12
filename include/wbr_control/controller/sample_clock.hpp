#pragma once

#include <cmath>

namespace controller
{
// Fixed-step controller: source timestamps must advance by one configured period.
// Reset only on an explicit simulation/backend epoch reset, never on stale data.
class sample_clock
{
public:
    void reset() { initialized_ = false; }
    bool accept(double time, float dt)
    {
        if (!std::isfinite(time) || time < 0.0 || !std::isfinite(dt) || dt <= 0.0f) return false;
        if (!initialized_) { last_ = time; initialized_ = true; return true; }
        const double elapsed = time - last_;
        if (elapsed <= 0.0) return false;
        last_ = time;
        return elapsed >= dt * 0.5 && elapsed <= dt * 1.5;
    }
private:
    double last_ = 0.0;
    bool initialized_ = false;
};
}
