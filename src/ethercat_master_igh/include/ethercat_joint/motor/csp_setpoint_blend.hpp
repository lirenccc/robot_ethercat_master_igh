/**
 * @file csp_setpoint_blend.hpp
 * @brief 把慢于总线的 CSP 目标拆到每个总线周期（纯函数，无硬件依赖）
 *
 * 主机每拍给出一个绝对目标。速度与这段弦线一致时按间隔均分。
 * 重新指向且入段速度与弦线不同时，用两端速度、零端加速度的五次埃尔米特。
 * 与总线同拍的目标直接对齐。更慢的目标最多铺到 100 ms。
 */

#ifndef ETHERCAT_JOINT_MOTOR_CSP_SETPOINT_BLEND_HPP
#define ETHERCAT_JOINT_MOTOR_CSP_SETPOINT_BLEND_HPP

#include <cmath>
#include <cstdint>

namespace ethercat_joint {

/** 2 ms 总线下 50 拍 = 100 ms，盖住 10 ms 控制环的抖动。 */
inline constexpr int32_t kCspSetpointBlendMaxSteps = 50;

struct CspSetpointBlend {
    int32_t origin = 0;
    int32_t goal = 0;
    int32_t index = 0;
    int32_t steps = 1;
    int32_t last_output = 0;
    uint64_t last_cmd_ns = 0;
    bool primed = false;
    bool have_vel = false;
    bool quintic = false;
    double vel_per_step = 0.0;
    double m0 = 0.0;
    double m1 = 0.0;
};

inline double cspQuinticHermite(
    double s, double p0, double p1, double slope0, double slope1) noexcept
{
    const double s3 = s * s * s;
    const double s4 = s3 * s;
    const double s5 = s4 * s;
    const double h00 = 1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5;
    const double h10 = s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5;
    const double h01 = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
    const double h11 = -4.0 * s3 + 7.0 * s4 - 3.0 * s5;
    return h00 * p0 + h10 * slope0 + h01 * p1 + h11 * slope1;
}

inline void resetCspSetpointBlend(
    CspSetpointBlend & blend, int32_t position, uint64_t now_ns) noexcept
{
    blend.origin = position;
    blend.goal = position;
    blend.index = 1;
    blend.steps = 1;
    blend.last_output = position;
    blend.last_cmd_ns = now_ns;
    blend.primed = true;
    blend.have_vel = false;
    blend.quintic = false;
    blend.vel_per_step = 0.0;
    blend.m0 = 0.0;
    blend.m1 = 0.0;
}

inline int32_t stepCspSetpointBlend(
    CspSetpointBlend & blend,
    int32_t goal,
    uint64_t now_ns,
    uint64_t bus_cycle_ns) noexcept
{
    if (!blend.primed) {
        resetCspSetpointBlend(blend, goal, now_ns);
        return goal;
    }
    if (goal != blend.goal) {
        int32_t steps = 1;
        if (bus_cycle_ns > 0U && now_ns > blend.last_cmd_ns) {
            const uint64_t dt = now_ns - blend.last_cmd_ns;
            const uint64_t n = (dt + bus_cycle_ns / 2U) / bus_cycle_ns;
            if (n >= 2U) {
                const uint64_t capped = n > static_cast<uint64_t>(kCspSetpointBlendMaxSteps)
                    ? static_cast<uint64_t>(kCspSetpointBlendMaxSteps)
                    : n;
                steps = static_cast<int32_t>(capped);
            }
        }
        const double v0 = blend.have_vel ? blend.vel_per_step : 0.0;
        blend.origin = blend.last_output;
        blend.goal = goal;
        blend.steps = steps;
        blend.index = 1;
        blend.last_cmd_ns = now_ns;
        const double delta = static_cast<double>(blend.goal) - static_cast<double>(blend.origin);
        const double chord = delta / static_cast<double>(steps);
        blend.quintic = blend.have_vel && std::fabs(v0) > 0.5 &&
            std::fabs(v0 - chord) > 0.5 && steps >= 2;
        blend.m0 = v0 * static_cast<double>(steps);
        blend.m1 = delta;
    } else if (blend.index < blend.steps) {
        ++blend.index;
    }
    const int32_t prev = blend.last_output;
    int32_t out = blend.goal;
    if (blend.quintic && blend.steps > 0) {
        const double s = static_cast<double>(blend.index) / static_cast<double>(blend.steps);
        out = static_cast<int32_t>(std::llround(cspQuinticHermite(
            s, static_cast<double>(blend.origin), static_cast<double>(blend.goal),
            blend.m0, blend.m1)));
    } else if (blend.steps > 0) {
        const int64_t delta =
            static_cast<int64_t>(blend.goal) - static_cast<int64_t>(blend.origin);
        out = static_cast<int32_t>(
            static_cast<int64_t>(blend.origin) +
            delta * static_cast<int64_t>(blend.index) / static_cast<int64_t>(blend.steps));
    }
    blend.vel_per_step = static_cast<double>(out - prev);
    blend.have_vel = true;
    blend.last_output = out;
    return out;
}

}  // namespace ethercat_joint

#endif  // ETHERCAT_JOINT_MOTOR_CSP_SETPOINT_BLEND_HPP
