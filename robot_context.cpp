// ============================================================================
// robot_context.cpp — 共通の小さな関数
// ============================================================================
#include "robot_context.h"

// spikeapi の IMU は resetHeading()（0 に戻す）しか持たないので、
// 値を指定して張るときは pbio の関数を直接呼ぶ。
extern "C" {
#include <pbio/imu.h>
}

#include <cmath>

namespace {
constexpr double RC_PI = 3.14159265358979;
}

float rc_imu_heading(spikeapi::IMU& imu)
{
    // imu.getHeading() を直接呼んでよいのはここだけ。
    return rc_mirror_deg(imu.getHeading());
}

float rc_heading_raw_deg(RobotContext& ctx)
{
    return rc_imu_heading(ctx.imu);
}

void rc_set_heading(RobotContext& ctx, float deg, int settle_ms)
{
    // deg はLコース基準。Rコースでは物理的な角度（符号反転）にして設定する。
    pbio_imu_set_heading(rc_mirror_deg(deg));
    rc_sleep_ms(ctx, settle_ms);
}

double rc_moved_mm(RobotContext& ctx, int32_t start_left, int32_t start_right)
{
    const int32_t delta_left  = ctx.left_wheel.getCount()  - start_left;
    const int32_t delta_right = ctx.right_wheel.getCount() - start_right;
    const double mean_deg = ((double)delta_left + (double)delta_right) * 0.5;
    return std::fabs(mean_deg * RC_PI * CFG_WHEEL_DIAMETER_MM / 360.0);
}

void rc_sleep_ms(RobotContext& ctx, int ms)
{
    if (ms <= 0) return;
    ctx.clock.sleep((uint64_t)ms * 1000);
}

void rc_stop(RobotContext& ctx)
{
    ctx.left_wheel.brake();
    ctx.right_wheel.brake();
}

void rc_hold(RobotContext& ctx)
{
    ctx.left_wheel.hold();
    ctx.right_wheel.hold();
}

int rc_pct_to_dps(int pct)
{
    if (pct >  100) pct =  100;
    if (pct < -100) pct = -100;
    return (pct * CFG_MAX_SPEED_DPS) / 100;
}

void rc_show(RobotContext& ctx, char c)
{
    ctx.display.showChar(c);
}
