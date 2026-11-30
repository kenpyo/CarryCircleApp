// ============================================================================
// et_drive.cpp — ジャイロの向きの読み方
// ============================================================================
#include "et_drive.h"

namespace {
// pbio の向きは時計回りが正。このプログラムは反時計回りを正にする。
constexpr float DR_YAW_SIGN = -1.0f;
}

float dr_normalize_deg(float deg)
{
    while (deg >  180.0f) deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

float dr_yaw_deg(RobotContext& ctx)
{
    return dr_normalize_deg(DR_YAW_SIGN * rc_imu_heading(ctx.imu));
}
