// ============================================================================
// rally_cross_control.h — 直進の横ずれを戻す外側のループ（ETラリーの直進と同じ）
// ----------------------------------------------------------------------------
// 予定の直線からの横ずれ（cross_left_mm）に比例して、狙う向きを少しだけ傾ける。
// 傾きは最大 ±1.78 度（0.031 rad）、走り出しの 0.15 秒で 0 から上げ、
// 1周期あたりの変化も制限する。内側の向きの PD は heading_pd.h。
// ============================================================================
#ifndef RALLY_CROSS_CONTROL_H
#define RALLY_CROSS_CONTROL_H

#include <cmath>

struct RallyCrossGuide {
    static constexpr double PI = 3.141592653589793;
    double nominal_deg;
    double previous_yaw_deg;
    double forward_mm = 0.0;
    double cross_left_mm = 0.0;
    double correction_rad = 0.0;

    RallyCrossGuide(double nominal, double yaw)
        : nominal_deg(nominal), previous_yaw_deg(yaw) {}

    double update(double step_mm, double yaw_deg, double dt_seconds,
                  double elapsed_seconds) {
        const double change = std::remainder(yaw_deg - previous_yaw_deg, 360.0);
        const double relative_rad =
            (previous_yaw_deg + change * 0.5 - nominal_deg) * PI / 180.0;
        forward_mm += step_mm * std::cos(relative_rad);
        cross_left_mm += step_mm * std::sin(relative_rad);
        previous_yaw_deg = yaw_deg;

        // 横ずれ 1mm あたり 0.0044 rad、上限 0.031 rad。
        double wanted = -0.0044 * cross_left_mm;
        if (wanted > 0.031) wanted = 0.031;
        if (wanted < -0.031) wanted = -0.031;
        double ramp = elapsed_seconds / 0.15;
        if (ramp > 1.0) ramp = 1.0;
        if (ramp < 0.0) ramp = 0.0;
        wanted *= ramp;
        double dt = dt_seconds;
        if (dt < 0.0) dt = 0.0;
        if (dt > 0.05) dt = 0.05;
        const double slew = 0.010 * dt / 0.010;
        double delta = wanted - correction_rad;
        if (delta > slew) delta = slew;
        if (delta < -slew) delta = -slew;
        correction_rad += delta;
        return nominal_deg + correction_rad * 180.0 / PI;
    }
};

#endif
