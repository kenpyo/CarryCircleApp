// ============================================================================
// circle_motion.h — 周回の半径・向き・速さの計算
// ----------------------------------------------------------------------------
// 半径と回る向きは CarryPlan（経路）から来る。集めた形は配置ごとに変わるので、
// 円の中心・半径・向きは経路を解いたときに決まる（carry_layout.h）。
//
// dir は「yaw が増える向きに回るなら +1」。
//   dir=+1 … 図で左回り（右輪が外）
//   dir=-1 … 図で右回り（左輪が外）
// 呼ぶ側は回った角度に dir を掛けて、いつでも「回った量が正」になるようにする。
// ============================================================================
#ifndef CARRY_CIRCLE_MOTION_H
#define CARRY_CIRCLE_MOTION_H
#include "carry_plan.h"
#include <cmath>
#include <cstdint>

constexpr double CIRCLE_PI=3.141592653589793;

// 経路が持つ半径。壊れた値なら設定の値を使う。
inline double circle_radius(const CarryConfig& c,const CarryPlan& p) {
    return (std::isfinite(p.circle_radius_mm) && p.circle_radius_mm>c.wheel_tread_mm/2) ?
        p.circle_radius_mm : c.circle_radius_mm;
}
// yaw が増える向きに回るなら +1。
inline double circle_dir(const CarryPlan& p) { return p.circle_increasing ? -1.0 : 1.0; }

inline double circle_inner_dps(const CarryConfig& c,double radius) {
    return c.circle_outer_speed_dps*(radius-c.wheel_tread_mm/2)/(radius+c.wheel_tread_mm/2);
}
// 円に沿って進んだ距離。左右の車輪の差から出す（速さの比を丸めた誤差が積もらない）。
inline double circle_progress_mm(double radius,double dir,double left_deg,double right_deg,
                                 double wheel_diameter_mm,double tread_mm) {
    return dir*radius*(right_deg-left_deg)*wheel_diameter_mm*CIRCLE_PI/(360*tread_mm);
}
// 走り出しのランプ（0.6 秒で 0→1、smoothstep）。
inline double circle_ramp(uint64_t elapsed_us) {
    const double u=std::fmin(1.0,elapsed_us/600000.0);
    return u*u*(3-2*u);
}
// 内外輪の速さ [deg/s]。外輪が上限を超えるときは、比を保ったまま両方下げる
// （外輪だけが頭打ちすると内外の比が崩れ、実際の半径が大きくなる）。
inline void circle_wheel_dps(const CarryConfig& c,double radius,double* outer,double* inner) {
    *outer=c.circle_outer_speed_dps;
    *inner=circle_inner_dps(c,radius);
    if (c.circle_max_wheel_dps>0 && *outer>c.circle_max_wheel_dps) {
        const double k=c.circle_max_wheel_dps/ *outer;
        *outer*=k; *inner*=k;
    }
}
#endif
