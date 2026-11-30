// ============================================================================
// carry_tracking.h — 予定の直線に対するずれと、車輪とジャイロによる自己位置
// ============================================================================
#ifndef CARRY_TRACKING_H
#define CARRY_TRACKING_H
#include "carry_plan.h"
#include <cstdint>
#include <cmath>

// start→end の直線に対する今の位置。
//   remaining      … 終点までの残り（線に沿った距離。通り過ぎると負）
//   cross          … 横ずれ（正=進む向きの右）
//   target_heading … 140mm 先で線に戻る向き（±12 度まで）
struct CarryTrackError { double remaining, cross, target_heading; };
inline CarryTrackError carry_track_error(CarryPoint start,CarryPoint end,
                                         CarryPoint actual,bool reverse) {
    const double length=carry_distance(start,end);
    if (length<0.01) return {0,0,0};
    const double ux=(end.x-start.x)/length,uy=(end.y-start.y)/length;
    const double dx=actual.x-start.x,dy=actual.y-start.y;
    const double along=dx*ux+dy*uy;
    const double cross=dx*uy-dy*ux;
    double correction=-std::atan2(cross,140.0)*180.0/3.141592653589793;
    if (correction>12) correction=12;
    if (correction<-12) correction=-12;
    return {length-along,cross,carry_heading(start,end)+(reverse ? 180 : 0)+correction};
}

// 自己位置。距離は左右の車輪の平均、向きはジャイロ。区間の真ん中の向きで進める。
struct CarryOdom {
    CarryPoint point;
    int32_t left,right;
    double yaw;
    void update(int32_t next_left,int32_t next_right,double next_yaw,double wheel_mm) {
        const double change=std::remainder(next_yaw-yaw,360.0);
        const double mid=(yaw+change*0.5)*3.141592653589793/180.0;
        const double distance=(((double)next_left-left)+((double)next_right-right))*0.5*
            wheel_mm*3.141592653589793/360.0;
        point.x+=distance*std::sin(mid);
        point.y+=distance*std::cos(mid);
        left=next_left; right=next_right; yaw=next_yaw;
    }
};
#endif
