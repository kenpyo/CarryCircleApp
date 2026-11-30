// ============================================================================
// carry_yellow_fix.h — 縦の黒線の上の目印（色の丸）を横切ったときに y を直す
// ----------------------------------------------------------------------------
// 線をなぞりながら、色を読み始めた所と、色が終わって黒（または白）に戻った所の
// 真ん中を目印の中心として、自己位置の y を合わせる。上へ走っても下へ走ってもよい。
//   position_window=true … 目印の予定位置 ±post_red_y_window_mm の外では読まない
//   white_exit=true      … 色のあとに白を読んでも「抜けた」とみなす
// ============================================================================
#ifndef CARRY_YELLOW_FIX_H
#define CARRY_YELLOW_FIX_H
#include "carry_tracking.h"
#include <cmath>

class CarryYellowFix {
public:
    CarryYellowFix(const CarryConfig& config,double center_y,bool position_window=true,bool white_exit=false):
        c(config),reference_y(center_y),position_window_enabled(position_window),white_exit_enabled(white_exit) {}
    bool done() const { return state==DONE; }
    const char* error=nullptr;
    double observed_center_y=0,width_mm=0,correction_mm=0;
    void reset() {
        state=ENTRY; count=0; entry_y=exit_y=0;
        observed_center_y=width_mm=correction_mm=0; error=nullptr;
    }

    void update(CarryOdom& pose,bool yellow,int reflection) {
        if (done() || error) return;
        const double sensor_y=pose.point.y+c.sensor_forward_mm*
            std::cos(pose.yaw*3.141592653589793/180);
        if (reflection<0 || reflection>100 || !std::isfinite(sensor_y)) {
            error="invalid floor sensor sample"; return;
        }
        if (position_window_enabled && sensor_y>reference_y+c.post_red_y_window_mm) return;
        if (position_window_enabled && sensor_y<reference_y-c.post_red_y_window_mm) {
            error="yellow circle not confirmed inside search window"; return;
        }
        if (state==ENTRY) {
            if (yellow && count==0) entry_y=sensor_y;
            count=yellow ? count+1 : 0;
            if (count>=c.dango_confirm_count) { state=EXIT; count=0; }
        } else {
            // 色の取りこぼし1回では抜けたことにしない。続けて読めたら確定。
            const bool black=!yellow && (reflection<=55 ||
                (white_exit_enabled && reflection>=c.dango_white_min_reflection));
            if (black && count==0) exit_y=sensor_y;
            count=black ? count+1 : 0;
            if (count<c.dango_confirm_count) return;
            // 幅は横切った長さ（向きに依らない）。中心も向きに依らない。
            width_mm=std::fabs(entry_y-exit_y);
            if (width_mm<c.post_red_yellow_min_width_mm ||
                width_mm>c.post_red_yellow_max_width_mm) {
                error="unexpected yellow circle crossing width"; return;
            }
            observed_center_y=(entry_y+exit_y)*0.5;
            correction_mm=reference_y-observed_center_y;
            if (position_window_enabled && std::fabs(correction_mm)>c.post_red_y_window_mm) {
                error="yellow circle correction exceeds limit"; return;
            }
            pose.point.y+=correction_mm;
            state=DONE;
        }
    }
private:
    const CarryConfig& c;
    const double reference_y;
    const bool position_window_enabled;
    const bool white_exit_enabled;
    enum State { ENTRY,EXIT,DONE } state=ENTRY;
    int count=0;
    double entry_y=0,exit_y=0;
};
#endif
