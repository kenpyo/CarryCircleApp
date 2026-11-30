// ============================================================================
// carry_line_fix.h — 団子線（左の縦の黒線）を横切ったときに x を直す
// ----------------------------------------------------------------------------
// 空荷の移動で団子線を横切る段では、白→黒→白を読み、黒の入口と出口の真ん中を
// 線の中心として自己位置の x を合わせる。縦線での位置調整（LINE_CROSS_FIX）でも
// 同じ読み方を使う。
// ============================================================================
#ifndef CARRY_LINE_FIX_H
#define CARRY_LINE_FIX_H
#include "carry_tracking.h"
#include <cmath>

// この移動の段で団子線を横切るか（横切るなら走りながら x を直す）。
inline bool carry_crosses_dango(const CarryConfig& c,CarryPoint start,const CarryStep& step) {
    // 線の上の色円（直径約80mm）の高さで横切るときは測らない。色円の上では黒が
    // 読めず、測り直しが失敗扱いになってしまう。センサの通る幅と余裕で ±60mm。
    for (int m = 0; m < 4; m++)
        if (std::fabs(start.y - c.line_fix_left_mark_y_mm[m]) < 60.0 &&
            std::fabs(step.target.y - c.line_fix_left_mark_y_mm[m]) < 60.0) return false;
    return c.dango_fix_enabled && step.kind==CarryKind::TRANSIT && !step.reverse &&
        std::fabs(step.target.y-start.y)<0.01 &&
        ((start.x<c.dango_x_mm-c.dango_window_mm &&
          step.target.x>c.dango_x_mm+c.dango_window_mm) ||
         (start.x>c.dango_x_mm+c.dango_window_mm &&
          step.target.x<c.dango_x_mm-c.dango_window_mm));
}

// 白→黒→白を読んで線の中心を求め、自己位置の x を合わせる。
//   position_window=true なら、線の予定位置 ±dango_window_mm の外では読まない。
class CarryDangoFix {
public:
    explicit CarryDangoFix(const CarryConfig& config,bool west=false,bool position_window=true)
        :c(config),direction(west ? -1 : 1),position_window_enabled(position_window) {}
    bool done() const { return state==DONE; }
    bool failed() const { return error!=nullptr; }
    const char* error=nullptr;
    double observed_center_x=0,width_mm=0,correction_mm=0;

    void reset() {
        state=WHITE_BEFORE; count=0; entry_x=exit_x=0;
        error=nullptr; observed_center_x=width_mm=correction_mm=0;
    }

    void update(CarryOdom& pose,int reflection) {
        if (done() || failed()) return;
        const double sensor_x=pose.point.x+
            c.sensor_forward_mm*std::sin(pose.yaw*3.141592653589793/180);
        const double along=direction*(sensor_x-c.dango_x_mm);
        if (position_window_enabled) {
            if (along < -c.dango_window_mm) return;
            if (along > c.dango_window_mm) {
                error="dango line not confirmed inside search window"; return;
            }
        }
        if (reflection<0 || reflection>100 ||
            std::fabs(std::remainder(pose.yaw-direction*90.0,360.0))>15) {
            error="invalid reflection or heading at dango line"; return;
        }
        const bool white=reflection>=c.dango_white_min_reflection;
        const bool dark=reflection<=c.dango_dark_max_reflection;
        if (state==WHITE_BEFORE) {
            count=white ? count+1 : 0;
            if (count>=c.dango_confirm_count) { state=DARK_LINE; count=0; }
        } else if (state==DARK_LINE) {
            if (dark && count==0) entry_x=sensor_x;
            count=dark ? count+1 : 0;
            if (count>=c.dango_confirm_count) { state=WHITE_AFTER; count=0; }
        } else {
            if (white && count==0) exit_x=sensor_x;
            count=white ? count+1 : 0;
            if (count<c.dango_confirm_count) return;
            width_mm=direction*(exit_x-entry_x);
            if (width_mm<c.dango_min_width_mm || width_mm>c.dango_max_width_mm) {
                error="unexpected dango line crossing width"; return;
            }
            // 確定した時点ではなく、白黒が変わった最初のサンプルの位置を使う。
            observed_center_x=(entry_x+exit_x)*0.5;
            correction_mm=c.dango_x_mm-observed_center_x;
            pose.point.x+=correction_mm;
            state=DONE;
        }
    }
private:
    const CarryConfig& c;
    const int direction;
    const bool position_window_enabled;
    enum State { WHITE_BEFORE,DARK_LINE,WHITE_AFTER,DONE } state=WHITE_BEFORE;
    int count=0;
    double entry_x=0,exit_x=0;
};
#endif
