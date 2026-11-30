// ============================================================================
// carry_rally_fix.h — 灰色の目印（格子点の丸）を横切ったときの位置の補正
// ----------------------------------------------------------------------------
// ETラリーと同じ方式。丸（直径 gray_marker_diameter_mm）を横切った弦の入口と出口
// から、弦の真ん中と丸の中心のずれを求めて自己位置を直す。
//   進む向き（along） … 真ん中と中心の差をそのまま使う（ゲインと上限つき）
//   横（lateral）      … 弦の長さから中心までの距離は分かるが、左右の符号は出ない。
//                        今の推定で左右が分かるほどずれているときだけ使う。
// ============================================================================
#ifndef CARRY_RALLY_FIX_H
#define CARRY_RALLY_FIX_H
#include "carry_tracking.h"

struct CarryRallyCorrection {
    bool applied=false;
    CarryPoint delta{0,0};
    double chord=0,raw_along=0,along=0,lateral=0;
};

// 弦の入口・出口と、対応づけた丸の中心から、補正量を出す。
inline CarryRallyCorrection carry_rally_event(const CarryConfig& c,CarryPoint entry,
                                             CarryPoint exit,double yaw,CarryPoint marker,
                                             bool lateral_enabled=true) {
    CarryRallyCorrection result;
    result.chord=carry_distance(entry,exit);
    if (!std::isfinite(result.chord) || result.chord<c.gray_min_width_mm ||
        result.chord>c.gray_max_width_mm || !std::isfinite(yaw)) return result;
    const CarryPoint middle=carry_scale(carry_add(entry,exit),0.5);
    if (carry_distance(middle,marker)>c.gray_assoc_mm) return result;
    const CarryPoint u=carry_direction(yaw),n={-u.y,u.x};
    const CarryPoint error={marker.x-middle.x,marker.y-middle.y};
    result.raw_along=error.x*u.x+error.y*u.y;
    result.along=std::fmax(-c.gray_along_max_mm,
        std::fmin(c.gray_along_max_mm,result.raw_along*c.gray_along_gain));
    const double lat=error.x*n.x+error.y*n.y;
    const double half=(result.chord-c.gray_chord_offset_mm)*0.5;
    const double radius=c.gray_marker_diameter_mm*0.5;
    const double true_lat=half<radius ? std::sqrt(std::fmax(0.0,radius*radius-half*half)) : 0;
    // 弦の長さには左右の符号が無いので、推定が真ん中に近いときは横を直さない。
    if (lateral_enabled && true_lat>=c.gray_lat_min_mm && std::fabs(lat)>=3) {
        const double sign=lat>=0 ? 1 : -1;
        result.lateral=std::fmax(-c.gray_lat_max_mm,
            std::fmin(c.gray_lat_max_mm,(lat-sign*true_lat)*c.gray_lat_gain));
    }
    result.delta={u.x*result.along+n.x*result.lateral,
                  u.y*result.along+n.y*result.lateral};
    result.applied=true;
    return result;
}

// 弦の真ん中に近い丸を探す（gray_assoc_mm 以内）。支柱が立っている丸は見えないので除く。
inline bool carry_rally_nearest(const CarryConfig& c,CarryPoint expected,CarryPoint& marker) {
    double best=c.gray_assoc_mm;
    bool found=false;
    for (int row=0;row<5;++row) for (int col=0;col<5;++col) {
        const CarryPoint p={col*c.pitch_mm,row*c.pitch_mm};
        bool observable=true;
        for (int gate=0;gate<3;++gate) {
            CarryGate g=c.initial[gate];
            if (gate==0) {
                // 赤だけは「青の隣に置いた位置」を使う（決め打ちの配置の名残で、
                // 自動配置で集めた位置とは一致しない。README の「既知の点」を参照）。
                const double x=c.initial[1].a.x-c.gate_gap_mm;
                g={{x,c.initial[1].a.y},{x,c.initial[1].b.y}};
            }
            if (carry_distance(p,g.a)<1 || carry_distance(p,g.b)<1) observable=false;
        }
        const double distance=carry_distance(p,expected);
        if (observable && distance<=best) { best=distance; marker=p; found=true; }
    }
    return found;
}

// 走りながら毎周期呼ぶ。白を2回読んでから構え、灰色を2回続けて読んだら入口、
// そのあと白を2回続けて読んだら出口として、補正を1回入れる。
class CarryRallyFix {
public:
    explicit CarryRallyFix(const CarryConfig& config):c(config) {}
    int entered=0,applied=0,chord_rejected=0,association_rejected=0;
    CarryPoint last_marker{0,0};
    CarryRallyCorrection last;

    void update(CarryOdom& pose,bool enabled,bool gray) {
        if (!enabled) { armed=in_gray=false; count=0; return; }
        const CarryPoint sensor=carry_add(pose.point,carry_scale(carry_direction(pose.yaw),c.sensor_forward_mm));
        if (!armed) {
            count=gray ? 0 : count+1;
            if (count>=2) { armed=true; count=0; }
            return;
        }
        if (!in_gray) {
            if (gray && count==0) candidate=sensor;
            count=gray ? count+1 : 0;
            if (count>=2) { entry=candidate; entry_yaw=pose.yaw; in_gray=true; count=0; ++entered; }
            return;
        }
        if (!gray && count==0) candidate=sensor;
        count=gray ? 0 : count+1;
        if (count<2) return;
        in_gray=false; count=0;
        const double chord=carry_distance(entry,candidate);
        if (chord<c.gray_min_width_mm || chord>c.gray_max_width_mm ||
            std::fabs(std::remainder(pose.yaw-entry_yaw,360.0))>15) {
            ++chord_rejected; return;
        }
        const CarryPoint middle=carry_scale(carry_add(entry,candidate),0.5);
        if (!carry_rally_nearest(c,middle,last_marker)) { ++association_rejected; return; }
        last=carry_rally_event(c,entry,candidate,pose.yaw,last_marker);
        if (last.applied) { pose.point=carry_add(pose.point,last.delta); ++applied; }
    }
private:
    const CarryConfig& c;
    bool armed=false,in_gray=false;
    int count=0;
    CarryPoint entry{0,0},candidate{0,0};
    double entry_yaw=0;
};
#endif
