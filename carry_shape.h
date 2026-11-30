// ============================================================================
// carry_shape.h — 機体とゲートの「形」の当たり判定（長方形どうし）
// ----------------------------------------------------------------------------
// 経路を作る側（layout_auto_plan.cpp・carry_pinwheel.cpp）と点検（tools_check_route.cpp）
// が同じ形で判定するように、ここにまとめる。
// 機体は 220x135mm ほどの長方形（その場旋回だけはひし形で見る）、支柱には
// 73x20mm の足が付いている。点と円ではなく【長方形どうし】で見る（分離軸）。
// ============================================================================
#ifndef CARRY_SHAPE_H
#define CARRY_SHAPE_H

#include "carry_plan.h"
#include <cmath>

struct CarryRect { CarryPoint c, u; double hu, hv; };  // 中心・長辺の向き・半長・半幅

inline CarryPoint carry_perp(CarryPoint a) { return {-a.y, a.x}; }

inline double carry_rect_support(const CarryRect& r, CarryPoint v)
{
    const CarryPoint w = carry_perp(r.u);
    return std::fabs(r.u.x * v.x + r.u.y * v.y) * r.hu +
           std::fabs(w.x * v.x + w.y * v.y) * r.hv;
}

/* 2つの長方形の隔たり[mm]。重なっていれば 0 以下。4本の軸で測った最大値。 */
inline double carry_rect_gap(const CarryRect& a, const CarryRect& b)
{
    const CarryPoint axes[4] = {a.u, carry_perp(a.u), b.u, carry_perp(b.u)};
    const CarryPoint d = {b.c.x - a.c.x, b.c.y - a.c.y};
    double best = -1e18;
    for (int i = 0; i < 4; i++) {
        const CarryPoint v = axes[i];
        const double gap = std::fabs(d.x * v.x + d.y * v.y)
                         - carry_rect_support(a, v) - carry_rect_support(b, v);
        if (gap > best) best = gap;
    }
    return best;
}

/* 点から長方形までの距離（内部なら 0）。 */
inline double carry_point_rect_dist(CarryPoint q, const CarryRect& r)
{
    const CarryPoint d = {q.x - r.c.x, q.y - r.c.y};
    const CarryPoint w = carry_perp(r.u);
    const double a = std::fabs(d.x * r.u.x + d.y * r.u.y) - r.hu;
    const double b = std::fabs(d.x * w.x + d.y * w.y) - r.hv;
    const double ax = a > 0 ? a : 0, bx = b > 0 ? b : 0;
    return std::sqrt(ax * ax + bx * bx);
}

/* 支柱の足。長辺はゲートの通過方向（2本の支柱を結ぶ線に直角）。 */
inline CarryRect carry_foot_rect(const CarryConfig& c, CarryPoint post,
                                 CarryPoint gate_axis)
{
    const double L = std::sqrt(gate_axis.x * gate_axis.x + gate_axis.y * gate_axis.y);
    const CarryPoint a = L < 1e-9 ? CarryPoint{1, 0}
                                  : CarryPoint{gate_axis.x / L, gate_axis.y / L};
    return {post, carry_perp(a), c.post_foot_long_mm / 2, c.post_foot_short_mm / 2};
}

/* 機体はひし形。前の頂点（アームを上げると70mm・
   下げると100mm）、左右の頂点（車軸の位置で±67.5mm）、後ろの頂点（110mm）。
   長方形で見ると後端の角が車軸から129.1mm になり、ゲートの開口230mmの中で
   その場旋回できないことになるが、実機では回れる。ひし形なら後ろは
   真後ろ110mmの1点だけなので回れる。
   その場旋回の判定だけこれを使う（進む動きは長方形のままで安全側）。 */
inline double carry_diamond_dist(const CarryConfig& c, CarryPoint axle,
                                 double heading_deg, bool arm_up, CarryPoint q,
                                 double front_override = -1.0)
{
    const CarryPoint f = carry_direction(heading_deg);
    const CarryPoint r = carry_perp(f);
    // front_override >= 0 なら前端をそれにする。足(高さ20mm)の判定では
    // foot_front_mm(=0) を渡す。アームを上げていれば車軸より前は足を跨げる。
    const double fr = front_override >= 0.0 ? front_override
                    : (arm_up ? c.whole_robot_front_arm_up_mm : c.whole_robot_front_mm);
    const CarryPoint v[4] = {
        {axle.x + f.x * fr,                axle.y + f.y * fr},
        {axle.x + r.x * c.body_half_width_mm, axle.y + r.y * c.body_half_width_mm},
        {axle.x - f.x * c.whole_robot_rear_mm, axle.y - f.y * c.whole_robot_rear_mm},
        {axle.x - r.x * c.body_half_width_mm, axle.y - r.y * c.body_half_width_mm}};
    bool inside = true; double best = 1e18;
    for (int i = 0; i < 4; i++) {
        const CarryPoint a = v[i], b = v[(i + 1) & 3];
        const double ex = b.x - a.x, ey = b.y - a.y;
        if (ex * (q.y - a.y) - ey * (q.x - a.x) > 0.0) inside = false;
        const double L2 = ex * ex + ey * ey;
        double t = L2 > 1e-9 ? ((q.x - a.x) * ex + (q.y - a.y) * ey) / L2 : 0.0;
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        const double dx = q.x - (a.x + ex * t), dy = q.y - (a.y + ey * t);
        const double d = std::sqrt(dx * dx + dy * dy);
        if (d < best) best = d;
    }
    return inside ? 0.0 : best;
}

/* 足(高さ20mm)との当たりで見る「低い部分」。アームを上げていれば車軸より前は
   足を跨げるので、床の近くにあるのはタイヤと車軸より後ろだけ。 */
inline CarryRect carry_foot_body_rect(const CarryConfig& c, CarryPoint axle,
                                      double heading_deg)
{
    const CarryPoint f = carry_direction(heading_deg);
    const double front = c.foot_front_mm, rear = c.foot_rear_mm;
    const CarryPoint ctr = {axle.x + f.x * (front - rear) / 2,
                            axle.y + f.y * (front - rear) / 2};
    return {ctr, f, (front + rear) / 2, c.body_half_width_mm};
}

/* 機体の長方形。車軸の位置と向きから作る。arm_up なら前端が縮む。 */
inline CarryRect carry_body_rect(const CarryConfig& c, CarryPoint axle,
                                 double heading_deg, bool arm_up)
{
    const CarryPoint f = carry_direction(heading_deg);
    const double front = arm_up ? c.whole_robot_front_arm_up_mm : c.whole_robot_front_mm;
    const double rear  = c.whole_robot_rear_mm;
    const CarryPoint ctr = {axle.x + f.x * (front - rear) / 2,
                            axle.y + f.y * (front - rear) / 2};
    return {ctr, f, (front + rear) / 2, c.body_half_width_mm};
}

/* 機体の実形状（支柱＝背が高いもの用）。
   車軸より後ろ〜アームの根元(+70mm)までは全幅140mm、そこから前端(+110mm)までは
   アーム2本ぶんの幅しかない。支柱を「車軸を中心にした円」だけで見ると、
   アームの突き出している所にある支柱を見落とすので、この形で測る。 */
inline double carry_post_body_gap(const CarryConfig& c, CarryPoint axle,
                                  double heading_deg, bool arm_up, CarryPoint post)
{
    const CarryPoint f = carry_direction(heading_deg);
    const double rear  = c.whole_robot_rear_mm;
    const double front = arm_up ? c.whole_robot_front_arm_up_mm
                                : c.whole_robot_front_mm;
    const double root  = front < c.arm_root_mm ? front : c.arm_root_mm;
    const CarryPoint cb = {axle.x + f.x * (root - rear) / 2,
                           axle.y + f.y * (root - rear) / 2};
    const CarryRect body = {cb, f, (root + rear) / 2, c.body_half_width_mm};
    double g = carry_point_rect_dist(post, body);
    // アームは2本の棒で、間(57mm)は空いている。ここを塞いだ1枚の板で見ると
    //   掴んだ支柱の隣を通れなくなり、ほとんどの配置が組めなくなる。
    if (front > root + 0.01) {
        const CarryPoint w = carry_perp(f);
        const double inner = c.arm_gap_mm / 2, outer = c.arm_half_width_mm;
        const double mid = (front + root) / 2, lat = (inner + outer) / 2;
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            const CarryPoint ca = {axle.x + f.x * mid + w.x * sgn * lat,
                                   axle.y + f.y * mid + w.y * sgn * lat};
            const CarryRect arm = {ca, f, (front - root) / 2, (outer - inner) / 2};
            const double ga = carry_point_rect_dist(post, arm);
            if (ga < g) g = ga;
        }
    }
    return g - c.post_radius_mm;
}

/* 立入禁止の区域と機体（アームを含む長方形）の隔たり。区域が無ければ大きな値。 */
inline double carry_keepout_gap(const CarryConfig& c, CarryPoint axle, double heading_deg, bool arm_up)
{
    double g = 1e18;
    const CarryRect bd = carry_body_rect(c, axle, heading_deg, arm_up);
    for (int z = 0; z < c.keepout_n && z < CARRY_KEEPOUT_MAX; z++) {
        const CarryZone& k = c.keepout[z];
        const CarryRect zr = {{(k.x0 + k.x1) / 2, (k.y0 + k.y1) / 2}, {1, 0},
                              std::fabs(k.x1 - k.x0) / 2, std::fabs(k.y1 - k.y0) / 2};
        const double d = carry_rect_gap(bd, zr);
        if (d < g) g = d;
    }
    return g;
}

#endif
