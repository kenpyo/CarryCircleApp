/* 焼いた経路(carry_baked_plan.h)を検査する（実機には載せない）。
 *   g++ -O2 -std=c++17 -I. -o /tmp/check tools_check_route.cpp carry_layout.cpp \
 *       layout_auto_plan.cpp carry_plan.cpp carry_pinwheel.cpp && /tmp/check
 * 見るもの:
 *   ① 段の整合  … 配置がゲート配置と合うか、段数、周回で終わるか
 *   ② 後退の使い方 … ゲートを抜ける(RELEASE)以外で後退していないか
 *   ③ 当たり    … 機体(ひし形)が支柱・足に当たらないか。押している間と、
 *                  掴んでから離すまでは、そのゲート自身は見ない（触れて当然）
 *   ④ 開口くぐり … 空荷の移動でゲートの開口をくぐっていないか
 *   ⑤ 旋回      … 段の継ぎ目でその場旋回するとき、支柱・足を払わないか
 * ゲートは押しに従って動かしながら見る（掴んだ支柱を押し、相方は真後ろ）。 */
#include "carry_config.h"
#include "carry_layout.h"
#include "carry_shape.h"
#include <cstdio>
#include <cmath>

namespace {
constexpr double PI = 3.14159265358979323846;
double norm180(double d){ while(d>180)d-=360; while(d<-180)d+=360; return d; }
CarryPoint uvec(double h){ const double r=h*PI/180; return {std::sin(r),std::cos(r)}; }
int problems = 0;
void bad(int i, const char* what, double v, const char* unit) {
    std::printf("  ✗ 段%3d  %s (%.1f%s)\n", i, what, v, unit);
    ++problems;
}
void bad2(int i, const char* what, double v, int g, int e, CarryPoint post,
          CarryPoint q, double hh, bool armup) {
    static const char* nm[3] = {"赤","青","黄"};
    std::printf("  ✗ 段%3d  %s %.1fmm  相手=%s支柱%d(%.0f,%.0f) 機体(%.0f,%.0f) 向き%.0f アーム%s\n",
                i, what, v, nm[g], e, post.x, post.y, q.x, q.y, hh, armup ? "上" : "下");
    ++problems;
}
}

int main(void)
{
    const CarryConfig c = carry_config();
    static CarryPlan p;
    const CarryPoint entry = carry_add(c.entry_sensor,
        carry_scale(carry_direction(0.0), -c.sensor_forward_mm));
    if (!carry_load_baked_plan(c, p)) {
        std::printf("経路を読めません: %s\n", p.error ? p.error : "?");
        return 1;
    }
    std::printf("段数 %d / 進入点 (%.1f,%.1f) / 運搬中のアームの緩和 %.1fmm\n",
                p.count, entry.x, entry.y, c.push_post_margin_mm);

    // ゲートは押しに従って動かす。gates[g] がいまの位置。
    CarryGate gates[3];
    for (int g = 0; g < 3; g++) gates[g] = c.initial[g];

    CarryPoint at = entry;
    double h_prev = 0.0;
    int held = -1;              // いま掴んでいるゲート（-1=空荷）
    CarryPoint held_post{}, held_other{};   // 掴んだ支柱と相方のいまの位置

    for (int i = 0; i < p.count; i++) {
        const CarryStep& s = p.steps[i];
        const bool empty = (s.kind == CarryKind::TRANSIT ||
                            s.kind == CarryKind::LINE_CROSS_FIX ||
                            s.kind == CarryKind::LINE_MARK_FIX);
        const bool arm_up = (s.kind == CarryKind::RELEASE ||
                             s.kind == CarryKind::RELEASE_PIVOT);
        // ② 後退はゲートを抜けるときだけ
        if (s.reverse && s.kind != CarryKind::RELEASE)
            bad(i, "ゲートを抜ける以外で後退している", 0, "");

        if (s.kind == CarryKind::CONTACT && s.gate >= 0) {
            held = s.gate;
            // 掴んだのは、いまの機体に近いほうの支柱
            const double da = carry_distance(s.target, gates[held].a);
            const double db = carry_distance(s.target, gates[held].b);
            held_post  = (da <= db) ? gates[held].a : gates[held].b;
            held_other = (da <= db) ? gates[held].b : gates[held].a;
        }

        // ③⑤ 当たりの検査。押している間と掴んでいる間は、そのゲートを外す
        const int skip = (held >= 0 && s.kind != CarryKind::TRANSIT) ? held : -1;
        const int n = (int)std::ceil(carry_distance(at, s.target) / 10.0) + 1;
        const double dpiv = norm180(s.heading_deg - h_prev);
        const int npiv = (i > 0 && std::fabs(dpiv) > 1.0)
                       ? (int)std::ceil(std::fabs(dpiv) / c.pivot_check_step_deg) : 0;
        for (int k = -npiv; k <= n; k++) {
            const bool piv = (k < 0);
            const double t = piv ? 0.0 : (double)k / n;
            const CarryPoint q = {at.x + t*(s.target.x-at.x), at.y + t*(s.target.y-at.y)};
            const double hh = piv ? (h_prev + dpiv*(double)(npiv+k)/npiv) : s.heading_deg;
            // コース上の障害物（立入禁止の区域）
            if (c.keepout_n > 0) {
                const double kg = carry_keepout_gap(c, q, hh, arm_up);
                if (kg < c.keepout_margin_mm) {
                    bad(i, piv ? "旋回で障害物（立入禁止の区域）に近づく" : "障害物（立入禁止の区域）に近づく", kg, "mm");
                    break;
                }
            }
            for (int g = 0; g < 3; g++) {
                if (g == skip) continue;
                const CarryPoint ax = {gates[g].b.x-gates[g].a.x, gates[g].b.y-gates[g].a.y};
                for (int e = 0; e < 2; e++) {
                    const CarryPoint post = e ? gates[g].b : gates[g].a;
                    // 運んでいる間は、アームが隣の支柱をかすめるのを計画側も
                    // 許している（push_post_margin_mm）。同じ基準で見る。
                    const double allow = (skip >= 0) ? c.push_post_margin_mm : 0.0;
                    // carry_post_body_gap は内部で支柱の半径を引いて返す。
                    //   ここで引き直すと 10mm ぶん厳しくなる。
                    const double gp = carry_post_body_gap(c, q, hh, arm_up, post);
                    if (gp < -allow) { bad2(i, piv ? "旋回で支柱に当たる" : "支柱に当たる", gp, g, e, post, q, hh, arm_up); k = n+1; g = 3; break; }
                    const CarryRect bd = carry_foot_body_rect(c, q, hh);
                    const double fg = carry_rect_gap(bd, carry_foot_rect(c, post, ax));
                    if (fg < -allow) { bad2(i, piv ? "旋回で足に当たる" : "足に当たる", fg, g, e, post, q, hh, arm_up); k = n+1; g = 3; break; }
                }
            }
        }
        // ④ 空荷でゲートの開口をくぐらない
        if (empty) {
            for (int g = 0; g < 3; g++) {
                const CarryPoint a0 = gates[g].a, b0 = gates[g].b;
                const double seg = carry_segment_distance(a0, at, s.target);
                const double seg2 = carry_segment_distance(b0, at, s.target);
                if (seg < c.pitch_mm && seg2 < c.pitch_mm) {
                    // 開口の線分と交差するか
                    const double d1 = carry_segment_distance(
                        {(a0.x+b0.x)/2,(a0.y+b0.y)/2}, at, s.target);
                    if (d1 < c.body_half_width_mm)
                        bad(i, "空荷でゲートの開口をくぐっている", d1, "mm");
                }
            }
        }

        // 押したらゲートが動く。掴んだ支柱は機体の前、相方は真後ろに付いてくる。
        if (s.kind == CarryKind::PUSH && held >= 0) {
            const CarryPoint u = uvec(s.heading_deg);
            const CarryPoint np = {s.target.x + u.x*c.contact_forward_mm,
                                   s.target.y + u.y*c.contact_forward_mm};
            const CarryPoint back = {np.x - u.x*c.pitch_mm, np.y - u.y*c.pitch_mm};
            held_post = np; held_other = back;
            const bool first_is_held =
                carry_distance(gates[held].a, held_post) <= carry_distance(gates[held].b, held_post);
            if (first_is_held) gates[held] = {np, back}; else gates[held] = {back, np};
        }
        if (s.kind == CarryKind::RELEASE_PIVOT || (s.kind == CarryKind::RELEASE && !s.reverse)) {
            // 離脱中はまだ触れている扱いのまま
        }
        if (empty) held = -1;

        at = s.target; h_prev = s.heading_deg;
    }

    // ① 終わり方
    if (p.count < 2 || p.steps[p.count-1].kind != CarryKind::CIRCLE_RUN ||
        p.steps[p.count-2].kind != CarryKind::CIRCLE_APPROACH) {
        std::printf("  ✗ 最後が「周回接近 → 周回」になっていない\n"); ++problems;
    }
    std::printf(problems ? "\n問題 %d 件\n" : "\n問題なし\n", problems);
    return problems ? 1 : 0;
}
