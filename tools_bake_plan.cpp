// ============================================================================
// tools_bake_plan.cpp — 経路を PC で解いて carry_baked_plan.h を書き出す（実機には載せない）
// ----------------------------------------------------------------------------
// ふだんはビルドのたびに bake_plan.sh が必要なときだけ呼ぶ。手で作るときは:
//   g++ -O2 -std=c++17 -I. -o /tmp/bake tools_bake_plan.cpp carry_layout.cpp
//       layout_auto_plan.cpp carry_plan.cpp carry_pinwheel.cpp
//   /tmp/bake > carry_baked_plan.h
// 見出しのコメントに、経路の長さ・選ばれた集め方・掴み方・位置調整の目印を出す。
// 当日に別の形を試すときは、ここに出る CFG_CARRY_PIN_* を course_config.h に書く。
// ============================================================================
#include "carry_config.h"
#include "carry_layout.h"
#include <cstdio>
#include <cmath>

static const char* kind_enum(CarryKind k)
{
    // 段の種類を増やしたら必ずここにも足す（bake_plan.sh は -Werror=switch で止める）。
    switch (k) {
    case CarryKind::TRANSIT:         return "TRANSIT";
    case CarryKind::CONTACT:         return "CONTACT";
    case CarryKind::PUSH:            return "PUSH";
    case CarryKind::RELEASE:         return "RELEASE";
    case CarryKind::RELEASE_PIVOT:   return "RELEASE_PIVOT";
    case CarryKind::LINE_CROSS_FIX:  return "LINE_CROSS_FIX";
    case CarryKind::LINE_MARK_FIX:   return "LINE_MARK_FIX";
    case CarryKind::CIRCLE_APPROACH: return "CIRCLE_APPROACH";
    case CarryKind::CIRCLE_RUN:      return "CIRCLE_RUN";
    }
    return "TRANSIT";
}

int main(void)
{
    const CarryConfig c = carry_config();
    static CarryPlan p;
    // 原点（LAP の青帯の終わり）で、機体は +y 向きに止まっている前提。
    const CarryPoint entry = carry_add(c.entry_sensor,
        carry_scale(carry_direction(0.0), -c.sensor_forward_mm));
    if (!carry_build_auto_plan(c, entry, p)) {
        std::fprintf(stderr, "経路を組めませんでした: %s\n", p.error ? p.error : "?");
        return 1;
    }
    // 経路の長さ（周回そのものは配置によらないので入れない）。
    double route_mm = 0.0;
    {   CarryPoint prev = entry;
        for (int i = 0; i < p.count; i++) {
            if (p.steps[i].kind == CarryKind::CIRCLE_RUN ||
                p.steps[i].kind == CarryKind::CIRCLE_APPROACH) {
                prev = p.steps[i].target; continue;
            }
            route_mm += carry_distance(prev, p.steps[i].target);
            prev = p.steps[i].target;
        }
    }
    std::printf("/* 自動生成: tools_bake_plan.cpp が書き出したもの。手で編集しない。\n");
    std::printf(" * course_config.h のゲート配置や経路の設定を変えると、ビルド時に作り直される。\n");
    std::printf(" * ゲート配置: 赤(%.0f,%.0f)-(%.0f,%.0f) 青(%.0f,%.0f)-(%.0f,%.0f) 黄(%.0f,%.0f)-(%.0f,%.0f)\n",
        c.initial[0].a.x, c.initial[0].a.y, c.initial[0].b.x, c.initial[0].b.y,
        c.initial[1].a.x, c.initial[1].a.y, c.initial[1].b.x, c.initial[1].b.y,
        c.initial[2].a.x, c.initial[2].a.y, c.initial[2].b.x, c.initial[2].b.y);
    std::printf(" * 経路長%.0fmm 段数%d 周回半径%.1fmm 運搬の余裕%.1fmm\n",
        route_mm, p.count, p.circle_radius_mm, carry_plan_transit_margin_mm());
    if (carry_plan_used_pinwheel()) {
        static const char* nm[3] = {"赤", "青", "黄"};
        const int av = carry_plan_pinwheel_anvil();
        const int fs = carry_plan_pinwheel_first();
        std::printf(" * 集め方: 風車型  当て台=%s（動かさない） 先に運ぶ=%s 中心側の支柱=%s\n"
                    " *   別の形にするときは CFG_CARRY_PIN_ANVIL=%d / CFG_CARRY_PIN_FIRST=%d / "
                    "CFG_CARRY_PIN_INNER=%d を書き換える。\n",
            av >= 0 ? nm[av] : "?", fs >= 0 ? nm[fs] : "?",
            carry_plan_pinwheel_inner() ? "b" : "a", av, fs, carry_plan_pinwheel_inner());
    } else {
        std::printf(" * 集め方: %s\n", carry_plan_assembly_linked_only()
            ? "3つが繋がっているだけ（接触する形は作れなかった）"
            : "全部の組が接触（風車型にはできなかった）");
    }
    {   static const char* gp[2] = {"押す側", "相方"};
        static const char* sd[2] = {"-45度", "+45度"};
        static const char* lf[2] = {"左", "右"};
        const int g0 = carry_plan_grab_post(0), g1 = carry_plan_grab_post(1);
        const int s0 = carry_plan_grab_side(0), s1 = carry_plan_grab_side(1);
        std::printf(" * 掴み方: 1本目=%sの支柱/%s  2本目=%sの支柱/%s"
                    "（CFG_CARRY_PIN_GRAB1=%d SIDE1=%d / GRAB2=%d SIDE2=%d）\n",
            g0 >= 0 ? gp[g0] : "?", s0 >= 0 ? sd[s0] : "?",
            g1 >= 0 ? gp[g1] : "?", s1 >= 0 ? sd[s1] : "?", g0, s0, g1, s1);
        const int fr = carry_plan_line_fix_ref(), fm = carry_plan_line_fix_mark();
        if (fr >= 0)
            std::printf(" * 1本目のあとの位置調整: %sの縦線の %d 番目の目印へ%sに走る\n",
                        lf[fr], fm, carry_plan_line_fix_down() ? "下向き" : "上向き");
    }
    std::printf(" */\n");
    std::printf("#ifndef CARRY_BAKED_PLAN_H\n#define CARRY_BAKED_PLAN_H\n");
    std::printf("#include \"carry_plan.h\"\n\n");
    std::printf("#define CARRY_BAKED_PLAN_PRESENT 1\n\n");
    // どの配置向けに焼いたか。実機側で今の設定と突き合わせる。
    std::printf("static const CarryGate carry_baked_initial[3] = {\n");
    for (int g = 0; g < 3; g++)
        std::printf("    {{%.1f,%.1f},{%.1f,%.1f}},\n", c.initial[g].a.x, c.initial[g].a.y,
                    c.initial[g].b.x, c.initial[g].b.y);
    std::printf("};\n");
    std::printf("static const CarryPoint carry_baked_entry = {%.1f,%.1f};\n", entry.x, entry.y);
    std::printf("static const CarryGate carry_baked_desired[3] = {\n");
    for (int g = 0; g < 3; g++)
        std::printf("    {{%.1f,%.1f},{%.1f,%.1f}},\n", p.desired[g].a.x, p.desired[g].a.y,
                    p.desired[g].b.x, p.desired[g].b.y);
    std::printf("};\n");
    std::printf("static const CarryPoint carry_baked_circle_center = {%.3f,%.3f};\n",
                p.circle_center.x, p.circle_center.y);
    std::printf("static const CarryPoint carry_baked_circle_entry  = {%.3f,%.3f};\n",
                p.circle_entry.x, p.circle_entry.y);
    std::printf("static const double carry_baked_circle_radius_mm = %.4f;\n", p.circle_radius_mm);
    std::printf("static const double carry_baked_circle_entry_heading_deg = %.4f;\n",
                p.circle_entry_heading_deg);
    std::printf("static const bool carry_baked_circle_increasing = %s;\n",
                p.circle_increasing ? "true" : "false");
    std::printf("static const int carry_baked_count = %d;\n", p.count);
    std::printf("static const CarryStep carry_baked_steps[%d] = {\n", p.count);
    for (int i = 0; i < p.count; i++) {
        const CarryStep& s = p.steps[i];
        std::printf("    {{%.3f,%.3f},%.4f,CarryKind::%s,%d,%s,%s}, // %2d %s\n",
            s.target.x, s.target.y, s.heading_deg, kind_enum(s.kind),
            s.gate, s.reverse ? "true" : "false", s.stop ? "true" : "false",
            i, carry_kind_name(s.kind));
    }
    std::printf("};\n#endif /* CARRY_BAKED_PLAN_H */\n");
    return 0;
}
