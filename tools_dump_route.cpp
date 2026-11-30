/* 配置を引数で与えて経路を書き出す（実機には載せない。経路図の元データ）。
 *   引数: rr rc bc br yr yc   （赤の行・列 / 青の列・行 / 黄の行・列、1起点）
 *   環境変数で設定を上書きできる（FIXREF FIXMARK REVMAX HOP TURNCOST ...）。*/
#include "carry_config.h"
#include "carry_layout.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
int main(int argc, char** argv)
{
    CarryConfig c = carry_config();
    if (argc >= 7) {
        const double P = c.pitch_mm;
        const int rr = atoi(argv[1]), rc = atoi(argv[2]);
        const int bc = atoi(argv[3]), br = atoi(argv[4]);
        const int yr = atoi(argv[5]), yc = atoi(argv[6]);
        c.initial[0] = {{(rc-1)*P,(rr-1)*P},{rc*P,(rr-1)*P}};        // 赤: 横
        c.initial[1] = {{(bc-1)*P,(br-1)*P},{(bc-1)*P,br*P}};        // 青: 縦
        c.initial[2] = {{(yc-1)*P,(yr-1)*P},{yc*P,(yr-1)*P}};        // 黄: 横
    }
    if (const char* v = getenv("FIXREF"))   c.line_fix_pin_ref = atoi(v);
    if (const char* v = getenv("FIXMARK"))  c.line_fix_pin_mark = atoi(v);
    if (const char* v = getenv("FIXMARK2")) c.line_fix_pin_mark2 = atoi(v);
    if (const char* v = getenv("REVMAX"))   c.transit_reverse_max_mm = atof(v);
    if (const char* v = getenv("HOP"))      c.dj_free_hop_mm = atof(v);
    if (const char* v = getenv("TURNCOST")) c.transit_turn_cost_mm = atof(v);
    if (const char* v = getenv("FIXDOWN"))  c.line_fix_allow_downward = atoi(v) != 0;
    if (const char* v = getenv("EXITROW"))  c.line_fix_exit_to_gray_row = atoi(v) != 0;
    if (const char* v = getenv("CHAIN"))    c.line_fix_chain_marks = atoi(v) != 0;
    if (const char* v = getenv("ANVIL"))    c.pinwheel_pin_anvil = atoi(v);
    if (const char* v = getenv("FIRST"))    c.pinwheel_pin_first = atoi(v);
    if (const char* v = getenv("INNER"))    c.pinwheel_pin_inner = atoi(v);
    if (const char* v = getenv("SHAPE"))    c.pinwheel_pin_shape = atoi(v);
    if (const char* v = getenv("BEST"))     c.pinwheel_best_route = atoi(v) != 0;
    if (const char* v = getenv("ESCBACK")) c.escape_pivot_back_mm = atof(v);
    if (const char* v = getenv("PMARGIN")) c.escape_post_margin_mm = atof(v);
    if (const char* v = getenv("LAG"))     c.escape_lag_deg = atof(v);
    if (const char* v = getenv("KEEP"))    c.escape_keep_post = atoi(v) != 0;

    static CarryPlan p;
    const CarryPoint entry = carry_add(c.entry_sensor,
        carry_scale(carry_direction(0.0), -c.sensor_forward_mm));
    std::printf("#entry,%.1f,%.1f\n", entry.x, entry.y);
    // 経路図の背景（コース画像の代わりに描く）: 縦の黒線とその目印、LAP の線、通れない区域
    std::printf("#vline,%.1f\n#vline,%.1f\n", c.line_fix_left_x_mm, c.line_fix_right_x_mm);
    for (double y : c.line_fix_left_mark_y_mm)  std::printf("#mark,%.1f,%.1f\n", c.line_fix_left_x_mm, y);
    for (double y : c.line_fix_right_mark_y_mm) std::printf("#mark,%.1f,%.1f\n", c.line_fix_right_x_mm, y);
    std::printf("#lapline,%.1f\n", c.entry_sensor.x);
    for (int z = 0; z < c.keepout_n; z++)
        std::printf("#keepout,%.1f,%.1f,%.1f,%.1f\n",
            c.keepout[z].x0, c.keepout[z].y0, c.keepout[z].x1, c.keepout[z].y1);
    for (int i = 0; i < 3; i++)
        std::printf("#initial,%d,%.1f,%.1f,%.1f,%.1f\n", i,
            c.initial[i].a.x, c.initial[i].a.y, c.initial[i].b.x, c.initial[i].b.y);
    if (!carry_build_auto_plan(c, entry, p)) {
        std::printf("#result,0,%s\n", p.error ? p.error : "?");
        return 1;
    }
    for (int i = 0; i < 3; i++)
        std::printf("#desired,%d,%.1f,%.1f,%.1f,%.1f\n", i,
            p.desired[i].a.x, p.desired[i].a.y, p.desired[i].b.x, p.desired[i].b.y);
    // CarryKind の並びと同じ順（make_route_svg.py は、この名前で色を決める）
    static const char* kn[] = {"移動","掴む","押す","離す","旋回離脱",
        "縦線横切","縦線目印","周回接近","周回"};
    static_assert(sizeof(kn) / sizeof(kn[0]) == (int)CarryKind::CIRCLE_RUN + 1,
                  "kn[] と CarryKind の数が合っていない");
    std::printf("#steplist\n");
    CarryPoint pv = entry; double len = 0;
    for (int i = 0; i < p.count; i++) {
        const double dx = p.steps[i].target.x - pv.x, dy = p.steps[i].target.y - pv.y;
        const double d = std::sqrt(dx*dx + dy*dy);
        if (p.steps[i].kind != CarryKind::CIRCLE_RUN &&
            p.steps[i].kind != CarryKind::CIRCLE_APPROACH) len += d;
        std::printf("%3d %-10s g%d %7.1f %7.1f  %6.1f度 %5.0fmm%s%s\n", i,
            kn[(int)p.steps[i].kind], p.steps[i].gate,
            p.steps[i].target.x, p.steps[i].target.y, p.steps[i].heading_deg, d,
            p.steps[i].reverse ? " 後退" : "", p.steps[i].stop ? " 停止" : "");
        pv = p.steps[i].target;
    }
    std::printf("#circle,%.1f,%.1f,%.1f\n#margin,%.1f\n#pinwheel,%d\n"
                "#fix,%d,%d,%d\n#len,%.0f\n#steps,%d\n#result,1,ok\n",
        p.circle_center.x, p.circle_center.y, p.circle_radius_mm,
        carry_plan_transit_margin_mm(), carry_plan_used_pinwheel() ? 1 : 0,
        carry_plan_line_fix_ref(), carry_plan_line_fix_mark(),
        carry_plan_line_fix_down() ? 1 : 0, len, p.count);
    return 0;
}
