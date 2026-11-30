// ============================================================================
// layout_auto_plan.cpp — carry_layout が解いた置き方から、走る段の並びを組み立てる
// ----------------------------------------------------------------------------
// どのゲート配置でも同じ手順で組む。ゲートごとに
//   掴む手前へ移動 → 掴む → 押す（直進・円弧。最後の直進は負荷で止める）
//   → まっすぐ下がってアームを上げる → その場旋回か円弧で抜ける
// を2回くり返し（1本目のあとに縦線で位置を取り直す）、最後に周回円へ入る。
// 段を足すたびに add() が機体・アーム・足の当たりを確かめ、通らない段は足さない。
// 組めないときは、余裕・押しの回転・助走の長さなどを段階的に緩めてやり直す。
// ============================================================================
#include <cstdio>
#include <cstdlib>
#include "carry_layout.h"
#include "carry_shape.h"
#include "carry_pinwheel.h"
#include <cmath>

namespace {
constexpr double PI = 3.141592653589793;

CarryPoint uvec(double deg) { return carry_direction(deg); }
CarryPoint shift(CarryPoint p, CarryPoint u, double t) { return {p.x + u.x * t, p.y + u.y * t}; }
double norm180(double a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
/* 「直進→接線円弧→直進」が入るかだけを見る（当たり判定はしない）。
   掴む向きを決める前に呼べるので、接近経路を組み直す回数を減らせる。 */
bool push_fits(CarryPoint from_pt, CarryPoint end, double from, double to,
               double radius, double min_last)
{
    const CarryPoint u = carry_direction(from), v = carry_direction(to);
    const double det = u.x * v.y - u.y * v.x;
    const double change = norm180(to - from);
    if (std::fabs(det) < 0.01 || std::fabs(change) < 0.01) return false;
    const double r = radius / (change > 0 ? 1 : -1);
    const double PI_ = 3.14159265358979323846;
    const CarryPoint d = {end.x - from_pt.x - r * (std::cos(from * PI_ / 180) - std::cos(to * PI_ / 180)),
                          end.y - from_pt.y - r * (std::sin(to * PI_ / 180) - std::sin(from * PI_ / 180))};
    const double lead = (d.x * v.y - d.y * v.x) / det;
    const double last = (u.x * d.y - u.y * d.x) / det;
    return lead >= 0.0 && last >= min_last;
}

double post_dist(const CarryGate* g, CarryPoint p, int skip_gate,
                 const CarryPoint* skip_post)
{
    double m = 1e18;
    for (int i = 0; i < 3; i++) {
        if (i == skip_gate) continue;
        for (int k = 0; k < 2; k++) {
            const CarryPoint q = k ? g[i].b : g[i].a;
            if (skip_post && carry_distance(q, *skip_post) < 1.0) continue;
            const double d = carry_distance(p, q);
            if (d < m) m = d;
        }
    }
    return m;
}

/* 形の当たり判定は carry_shape.h にまとめてある。ここでは短い名前で使う。 */
using Rect = CarryRect;
inline double rect_gap(const Rect& a, const Rect& b) { return carry_rect_gap(a, b); }
inline double point_rect_dist(CarryPoint q, const Rect& r) { return carry_point_rect_dist(q, r); }
inline Rect foot_rect(const CarryConfig& c, CarryPoint p, CarryPoint ax)
    { return carry_foot_rect(c, p, ax); }
inline Rect foot_body_rect(const CarryConfig& c, CarryPoint axle, double h)
    { return carry_foot_body_rect(c, axle, h); }
inline Rect body_rect(const CarryConfig& c, CarryPoint axle, double h, bool arm_up)
    { return carry_body_rect(c, axle, h, arm_up); }
inline double post_body_gap(const CarryConfig& c, CarryPoint axle, double h,
                            bool arm_up, CarryPoint post)
    { return carry_post_body_gap(c, axle, h, arm_up, post); }

/* 2つの線分がちゃんと交差するか（端点で触れるだけは含めない）。
   掴みに行く相手の開口は、「中で止まる」のは正常で、「向こう側へ抜ける」
   のだけが禁止。線からの距離で見ると閾値の選び方に困るが、
   車軸の通る線分と開口の線分の交差で見れば閾値は要らない。 */
bool segs_cross(CarryPoint p0, CarryPoint p1, CarryPoint a, CarryPoint b)
{
    auto cr = [](CarryPoint o, CarryPoint u, CarryPoint v) {
        return (u.x - o.x) * (v.y - o.y) - (u.y - o.y) * (v.x - o.x);
    };
    const double d1 = cr(a, b, p0), d2 = cr(a, b, p1);
    const double d3 = cr(p0, p1, a), d4 = cr(p0, p1, b);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
           ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}
/* 余裕の一時的な差し替え（補正に寄る間・掴みに行く間） */
struct MarginGuard {
    double& m; double save;
    MarginGuard(double& r, double v) : m(r), save(r) { m = v; }
    ~MarginGuard() { m = save; }
};

/* 選ばれた掴み方と位置補正の線。当日に CFG_CARRY_PIN_* で上書きするとき、
   「今はどれが選ばれているか」を知るための窓。carry_baked_plan.h の見出しに出る。
   grab[k] 0=押す側の支柱 1=相方 / side[k] 0=-45度 1=+45度
   fix_ref 0=左の縦線 1=右の縦線 / fix_mark その線の何番目の目印か（0起点） */
int g_grab[2] = {-1, -1}, g_side[2] = {-1, -1};
int g_fix_ref = -1, g_fix_mark = -1;
bool g_fix_down = false;   // 目印へ下向き(0度)に走ったか

/* 空荷で動いている区間か（押す・離す・周回に入る所は別扱い） */
bool empty_travel(CarryKind k)
{
    return k == CarryKind::TRANSIT || k == CarryKind::LINE_CROSS_FIX ||
           k == CarryKind::LINE_MARK_FIX;
}

struct Builder {
    const CarryConfig& c;
    CarryPlan& p;
    CarryPoint at;
    CarryGate gates[3];
    // 運搬中、相方の足がある側（向きが増える側=+1 / 減る側=-1 / 0=見ない）。
    //   ゲートは掴んだ角度のまま機体についてくるので、機体から見た側は変わらない。
    int partner_side = 0;
    // 1本目を押し終わった所（車軸）。団子線で読む目印を高さで選ぶのに使う。
    CarryPoint first_push_end{0.0, 0.0};
    bool have_first_push_end = false;
    const CarryPoint* skip_post = nullptr;   // これから掴む支柱は障害物にしない
    // これから押すゲートの開口は、くぐる扱いにしない。
    //   ゲート軸に沿って押す場合、掴む姿勢は必ずそのゲートの2本の支柱の間に
    //   入る。「空荷では開口をくぐらない」をそこにも効かせると、物理的に唯一の
    //   掴み方が禁じられてしまう。これは通過ではなく接触の一部。
    int catch_gate = -1;
    // 押し終わって離れる間だけ、そのゲートの足に対して「始まりより近づかな
    //   ければよい」を許す。押した直後は足のすぐ脇に立っているため。
    //   他のゲートには最初から当たってはいけない。
    int leaving_gate = -1;
    // 押し終わりまであと何mm残っているか（この区間のぶんを除く）。
    //   アームが相手の支柱に触れても、押し終わり直前なら負荷検出が「着いた」と
    //   判定するので実害がない。手前で触れると、その分ゲートが届かない。
    double push_remain_after = 0.0;
    int escape_gate = -1;      // 直前に離脱したゲート
    // 押してから離れるまでは、そのゲートに触れている。小さい円弧で抜ける
    //   最後の手段に落とすときだけ立て、そのゲートを障害物から外す。
    bool escape_touch_ok = false;
    // 離脱中に必ず避ける「相方の支柱」。keep_pivot を中心に、計算上の向き
    //   keep_axis_deg から escape_lag_deg 手前までの扇形すべてを避ける。
    bool   keep_post_on = false;
    CarryPoint keep_pivot{0, 0};
    double keep_axis_deg = 0;
    double keep_len = 250.0;      // 掴んだ支柱から相方までの距離（ゲートの長さ）
    // 移動の最後の区間だけ、次に必要な向き（next_heading）まで含めて
    //   前進／後退と回り方を選ぶ。
    double next_heading = 1e9;   // 1e9 なら未設定
    bool   bias_next = false;    // 最後の区間だけ true
    // 探索の試し打ち中は旋回判定をしない。そこでの「前の向き」は
    //   実際の継ぎ目ではなく意味がないし、毎回 36 姿勢分が無駄になる。
    //   本当の継ぎ目は、経路を実際に出すときに見る。
    bool probing = false;
    /* その場で自由に回れるか。低い部分（車軸から後ろ foot_rear_mm、
       半幅 body_half_width_mm）が回ると、半径 sqrt(rear^2+half^2) の円を描く。
       その円がどの足・支柱とも重ならなければ、どんな向きへでも回れる。 */
    bool pivot_clear(CarryPoint q, double need) const {
        const double R = std::sqrt(c.foot_rear_mm * c.foot_rear_mm +
                                   c.body_half_width_mm * c.body_half_width_mm);
        for (int gi = 0; gi < 3; gi++) {
            const CarryPoint ax = {gates[gi].b.x - gates[gi].a.x,
                                   gates[gi].b.y - gates[gi].a.y};
            for (int k = 0; k < 2; k++) {
                const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                if (point_rect_dist(q, foot_rect(c, post, ax)) < R + need) return false;
                if (carry_distance(q, post) < R + c.post_radius_mm + need) return false;
            }
        }
        return true;
    }
    /* その場旋回に求める余裕[mm]。止まって回るだけなので走行より狭くてよいが、
       寄っていく区間（掴みに行く・線へ寄る）では走行の要求を超えて求めない。 */
    double pivot_need(double need) const {
        return need < c.pivot_margin_mm ? need : c.pivot_margin_mm;
    }
    /* 引数なし版。区間の種類が分からない所（経路探索・離脱）で使う。 */
    double pivot_need(void) const {
        return pivot_need(margin_override >= 0.0 ? margin_override
                                                 : c.transit_margin_mm);
    }
    /* h0 から h1 へ、q でその場旋回できるか。 */
    bool pivot_ok_to(CarryPoint q, double h0, double h1, double need) const {
        const double dh = norm180(h1 - h0);
        if (std::fabs(dh) < 1.0) return true;
        // 刻みの間でいちばん近づく所を見逃さないよう、pivot_check_step_deg 刻みで見る。
        const int np = (int)std::ceil(std::fabs(dh) / c.pivot_check_step_deg);
        for (int t = 0; t <= np; t++) {
            const double hh = h0 + dh * t / np;
            const Rect bd = foot_body_rect(c, q, hh);
            for (int gi = 0; gi < 3; gi++) {
                const CarryPoint ax = {gates[gi].b.x - gates[gi].a.x,
                                       gates[gi].b.y - gates[gi].a.y};
                for (int k = 0; k < 2; k++) {
                    const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                    if (rect_gap(bd, foot_rect(c, post, ax)) < need) return false;
                    if (carry_distance(q, post) <
                        c.body_half_width_mm + c.post_radius_mm + need) return false;
                }
            }
        }
        return true;
    }
    bool retreat(double amount) {
        if (amount <= 0.0 || p.count == 0) return true;
        // 押したゲートのすぐ脇から下がる動きなので、掴みに行くときと
        //   同じ緩い余裕で見る。transit の 18.5mm を要求すると、密集地から
        //   抜けるための後退そのものが作れなくなる。
        MarginGuard g(margin_override, c.catch_margin_mm);
        const double h = p.steps[p.count - 1].heading_deg;
        return add(shift(at, uvec(h), -amount), h, CarryKind::RELEASE,
                   escape_gate, true);
    }
    // いま灰色の目印で位置を直せる状態か。
    //   スタート直後はライントレースで入ってくるので自己位置は確か＝読める。
    //   最初のゲートを押すと、ゲートに引きずられた横ずれが乗るので読めなくなる。
    //   縦線で位置を取り直すと、また読めるようになる。
    //   読めない間は「250 の倍数の線を走ると得」の割引も寄り道も意味がないので切る。
    //   候補を試して巻き戻した段の影響が残らないよう、確定した段から毎回数える。
    bool gray_reliable(void) const {
        bool ok = true;
        for (int i = 0; i < p.count; i++) {
            if (p.steps[i].kind == CarryKind::PUSH) ok = false;
            else if (p.steps[i].kind == CarryKind::LINE_MARK_FIX) ok = true;
        }
        return ok;
    }
    bool arm_up = false;   // アームを上げて動いている区間（前端が 110 -> 90 に縮む）
    // 補正の線へ寄っている間は、この余裕で見る（負なら通常値）。
    //   線は格子のすぐ外にあり、助走点(x=15 / 1018)は格子の端から15〜18mmしか
    //   離れていないので、空荷の 50mm では到達できない。
    double margin_override = -1.0;
    bool add(CarryPoint end, double heading, CarryKind kind, int gate = -1,
             bool reverse = false, bool stop = true) {
        if (!std::isfinite(end.x) || !std::isfinite(end.y) || !std::isfinite(heading) ||
            end.x < c.min_x || end.x > c.max_x || end.y < c.min_y || end.y > c.max_y ||
            p.count >= CARRY_MAX_STEPS) {
            p.error = "auto plan waypoint outside bounds or capacity"; return false;
        }
        // 押した直後は、動かしたゲートの開口の【中】に立っている。そこから
        //   出られないと最初の一歩で詰むので、「区間の始まりで既に重なっている
        //   開口」はこの区間では見ない。入るのは禁止、出るのは許す。
        // 同じ理由で、足からの余裕も「区間の始まりで既に足りていない足」は
        //   この区間では見ない。押した直後は足に触れる距離に立っているので、
        //   一律に禁じると離れる動きそのものが作れない。離れるのは許し、
        //   始まりより近づくことだけを禁じる。
        double start_gap[3][2];
        for (int gi = 0; gi < 3; gi++) start_gap[gi][0] = start_gap[gi][1] = 1e18;
        bool start_in_opening[3] = {false, false, false};
        // 区間の始まりの姿勢は、まだ回る前の向き。
        const double h_prev = p.count > 0 ? p.steps[p.count - 1].heading_deg : heading;
        if (c.transit_avoid_gate_opening && empty_travel(kind)) {
            const Rect bd0 = body_rect(c, at, h_prev, arm_up);
            for (int gi = 0; gi < 3; gi++) {
                const CarryPoint a0 = gates[gi].a, b0 = gates[gi].b;
                const CarryPoint d0 = {b0.x - a0.x, b0.y - a0.y};
                const double L0 = std::sqrt(d0.x * d0.x + d0.y * d0.y);
                if (L0 < 1.0) continue;
                const Rect gl = {{(a0.x + b0.x) / 2, (a0.y + b0.y) / 2},
                                 {d0.x / L0, d0.y / L0}, L0 / 2, 0.0};
                start_in_opening[gi] = rect_gap(bd0, gl) < 0.0;
            }
        }
        // 押している間は相手のゲートの位置が分からないので見ない。
        //   押し終わって gates[] を最終位置に更新したあと（leaving_gate が
        //   立っている間）は位置が確定しているので見る。離脱で、引きずられて
        //   後ろにいる相方の支柱に突っ込まないように。RELEASE_PIVOT も離脱の一部。
        const bool moving_gate = (kind == CarryKind::PUSH ||
                                  kind == CarryKind::RELEASE ||
                                  kind == CarryKind::RELEASE_PIVOT);
        const int  ignore_gate =
            (moving_gate && (gate != leaving_gate || escape_touch_ok)) ? gate : -1;
        // 掴みに行く相手の開口は「入るのは許すが、反対側へ抜けるのは禁止」。
        if (catch_gate >= 0 &&
            segs_cross(at, end, gates[catch_gate].a, gates[catch_gate].b)) {
            p.error = "auto plan crosses the gate it is going to catch"; return false;
        }
        // 向こう側へ抜けたかどうかは、実際に開口（線分）に重なったかと
        //   合わせて判定する。無限直線で見ると、開口の外側を回り込む
        //   経路まで弾いてしまう。
        // 「離れる動きの例外」はゲートごと・支柱ごとに持つ。
        double start_post_d[3][2] = {{1e18,1e18},{1e18,1e18},{1e18,1e18}};
        if (empty_travel(kind) || kind == CarryKind::CONTACT)
            for (int gi = 0; gi < 3; gi++)
                for (int k = 0; k < 2; k++)
                    start_post_d[gi][k] =
                        carry_distance(at, k ? gates[gi].b : gates[gi].a);
        double start_body_gap[3][2] = {{1e18, 1e18}, {1e18, 1e18}, {1e18, 1e18}};
        {
            const Rect bd0 = foot_body_rect(c, at, h_prev);
            for (int gi = 0; gi < 3; gi++) {
                if (gi == ignore_gate) continue;
                const CarryPoint ax0 = {gates[gi].b.x - gates[gi].a.x,
                                        gates[gi].b.y - gates[gi].a.y};
                for (int k = 0; k < 2; k++) {
                    const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                    start_gap[gi][k] = rect_gap(bd0, foot_rect(c, post, ax0));
                    start_body_gap[gi][k] =
                        post_body_gap(c, at, h_prev, arm_up, post);
                }
            }
        }
        // 区間の継ぎ目で向きが変わるとき、機体はその場で回るので、その旋回も見る。
        //   円弧の途中（押し・離脱が続く所）は回りながら進むので除く。
        const double dpiv = norm180(heading - h_prev);
        // 回りながら進むのは、掴んでから離すまでの間だけ（離す → 周回へ向く、などの
        //   継ぎ目は止まって回る）。
        auto carried = [](CarryKind k) {
            return k == CarryKind::CONTACT || k == CarryKind::PUSH ||
                   k == CarryKind::RELEASE;
        };
        const bool in_arc = p.count > 0 && carried(p.steps[p.count - 1].kind)
                            && carried(kind);
        const int npiv = (p.count > 0 && !in_arc && !probing && std::fabs(dpiv) > 1.0)
                       ? (int)std::ceil(std::fabs(dpiv) / c.pivot_check_step_deg) : 0;
        const int n = (int)std::ceil(carry_distance(at, end) / 10) + 1;
        for (int i = -npiv; i <= n; i++) {
            const bool piv = (i < 0);
            const double t = piv ? 0.0 : (double)i / n;
            const CarryPoint q = {at.x + t * (end.x - at.x), at.y + t * (end.y - at.y)};
            const double hh = piv ? (h_prev + dpiv * (double)(npiv + i) / npiv) : heading;
            // 補正の線（団子線・右の黒線）は格子のすぐ外にあり、格子の端の支柱の
            //   そばをかすめないと届かない。ここだけ緩い値を使う。
            const double need = margin_override >= 0.0 ? margin_override
                              : ((kind == CarryKind::LINE_CROSS_FIX ||
                                  kind == CarryKind::LINE_MARK_FIX)
                                 ? c.line_fix_margin_mm : c.transit_margin_mm);
            // 離脱中は、相方の支柱（追従の遅れを含む範囲）から離れていること。
            //   ignore_gate / escape_touch_ok の影響を受けない独立した検査。
            if (keep_post_on && c.escape_keep_post) {
                const int ns = c.escape_lag_steps > 0 ? c.escape_lag_steps : 1;
                for (int t2 = 0; t2 <= ns; t2++) {
                    const double lag = c.escape_lag_deg * (double)t2 / ns;
                    const double ah = (keep_axis_deg - lag) * PI / 180.0;
                    const CarryPoint post = {keep_pivot.x + keep_len * std::sin(ah),
                                             keep_pivot.y + keep_len * std::cos(ah)};
                    const CarryPoint ax = {post.x - keep_pivot.x, post.y - keep_pivot.y};
                    const Rect bd = foot_body_rect(c, q, hh);
                    const double gp = piv
                        ? carry_diamond_dist(c, q, hh, arm_up, post) - c.post_radius_mm
                        : post_body_gap(c, q, hh, arm_up, post);
                    if ((!piv && rect_gap(bd, foot_rect(c, post, ax)) < c.escape_post_margin_mm) ||
                        gp < c.escape_post_margin_mm) {
                        p.error = "escape would hit the trailing post";
                        return false;
                    }
                }
            }
            if (empty_travel(kind) || kind == CarryKind::CONTACT) {
                // 空荷の区間では、支柱にも足と同じ余裕を求める（掴んでから離すまでは
                //   ゲートに触れているので見ない）。その場旋回は旋回用の余裕で見るが、
                //   走行の要求を超えては求めない。
                const double needq = piv ? pivot_need(need) : need;
                const double pneed = c.body_half_width_mm + c.post_radius_mm + needq;
                // 「始まりより近づかなければよい」の例外は、押したゲートの
                //   支柱にだけ効かせる（足・アームの判定と同じ約束）。
                for (int gi = 0; gi < 3; gi++) {
                    if (gi == ignore_gate) continue;
                    for (int k = 0; k < 2; k++) {
                        const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                        if (skip_post && carry_distance(post, *skip_post) < 1.0) continue;
                        const double pd = carry_distance(q, post);
                        const double pallow = (!piv && gi == leaving_gate)
                                            ? start_post_d[gi][k] : pneed;
                        if (pd < pneed && pd < pallow - 0.001) {
                            p.error = "auto plan passes too close to a post"; return false;
                        }
                    }
                }
                // 円だけではアームの突き出している所が抜ける。
                //   実形状（本体＋アーム）でも見る。離れる動きの例外は
                //   同じ考え方で、始まりの隙間より悪くならなければよい。
                for (int gi = 0; gi < 3; gi++) {
                    if (gi == ignore_gate) continue;
                    for (int k = 0; k < 2; k++) {
                        const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                        if (skip_post && carry_distance(post, *skip_post) < 1.0) continue;
                        const double bg = piv
                            ? carry_diamond_dist(c, q, hh, arm_up, post) - c.post_radius_mm
                            : post_body_gap(c, q, hh, arm_up, post);
                        const double ballow = (!piv && gi == leaving_gate)
                                            ? start_body_gap[gi][k] : needq;
                        if (bg < needq && bg < ballow - 0.001) {
                            p.error = "auto plan body passes too close to a post";
                            return false;
                        }
                    }
                }
            }
            // アームは掴んだ支柱より 40〜50mm 先まで突き出しているので、押し・離しの
            //   間も、別のゲートの支柱を払わないか見る。
            if (kind == CarryKind::PUSH || kind == CarryKind::RELEASE) {
                // 残りがわずかなら、触れても負荷検出で止まるだけなので許す。
                const double remain = carry_distance(q, end) + push_remain_after;
                if (remain > c.arm_touch_last_mm) {
                    for (int gi = 0; gi < 3; gi++) {
                        if (gi == gate || gi == ignore_gate) continue;
                        for (int k = 0; k < 2; k++) {
                            const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                            if (post_body_gap(c, q, hh, arm_up, post)
                                < c.push_post_margin_mm) {
                                p.error =
                                  "arm would sweep another gate's post while pushing";
                                return false;
                            }
                        }
                    }
                }
            }
            // 空荷の区間はゲートの開口（支柱と支柱の間）をくぐらない。
            //   開口の幅は 250-20=230mm、機体は 135mm で片側 47mm しか取れず、
            //   空荷の余裕 50mm と両立しない。くぐるのは周回のときだけ。
            if (c.transit_avoid_gate_opening && empty_travel(kind)) {
                const Rect bd = body_rect(c, q, hh, arm_up);
                for (int gi = 0; gi < 3; gi++) {
                    if (gi == gate || gi == catch_gate || start_in_opening[gi]) continue;
                    const CarryPoint a0 = gates[gi].a, b0 = gates[gi].b;
                    const CarryPoint d = {b0.x - a0.x, b0.y - a0.y};
                    const double L = std::sqrt(d.x * d.x + d.y * d.y);
                    if (L < 1.0) continue;
                    const Rect gap_line = {{(a0.x + b0.x) / 2, (a0.y + b0.y) / 2},
                                           {d.x / L, d.y / L}, L / 2, 0.0};
                    if (rect_gap(bd, gap_line) < 0.0) {
                        p.error = "auto plan passes through a gate opening while empty";
                        return false;
                    }
                }
            }
            // コース上の障害物（立入禁止の区域）。どの段でも、旋回中も見る。
            if (c.keepout_n > 0 && carry_keepout_gap(c, q, hh, arm_up) < c.keepout_margin_mm) {
                p.error = "auto plan enters a course obstacle (keep-out zone)";
                return false;
            }
            // 機体の低い部分と支柱の足（73x20）を長方形どうしで見る。
            //   押している相手(gate)と、これから掴む支柱(skip_post)は除く。
            {
                const Rect bd = foot_body_rect(c, q, hh);
                for (int gi = 0; gi < 3; gi++) {
                    if (gi == ignore_gate) continue;
                    const CarryPoint ax = {gates[gi].b.x - gates[gi].a.x,
                                           gates[gi].b.y - gates[gi].a.y};
                    for (int k = 0; k < 2; k++) {
                        const CarryPoint post = k ? gates[gi].b : gates[gi].a;
                        // その場旋回の間だけ、機体をひし形で見る（実機の形）。
                        const double g = piv
                            ? [&]{ double m = 1e18;
                                   const Rect fr = foot_rect(c, post, ax);
                                   const CarryPoint cs[4] = {
                                     {fr.c.x + fr.u.x*fr.hu + (-fr.u.y)*fr.hv,
                                      fr.c.y + fr.u.y*fr.hu + ( fr.u.x)*fr.hv},
                                     {fr.c.x + fr.u.x*fr.hu - (-fr.u.y)*fr.hv,
                                      fr.c.y + fr.u.y*fr.hu - ( fr.u.x)*fr.hv},
                                     {fr.c.x - fr.u.x*fr.hu + (-fr.u.y)*fr.hv,
                                      fr.c.y - fr.u.y*fr.hu + ( fr.u.x)*fr.hv},
                                     {fr.c.x - fr.u.x*fr.hu - (-fr.u.y)*fr.hv,
                                      fr.c.y - fr.u.y*fr.hu - ( fr.u.x)*fr.hv}};
                                   for (int t4 = 0; t4 < 4; t4++) {
                                     const double d4 = carry_diamond_dist(c, q, hh, arm_up,
                                                                          cs[t4], c.foot_front_mm);
                                     if (d4 < m) m = d4; }
                                   return m; }()
                            : rect_gap(bd, foot_rect(c, post, ax));
                        // その場旋回の間は例外を使わない。平行移動で離れるのは
                        //   良くても、重なったまま回ると足を払う。
                        const double needf = piv ? pivot_need(need) : need;
                        const double allow = (!piv && gi == leaving_gate)
                                           ? start_gap[gi][k] : needf;
                        if (g < needf && g < allow - 0.001) {
                            p.error = "auto plan body passes too close to a gate foot";
                            return false;
                        }
                    }
                }
            }
        }
        p.steps[p.count++] = {end, heading, kind, gate, reverse, stop};
        at = end; return true;
    }
    /* 空荷の移動。進みたい向き D に対して、機体の向きは D（前進）でも D+180（後退）
       でもよい形にしてあるが、後退は transit_reverse_max_mm までしか使わない
       （既定 0 ＝ 空荷では後退しない）。 */
    bool transit(CarryPoint end) {
        const double L = carry_distance(at, end);
        if (L < 0.01) return true;
        const double hf = carry_heading(at, end);
        const double hr = norm180(hf + 180.0);
        const double h0 = p.count > 0 ? p.steps[p.count - 1].heading_deg : hf;
        const bool rev_ok = (L <= c.transit_reverse_max_mm);
        // 入りの回頭だけでなく、出の回頭（次に必要な向き）も足して比べる。
        const auto turn_cost = [&](double h) {
            double v = std::fabs(norm180(h - h0));
            if (bias_next && next_heading < 1e8)
                v += std::fabs(norm180(next_heading - h));
            return v;
        };
        // 前進を優先する。回頭量で選ぶと、短い後退が無数に混ざる。
        bool rev_first = !c.transit_prefer_forward &&
                         rev_ok && turn_cost(hr) < turn_cost(hf);
        for (int k = 0; k < 2; k++) {
            const bool rev = (k == 0) ? rev_first : !rev_first;
            if (rev && !rev_ok) continue;
            const CarryPoint sa = at; const int sv = p.count;
            if (add(end, rev ? hr : hf, CarryKind::TRANSIT, -1, rev)) return true;
            p.count = sv; at = sa; p.error = nullptr;
        }
        // ここまでで駄目なら、旋回する点をずらす。いまの向きのまま少し進んで、
        //   空いた所で回ってから end へ向かう。折れ点がゲートの近くのときに効く。
        for (int k = 0; k < c.transit_pivot_shift_n; k++) {
            const double d = c.transit_pivot_shift_mm[k];
            if (d <= 0.01 || d >= L) continue;
            const CarryPoint mid = shift(at, uvec(h0), d);
            const CarryPoint sa = at; const int sv = p.count;
            // いまの向きのまま mid まで進む（回らない）→ mid で回って end へ
            if (add(mid, h0, CarryKind::TRANSIT, -1, false) &&
                add(end, carry_heading(mid, end), CarryKind::TRANSIT, -1, false))
                return true;
            p.count = sv; at = sa; p.error = nullptr;
        }
        return false;
    }
    /* ゲートを迂回する経路をダイクストラで探す（ETラリーの経路探索と同じ考え方）。
         ・125mm 格子の点をノードにする（始点・終点も必ず入れる）
         ・縦か横に並ぶ2点を結ぶ直線を辺にする
         ・辺が通れるかは add() と同じ判定（足から transit_margin_mm、開口をくぐらない）
         ・コストは距離 ＋ 曲がる回数の定額 − 灰色の目印を踏む価値 */
    // 斜めを許す最初/最後の一歩の長さ。短いと、届かせるためだけの中継点が
    // 挟まって旋回が1つ増える。設定から上書きできる。
    double dj_free_hop_mm(void) const { return c.dj_free_hop_mm; }
    static constexpr int DJ_MAX = 24;          // 片軸の候補座標の数
    bool point_ok(CarryPoint q, double heading) {
        const CarryPoint save = at; const int saved = p.count; const char* se = p.error;
        const bool sp = probing; probing = true;
        at = q;
        const bool ok = add(q, heading, CarryKind::TRANSIT);
        p.count = saved; at = save; p.error = se; probing = sp;
        return ok;
    }
    bool seg_ok(CarryPoint a, CarryPoint b) {  // a→b をまっすぐ行けるか（手は加えない）
        const CarryPoint save = at; const int saved = p.count; const char* se = p.error;
        const bool sp = probing; probing = true;
        at = a;
        const double Lab = carry_distance(a, b);
        bool ok = Lab < 0.01;
        if (!ok) {
            const double hf = carry_heading(a, b);
            ok = add(b, hf, CarryKind::TRANSIT);
            // 後退は transit() と同じ条件でだけ許す（探索と出力で答えが食い違わないように）。
            if (!ok && Lab <= c.transit_reverse_max_mm) {
                at = a; p.count = saved;
                ok = add(b, norm180(hf + 180.0), CarryKind::TRANSIT, -1, true);
            }
        }
        p.count = saved; at = save; p.error = se; probing = sp;
        return ok;
    }
    bool transit_via(CarryPoint end) {
        const bool gray_ok = gray_reliable();
        // 最後の区間だけ「次に必要な向き」を加味して前進/後退を選ぶ。
        const auto final_leg = [&](CarryPoint e) {
            const bool sb = bias_next; bias_next = true;
            const bool r = transit(e); bias_next = sb; return r;
        };
        // 直行で行けるかは、向き直りの旋回も含めて見る。
        const double h_cur = p.count > 0 ? p.steps[p.count - 1].heading_deg : 0.0;
        const double direct = carry_distance(at, end);
        const bool direct_ok = seg_ok(at, end) &&
            (p.count == 0 || direct < 0.01 ||
             pivot_ok_to(at, h_cur, carry_heading(at, end), pivot_need()));
        // 直線で行けても、斜めの直線では灰色の目印で直せない。長い区間だけ、格子を
        //   たどる経路（目印を踏める線を割引）と比べて安いほうを採る。
        if (direct_ok && (!gray_ok || direct < c.gray_prefer_min_mm))
            return final_leg(end);
        const bool want_grid = direct_ok;   // 比較のために探索も回す
        // ---- 候補座標（125mm 格子 ＋ 補正の線 ＋ 始点・終点）を作って並べる ----
        static double xs[DJ_MAX], ys[DJ_MAX];
        int nx = 0, ny = 0;
        auto push = [](double* v, int& n, double t) {
            for (int i = 0; i < n; i++) if (std::fabs(v[i] - t) < 1.0) return;
            if (n < DJ_MAX) v[n++] = t;
        };
        // 格子は 0 基準の 125mm 刻み（灰色の目印がある 250 の倍数の線を含む）。
        for (double t = std::ceil(c.min_x / 125.0) * 125.0; t <= c.max_x + 0.1; t += 125.0)
            push(xs, nx, t);
        for (double t = std::ceil(c.min_y / 125.0) * 125.0; t <= c.max_y + 0.1; t += 125.0)
            push(ys, ny, t);
        push(xs, nx, c.line_fix_left_x_mm); push(xs, nx, c.line_fix_right_x_mm);
        push(xs, nx, at.x); push(xs, nx, end.x);
        push(ys, ny, at.y); push(ys, ny, end.y);
        auto sortv = [](double* v, int n) {
            for (int i = 1; i < n; i++) { const double t = v[i]; int j = i - 1;
                while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; j--; } v[j + 1] = t; }
        };
        sortv(xs, nx); sortv(ys, ny);
        const int N = nx * ny;
        if (N > DJ_MAX * DJ_MAX) return false;
        auto pt = [&](int i) { return CarryPoint{xs[i / ny], ys[i % ny]}; };
        // ---- 前計算: 各ノードで機体が収まるか（横向き・縦向き）------------
        //   front==rear なので、機体の長方形は「軸」だけで決まり、向きの符号には
        //   よらない。ここを1回で済ませないと、辺ごとに同じ判定を繰り返すことになる。
        static bool okh[DJ_MAX * DJ_MAX], okv[DJ_MAX * DJ_MAX];
        // そのノードで「その場旋回」ができるか。できない所で曲がる経路を
        //   作っても、出力するときに旋回判定で弾かれて探索し直しになる。
        static bool okp[DJ_MAX * DJ_MAX];
        for (int i = 0; i < N; i++) {
            okh[i] = point_ok(pt(i), 90.0);    // +x 向き
            okv[i] = point_ok(pt(i), 0.0);     // +y 向き
            okp[i] = pivot_clear(pt(i), pivot_need());
        }
        // 辺が通れるかを覚えておく。有向にする（機体の前後の長さが違い、始点側に
        //   だけ効く例外もあるので、seg_ok(a,b) と seg_ok(b,a) は同じではない）。
        static signed char segc[DJ_MAX * DJ_MAX * 4];
        for (int i = 0; i < N * 4; i++) segc[i] = -1;
        const auto edge_ok = [&](int a, int b, int d) {
            const int key = a * 4 + d;
            if (segc[key] < 0) segc[key] = seg_ok(pt(a), pt(b)) ? 1 : 0;
            return segc[key] != 0;
        };
        // ---- 状態 = (ノード, 向き0..3)。隣り合う格子点だけを辺にする ----------
        //   dir 0:+x 1:-x 2:+y 3:-y
        static double dist[DJ_MAX * DJ_MAX * 4];
        static int    prevs[DJ_MAX * DJ_MAX * 4];
        static bool   done[DJ_MAX * DJ_MAX * 4];
        const int S = N * 4;
        for (int i = 0; i < S; i++) { dist[i] = 1e18; prevs[i] = -1; done[i] = false; }
        // 始点と終点は格子に乗らない（掴む手前の点は押す向きが斜めなので格子線に乗らず、
        //   支柱の列に近くて機体が入らないこともある）。そこで最初の一歩と最後の一歩
        //   だけ斜めの直線を許す。中間は縦横だけ。
        int s_id = -1, g_id = -1;
        for (int i = 0; i < N; i++) {
            if (carry_distance(pt(i), at)  < 1.0) s_id = i;
            if (carry_distance(pt(i), end) < 1.0) g_id = i;
        }
        // 出発時の旋回も探索に入れる（出力するときに1歩目が弾かれないように）。
        const double h_now = p.count > 0 ? p.steps[p.count - 1].heading_deg : 0.0;
        const bool have_h = p.count > 0;
        static const double dir_h[4] = {90.0, -90.0, 0.0, 180.0};
        if (s_id >= 0) for (int d = 0; d < 4; d++) {
            // 「後退向きに回れる」を逃げ道にするのは、後退が許されているときだけ。
            if (have_h &&
                !pivot_ok_to(at, h_now, dir_h[d], pivot_need()) &&
                !(c.transit_reverse_max_mm > 0.0 &&
                  pivot_ok_to(at, h_now, norm180(dir_h[d] + 180.0),
                              pivot_need()))) continue;
            // 入口・出口の回頭も費用に入れる（灰色が読めない間）。
            dist[s_id * 4 + d] = (have_h && !gray_ok)
                ? std::fabs(norm180(dir_h[d] - h_now)) / 90.0 * c.transit_turn_cost_mm
                : 0.0;
        }
        int nstart = 0;
        for (int i = 0; i < N; i++) {
            if (i == s_id) continue;
            const double L = carry_distance(at, pt(i));
            if (L < 1.0 || L > dj_free_hop_mm()) continue;
            if (have_h && !pivot_ok_to(at, h_now, carry_heading(at, pt(i)),
                                       pivot_need())) continue;
            if (!seg_ok(at, pt(i))) continue;
            // 向きは未確定なので4方向に置く。入りの回頭ぶんだけ計上する。
            const double hin = carry_heading(at, pt(i));
            const double tin = (have_h && !gray_ok)
                ? std::fabs(norm180(hin - h_now)) / 90.0 * c.transit_turn_cost_mm : 0.0;
            // 入った向き hin から各方向へ向き直る分も計上する（灰色が読めない
            //   間だけ。読めるときは灰色に乗るのを優先する）。
            for (int d = 0; d < 4; d++) {
                const double td = gray_ok ? 0.0
                    : std::fabs(norm180(dir_h[d] - hin)) / 90.0 * c.transit_turn_cost_mm;
                if (L + tin + td < dist[i * 4 + d]) dist[i * 4 + d] = L + tin + td;
            }
            nstart++;
        }
        if (s_id < 0 && nstart == 0) return false;
        for (int it = 0; it < S; it++) {
            int u = -1; double bd = 1e18;
            for (int i = 0; i < S; i++) if (!done[i] && dist[i] < bd) { bd = dist[i]; u = i; }
            if (u < 0) break;
            done[u] = true;
            const int un = u / 4, ud = u % 4;
            const int ux = un / ny, uy = un % ny;
            for (int d = 0; d < 4; d++) {
                int vx = ux, vy = uy;
                if (d == 0) vx++; else if (d == 1) vx--; else if (d == 2) vy++; else vy--;
                if (vx < 0 || vx >= nx || vy < 0 || vy >= ny) continue;
                const int vn = vx * ny + vy, v = vn * 4 + d;
                if (done[v]) continue;
                const bool horiz = (d <= 1);
                if (horiz ? !(okh[un] && okh[vn]) : !(okv[un] && okv[vn])) continue;
                if (d != ud && !okp[un]) continue;   // ここでは曲がれない
                const double L = carry_distance(pt(un), pt(vn));
                if (L < 1.0) continue;
                // 灰色の目印での補正は、格子点（250 の倍数）の上をまっすぐ通るときだけ効く。
                //   その区間が実際に通る目印の数を数え、目印を踏む経路が安くなるようにする。
                //   支柱が立っている格子点の目印は見えないので数えない。
                const double gline = horiz ? pt(un).y : pt(un).x;
                bool graycap = gray_ok &&
                    gline >= -0.01 && gline <= 4 * c.pitch_mm + 0.01 &&
                    std::fabs(gline - c.pitch_mm * std::floor(gline / c.pitch_mm + 0.5)) < 1.0;
                int nmark = 0;
                if (graycap) {
                    const double a0 = horiz ? pt(un).x : pt(un).y;
                    const double a1 = horiz ? pt(vn).x : pt(vn).y;
                    const double lo = a0 < a1 ? a0 : a1, hi = a0 < a1 ? a1 : a0;
                    for (int m = 0; m <= 4; m++) {
                        const double t = m * c.pitch_mm;
                        if (t < lo - 0.01 || t > hi + 0.01) continue;
                        const CarryPoint q = horiz ? CarryPoint{t, gline}
                                                   : CarryPoint{gline, t};
                        if (post_dist(gates, q, -1, nullptr) >= 60.0) nmark++;
                    }
                    graycap = nmark > 0;
                }
                // 灰色は踏んだ点の数で評価する（短い区間で2点踏む経路も正しく評価する）。
                const double edge = graycap
                    ? std::fmax(L - nmark * c.gray_marker_bonus_mm,
                                L * c.gray_line_discount)
                    : L;
                const double nd = dist[u] + edge + (d == ud ? 0.0 : c.transit_turn_cost_mm);
                if (nd >= dist[v]) continue;
                if (!edge_ok(un, vn, d)) continue;
                dist[v] = nd; prevs[v] = u;
            }
        }
        // ---- 終点へは、どのノードからでも斜めの直線1本で入れることにする -------
        //   安い順に試して、実際に通れた最初のものを採る（ふつう1回で決まる）。
        static bool tried[DJ_MAX * DJ_MAX * 4];
        for (int i = 0; i < S; i++) tried[i] = false;
        int gbest = -1; double gcost = 1e18;
        for (;;) {
            int u = -1; double bc = 1e18;
            for (int i = 0; i < S; i++) {
                if (tried[i] || dist[i] >= 1e17) continue;
                const int nn = i / 4;
                const double hop = carry_distance(pt(nn), end);
                if (nn != g_id && hop > dj_free_hop_mm()) continue;
                if (nn != g_id && !okp[nn]) continue;
                double tout = 0.0;
                if (!gray_ok && nn != g_id && hop > 0.01)
                    tout = std::fabs(norm180(carry_heading(pt(nn), end) - dir_h[i % 4]))
                           / 90.0 * c.transit_turn_cost_mm;
                const double cost = dist[i] + hop + tout;
                if (cost < bc) { bc = cost; u = i; }
            }
            if (u < 0) break;
            tried[u] = true;
            const int nn = u / 4;
            if (nn == g_id || seg_ok(pt(nn), end)) { gbest = u; gcost = bc; break; }
        }
        if (gbest < 0) {
            if (want_grid) { p.error = nullptr; return final_leg(end); }
            p.error = "auto plan cannot route around the gates"; return false;
        }
        // 格子経路のコスト（割引・旋回込み）が直線より高ければ、直線を採る。
        // 直線側にも、その向きへ回る分を同じ尺度で足して揃える。
        const double direct_turn = (!gray_ok && p.count > 0 && direct > 0.01)
            ? std::fabs(norm180(carry_heading(at, end) - h_cur)) / 90.0 * c.transit_turn_cost_mm
            : 0.0;
        if (want_grid && gcost >= direct + direct_turn) {
            p.error = nullptr; return final_leg(end);
        }
        // ---- 逆にたどり、同じ向きが続く所はまとめて1区間にする ----------------
        static int seq[DJ_MAX * DJ_MAX * 4];
        int m = 0;
        for (int v = gbest; v >= 0; v = prevs[v]) { if (m < S) seq[m++] = v; }
        for (int i = m - 1; i >= 0; i--) {
            // 最初の一歩で飛び込んだノードは向きが未確定なのでまとめない。
            //   ただし飛び込む向きと出る向きが同じなら分けない（途中で止まらないように）。
            bool injected = (prevs[seq[i]] < 0 && seq[i] / 4 != s_id);
            if (injected && i > 0) {
                const double hh = carry_heading(at, pt(seq[i] / 4));
                if (std::fabs(norm180(hh - dir_h[seq[i - 1] % 4])) < 1.0) injected = false;
            }
            if (!injected && i > 0 && (seq[i] % 4) == (seq[i - 1] % 4)) continue;
            if (!transit(pt(seq[i] / 4))) return false;
        }
        return final_leg(end);
    }
    /* 前進しながら回る円弧。radius は車軸が描く円の半径。 */
    bool fwd_arc(double from, double to, double radius, CarryKind kind, int gate) {
        const double change = norm180(to - from);
        if (std::fabs(change) < 0.01) return true;
        const double sign = change > 0 ? 1 : -1;
        // 運搬中（carry_arcs の中）は、相方の足のほうへ曲がる円弧に半径の下限をかける。
        //   半径がゲートの長さより小さいと、相方の足がつっかえる。反対側へ振る円弧は自由。
        if (kind == CarryKind::PUSH && partner_side != 0 && (int)sign == partner_side &&
            radius < c.carry_partner_min_radius_mm - 0.001) {
            p.error = "carry arc toward the partner post is too tight";
            return false;
        }
        const int n = (int)std::ceil(std::fabs(change) / 5);
        const CarryPoint base = at;
        for (int i = 1; i <= n; i++) {
            const double hh = (from + change * i / n) * PI / 180, h0 = from * PI / 180;
            const CarryPoint q = {base.x + radius / sign * (std::cos(h0) - std::cos(hh)),
                                  base.y + radius / sign * (std::sin(hh) - std::sin(h0))};
            if (!add(q, from + change * i / n, kind, gate, false, false)) return false;
        }
        return true;
    }
    /* 直進 → 接線円弧 → 直進 で end に向き to で着く。
       lead と last は連立で決まる。どちらかが足りなければ false。 */
    bool push_curved(CarryPoint end, double from, double to, int gate, double min_last) {
        return push_curved_r(end, from, to, gate, min_last,
                             c.push_radius_mm, c.push_min_lead_mm);
    }
    /* 半径と助走の下限を指定できる版（風車型の運びで使う）。 */
    bool push_curved_r(CarryPoint end, double from, double to, int gate,
                       double min_last, double radius, double min_lead) {
        const CarryPoint u = uvec(from), v = uvec(to);
        const double det = u.x * v.y - u.y * v.x;
        const double change = norm180(to - from);
        if (std::fabs(det) < 0.01 || std::fabs(change) < 0.01) return false;
        const double r = radius / (change > 0 ? 1 : -1);
        const CarryPoint d = {end.x - at.x - r * (std::cos(from * PI / 180) - std::cos(to * PI / 180)),
                              end.y - at.y - r * (std::sin(to * PI / 180) - std::sin(from * PI / 180))};
        const double lead = (d.x * v.y - d.y * v.x) / det;
        const double last = (u.x * d.y - u.y * d.x) / det;
        // 曲げる前にまっすぐ押す距離を確保する。
        if (!(lead >= 0.0) || !(last >= min_last)) return false;
        if (lead < min_lead - 0.001) return false;
        return (lead <= 0.01 || add(shift(at, u, lead), from, CarryKind::PUSH, gate, false, false)) &&
               fwd_arc(from, to, radius, CarryKind::PUSH, gate) &&
               add(end, to, CarryKind::PUSH, gate);
    }
    /* 風車型の運び。掴んだ姿勢 (at, from) から目標の車軸 end へ、向き to で着ける。
       円弧1本で届かなければ、先に小さい円弧を足して2本にする。
       大きい半径ほどゲートが素直についてくるので、大きいほうから試す。 */
    bool carry_arcs(CarryPoint end, double from, double to, int gate,
                    const CarryPoint* partner = nullptr) {
        const double ml = c.carry_min_last_mm, ld = c.carry_min_lead_mm;
        // 最初に曲がる向きが相方の足のほうなら、先に carry_partner_lead_mm まっすぐ
        //   押してから曲がる（掴んですぐ相方のほうへ曲がると、相方の足がつっかえる）。
        const CarryPoint at0 = at;
        const auto toward_partner = [&](double sign) -> bool {
            if (!partner || c.carry_partner_lead_mm <= 0.0 || sign == 0.0) return false;
            const CarryPoint w = {partner->x - at0.x, partner->y - at0.y};
            const CarryPoint u0 = uvec(from), u1 = uvec(from + (sign > 0 ? 5.0 : -5.0));
            return (u1.x * w.x + u1.y * w.y) > (u0.x * w.x + u0.y * w.y);
        };
        const double ld1 = toward_partner(norm180(to - from))
                         ? std::fmax(ld, c.carry_partner_lead_mm) : ld;
        // 相方の側を覚えて、fwd_arc で「相方のほうへ急に曲がる円弧」を弾く。抜けるときに戻す。
        struct SideGuard { int& v; ~SideGuard() { v = 0; } } side_guard{partner_side};
        if (partner && c.carry_partner_min_radius_mm > 0.0)
            partner_side = toward_partner(1.0) ? 1 : -1;
        // 表の広さ（n0 まで / 全部）は呼ぶ側が決める。ここで二段構えにすると、
        //   選ばれる経路が変わってしまう。
        const int nr = c.carry_radius_n, nb = c.carry_bend_n;
        for (int i = 0; i < nr; i++) {
            const int sv = p.count; const CarryPoint sa = at;
            if (push_curved_r(end, from, to, gate, ml, c.carry_radius_mm[i], ld1))
                return true;
            p.count = sv; at = sa; p.error = nullptr;
        }
        for (int i = 0; i < nr; i++)
            for (int d = 0; d < nb; d++)
                for (int sg = -1; sg <= 1; sg += 2) {
                    const double hm = from + sg * c.carry_bend_deg[d];
                    // どちらへ曲がるときも、掴んだらまず carry_min_lead_mm まっすぐ押す
                    //   （前後に少しずれても掴めるように）。
                    const double pre = std::fmax(ld, toward_partner((double)sg)
                                                     ? c.carry_partner_lead_mm : 0.0);
                    for (int j = 0; j < nr; j++) {
                        const int sv = p.count; const CarryPoint sa = at;
                        if ((pre <= 0.01 || add(shift(at, uvec(from), pre), from,
                                                CarryKind::PUSH, gate, false, false)) &&
                            fwd_arc(from, hm, c.carry_radius_mm[i],
                                    CarryKind::PUSH, gate) &&
                            push_curved_r(end, hm, to, gate, ml,
                                          c.carry_radius_mm[j], 0.0))
                            return true;
                        p.count = sv; at = sa; p.error = nullptr;
                    }
                }
        if (!p.error) p.error = "carry arcs do not fit";
        return false;
    }
    /* 後退しながら回る。radius は車軸が描く円の半径。 */
    bool escape_arc(double from, double change, double radius, int gate) {
        const double sign = change > 0 ? 1 : -1;
        const int n = (int)std::ceil(std::fabs(change) / 5);
        const CarryPoint base = at;
        for (int i = 1; i <= n; i++) {
            const double h = (from + change * i / n) * PI / 180, h0 = from * PI / 180;
            const CarryPoint q = {base.x - radius / sign * (std::cos(h0) - std::cos(h)),
                                  base.y - radius / sign * (std::sin(h) - std::sin(h0))};
            if (!add(q, from + change * i / n, CarryKind::RELEASE, gate, true, i == n))
                return false;
        }
        return true;
    }
    /* ------------------------------------------------------------------
       縦の黒線で位置を取り直す。左右の線と、その上の目印の組み合わせから
       いちばん寄り道の短いものを選ぶ。
         左 = 団子線(x=-150)。色の丸 直径80mm が y=125/375/625/875 に乗っている。
         右 = 右の黒線(x=1178)。青の帯 高さ約100mm が y=143/443/743 に乗っている。
       手順は 線の手前へ移動 → 線を横切る(X) → 線沿いに目印まで走る(Y)。
       灰色の点(直径45mm)と違い、線は横にずれても必ず横切れる。目印も線の上に
       乗っていて線より太いので、縁をなぞっていれば見逃さない。
       1回の寄り道で両方の軸が直る。
       ------------------------------------------------------------------ */
    bool line_fix(CarryPoint toward) {
        struct Ref { double x, grid_side; const double* ys; int n; double y0, y1; };
        const Ref refs[2] = {
            // 格子は団子線の東、右の黒線の西にある
            {c.line_fix_left_x_mm,  +1.0, c.line_fix_left_mark_y_mm,  4,
             c.line_fix_left_y_min_mm,  c.line_fix_left_y_max_mm},
            {c.line_fix_right_x_mm, -1.0, c.line_fix_right_mark_y_mm, 3,
             c.line_fix_right_y_min_mm, c.line_fix_right_y_max_mm},
        };
        double best = 1e18;
        CarryPoint b_app{}, b_cross{}, b_mark{};
        double b_join_h = 0, b_run_h = 0;
        int b_ref = -1, b_k = -1, b_k2 = -1;
        bool b_relax = false;   // 助走点への移動を緩めた余裕で組んだか
        bool got = false;
        // 高さで選ぶときは、まず「押し終わりの高さに近い目印」だけで
        //   試し、組めなかったときだけ全部の目印へ広げる（pass 1）。
        const bool by_height = c.line_fix_mark_by_height && have_first_push_end;
        for (int pass = 0; pass < (by_height ? 2 : 1) && !got; pass++)
        for (int r = 0; r < 2; r++) {
            // 当日の上書き。指定された線・目印だけを試す。
            if (c.line_fix_pin_ref >= 0 && r != c.line_fix_pin_ref) continue;
            const Ref& rf = refs[r];
            const double join_h = rf.grid_side > 0 ? -90.0 : 90.0;   // 線へ向かう向き
            int k_near = -1;
            if (by_height && pass == 0) {
                double dmin = 1e18;
                for (int k = 0; k < rf.n; k++) {
                    if (rf.ys[k] < rf.y0 || rf.ys[k] > rf.y1) continue;
                    const double d = std::fabs(rf.ys[k] - first_push_end.y);
                    if (d < dmin) { dmin = d; k_near = k; }
                }
            }
            for (int k = 0; k < rf.n; k++) {
                if (k_near >= 0 && k != k_near) continue;
                if (!by_height && c.line_fix_pin_mark >= 0 && k != c.line_fix_pin_mark) continue;
                const double my = rf.ys[k];
                // 横の助走の長さは line_fix_approach_mm を中心に振って、行ける所を探す
                //   （近い順に見るので、ふつうは 160mm が選ばれる）。
                // 走る向きは上(180度)と下(0度)の両方を試す（補正のあと下へ向かう経路で
                //   往復と大きな回頭が要らなくなる）。
                // 線に乗ったまま、続く目印も読みながら走れる。k で線に入り、k2 まで走る
                //   （k2==k なら1つだけ）。助走点と横切り位置は k2 に依らないので、
                //   助走は (目印k, 向き, 助走距離) ごとに1回だけ組む。
                for (int dn = 0; dn < (c.line_fix_allow_downward ? 2 : 1); dn++)
                for (int ai = 0; ai < c.line_fix_approach_steps; ai++) {
                    const double appd = c.line_fix_approach_mm
                                      + ((ai + 1) / 2) * c.line_fix_approach_step_mm
                                        * ((ai % 2) ? -1.0 : 1.0);
                    if (appd < c.line_fix_approach_min_mm) continue;
                    const double run_h = dn ? 0.0 : 180.0;   // 0=下へ 180=上へ
                    // 横切る位置は「走り出す側の隣の目印を越えない」ことだけが
                    // 要件（越えるとそちらを先に踏んで取り違える）。その範囲で
                    // 今いる高さのまま横切る。
                    double gap = 2 * c.line_fix_cross_offset_mm;
                    if (dn) { if (k > 0)        gap = std::fabs(my - rf.ys[k - 1]); }
                    else    { if (k + 1 < rf.n) gap = std::fabs(rf.ys[k + 1] - my); }
                    const double rmax = std::fmin(c.line_fix_cross_offset_mm, gap * 0.5);
                    const double rmin = c.line_fix_mark_runup_min_mm;
                    if (rmax < rmin) continue;          // この目印は走り出せない
                    double run = dn ? (my - at.y) : (at.y - my);
                    run = std::fmax(rmin, std::fmin(rmax, run));
                    const CarryPoint cross = {rf.x, dn ? my - run : my + run};
                    const CarryPoint app   = {rf.x + rf.grid_side * appd, cross.y};
                    if (cross.y < c.min_y || cross.y > c.max_y) continue;
                    if (cross.y < rf.y0 || cross.y > rf.y1) continue;   // 線が無い所
                    if (my < rf.y0 || my > rf.y1) continue;
                    // 枝刈りの下限は「線に入る目印まで」で見る（k2 はこれ以上遠い）。
                    if (carry_distance(at, app) + appd + run +
                        carry_distance({rf.x, my}, toward) >= best) continue;
                    const CarryPoint save = at; const int saved = p.count;
                    // 助走点へ向かう移動だけ、余裕を line_fix_approach_relax_mm まで緩めた案も
                    //   作り、line_fix_approach_relax_cost_mm を足して比べる（往復や大きな旋回を
                    //   大きく減らせるときだけ選ばれる）。
                    const double cur_need = margin_override >= 0.0 ? margin_override
                                                                   : c.transit_margin_mm;
                    const int nrx = (c.line_fix_approach_relax_mm > 0.0 &&
                                     c.line_fix_approach_relax_mm < cur_need - 0.01) ? 2 : 1;
                    bool any = false;
                    for (int rx = 0; rx < nrx; rx++) {
                    p.count = saved; at = save; p.error = nullptr;
                    next_heading = join_h;    // 線へ向かう向き
                    bool okv;
                    if (rx) { MarginGuard mg(margin_override, c.line_fix_approach_relax_mm);
                              okv = transit_via(app); }
                    else okv = transit_via(app);
                    next_heading = 1e9;
                    if (!(okv && add(cross, join_h, CarryKind::LINE_CROSS_FIX))) {
                        p.count = saved; at = save; p.error = nullptr; continue;
                    }
                    const CarryPoint at_cross = at; const int v_cross = p.count;
                    // 線に乗ったまま、続く目印も読みながら走る（k..k2）。
                    for (int k2 = k; k2 >= 0 && k2 < rf.n; k2 += (dn ? 1 : -1)) {
                        if ((by_height || !c.line_fix_chain_marks) && k2 != k) break;
                        // 線が描かれていない所まで走ると縁をなぞれない
                        if (rf.ys[k2] < rf.y0 || rf.ys[k2] > rf.y1) break;
                        p.count = v_cross; at = at_cross; p.error = nullptr;
                        bool ok = true;
                        for (int j = k; ok; j += (dn ? 1 : -1)) {
                            ok = add({rf.x, rf.ys[j]}, run_h, CarryKind::LINE_MARK_FIX);
                            if (j == k2) break;
                        }
                        if (!ok) break;         // ここが届かないなら、この先も届かない
                        if (!by_height && c.line_fix_pin_mark2 >= 0 && k2 != c.line_fix_pin_mark2) continue;
                        const CarryPoint mark = {rf.x, rf.ys[k2]};
                        // 旋回を数える。距離だけで比べると、横切りまでに90度を
                        //   2回入れる候補とほぼまっすぐ入れる候補が同じ扱いになる。
                        double act = 0.0;
                        CarryPoint q0 = save;
                        double h0 = saved > 0 ? p.steps[saved - 1].heading_deg
                                              : p.steps[saved].heading_deg;
                        for (int t = saved; t < p.count; t++) {
                            act += carry_distance(q0, p.steps[t].target);
                            act += std::fabs(norm180(p.steps[t].heading_deg - h0))
                                   / 90.0 * c.transit_turn_cost_mm;
                            q0 = p.steps[t].target; h0 = p.steps[t].heading_deg;
                        }
                        // 目印から次の行き先へ向き直る分も数える（直線の見積り）。
                        act += carry_distance(mark, toward);
                        act += std::fabs(norm180(carry_heading(mark, toward) - h0))
                               / 90.0 * c.transit_turn_cost_mm;
                        if (rx) act += c.line_fix_approach_relax_cost_mm;
                        any = true;
                        if (act < best) {
                            best = act; b_app = app; b_cross = cross; b_mark = mark;
                            b_relax = (rx != 0);
                            b_join_h = join_h; b_run_h = run_h; got = true;
                            b_ref = r; b_k = k; b_k2 = k2;
                            g_fix_ref = r; g_fix_mark = k2; g_fix_down = (run_h < 90.0);
                        }
                    }
                    }
                    p.count = saved; at = save; p.error = nullptr;
                    if (any) break;   // この目印・向きでは、通った最初の助走を採る
                }
            }
        }
        if (!got) { p.error = "no clear vertical line to cross"; return false; }
        bool okapp;
        if (b_relax) { MarginGuard mg(margin_override, c.line_fix_approach_relax_mm);
                       okapp = transit_via(b_app); }
        else okapp = transit_via(b_app);
        if (!(okapp && add(b_cross, b_join_h, CarryKind::LINE_CROSS_FIX))) return false;
        {
            const Ref& rf = refs[b_ref];
            const int stp = b_k2 >= b_k ? 1 : -1;
            for (int j = b_k; ; j += stp) {
                if (!add({rf.x, rf.ys[j]}, b_run_h, CarryKind::LINE_MARK_FIX)) return false;
                if (j == b_k2) break;
            }
        }
        // 線に乗ったまま、進む向きの最初の灰色の行(250の倍数)まで出ておく。
        //   向きを変えないので旋回は増えない。ここから1回旋回すれば灰色の行を
        //   走れる。無いと「斜めで行へ寄る→行を走る」で旋回が1つ増える。
        if (c.line_fix_exit_to_gray_row) {
            const double dir = b_run_h < 90.0 ? 1.0 : -1.0;   // 0度=下(+y) 180度=上(-y)
            double ry = 1e18;
            for (int m = 0; m <= 4; m++) {
                const double t = m * c.pitch_mm;
                if ((t - b_mark.y) * dir <= 1.0) continue;          // 進む先だけ
                if (ry > 1e17 || (t - b_mark.y) * dir < (ry - b_mark.y) * dir) ry = t;
            }
            if (ry < 1e17 && std::fabs(ry - b_mark.y) <= c.pitch_mm + 0.1) {
                const CarryPoint sa = at; const int sv = p.count;
                if (!add({b_mark.x, ry}, b_run_h, CarryKind::TRANSIT))
                    { p.count = sv; at = sa; p.error = nullptr; }
            }
        }
        return true;
    }
};
}



static bool build_from_solution(const CarryConfig& c, CarryPoint entry,
                                const CarryLayoutSolution& s, CarryPlan& p)
{
    p.count = 0; p.error = nullptr;
    Builder b{c, p, entry, {c.initial[0], c.initial[1], c.initial[2]}};
    for (int i = 0; i < 3; i++) p.desired[i] = s.placed[i];
    // 最後のゲートの離脱がそのまま周回円の上に降りたか。
    bool landed_on_circle = false;

    for (int i = 0; i < 2; i++) {
        const CarryPushPlan& q = s.push[i];
        // 2段押しなら、掴むときに向いているのは【1段目の向き】。
        //   最終の向きへは、掴んだまま途中で向きを変えて合わせる。
        const double push_h0 = q.two_stage ? q.stage1_heading_deg : q.heading_deg;
        const CarryPoint u0 = uvec(push_h0);
        // 掴む向きは、引きずられる支柱の逆側へ push_catch_offset_deg だけずらせる
        //   （符号は押す向きと、押す支柱から相方への向きの外積で決まる。既定は 0）。
        double catch_off = c.push_catch_offset_deg;
        {
            const CarryPoint w0 = {q.other_from.x - q.from.x, q.other_from.y - q.from.y};
            const double wl = std::sqrt(w0.x * w0.x + w0.y * w0.y);
            if (wl < 1.0) catch_off = 0.0;
            else {
                const CarryPoint w = {w0.x / wl, w0.y / wl};
                const double cross = u0.x * w.y - u0.y * w.x;
                catch_off = (cross >= 0 ? 1.0 : -1.0) * c.push_catch_offset_deg;
            }
        }
        // 掴む姿勢の見積り（補正の寄り先のヒントに使う。実際の値は下で決まる）。
        const CarryPoint hold0 = shift(q.from, uvec(push_h0 + catch_off),
                                       -c.contact_forward_mm);
        // 1本目を押し終えたあと、2本目を掴みに行く前に縦線で位置を取り直す。
        // 押しは負荷で止めるので、そのままだと誤差が残る。
        if (i == 1) {
            // まずそのまま、駄目なら少しずつ下がってから試す
            bool fixed = false;
            for (double bk = 0.0; bk <= c.escape_back_mm + 0.1 && !fixed;
                 bk += c.escape_back_step_mm) {
                const CarryPoint sa = b.at; const int sv = p.count;
                if (b.retreat(bk) && b.line_fix(hold0)) fixed = true;
                else { p.count = sv; b.at = sa; p.error = nullptr; }
            }
            if (!fixed) { p.error = "no clear vertical line to cross"; return false; }
        }
        // 押し終わりの向き。風車型は目標の向き（中心向き）を outer→inner から出す。
        //   それ以外は押す向き。
        const double final_h = q.pinwheel ? carry_heading(q.outer, q.inner)
                                          : q.heading_deg;
        const CarryPoint uf = uvec(final_h);
        const CarryPoint done = shift(q.inner, uf, -c.contact_forward_mm);
        if (q.pinwheel) {
            // 掴み方は4候補（支柱2本 × ±45度）。押す向きから逆算すると、回転0度の配置で
            //   自分のゲートのもう片方の支柱に助走の通り道を塞がれて掴めなくなる。
            b.leaving_gate = -1; b.arm_up = false; b.keep_post_on = false;
            const CarryPoint save_at = b.at; const int saved = p.count;
            bool got = false; const char* why2 = nullptr;
            for (int pp = 0; pp < 2 && !got; pp++) {
                // 当日の上書き。指定された掴み方だけを試す。
                if (c.pin_grab[i] >= 0 && pp != c.pin_grab[i]) continue;
                const CarryPoint grab = pp ? q.other_from : q.from;
                const CarryPoint oth  = pp ? q.from : q.other_from;
                const double base = carry_heading(oth, grab);   // 内側から外へ
                for (int sg = -1; sg <= 1 && !got; sg += 2) {
                    if (c.pin_side[i] >= 0 && (sg > 0) != (c.pin_side[i] != 0)) continue;
                    const double ch = base + 45.0 * sg;
                    const CarryPoint cu = uvec(ch);
                    const CarryPoint hold = shift(grab, cu, -c.contact_forward_mm);
                    for (double back = c.precontact_mm; back >= 0.0 && !got;
                         back -= c.precontact_step_mm) {
                        p.count = saved; b.at = save_at; p.error = nullptr;
                        const CarryPoint rp = shift(hold, cu, -back);
                        b.skip_post = &grab; b.catch_gate = q.gate;
                        bool okk = b.point_ok(rp, ch);
                        if (okk) { MarginGuard g(b.margin_override, c.catch_margin_mm);
                                   okk = b.seg_ok(rp, hold); }
                        if (okk) { b.next_heading = ch; okk = b.transit_via(rp);
                                   b.next_heading = 1e9; }
                        if (okk) { MarginGuard g(b.margin_override, c.catch_margin_mm);
                                   okk = b.add(hold, ch, CarryKind::CONTACT, q.gate); }
                        b.skip_post = nullptr; b.catch_gate = -1;
                        if (okk) okk = b.carry_arcs(done, ch, final_h, q.gate, &oth);
                        if (okk) { got = true; g_grab[i] = pp; g_side[i] = sg > 0; }
                        else if (!why2) why2 = p.error;
                    }
                }
            }
            if (!got) {
                p.count = saved; b.at = save_at;
                p.error = why2 ? why2 : "pinwheel: cannot catch or carry";
                return false;
            }
        } else {
            b.leaving_gate = -1; b.keep_post_on = false;
            b.arm_up = false;        // 掴みに行く間は下げた状態で見る
            // 掴む向きを決めてから寄る。向きを変えると掴む姿勢そのものが動くので、
            //   「寄る → 掴む → 押す」を1組にして、通る組を探す。
            //   角度を大きいほうから試し、どれも入らなければ最後に直進（off=0）。
            //   緩い余裕（catch_margin_mm）を使うのは、最後の助走 rp→hold と掴む姿勢の
            //   まわりだけ。そこまでの移動は空荷なので通常の余裕で引く。
            //   円弧が入る最大の角度は先に幾何だけで決め、候補は最大2つに絞る。
            // 2段なら1段目の終点まで、1段なら最終までで判定する
            const CarryPoint mid_axle = q.two_stage
                ? shift(q.mid, u0, -c.contact_forward_mm) : done;
            const double first_to = q.two_stage ? q.stage1_heading_deg : q.heading_deg;
            const double first_min = q.two_stage ? 0.0 : c.push_min_last_mm;
            double offs[2]; int noff = 0;
            for (int ki = 0; ki < 5; ki++) {
                const double off = catch_off * (1.0 - 0.2 * ki);
                if (std::fabs(off) < 0.5) continue;
                const CarryPoint h2 = shift(q.from, uvec(push_h0 + off),
                                            -c.contact_forward_mm);
                if (push_fits(h2, mid_axle, push_h0 + off, first_to,
                              c.push_radius_mm, first_min)) { offs[noff++] = off; break; }
            }
            offs[noff++] = 0.0;      // 最後は直進に戻す
            bool done_push = false;
            const CarryPoint push_save_at = b.at; const int push_saved = p.count;
            const char* why = nullptr;
            for (int ki = 0; ki < noff && !done_push; ki++) {
                const double off = offs[ki];
                const double ch = push_h0 + off;
                const CarryPoint cu = uvec(ch);
                const CarryPoint hold = shift(q.from, cu, -c.contact_forward_mm);
                p.count = push_saved; b.at = push_save_at; p.error = nullptr;
                // 掴む手前の点。コースの端や支柱に当たるときは、入らなくなるまで縮める。
                // （格子の外は上下 200mm しかないので、長い助走が取れない配置がある）
                // 助走の起点は「そこまで行ける」だけでは足りない。そこから掴む姿勢まで
                //   まっすぐ入れることまで確かめる。長い助走だと、相手ゲートのもう1本の
                //   支柱を突き抜けてしまうことがある（軸に沿って押す配置）。
                bool got_ready = false;
                for (double back = c.precontact_mm; back >= 0.0 && !got_ready;
                     back -= c.precontact_step_mm) {
                    const CarryPoint save_at = b.at; const int saved = p.count;
                    // 安価な判定で先に落とす（周回入口と同じ考え方）。
                    const CarryPoint rp = shift(hold, cu, -back);
                    b.skip_post = &q.from; b.catch_gate = q.gate;
                    // 助走の起点 rp は空荷で立つ場所なので通常の余裕で見る。
                    // 助走そのもの(rp→hold)と掴む姿勢だけ catch_margin_mm で見る。
                    bool pre_ok = b.point_ok(rp, ch);
                    if (pre_ok) {
                        MarginGuard g(b.margin_override, c.catch_margin_mm);
                        pre_ok = b.seg_ok(rp, hold);
                    }
                    if (!pre_ok) {
                        b.skip_post = nullptr; b.catch_gate = -1; p.error = nullptr; continue;
                    }
                    b.next_heading = ch;          // 掴む向き
                    bool ok = b.transit_via(rp);
                    b.next_heading = 1e9;
                    if (ok) {
                        MarginGuard g(b.margin_override, c.catch_margin_mm);
                        ok = b.add(hold, ch, CarryKind::CONTACT, q.gate);
                    }
                    b.skip_post = nullptr; b.catch_gate = -1;
                    if (ok) got_ready = true;
                    else { p.count = saved; b.at = save_at;
                           if (!why) why = p.error;
                           p.error = nullptr; }
                }
                if (!got_ready) {
                    if (!why) why = "cannot reach the catch approach";
                    continue;
                }
                // 【1段目】掴んだ向き ch から push_h0 へ。2段なら中間点まで。
                bool pushed = true;
                b.push_remain_after = q.two_stage ? carry_distance(mid_axle, done) : 0.0;
                if (off == 0.0) {   // 傾けなし = そのまま直進
                    if (!b.add(mid_axle, push_h0, CarryKind::PUSH, q.gate)) {
                        why = p.error; pushed = false;
                    }
                } else if (!b.push_curved(mid_axle, ch, push_h0, q.gate, first_min)) {
                    why = "push arc does not fit"; pushed = false;
                }
                b.push_remain_after = 0.0;
                if (!pushed) continue;
                // 【2段目】掴んだまま向きを変えて、最終位置へ押し込む。
                //   足の接触で止まるのはこちらだけ。
                if (q.two_stage) {
                    if (!b.push_curved(done, push_h0, q.heading_deg, q.gate,
                                       c.push_min_last_mm)) {
                        why = "second push arc does not fit"; continue;
                    }
                }
                done_push = true;
            }
            if (!done_push) {
                p.count = push_saved; b.at = push_save_at;
                p.error = why ? why : "cannot reach the catch approach";
                return false;
            }
        }

        // まっすぐ下がってアームを上げ、そのあと後退しながら逃げる。
        // +4mm は、アームを上げる判定が「下がった量 >= release_before_arm_mm」で、
        //   到着判定が「残り <= 3mm」なので、ちょうど同じ長さにすると
        //   アームが上がる前に区間が終わり、円弧の最初の数mmをアームを下げたまま
        //   走ってしまうため。下がれる量(20〜30mm)の中に収まる。
        if (!b.add(shift(done, uf, -(c.release_before_arm_mm + 4.0)), final_h,
                   CarryKind::RELEASE, q.gate, true)) return false;
        b.gates[q.gate] = {q.inner, q.outer};
        b.leaving_gate = q.gate;
        if (i == 0) { b.first_push_end = done; b.have_first_push_end = true; }
        // ここから離脱が終わるまで、相方の支柱（追従の遅れの範囲ごと）を避ける。
        //   掴んでいた支柱 q.inner を中心に、計算上の向きから escape_lag_deg
        //   手前までの扇形を障害物として扱う。
        b.keep_post_on = true;
        b.keep_pivot = q.inner;
        b.keep_axis_deg = carry_heading(q.inner, q.outer);
        b.keep_len = carry_distance(q.inner, q.outer);
        // この時点でアームは上がっている（前端が縮む）。
        b.arm_up = true;
        // 離脱の向きを決める「次の行き先」。1本目のあとは、次に掴むゲートではなく
        //   位置調整の縦線へ向かうので、そちらを向いて抜ける。
        CarryPoint nxt = s.circle_center;
        if (i == 0) {
            // 線は line_fix() と同じ規則で選ぶ（線へ寄ったあと2本目のゲートへ向かう
            //   所まで見積もって近いほう）。食い違うと、抜けた向きと逆へ大回りする。
            const CarryPoint lp = {c.line_fix_left_x_mm,  b.at.y};
            const CarryPoint rp = {c.line_fix_right_x_mm, b.at.y};
            const double cl = carry_distance(b.at, lp) +
                              carry_distance(lp, s.push[1].from);
            const double cr = carry_distance(b.at, rp) +
                              carry_distance(rp, s.push[1].from);
            nxt = cl <= cr ? lp : rp;
            // 当日に線を指定したなら、離脱もそちらを向く。
            if (c.line_fix_pin_ref == 0) nxt = lp;
            else if (c.line_fix_pin_ref == 1) nxt = rp;
        }
        bool escaped = false;
        bool pivot_escaped = false;   // その場旋回で抜けたか
        bool on_circle = false;   // 離脱で周回円の上に接線向きで降りられたか
        // 最後のゲートなら、離脱の円弧でそのまま周回円の上に接線向きで降りられないか
        //   先に試す。降りられれば、集めたゲートの外側を回らずにそのまま周回へ入れる。
        //   式に頼らず、半径と角を振って実際に引いてみる（当たりも escape_arc が見る）。
        //   relaxed は、掴んだ支柱に触れている分だけ余裕を緩める段。
        const auto try_on_circle = [&](bool relaxed) -> bool {
            if (i != 1 || !c.escape_onto_circle || s.circle_radius_mm <= 1.0)
                return false;
            const CarryPoint ctr = s.circle_center;
            const double rr = s.circle_radius_mm;
            MarginGuard eg(b.margin_override,
                           relaxed ? c.catch_margin_mm : b.margin_override);
            const bool sv_touch = b.escape_touch_ok;
            if (relaxed) b.escape_touch_ok = true;
            bool got = false;
            // 先に式で終端の姿勢を出し、周回円に乗って接線を向くものだけ escape_arc で
            //   当たりを見る（全部引くと6千通り以上になる）。半径は小さいほうまで見る。
            const CarryPoint base0 = b.at;
            const double from0 = q.heading_deg;
            for (double R = 5.0; R <= 125.1 && !got; R += 1.0)
                for (int sgn = 0; sgn < 2 && !got; sgn++)
                    for (double t = 5.0; t <= 170.1 && !got; t += 1.0) {
                        const double change = (sgn ? -1.0 : 1.0) * t;
                        const double sg = change > 0 ? 1.0 : -1.0;
                        const double h0r = from0 * PI / 180.0;
                        const double hr = (from0 + change) * PI / 180.0;
                        const CarryPoint pe = {
                            base0.x - R / sg * (std::cos(h0r) - std::cos(hr)),
                            base0.y - R / sg * (std::sin(hr) - std::sin(h0r))};
                        const double dr = carry_distance(pe, ctr) - rr;
                        if (std::fabs(dr) > c.escape_circle_tol_mm) continue;
                        const double phi = std::atan2(pe.y - ctr.y, pe.x - ctr.x);
                        const CarryPoint n = {std::cos(phi), std::sin(phi)};
                        const CarryPoint v = s.circle_increasing
                                           ? CarryPoint{-n.y, n.x} : CarryPoint{n.y, -n.x};
                        const double hw = std::atan2(v.x, v.y) * 180.0 / PI;
                        const double de = std::fabs(norm180(hw - (from0 + change)));
                        if (de > c.escape_circle_tol_deg) continue;
                        // ここまで来たものだけ、実際に引いて当たりを見る
                        const CarryPoint sa = b.at; const int sv = p.count;
                        if (!b.escape_arc(from0, change, R, q.gate)) {
                            p.count = sv; b.at = sa; p.error = nullptr; continue;
                        }
                        got = true;
                    }
            b.escape_touch_ok = sv_touch;
            return got;
        };
        if (try_on_circle(false)) { escaped = true; on_circle = true; }
        // 円弧で抜けるときの向きは、相方が遅れて残る側と反対に固定する。
        //   引きずられる支柱は、押しで回った向きに回り切らずに手前に残る。
        //   押しで左へ回ったなら相方は左後ろに残るので、右へ抜ける。
        //   ゲートの軸が初期からどちらへ何度回ったかで判定する（実機ではゲートの
        //   ずれを測れないので、押しの回り方だけで決める）。
        int fixed_sgn = 0;
        if (c.escape_fixed_side) {
            // 掴んだ支柱が最終位置で inner/outer のどちらになるかは配置による。
            //   近いほうを掴んだ支柱とみなして対応を取る。
            const bool inner_is_grabbed =
                carry_distance(q.from, q.inner) <= carry_distance(q.from, q.outer);
            const CarryPoint fin_a = inner_is_grabbed ? q.inner : q.outer;
            const CarryPoint fin_b = inner_is_grabbed ? q.outer : q.inner;
            const double rot = norm180(carry_heading(fin_a, fin_b) -
                                       carry_heading(q.from, q.other_from));
            if (std::fabs(rot) > 5.0) {
                // 押しで左へ回ったなら相方は左後ろに残る。そこから離れるには、後退の向きを
                //   右前へ向けたい。後退は機体の向きと逆なので、機体は左へ回す（押しと同じ向き）。
                fixed_sgn = rot > 0 ? 0 : 1;
            } else {
                // ほぼ回していない＝相方は真後ろ。次の行き先へ向きやすいほう。
                const double want = carry_heading(b.at, nxt);
                // ここも同じ。後退禁止なら抜けた向きそのままで次へ向かう。
                const double extra = c.transit_reverse_max_mm > 0.0 ? 180.0 : 0.0;
                double best = 1e18;
                for (int t2 = 0; t2 < 2; t2++) {
                    const double ch = (t2 ? -1 : 1) * c.escape_turn_deg;
                    const double sc = std::fabs(norm180(
                        norm180(q.heading_deg + ch + extra) - want));
                    if (sc < best) { best = sc; fixed_sgn = t2; }
                }
            }
        }
        // その場旋回で抜ける。後退しながら回る円弧は車軸が相方の支柱へ近づくが、
        //   その場で回れば近づかない。回り終わってから、相方のいない向きへ下がる。
        //   アームは直前の下がりで上げ終わっている（arm_up=true）。
        if (!escaped && c.escape_pivot_enabled) {
            // 離したばかりのゲートの脇に立っているので、そのゲートは
            // 既存の判定から外す（円弧の最後の手段と同じ扱い）。
            // 相方の支柱は keep_post_on の検査が別に見るので外れない。
            MarginGuard pg(b.margin_override, c.catch_margin_mm);
            b.escape_touch_ok = true;
            // 旋回角は「回ってから下がる（または進む）と、次の行き先 nxt へ向かう」角度を
            //   直接計算する。回す角は ±120度 までに絞る（大きく回すと、離したゲートの
            //   足を後端が払う）。前進でも後退でも行けるので、回る量の少ないほうを選ぶ。
            const double want_fwd  = carry_heading(b.at, nxt);
            // 後退が禁じられているなら「後退で向かう向き」は使えない。
            const double want_back0 = c.transit_reverse_max_mm > 0.0
                                    ? norm180(want_fwd + 180.0) : want_fwd;
            //   左右は「抜けた先が次の行き先に近いほう」を先に試す（相方に当たる側は
            //   keep_post の検査が落とす）。90度を先に試す。
            double sg = fixed_sgn ? -1.0 : 1.0;
            {
                // 左右は「抜けた向きから、そのまま前進で次の行き先へ向かえるか」で選ぶ。
                const auto turn_after = [&](double pa) {
                    const double h2 = norm180(q.heading_deg + pa);
                    const CarryPoint u2 = uvec(h2);
                    const CarryPoint e2 = {b.at.x - u2.x * c.escape_pivot_back_mm,
                                           b.at.y - u2.y * c.escape_pivot_back_mm};
                    // 抜けた所から nxt へ【前進】で向かうのに必要な回頭量
                    return std::fabs(norm180(carry_heading(e2, nxt) - h2));
                };
                if (turn_after(-sg * 90) < turn_after(sg * 90)) sg = -sg;
            }
            double PA[6] = {sg * 90, -sg * 90, sg * 60, -sg * 60, sg * 120, -sg * 120};
            int NPA = 6;
            // 90度を最優先する。基準は押し終わりの機体の向き（ゲートの軸は実機では
            //   分からないので、測れる自分の向きを使う）。きれいについてきていれば結果は
            //   ゲートの軸に直角になり、掴んだ支柱からも相方からも等しく離れる。
            //   抜けたあとに次の行き先へ向ける旋回は escape_pivot_aim が入れる。
            for (int pass0 = 0; pass0 < 2 && !escaped; pass0++)
                for (int k2 = 0; k2 < NPA && !escaped; k2++) {
                    const double nh = norm180(q.heading_deg + PA[k2]);
                    const CarryPoint sa = b.at; const int sv = p.count;
                    const bool okp = b.add(b.at, nh, CarryKind::RELEASE_PIVOT,
                                           q.gate, false, true);
                    // 下がる距離は、抜けた先でその場で回れるようになるまで伸ばす。
                    bool okb = false;
                    const CarryPoint sb = b.at; const int vb = p.count;
                    // 最後のゲートは、抜ける途中で周回円と交わる所で止める。そこが周回円の
                    //   上なので、あとは接線の向きへその場で回ればそのまま周回に入れる。
                    //   交点は2次方程式で出す。交点は前進側と後退側の2つあり、前進側を先に
                    //   試す。Dcirc>0 は後退、Dcirc<0 は前進（どちらも
                    //   shift(sb, uvec(nh), -Dcirc) が降りる点）。
                    double Dcirc = -1.0, Dcirc2 = -1.0;
                    if (okp && i == 1 && s.circle_radius_mm > 1.0) {
                        const CarryPoint fv = uvec(nh);
                        const double ex = sb.x - s.circle_center.x;
                        const double ey = sb.y - s.circle_center.y;
                        const double bq = -2.0 * (ex * fv.x + ey * fv.y);
                        const double cq = ex * ex + ey * ey -
                                          s.circle_radius_mm * s.circle_radius_mm;
                        const double dq = bq * bq - 4.0 * cq;
                        if (dq >= 0.0) {
                            const double r1 = (-bq - std::sqrt(dq)) / 2.0;
                            const double r2 = (-bq + std::sqrt(dq)) / 2.0;
                            const double lo = r1 < r2 ? r1 : r2, hi = r1 < r2 ? r2 : r1;
                            // 前進側（負の根）を第1候補、後退側を第2候補にする
                            const double mx = c.escape_pivot_back_max_mm;
                            if (lo < -1.0 && -lo <= mx) Dcirc  = lo;      // 前進
                            if (hi >  1.0 &&  hi <= mx) Dcirc2 = hi;      // 後退
                            if (Dcirc < -1e17) Dcirc = -1.0;
                            if (Dcirc > -0.5 && Dcirc < 1.0) Dcirc = -1.0;
                            if (Dcirc <= -1.0 + 1e-9 && Dcirc > -1.0 - 1e-9) Dcirc = -1.0;
                        }
                    }
                    bool landed = false;
                    const double Dtry[2] = {Dcirc, Dcirc2};
                    for (int ci = 0; ci < 2 && !landed; ci++) {
                    const double Dc = Dtry[ci];
                    if (std::fabs(Dc) > 1.0) {
                        const bool rev = Dc > 0.0;        // 正なら後退、負なら前進
                        p.count = vb; b.at = sb; p.error = nullptr;
                        if (b.add(shift(sb, uvec(nh), -Dc), nh,
                                  CarryKind::RELEASE, q.gate, rev, true)) {
                            okb = true;
                            // 周回円の上に乗った。その場で接線の向きへ回れば
                            //   そのまま周回を始められる。
                            const double phi = std::atan2(b.at.y - s.circle_center.y,
                                                          b.at.x - s.circle_center.x);
                            const CarryPoint nv = {std::cos(phi), std::sin(phi)};
                            const CarryPoint tv = s.circle_increasing
                                                ? CarryPoint{-nv.y, nv.x}
                                                : CarryPoint{nv.y, -nv.x};
                            const double hw = std::atan2(tv.x, tv.y) * 180.0 / PI;
                            const CarryPoint s3 = b.at; const int v3 = p.count;
                            if (std::fabs(norm180(hw - nh)) < 3.0) landed = true;
                            else if (b.add(b.at, hw, CarryKind::RELEASE_PIVOT,
                                           q.gate, false, true)) landed = true;
                            else { p.count = v3; b.at = s3; p.error = nullptr; }
                        } else { p.count = vb; b.at = sb; p.error = nullptr; }
                    }
                    }
                    if (landed) { escaped = true; on_circle = true; pivot_escaped = true;
                                  landed_on_circle = true; }
                    // 抜けられる最初の距離で確定する（回れるまで伸ばすと経路が伸びる）。
                    // 抜ける移動は前進でもよい。向きを180度変えて前進すれば、同じ所へ同じ
                    //   道筋で出られ、抜けたあとの向きが次の行き先に近くなる。前進を先に試す。
                    double body_h = nh;     // 抜け終わったときの機体の向き
                    double usedD = 0.0;
                    for (double D = c.escape_pivot_back_mm;
                         okp && !okb && D <= c.escape_pivot_back_max_mm + 0.1;
                         D += c.escape_pivot_back_step_mm) {
                        p.count = vb; b.at = sb; p.error = nullptr;
                        if (!b.add(shift(sb, uvec(nh), -D), nh,
                                   CarryKind::RELEASE, q.gate, true, true)) continue;
                        okb = true; usedD = D;
                    }
                    // 前進で抜けられるなら前進にする（抜ける向きは後退で決めたものを
                    //   変えない。自由にすると、コースの内側へ抜ける経路が選ばれてしまう）。
                    //   周回円の上に接線向きで降りた離脱では入れ替えない（接線の向きが壊れる）。
                    if (okb && !landed) {
                        const double mh = norm180(nh + 180.0);
                        const CarryPoint s3 = b.at; const int v3 = p.count;
                        p.count = sv; b.at = sa; p.error = nullptr;
                        if (b.add(b.at, mh, CarryKind::RELEASE_PIVOT, q.gate, false, true) &&
                            b.add(shift(sb, uvec(nh), -usedD), mh,
                                  CarryKind::RELEASE, q.gate, false, true)) {
                            body_h = mh;      // 前進で抜けられた
                        } else {              // 駄目なら後退のまま
                            p.count = v3; b.at = s3; p.error = nullptr;
                        }
                    }
                    if (!okb) { p.count = vb; b.at = sb; p.error = nullptr; }
                    // 次に向きたい向き。後退が禁じられていれば前進向きしかない。
                    const double aim_h =
                        std::fabs(norm180(want_fwd - body_h)) <=
                        std::fabs(norm180(want_back0 - body_h)) ? want_fwd : want_back0;
                    // 抜けた先で次の行き先へ向けておく（消すと、このあとの「向き直れる所まで
                    //   下がる」で経路が組めなくなる）。狙う向きは、下がる距離を決めたのと
                    //   同じ aim_h（回る量の少ないほう）。
                    const double want_back = aim_h;
                    // 周回円の上に乗ったなら、次の行き先へ向ける必要はない（向けると旋回が2回続く）。
                    if (okb && !landed && c.escape_pivot_aim &&
                        std::fabs(norm180(want_back - body_h)) > 3.0) {
                        const CarryPoint s2 = b.at; const int v2 = p.count;
                        if (!b.add(b.at, want_back, CarryKind::RELEASE_PIVOT,
                                   q.gate, false, true)) {
                            p.count = v2; b.at = s2; p.error = nullptr;
                        }
                    }
                    if (okb) { escaped = true; pivot_escaped = true; }
                    else { p.count = sv; b.at = sa; p.error = nullptr; }
                }
            b.escape_touch_ok = false;
        }
        if (!escaped) {
            // 大きい円弧はそのあとの旋回が楽になるが、後ろへの移動量も大きい。
            // 引きずられた支柱は機体の 60mm 後ろにいるので、入らなければ
            // 「小半径・大角度」（後ろへ少なく、横へ逃げる）に落としていく。
            //   後退量 = R*sin(t)、横への逃げ = R*(1-cos(t))
            const int NESC = 6;
            const double ER[NESC] = {c.escape_big_radius_mm,
                                     (c.escape_big_radius_mm + c.escape_radius_mm) / 2,
                                     c.escape_radius_mm, 40, 25, 18};
            const double ET[NESC] = {c.escape_big_turn_deg,
                                     (c.escape_big_turn_deg + c.escape_turn_deg) / 2,
                                     c.escape_turn_deg, 85, 110, 130};
            // 向きを外側の回しにする。固定版は「選んだ側で一巡 → 反対側で一巡」。
            //   escape_fixed_side=false のときは、内側で両方を試す順序になる。
            const int NSIDE = 2;
            for (int si = 0; si < NSIDE && !escaped; si++)
              for (int opt = 0; opt < NESC && !escaped; opt++) {
                {
                    const int sgn = c.escape_fixed_side
                                  ? (si == 0 ? fixed_sgn : 1 - fixed_sgn)
                                  : si;
                    const CarryPoint sa = b.at; const int sv = p.count;
                    const double change = (sgn ? -1 : 1) * ET[opt];
                    if (!b.escape_arc(q.heading_deg, change, ER[opt], q.gate)) {
                        p.count = sv; b.at = sa; p.error = nullptr; continue;
                    }
                    // その場で縦横のどれかへ向き直れるか
                    const double eh0 = p.steps[p.count - 1].heading_deg;
                    static const double dh4[4] = {90.0, -90.0, 0.0, 180.0};
                    bool any = false;
                    for (int d = 0; d < 4 && !any; d++)
                        any = b.pivot_ok_to(b.at, eh0, dh4[d], b.pivot_need()) ||
                              b.pivot_ok_to(b.at, eh0, norm180(dh4[d] + 180.0),
                                            b.pivot_need());
                    if (any) { escaped = true; break; }
                    p.count = sv; b.at = sa; p.error = nullptr;
                }
              }
            // 既存の離脱がここまで駄目なら、緩めた余裕で
            //   「周回円の上に降りる」離脱をもう一度試す。緩さは下の段と同じ。
            if (!escaped && try_on_circle(true)) { escaped = true; on_circle = true; }
            if (!escaped) {
                // どの円弧も「引きずられた支柱に触れない」を満たせないときは、そのゲートを
                //   障害物から外して、小さい円弧に落とす（押してから離れるまでは触れている）。
                MarginGuard eg(b.margin_override, c.catch_margin_mm);
                b.escape_touch_ok = true;
                // 左右どちらへ逃げるかは、「そのあとの後退が次の行き先へ
                //   向く」ほうを選ぶ。逆を選ぶと、回れる所まで下がってから
                //   また戻る往復になる。
                int best_sgn = -1; double best_sc = 1e18;
                for (int sgn = 0; sgn < 2; sgn++) {
                    const CarryPoint sa = b.at; const int sv = p.count;
                    const double change = (sgn ? -1 : 1) * c.escape_turn_deg;
                    if (b.escape_arc(q.heading_deg, change, c.escape_radius_mm, q.gate)) {
                        const double eh1 = p.steps[p.count - 1].heading_deg;
                        const double want = carry_heading(b.at, nxt);
                        const double sc =
                            std::fabs(norm180(norm180(eh1 + 180.0) - want));
                        if (sc < best_sc) { best_sc = sc; best_sgn = sgn; }
                    }
                    p.count = sv; b.at = sa; p.error = nullptr;
                }
                if (best_sgn >= 0) {
                    const double change = (best_sgn ? -1 : 1) * c.escape_turn_deg;
                    escaped = b.escape_arc(q.heading_deg, change,
                                           c.escape_radius_mm, q.gate);
                }
                b.escape_touch_ok = false;
            }
        }
        if (!escaped) { p.error = "no room to back away from the gate"; return false; }
        // 抜けた所がゲートの密集した袋小路のこともあるが、常に下がるのは無駄なので、
        //   次の段（補正線・周回入口）が通らなかったときだけ retreat() を伸ばしてやり直す。
        b.escape_gate = q.gate;
        // 周回円の上に降りたとき・その場旋回で抜けたときは、ここから下の
        //   「向き直りの円弧」と「旋回できるまでの後退」を飛ばす（姿勢を崩すため）。
        // それ以外は、下がりながら次の行き先へ後退で向かえる向きへ円弧で回る。
        if (!on_circle && !pivot_escaped) {
            const double eh0 = p.steps[p.count - 1].heading_deg;
            const double want = norm180(carry_heading(b.at, nxt) + 180.0);
            double need_turn = norm180(want - eh0);
            if (need_turn >  90.0) need_turn =  90.0;
            if (need_turn < -90.0) need_turn = -90.0;
            bool turned = false;
            for (double amt = c.escape_back_mm; amt >= 50.0 && !turned; amt -= 50.0) {
                for (int kk = 0; kk < 3 && !turned; kk++) {
                    const double ch = need_turn * (1.0 - 0.33 * kk);
                    if (std::fabs(ch) < 5.0) break;
                    const double rad = amt / (std::fabs(ch) * PI / 180.0);
                    const CarryPoint sa = b.at; const int sv = p.count;
                    MarginGuard rg(b.margin_override, c.catch_margin_mm);
                    if (b.escape_arc(eh0, ch, rad, q.gate)) turned = true;
                    else { p.count = sv; b.at = sa; p.error = nullptr; }
                }
            }
        }
        // 同じく、周回円の上・その場旋回のときは飛ばす。
        if (!on_circle && !pivot_escaped) {
            const double eh = p.steps[p.count - 1].heading_deg;
            const CarryPoint eu = uvec(eh);
            for (double back = 0.0; back <= c.escape_back_mm + 0.1;
                 back += c.escape_back_step_mm) {
                // 360度自由に回れることまでは要らない。動き出せればよいので、
                //   縦横4方向のどれかへ向き直れる（前進でも後退でも）だけで止める。
                //   自由に回れるまで下がると、離脱が平均 465mm まで伸びた。
                {
                    const CarryPoint qq = shift(b.at, eu, -back);
                    static const double dh4[4] = {90.0, -90.0, 0.0, 180.0};
                    bool any = false;
                    for (int d = 0; d < 4 && !any; d++)
                        any = b.pivot_ok_to(qq, eh, dh4[d], b.pivot_need()) ||
                              b.pivot_ok_to(qq, eh, norm180(dh4[d] + 180.0),
                                            b.pivot_need());
                    if (!any) continue;
                }
                if (back > 0.0) b.retreat(back);
                break;
            }
        }
    }

    // 円へ入る点を選ぶ。どの角度でも支柱からの余裕は確保済みなので、
    // 近くて回頭が小さく、抜ける接線も空いている所を採る。
    // 候補を1つだけ選ぶと、そこへ行く道が支柱で塞がっている配置で詰む。
    //   安い順に並べて、実際に行けた最初の点を使う。
    const CarryPoint cc = s.circle_center; const double rr = s.circle_radius_mm;
    struct Cand { double cost; CarryPoint e; double h; };
    static Cand cand[73];   // 72点＋降りた所
    int ncand = 0;
    for (int k = 0; k < 72; k++) {
        const double phi = k * 2 * PI / 72;
        const CarryPoint e = {cc.x + rr * std::cos(phi), cc.y + rr * std::sin(phi)};
        const CarryPoint n = {std::cos(phi), std::sin(phi)};
        const CarryPoint v = s.circle_increasing ? CarryPoint{-n.y, n.x} : CarryPoint{n.y, -n.x};
        const double h = std::atan2(v.x, v.y) * 180.0 / PI;
        const CarryPoint out = shift(e, v, c.circle_exit_mm);
        if (out.x < c.min_x || out.x > c.max_x || out.y < c.min_y || out.y > c.max_y) continue;
        if (post_dist(b.gates, out, -1, nullptr) < c.body_half_width_mm + c.post_radius_mm) continue;
        // 入口は開口の中なのでそこでは回れない。接線方向に手前から
        //   走り込む前提で、その助走点までの距離で比べる。
        //   入口そのものまでの距離で選ぶと、助走が機体と反対側に伸びる
        //   入口を選んでしまう。
        const CarryPoint up0 = shift(e, v, -c.circle_runup_mm);
        const double cost = carry_distance(b.at, up0) + c.circle_runup_mm +
                            2.0 * std::fabs(norm180(h - p.steps[p.count - 1].heading_deg));
        cand[ncand++] = {cost, e, h};
    }
    // 離脱で円の上に接線向きで降りていれば、降りた所そのものを最優先の入口にする
    //   （72点の刻みに選び直すと、降りた所から少し動いてしまう）。
    if (landed_on_circle && p.count > 0) {
        const double dr = carry_distance(b.at, cc) - rr;
        const double h_now = p.steps[p.count - 1].heading_deg;
        if (std::fabs(dr) < 1.0) {
            for (int k = ncand; k > 0; k--) cand[k] = cand[k - 1];
            cand[0] = {-1.0, b.at, h_now};
            ncand++;
        }
    }
    if (ncand == 0) { p.error = "no clear tangent out of the circle"; return false; }
    for (int i = 1; i < ncand; i++) {       // 挿入ソート（72件なのでこれで足りる）
        const Cand t = cand[i]; int j = i - 1;
        while (j >= 0 && cand[j].cost > t.cost) { cand[j + 1] = cand[j]; j--; }
        cand[j + 1] = t;
    }
    CarryPoint ebest{}; double hbest = 0; bool entered = false;
    // 円に入る所は集めた3つのゲートのそばを通るので、円の余裕（circle_margin_mm）で見る。
    //   狭い余裕を使うのは円のそばだけ。円へ向かう長い移動は空荷の余裕で探し、
    //   どの候補でも組めなかったときだけ2周目で緩める（全候補を試してから決める）。
    for (int pass = 0; pass < 2 && !entered; pass++) {
    const bool narrow_pass = (pass == 1);
    // そのまま円へ入れるならそれが一番短い。入れないときだけ、
    //   密集地から少しずつ下がってやり直す。
    for (double bk = 0.0; bk <= c.escape_back_mm + 0.1 && !entered;
         bk += c.escape_back_step_mm) {
        const CarryPoint bsa = b.at; const int bsv = p.count;
        {   // 下がるのは密集地の中なので、ここは円の余裕で見る。
            MarginGuard g(b.margin_override, c.circle_margin_mm);
            if (!b.retreat(bk)) { p.count = bsv; b.at = bsa; p.error = nullptr; continue; }
        }
        // 候補1つを実際に引いてみる。成否だけ返し、
        //   足した段はそのまま残す（呼ぶ側が採るか戻すかを決める）。
        const auto try_one = [&](int i) -> bool {
            const CarryPoint tv = uvec(cand[i].h);
            bool got_in = false;
            // 接線方向に助走してから入る。向き直りは助走点（開けた所）で済む。
            for (double ru = c.circle_runup_mm; ru >= -0.1 && !got_in;
                 ru -= c.circle_runup_step_mm) {
                const CarryPoint sa2 = b.at; const int sv2 = p.count;
                const CarryPoint up = shift(cand[i].e, tv, -ru);
                // 安価な判定で先に落とす。経路探索は高くつくので、
                //   「そこに機体が置けるか」「助走をまっすぐ走れるか」を
                //   先に見る。これで 974 回あった探索が大幅に減る。
                {   // 助走点と助走そのものは円のすぐそばなので、円の余裕で見る。
                    MarginGuard g(b.margin_override, c.circle_margin_mm);
                    if (!b.point_ok(up, cand[i].h)) { p.error = nullptr; continue; }
                    if (ru > 0.01 && !b.seg_ok(up, cand[i].e)) { p.error = nullptr; continue; }
                }
                b.next_heading = cand[i].h;   // 接線に乗る向き
                // 円へ向かう移動は、1周目は空荷の余裕で探す。どの候補でも
                //   組めなかったときだけ、2周目で円の余裕まで緩める。
                bool okk;
                if (narrow_pass) {
                    MarginGuard g(b.margin_override, c.circle_margin_mm);
                    okk = b.transit_via(up);
                } else {
                    okk = b.transit_via(up);
                }
                b.next_heading = 1e9;
                MarginGuard g(b.margin_override, c.circle_margin_mm);
                if (okk && ru > 0.01) okk = b.add(cand[i].e, cand[i].h,
                                                  CarryKind::TRANSIT);
                if (okk) {
                    const CarryPoint s2 = b.at; const int c2 = p.count;
                    const bool t2 = b.add(b.at, cand[i].h, CarryKind::TRANSIT);
                    p.count = c2; b.at = s2;
                    if (t2) { got_in = true; p.error = nullptr; break; }
                }
                p.count = sv2; b.at = sa2; p.error = nullptr;
            }
            return got_in;
        };
        // 最初に通った候補で確定しない（候補の費用は集めたゲートを無視した直線距離なので、
        //   塞がれていて大きく回り込む点が先に決まることがある）。最初に通った経路が長い
        //   ときだけ、費用がそれ未満の候補も引いてみて、一番短いものを採る。費用は昇順なので
        //   打ち切れる。
        int best_i = -1; double best_len = 1e18;
        for (int i = 0; i < ncand; i++) {
            if (best_i >= 0 && (!c.circle_entry_shortest ||
                                best_len <= c.circle_entry_search_mm ||
                                cand[i].cost >= best_len)) break;
            const CarryPoint save_at = b.at; const int saved = p.count;
            if (try_one(i)) {
                double len = 0; CarryPoint q = save_at;
                for (int k = saved; k < p.count; k++) {
                    len += carry_distance(q, p.steps[k].target);
                    q = p.steps[k].target;
                }
                if (len < best_len) { best_len = len; best_i = i; }
            }
            p.count = saved; b.at = save_at; p.error = nullptr;
        }
        if (best_i >= 0) {
            const CarryPoint save_at = b.at; const int saved = p.count;
            if (try_one(best_i)) {
                ebest = cand[best_i].e; hbest = cand[best_i].h; entered = true;
            } else { p.count = saved; b.at = save_at; p.error = nullptr; }
        }
        if (!entered) { p.count = bsv; b.at = bsa; p.error = nullptr; }
    }
    }
    if (!entered) { p.error = "cannot reach the circle entry"; return false; }
    if (p.count + 2 > CARRY_MAX_STEPS) { p.error = "auto plan circle capacity"; return false; }
    p.circle_center = cc; p.circle_radius_mm = rr;
    p.circle_entry = ebest; p.circle_entry_heading_deg = hbest;
    p.circle_increasing = s.circle_increasing;
    p.steps[p.count++] = {ebest, hbest, CarryKind::CIRCLE_APPROACH, -1, false, true};
    p.steps[p.count++] = {ebest, hbest, CarryKind::CIRCLE_RUN, -1, false, true};
    return true;
}

/* ソルバの最良解で経路が組めないことがある（ソルバは押す帯が足に当たらないかしか
   見ておらず、押し終わった機体が出られるかまでは見ていない）。そういう解は捨てて、
   次に安い解を試す。 */
static bool g_pinwheel_used = false;
static bool g_assembly_linked_only = false;
bool carry_plan_assembly_linked_only(void) { return g_assembly_linked_only; }
bool carry_plan_used_pinwheel(void) { return g_pinwheel_used; }
static double g_transit_margin_mm = 0.0;
double carry_plan_transit_margin_mm(void) { return g_transit_margin_mm; }
// 選ばれた風車型の形。当日に CFG_CARRY_PIN_* で上書きするとき、
//   「今はどれが選ばれているか」を知るための窓。-1 は風車型ではない。
static int g_pw_anvil = -1, g_pw_first = -1, g_pw_inner = -1, g_pw_shape = -1;
int carry_plan_pinwheel_shape(void) { return g_pw_shape; }
int carry_plan_grab_post(int k)  { return (k == 0 || k == 1) ? g_grab[k] : -1; }
int carry_plan_grab_side(int k)  { return (k == 0 || k == 1) ? g_side[k] : -1; }
int carry_plan_line_fix_ref(void)  { return g_fix_ref; }
int carry_plan_line_fix_mark(void) { return g_fix_mark; }
bool carry_plan_line_fix_down(void) { return g_fix_down; }
int carry_plan_pinwheel_anvil(void) { return g_pw_anvil; }
int carry_plan_pinwheel_first(void) { return g_pw_first; }
int carry_plan_pinwheel_inner(void) { return g_pw_inner; }
// 段ごとの失敗理由（0=風車型 1=全部の組が接触 2=繋がっていればよい）
static const char* g_rung_err[3];

/* 1段目（風車型）を、指定の余裕で一通り試す。仕様は carry_pinwheel.h。
   順に、
     ① 開き角120度固定の12通り（押す距離の小さい順）
     ② それが全部駄目なら、開き角を振った12通り（周回円の小さい順）
   をそれぞれ、運びの円弧の表「先頭の n0 本」→「全部」の順で試す。
   cc は呼ぶ側の static を借りる（CarryConfig は大きく、main タスクのスタックに積めない）。 */
/* 経路の走行距離[mm]。周回そのものは数えない（入口までで比べる）。 */
static double plan_length_mm(const CarryPlan& p, CarryPoint entry)
{
    CarryPoint prev = entry; double L = 0.0;
    for (int i = 0; i < p.count; i++) {
        const CarryKind k = p.steps[i].kind;
        if (k == CarryKind::CIRCLE_RUN || k == CarryKind::CIRCLE_APPROACH) {
            prev = p.steps[i].target; continue;
        }
        L += carry_distance(prev, p.steps[i].target);
        prev = p.steps[i].target;
    }
    return L;
}

static bool try_pinwheel_rung(const CarryConfig& c, CarryPoint entry,
                              CarryLayoutSolution& s, CarryPlan& p,
                              CarryConfig& cc, double margin,
                              const char** first_err,
                              double* out_len = nullptr, bool search_all = false,
                              int pick_var = -1, int pick_tbl = -1, int pick_i = -1,
                              double* out_rr = nullptr)
{
    static CarryPinwheelCand pw[CARRY_PINWHEEL_MAX];
    const bool two_tbl = c.carry_radius_n0 < c.carry_radius_n ||
                         c.carry_bend_n0 < c.carry_bend_n;
    // 比べる順は ③周回円の半径 → ④経路長（半径が同じときだけ長さで比べる）。
    double best_len = 1e18, best_rr = 1e18;
    int b_var = -1, b_tbl = -1, b_i = -1;
    for (int var = 0; var < 2; var++) {
        if (pick_var >= 0 && var != pick_var) continue;
        if (c.pinwheel_pin_shape >= 0 && var != c.pinwheel_pin_shape) continue;
        // 角度可変は120°固定が1つも組めないときだけ使う（周回円が大きくなるため）
        if (var == 1 && pick_var < 0 && c.pinwheel_pin_shape < 0 && b_var == 0) break;
        const int npw = var ? carry_pinwheel_var_candidates(c, pw)
                            : carry_pinwheel_candidates(c, pw);
        for (int tbl = 0; tbl < (two_tbl ? 2 : 1); tbl++) {
            if (pick_tbl >= 0 && tbl != pick_tbl) continue;
            cc = c;
            cc.transit_margin_mm = margin;
            if (tbl == 0 && two_tbl) {
                cc.carry_radius_n = c.carry_radius_n0;
                cc.carry_bend_n = c.carry_bend_n0;
            }
            for (int i = 0; i < npw; i++) {
                if (!pw[i].ok) continue;
                if (pick_i >= 0 && i != pick_i) continue;
                // 当日の上書き。指定に合わない形は見ない。
                if (c.pinwheel_pin_anvil >= 0 &&
                    pw[i].anvil != c.pinwheel_pin_anvil) continue;
                if (c.pinwheel_pin_first >= 0 &&
                    pw[i].move[0] != c.pinwheel_pin_first) continue;
                if (c.pinwheel_pin_inner >= 0 &&
                    pw[i].anvil_inner != c.pinwheel_pin_inner) continue;
                carry_pinwheel_solution(cc, pw[i], s);
                const bool okb = build_from_solution(cc, entry, s, p);
                if (okb) {
                    const double len = plan_length_mm(p, entry);
                    const double rr = pw[i].circle_radius_mm;
                    if (rr < best_rr - 0.5 ||
                        (rr < best_rr + 0.5 && len < best_len)) {
                        best_len = len; best_rr = rr;
                        b_var = var; b_tbl = tbl; b_i = i;
                    }
                    if (!search_all) goto done;
                    // 押す距離は経路長の下限。これを超える候補はもう勝てない。
                    //   候補は押す距離の小さい順なので、ここで打ち切れる。
                    if (i + 1 < npw &&
                        pw[i + 1].push_mm[0] + pw[i + 1].push_mm[1] >= best_len) break;
                    continue;
                }
                if (!*first_err) *first_err = p.error;
            }
        }
    }
done:
    if (b_var < 0) return false;
    // 一番短かったものをもう一度引いて p を確定させる（決定的なので同じ結果）。
    // 最初の成功で止めたときは p がそのまま答えなので、引き直さない。
    if (search_all) {
        try_pinwheel_rung(c, entry, s, p, cc, margin, first_err,
                          nullptr, false, b_var, b_tbl, b_i);
    }
    g_pinwheel_used = true;
    g_pw_shape = b_var;
    g_pw_anvil = pw[b_i].anvil;
    g_pw_first = pw[b_i].move[0];
    g_pw_inner = pw[b_i].anvil_inner;
    g_transit_margin_mm = margin;
    if (out_len) *out_len = best_len;
    if (out_rr) *out_rr = best_rr;
    return true;
}

bool carry_build_auto_plan(const CarryConfig& c, CarryPoint entry, CarryPlan& p)
{
    // static。main タスクのスタックは 4KB しかなく、解と候補表で 3KB 近く食う。
    static CarryLayoutSolution s;
    g_pinwheel_used = false;
    // 失敗の理由は段ごとに持つ（最後に落ちた段の理由が本当の原因）。
    const char** rung_err = g_rung_err;
    rung_err[0] = rung_err[1] = rung_err[2] = nullptr;
    const char** first_err = &rung_err[0];
    // 1段目: 風車型（carry_pinwheel.h の仕様）。どれも組めなければ、下の
    //   置き方の探索（形も探す）へ落ちる。
    // CarryConfig は大きく、main タスクのスタックに積めないので static にする（下の段と共用）。
    static CarryConfig cc;
    if (c.pinwheel_enabled) {
        double len0 = 1e18;
        if (try_pinwheel_rung(c, entry, s, p, cc, c.transit_margin_mm,
                              first_err, &len0, false)) {
            // 最初に通った経路が長すぎるときだけ探し直す。
            //   候補は押す距離の小さい順だが、安い候補が落ちて高い候補が
            //   通ると、極端に遠回りな解で確定してしまう。
            if (c.pinwheel_best_route && len0 > c.pinwheel_long_route_mm) {
                // 基準の順に比べる。③周回円が小さいほうが先、同じなら④経路長。
                //   余裕を緩めた解は、周回円が悪くならず、かつ明確に短いときだけ。
                double best = len0, brr = 1e18, bmargin = c.transit_margin_mm;
                bool ball = false;
                double l2 = 1e18, r2 = 1e18;
                if (try_pinwheel_rung(c, entry, s, p, cc, c.transit_margin_mm,
                                      first_err, &l2, true, -1, -1, -1, &r2)) {
                    best = l2; brr = r2; ball = true;
                }
                // 正規の余裕での総当たりで「長すぎる」を脱したなら、余裕を緩める段は
                //   もう回さない（緩和は長い経路の救済用で、計算時間の大半を占める）。
                const bool relax_needed = !ball || best > c.pinwheel_long_route_mm;
                for (int mg = 0; relax_needed && mg < c.pinwheel_relax_n; mg++) {
                    const double m2 = c.pinwheel_relax_mm[mg];
                    if (m2 >= c.transit_margin_mm - 0.001) continue;
                    double l3 = 1e18, r3 = 1e18;
                    if (try_pinwheel_rung(c, entry, s, p, cc, m2, first_err,
                                          &l3, true, -1, -1, -1, &r3) &&
                        r3 < brr + 0.5 &&
                        l3 < best - c.pinwheel_relax_gain_mm) {
                        best = l3; brr = r3; bmargin = m2; ball = true;
                    }
                }
                // 勝った設定でもう一度引いて p を確定させる。
                double dummy = 0;
                try_pinwheel_rung(c, entry, s, p, cc, bmargin, first_err,
                                  &dummy, ball);
            }
            return true;
        }
    }
    // 2段目と3段目。どちらも形も探す置き方の探索だが、集め方の基準①の厳しさが違う。
    //     2段目 … 3つの組が全部接触していること
    //     3段目 … 3つが繋がっていればよい（周回円が大きくなりやすいので最後）
    // アームが相手の支柱を払う置き方はまず避け、どうしても避けられない配置だけ
    //   掠る量を段階的に許す。
    const int nap = (c.assembly_check_enabled && c.assembly_require_all_pairs) ? 2 : 1;
    for (int ap = 0; ap < nap; ap++) {
    cc = c;
    cc.assembly_require_all_pairs = (ap == 0);
    g_assembly_linked_only = (ap == 1);
    first_err = &rung_err[1 + ap];
    const double relax[] = {c.push_post_margin_mm, 0.0, -5.0, -15.0, -1e9};
    // 緩める段（外から順に）:
    //   押しでゲートが回る角度（45度から）→ 空荷で足から残す余裕（広いほうから）
    //   → アームの緩和 → 掴みに行く間の余裕 → 助走の上限。
    //   助走は押しごとに入れた最初の長さを採るので、経路全体が組めなかったときに
    //   上限ごとやり直す。余裕の最後の段だけ、内側の段を全部回す（計算量を抑えるため）。
    const int nmp = cc.wide_rotation_enabled ? 3 : 1;
    for (int mp = 0; mp < nmp; mp++) {
    const bool last_mp = (mp == nmp - 1);
    cc.max_push_rotation_deg = mp == 0 ? c.max_push_rotation_deg
                                       : cc.wide_rotation_deg[mp - 1];
    if (mp > 0 && cc.max_push_rotation_deg <= c.max_push_rotation_deg) continue;
    const int nmg = cc.wide_transit_enabled ? 5 : 1;
    for (int mg = 0; mg < nmg; mg++) {
        // 回転角の段ごとに、余裕の最後の段では次善解を全部試す。
    const bool last_mg = (mg == nmg - 1);
    cc.transit_margin_mm = last_mg ? c.transit_margin_mm : cc.wide_transit_mm[mg];
    if (!last_mg && cc.transit_margin_mm <= c.transit_margin_mm) continue;
    g_transit_margin_mm = cc.transit_margin_mm;
    for (int r = 0; r < (last_mg ? 5 : 1); r++) {
        cc.push_post_margin_mm = relax[r];
        for (int cm = 0; cm < (last_mg ? 2 : 1); cm++) {
            cc.catch_margin_mm = cm ? 0.0 : c.catch_margin_mm;
            if (cm && c.catch_margin_mm <= 0.001) break;
            for (int pre = 0; pre < (last_mg ? 2 : 1); pre++) {
                cc.precontact_mm = pre ? c.precontact_max_mm : c.precontact_mm;
                if (pre && cc.precontact_mm <= c.precontact_mm + 0.001) break;
                // 広い余裕の段は「通れば儲けもの」なので次善解を少しだけ試す。
                //   最後の段（既定の余裕）だけ layout_attempts 回試す。
                const int budget = last_mg ? cc.layout_attempts
                                           : cc.wide_transit_attempts;
                double floor_cost = -1e18;
                for (int k = 0; k < budget; k++) {
                    if (!carry_solve_layout_above(cc, entry, floor_cost, s)) {
                        if (k == 0 && last_mp && last_mg && r == 0 && cm == 0 && pre == 0) {
                            p.count = 0; p.error = s.error; return false;
                        }
                        break;
                    }
                    floor_cost = s.total_travel_mm;
                    // 2段目も集め方の基準①②でふるう（3つが接触しない形や、通る部分が
                    //   他ゲートの足で埋まる形を通さない）。
                    if (cc.assembly_check_enabled &&
                        !carry_assembly_ok(cc, s.placed, nullptr, nullptr)) {
                        if (!*first_err) *first_err = "集め方の基準を満たさない";
                        continue;
                    }
                    if (build_from_solution(cc, entry, s, p)) {
                        return true;
                    }
                    if (!*first_err) *first_err = p.error;
                }
            }
        }
    }
    }
    }
    }
    g_assembly_linked_only = false;
    // 最後の手段。1段目を、運びの余裕を緩めてもう一度試す（18.5mm まで段階的に）。
    //   2段目3段目より後ろに置く。前に置くと、50mm で2段目の経路がある配置まで
    //   「周回円は小さいが余裕の少ない1段目」に化けてしまう。運ぶ途中でゲートを
    //   小突くと基準①（3つが接していること）が壊れるので、余裕のほうを重く見る。
    if (c.pinwheel_enabled)
        for (int mg = 0; mg < c.pinwheel_relax_n; mg++) {
            const double margin = c.pinwheel_relax_mm[mg];
            if (margin >= c.transit_margin_mm - 0.001) continue;
            if (try_pinwheel_rung(c, entry, s, p, cc, margin, &rung_err[0]))
                return true;
        }
    g_transit_margin_mm = 0.0;
    g_pw_anvil = -1; g_pw_first = -1; g_pw_inner = -1; g_pw_shape = -1;
    g_grab[0] = g_grab[1] = g_side[0] = g_side[1] = -1;
    g_fix_ref = g_fix_mark = -1; g_fix_down = false;
    p.count = 0;
    // 一番ゆるい段（＝最後に走った段）の理由を採る。そこで落ちたのが
    // 本当の原因で、上の段の理由は「もっと厳しい条件だから落ちた」だけ。
    p.error = "no layout plan";
    for (int i = 0; i < 3; i++) if (rung_err[i]) p.error = rung_err[i];
    return false;
}
