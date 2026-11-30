// carry_pinwheel.cpp — 風車型の目標配置を列挙する。仕様は carry_pinwheel.h を参照。
#include "carry_pinwheel.h"
#include "carry_shape.h"
#include <cmath>

namespace {

CarryPoint rot_about(CarryPoint u, double deg)
{
    const double r = deg * 3.141592653589793 / 180.0;
    const double cs = std::cos(r), sn = std::sin(r);
    return {u.x * cs - u.y * sn, u.x * sn + u.y * cs};
}

/* 内側の支柱を中心からどれだけ離すと、隣の腕の足とちょうど接するか。
   足の寸法だけで決まるので配置によらない（73x20mm なら 31mm 付近）。 */
double touching_rho(const CarryConfig& c)
{
    const CarryPoint u0 = {0, 1}, u1 = rot_about(u0, 120.0);
    double lo = 1.0, hi = 200.0;
    for (int i = 0; i < 60; i++) {
        const double m = (lo + hi) / 2;
        const CarryPoint p0 = {u0.x * m, u0.y * m}, p1 = {u1.x * m, u1.y * m};
        // 足の長辺はゲート軸と直角。腕の向き＝ゲート軸なので、軸として u を渡す。
        const double g = carry_rect_gap(carry_foot_rect(c, p0, u0),
                                        carry_foot_rect(c, p1, u1));
        if (g > 0.0) hi = m; else lo = m;
    }
    return (lo + hi) / 2;
}

/* 風車型の周回円。形が決まっているので半径も一定。一番余裕の大きいものを返す。 */
double pinwheel_circle_radius(const CarryConfig& c, const CarryGate* t, CarryPoint ctr)
{
    // 通れる半径の帯のうち、いちばん余裕の大きい半径を返す。
    //   最小の半径だと余裕が circle_margin_mm ちょうどしか残らず、開ループの
    //   周回では足に当たりやすい。最小にしたいときは circle_radius_safest=false。
    // 機体が掃く輪帯の外側は、車軸の横ではなく【後ろの角】で決まる。
    //   車軸から後ろ rear・横 半幅 の角は中心から sqrt((r+半幅)^2+rear^2)。
    // 内と外は当たったときの重さが違う（carry_plan.h の
    //   circle_outer_margin_mm を参照）。内側に当たると止まるので、内側の
    //   余裕が最大になる半径を選ぶ。外側はその分だけ削るが、下限は守る。
    const double need_in = c.circle_margin_mm;
    const double need_out = c.circle_outer_margin_mm;
    const double hw = c.body_half_width_mm;
    const double rear = c.whole_robot_rear_mm;
    const double step = 1.0;
    double best_r = 0.0, best_inner = -1.0;
    for (double r = c.circle_radius_min_mm; r <= c.circle_radius_max_mm; r += step) {
        // 機体が掃く輪帯。内側は車軸の横、外側は後ろの角。
        const double r_in = r - hw;
        const double r_out = std::sqrt((r + hw) * (r + hw) + rear * rear);
        double inner = 1e18, outer = 1e18;
        for (int g = 0; g < 3; g++) {
            // 支柱（背が高い）。中心側は輪帯の内、外側は輪帯の外にあること。
            const double di = carry_distance(ctr, t[g].a);   // 内側
            const double doo = carry_distance(ctr, t[g].b);  // 外側
            const double s1 = r_in - (di + c.post_radius_mm);
            const double s2 = (doo - c.post_radius_mm) - r_out;
            if (s1 < inner) inner = s1;
            if (s2 < outer) outer = s2;
        }
        for (int g = 0; g < 3; g++) {
            // 足（長方形）。まるごと内、またはまるごと外にあること。
            const CarryPoint ax = {t[g].b.x - t[g].a.x, t[g].b.y - t[g].a.y};
            for (int k = 0; k < 2; k++) {
                const CarryPoint post = k ? t[g].b : t[g].a;
                const CarryRect fr = carry_foot_rect(c, post, ax);
                const CarryPoint w = carry_perp(fr.u);
                double dmax = 0;
                for (int su = -1; su <= 1; su += 2)
                    for (int sv = -1; sv <= 1; sv += 2) {
                        const CarryPoint q = {fr.c.x + fr.u.x * su * fr.hu + w.x * sv * fr.hv,
                                              fr.c.y + fr.u.y * su * fr.hu + w.y * sv * fr.hv};
                        const double d = carry_distance(ctr, q);
                        if (d > dmax) dmax = d;
                    }
                const double dmin = carry_point_rect_dist(ctr, fr);
                const double s_in = r_in - dmax;       // 足まるごとが内側の空洞に収まる
                const double s_out = dmin - r_out;     // 足まるごとが外にある
                if (s_in >= s_out) { if (s_in < inner) inner = s_in; }
                else               { if (s_out < outer) outer = s_out; }
            }
        }
        if (inner < need_in || outer < need_out) continue;   // この半径では通れない
        if (!c.circle_radius_safest) return r;   // 通れる最小の半径
        if (inner > best_inner) { best_inner = inner; best_r = r; }
    }
    return best_r;
}

/* 腕 i の足と腕 j の足の隔たり。支柱4通りの組み合わせの最小。 */
double arm_gap(const CarryConfig& c, const CarryGate* t, int i, int j)
{
    const CarryPoint ai = {t[i].b.x - t[i].a.x, t[i].b.y - t[i].a.y};
    const CarryPoint aj = {t[j].b.x - t[j].a.x, t[j].b.y - t[j].a.y};
    double w = 1e18;
    for (int k = 0; k < 2; k++)
        for (int m = 0; m < 2; m++) {
            const CarryPoint p = k ? t[i].b : t[i].a;
            const CarryPoint q = m ? t[j].b : t[j].a;
            const double g = carry_rect_gap(carry_foot_rect(c, p, ai),
                                            carry_foot_rect(c, q, aj));
            if (g < w) w = g;
        }
    return w;
}

/* 中心からの距離 rho[3] と、そこから決まる目標 t[3] を並べる。
   中心は当て台の軸線上。rho[anvil] を動かすと中心ごと動く。 */
void lay_arms(const CarryConfig& c, CarryPoint inner, CarryPoint u, int anvil,
              const CarryPoint* dir, const double* rho,
              CarryPoint& ctr, CarryGate* t)
{
    ctr = {inner.x + u.x * rho[anvil], inner.y + u.y * rho[anvil]};
    for (int g = 0; g < 3; g++) {
        t[g].a = {ctr.x + dir[g].x * rho[g], ctr.y + dir[g].y * rho[g]};
        t[g].b = {ctr.x + dir[g].x * (rho[g] + c.pitch_mm),
                  ctr.y + dir[g].y * (rho[g] + c.pitch_mm)};
    }
}

/* 3本とも隣の足に接するまで、中心からの距離を内へ詰める（基準①）。
   腕1本ずつ「両隣との隔たりの小さいほう」を見て動かす Gauss-Seidel。
   開き角が120°でないと等距離では接しないので、3本別々に持つ。 */
void solve_contact(const CarryConfig& c, CarryPoint inner, CarryPoint u,
                   int anvil, const CarryPoint* dir, double* rho,
                   CarryPoint& ctr, CarryGate* t)
{
    for (int it = 0; it < 120; it++) {
        bool moved = false;
        for (int g = 0; g < 3; g++) {
            lay_arms(c, inner, u, anvil, dir, rho, ctr, t);
            const double g1 = arm_gap(c, t, g, (g + 1) % 3);
            const double g2 = arm_gap(c, t, g, (g + 2) % 3);
            const double mn = g1 < g2 ? g1 : g2;
            if (mn > 0.3 || mn < -0.1) {
                rho[g] -= mn * 0.5;
                if (rho[g] < 5.0) rho[g] = 5.0;
                moved = true;
            }
        }
        if (!moved) break;
    }
    lay_arms(c, inner, u, anvil, dir, rho, ctr, t);
}

/* 各ゲートを押し込み終わった瞬間、機体が「その時点で置かれているもの」に
   当たらないか。1本目は当て台だけ、2本目は当て台＋1本目が相手。
   押しは中心向きなので、掴んだ支柱＝内側、機体は外側にいる。
   アームは掴んだ支柱より 40mm 先まで突き出しているので、中心をまたいで
     隣の腕の内側支柱に届く。ここが一番きつい。 */
double final_push_gap(const CarryConfig& c, const CarryPinwheelCand& k,
                      const CarryGate* init, bool arm_up)
{
    double worst = 1e18;
    for (int i = 0; i < 2; i++) {
        const int g = k.move[i];
        const CarryGate& t = k.target[g];
        const CarryPoint ax = {t.b.x - t.a.x, t.b.y - t.a.y};
        const double L = std::sqrt(ax.x * ax.x + ax.y * ax.y);
        if (L < 1e-6) continue;
        const CarryPoint u = {ax.x / L, ax.y / L};        // 内→外
        const double h = carry_heading(t.b, t.a);          // 中心向き
        const CarryPoint axle = {t.a.x + u.x * c.contact_forward_mm,
                                 t.a.y + u.y * c.contact_forward_mm};
        const CarryRect body = carry_foot_body_rect(c, axle, h);
        for (int j = 0; j < 3; j++) {
            if (j == g) continue;
            // その時点で j がどこにいるか。当て台と、先に置いたものは目標位置。
            const bool placed = (j == k.anvil) || (i == 1 && j == k.move[0]);
            const CarryGate& o = placed ? k.target[j] : init[j];
            const CarryPoint axj = {o.b.x - o.a.x, o.b.y - o.a.y};
            for (int m = 0; m < 2; m++) {
                const CarryPoint p = m ? o.b : o.a;
                const double g1 = carry_rect_gap(body, carry_foot_rect(c, p, axj));
                const double g2 = carry_post_body_gap(c, axle, h, arm_up, p);
                const double gg = g1 < g2 ? g1 : g2;
                if (gg < worst) worst = gg;
            }
        }
    }
    return worst;
}

}  // namespace

int carry_pinwheel_candidates(const CarryConfig& c, CarryPinwheelCand* out)
{
    const double rho = touching_rho(c);
    const double P = c.pitch_mm;
    int n = 0;
    for (int anvil = 0; anvil < 3; anvil++) {
        for (int pi = 0; pi < 2; pi++) {
            const CarryPoint inner = pi ? c.initial[anvil].b : c.initial[anvil].a;
            const CarryPoint outer = pi ? c.initial[anvil].a : c.initial[anvil].b;
            const double L = carry_distance(inner, outer);
            if (L < 1e-6) continue;
            // u は「外側の支柱 → 内側の支柱」の向き。中心は内側の支柱の
            // さらに先（外側の支柱と反対側）に rho だけ離れた所。
            const CarryPoint u = {(inner.x - outer.x) / L, (inner.y - outer.y) / L};
            const CarryPoint ctr = {inner.x + u.x * rho, inner.y + u.y * rho};
            int others[2], no = 0;
            for (int g = 0; g < 3; g++) if (g != anvil) others[no++] = g;
            for (int sw = 0; sw < 2; sw++) {
                CarryPinwheelCand cand;
                cand.anvil = anvil; cand.anvil_inner = pi; cand.center = ctr;
                cand.move[0] = others[sw]; cand.move[1] = others[1 - sw];
                // 腕の向きは中心から外へ。当て台の腕は -u（内側の支柱→外側の支柱）。
                const CarryPoint uo = {-u.x, -u.y};
                CarryPoint dir[3];
                dir[anvil] = uo;
                dir[others[sw]]     = rot_about(uo,  120.0);
                dir[others[1 - sw]] = rot_about(uo, -120.0);
                for (int g = 0; g < 3; g++) {
                    cand.target[g].a = {ctr.x + dir[g].x * rho, ctr.y + dir[g].y * rho};
                    cand.target[g].b = {ctr.x + dir[g].x * (rho + P),
                                        ctr.y + dir[g].y * (rho + P)};
                }
                // 当て台は動かさないので、目標は初期位置そのものでなければならない
                // （inner/outer の順だけ入れ替わる）
                cand.target[anvil].a = inner; cand.target[anvil].b = outer;
                // ① コースに収まるか
                double edge = 1e18;
                for (int g = 0; g < 3; g++)
                    for (int k = 0; k < 2; k++) {
                        const CarryPoint p = k ? cand.target[g].b : cand.target[g].a;
                        double e = p.x - c.min_x;
                        if (c.max_x - p.x < e) e = c.max_x - p.x;
                        if (p.y - c.min_y < e) e = p.y - c.min_y;
                        if (c.max_y - p.y < e) e = c.max_y - p.y;
                        if (e < edge) edge = e;
                    }
                cand.edge_mm = edge;
                cand.robot_gap_mm = final_push_gap(c, cand, c.initial, c.pinwheel_arm_up);
                cand.circle_center = ctr;
                cand.circle_radius_mm = pinwheel_circle_radius(c, cand.target, ctr);
                cand.ok = true; cand.reason = nullptr;
                if (edge < c.pinwheel_edge_mm) { cand.ok = false; cand.reason = "コース端に寄りすぎ"; }
                else if (cand.robot_gap_mm < c.pinwheel_robot_gap_mm)
                    { cand.ok = false; cand.reason = "最後の押し込みで機体が入らない"; }
                else if (cand.circle_radius_mm <= 0.0)
                    { cand.ok = false; cand.reason = "周回円が引けない"; }
                // ④ 押す距離（概算。実際の経路長は経路を組むまで出ない）
                for (int i = 0; i < 2; i++) {
                    const int g = cand.move[i];
                    const double d1 = carry_distance(c.initial[g].a, cand.target[g].a)
                                    + carry_distance(c.initial[g].b, cand.target[g].b);
                    const double d2 = carry_distance(c.initial[g].b, cand.target[g].a)
                                    + carry_distance(c.initial[g].a, cand.target[g].b);
                    cand.push_mm[i] = (d1 < d2 ? d1 : d2) / 2;
                }
                // 並べ替えは全部そろってから。ここで return すると
                //   未整列のまま返ってしまう（12個ちょうどで必ず起きる）。
                if (n < CARRY_PINWHEEL_MAX) out[n++] = cand;
            }
        }
    }
    // ok を先に、その中では押す距離の合計が小さい順
    auto key = [](const CarryPinwheelCand& k) {
        return (k.ok ? 0.0 : 1e9) + k.push_mm[0] + k.push_mm[1];
    };
    for (int i = 1; i < n; i++) {
        const CarryPinwheelCand t = out[i]; const double tc = key(t);
        int j = i - 1;
        while (j >= 0 && key(out[j]) > tc) { out[j + 1] = out[j]; j--; }
        out[j + 1] = t;
    }
    return n;
}

int carry_pinwheel_var_candidates(const CarryConfig& c, CarryPinwheelCand* out)
{
    if (!c.pinwheel_angle_enabled) return 0;
    const double rho0 = touching_rho(c);
    const double a0 = c.pinwheel_angle_min_deg;
    const double a1 = c.pinwheel_angle_max_deg;
    const double as = c.pinwheel_angle_step_deg > 0.1 ? c.pinwheel_angle_step_deg : 5.0;
    int n = 0;
    for (int anvil = 0; anvil < 3; anvil++) {
        for (int pi = 0; pi < 2; pi++) {
            const CarryPoint inner = pi ? c.initial[anvil].b : c.initial[anvil].a;
            const CarryPoint outer = pi ? c.initial[anvil].a : c.initial[anvil].b;
            const double L = carry_distance(inner, outer);
            if (L < 1e-6) continue;
            const CarryPoint u = {(inner.x - outer.x) / L, (inner.y - outer.y) / L};
            const CarryPoint uo = {-u.x, -u.y};
            int others[2], no = 0;
            for (int g = 0; g < 3; g++) if (g != anvil) others[no++] = g;
            for (int sw = 0; sw < 2; sw++) {
                // この (当て台, 内側, 割り当て) での best を1つだけ残す。
                CarryPinwheelCand best; bool got = false;
                double best_key = 1e18;
                for (double t2 = a0; t2 <= a1 + 1e-9; t2 += as)
                    for (double t3 = a0; t3 <= a1 + 1e-9; t3 += as) {
                        // 3本目の開き角も下限を下回らないこと
                        if (360.0 - t2 - t3 < a0 - 1e-9) continue;
                        if (360.0 - t2 - t3 > a1 + 1e-9) continue;
                        CarryPoint dir[3];
                        dir[anvil] = uo;
                        dir[others[sw]]     = rot_about(uo,  t2);
                        dir[others[1 - sw]] = rot_about(uo, -t3);
                        double rho[3] = {rho0, rho0, rho0};
                        CarryPoint ctr; CarryGate t[3];
                        solve_contact(c, inner, u, anvil, dir, rho, ctr, t);
                        // 当て台は動かさないので、ぴったり初期位置でなければならない
                        // （lay_arms の作りから厳密に一致するが、念のため入れ直す）
                        t[anvil].a = inner; t[anvil].b = outer;
                        // ① コースに収まるか（足の長辺の半分ぶん余裕を見る）
                        double edge = 1e18;
                        for (int g = 0; g < 3; g++)
                            for (int k = 0; k < 2; k++) {
                                const CarryPoint p = k ? t[g].b : t[g].a;
                                double e = p.x - c.min_x;
                                if (c.max_x - p.x < e) e = c.max_x - p.x;
                                if (p.y - c.min_y < e) e = p.y - c.min_y;
                                if (c.max_y - p.y < e) e = c.max_y - p.y;
                                if (e < edge) edge = e;
                            }
                        if (edge < c.pinwheel_edge_mm) continue;
                        // ②③ 集め方の基準と周回円
                        if (!carry_assembly_ok(c, t, nullptr, nullptr)) continue;
                        const double rr = pinwheel_circle_radius(c, t, ctr);
                        if (rr <= 0.0) continue;
                        CarryPinwheelCand cand;
                        cand.anvil = anvil; cand.anvil_inner = pi; cand.center = ctr;
                        cand.move[0] = others[sw]; cand.move[1] = others[1 - sw];
                        for (int g = 0; g < 3; g++) cand.target[g] = t[g];
                        cand.edge_mm = edge;
                        cand.circle_center = ctr;
                        cand.circle_radius_mm = rr;
                        cand.robot_gap_mm =
                            final_push_gap(c, cand, c.initial, c.pinwheel_arm_up);
                        if (cand.robot_gap_mm < c.pinwheel_robot_gap_mm) continue;
                        for (int i = 0; i < 2; i++) {
                            const int g = cand.move[i];
                            const double d1 = carry_distance(c.initial[g].a, cand.target[g].a)
                                            + carry_distance(c.initial[g].b, cand.target[g].b);
                            const double d2 = carry_distance(c.initial[g].b, cand.target[g].a)
                                            + carry_distance(c.initial[g].a, cand.target[g].b);
                            cand.push_mm[i] = (d1 < d2 ? d1 : d2) / 2;
                        }
                        cand.ok = true; cand.reason = nullptr;
                        // ③が主、④が従。半径1mmの差を押し距離1000mmより重く見る。
                        const double key = rr * 1000.0 + cand.push_mm[0] + cand.push_mm[1];
                        if (key < best_key) { best_key = key; best = cand; got = true; }
                    }
                if (got && n < CARRY_PINWHEEL_MAX) out[n++] = best;
            }
        }
    }
    // 周回円の小さい順、同じなら押す距離の合計が小さい順
    auto key = [](const CarryPinwheelCand& k) {
        return k.circle_radius_mm * 1000.0 + k.push_mm[0] + k.push_mm[1];
    };
    for (int i = 1; i < n; i++) {
        const CarryPinwheelCand t = out[i]; const double tc = key(t);
        int j = i - 1;
        while (j >= 0 && key(out[j]) > tc) { out[j + 1] = out[j]; j--; }
        out[j + 1] = t;
    }
    return n;
}

void carry_pinwheel_solution(const CarryConfig& c, const CarryPinwheelCand& k,
                             CarryLayoutSolution& out)
{
    out.ok = true; out.error = "ok"; out.anvil = k.anvil;
    for (int g = 0; g < 3; g++) out.placed[g] = k.target[g];
    for (int i = 0; i < 2; i++) {
        const int g = k.move[i];
        CarryPushPlan& q = out.push[i];
        q.gate = g;
        q.from = c.initial[g].a; q.other_from = c.initial[g].b;
        q.target = k.target[g].a;
        q.inner = k.target[g].a; q.outer = k.target[g].b;
        q.heading_deg = carry_heading(k.target[g].b, k.target[g].a);
        q.distance_mm = k.push_mm[i];
        q.two_stage = false; q.mid = q.inner;
        q.stage1_heading_deg = q.heading_deg; q.stage1_mm = 0.0;
        q.pinwheel = true;
    }
    out.circle_center = k.circle_center;
    out.circle_radius_mm = k.circle_radius_mm;
    // 周回の向きは、円の上で赤→青→黄の順に並ぶほう（規約 表5-3）。
    // 腕の向きの角度から決める（開き角が120°でなくてもそのまま成り立つ）。
    double ang[3];
    for (int g = 0; g < 3; g++)
        ang[g] = std::atan2(k.target[g].b.y - k.circle_center.y,
                            k.target[g].b.x - k.circle_center.x);
    const double PI2 = 2 * 3.141592653589793;
    double d1 = ang[1] - ang[0]; while (d1 < 0) d1 += PI2;
    double d2 = ang[2] - ang[1]; while (d2 < 0) d2 += PI2;
    out.circle_increasing = (d1 + d2 < PI2 - 0.01);
    for (int g = 0; g < 3; g++) out.crossing[g] = k.target[g].a;
    out.clearance_mm = k.robot_gap_mm;
    out.total_push_mm = k.push_mm[0] + k.push_mm[1];
    out.total_travel_mm = out.total_push_mm;
}

bool carry_assembly_ok(const CarryConfig& c, const CarryGate* placed,
                       double* worst_contact_mm, double* min_opening_mm)
{
    // ① 接触の判定。全部の組で見るか（assembly_require_all_pairs）、
    //    「各ゲートが少なくとも1つと接していて、3つが繋がっている」で見るか。
    double pair[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) pair[i][j] = 1e18;
    double worst = -1e18;
    for (int i = 0; i < 3; i++)
        for (int j = i + 1; j < 3; j++) {
            const CarryPoint axi = {placed[i].b.x - placed[i].a.x,
                                    placed[i].b.y - placed[i].a.y};
            const CarryPoint axj = {placed[j].b.x - placed[j].a.x,
                                    placed[j].b.y - placed[j].a.y};
            double g = 1e18;
            for (int ki = 0; ki < 2; ki++)
                for (int kj = 0; kj < 2; kj++) {
                    const CarryPoint pi = ki ? placed[i].b : placed[i].a;
                    const CarryPoint pj = kj ? placed[j].b : placed[j].a;
                    const double gf = carry_rect_gap(carry_foot_rect(c, pi, axi),
                                                     carry_foot_rect(c, pj, axj));
                    const double gp = carry_distance(pi, pj) - 2 * c.post_radius_mm;
                    if (gf < g) g = gf;
                    if (gp < g) g = gp;
                }
            pair[i][j] = pair[j][i] = g;
            if (g > worst) worst = g;   // 一番離れている組
        }
    if (!c.assembly_require_all_pairs) {
        // 繋がってさえいればよい: 各ゲートが1つ以上と接し、3つが1固まりになる。
        const double tol = c.assembly_contact_mm;
        int deg[3] = {0, 0, 0}, edges = 0;
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
                if (pair[i][j] <= tol) { deg[i]++; deg[j]++; edges++; }
        // 2辺以上あって孤立したゲートが無ければ、3つは繋がっている
        const bool linked = (edges >= 2) && deg[0] && deg[1] && deg[2];
        worst = linked ? -1.0 : 1e18;
    }
    // ② 各ゲートの通過部分。支柱の内側だけを数え、他ゲートの足が射影で
    //    かぶる区間を削って、残る一番広い区間を見る。
    double open_min = 1e18;
    for (int g = 0; g < 3; g++) {
        const CarryPoint a = placed[g].a, b = placed[g].b;
        const CarryPoint ax = {b.x - a.x, b.y - a.y};
        const double L = std::sqrt(ax.x * ax.x + ax.y * ax.y);
        if (L < 1.0) { open_min = 0.0; break; }
        const CarryPoint u = {ax.x / L, ax.y / L};
        double lo[8], hi[8]; int nfree = 1;
        lo[0] = c.post_radius_mm; hi[0] = L - c.post_radius_mm;
        for (int o = 0; o < 3; o++) {
            if (o == g) continue;
            const CarryPoint axo = {placed[o].b.x - placed[o].a.x,
                                    placed[o].b.y - placed[o].a.y};
            for (int k = 0; k < 2; k++) {
                const CarryPoint post = k ? placed[o].b : placed[o].a;
                const CarryRect fr = carry_foot_rect(c, post, axo);
                const CarryPoint w = carry_perp(fr.u);
                double t0 = 1e18, t1 = -1e18, perp = 1e18;
                for (int su = -1; su <= 1; su += 2)
                    for (int sv = -1; sv <= 1; sv += 2) {
                        const CarryPoint q = {fr.c.x + fr.u.x * su * fr.hu + w.x * sv * fr.hv,
                                              fr.c.y + fr.u.y * su * fr.hu + w.y * sv * fr.hv};
                        const CarryPoint d = {q.x - a.x, q.y - a.y};
                        const double t = d.x * u.x + d.y * u.y;
                        const double pp = std::fabs(-d.x * u.y + d.y * u.x);
                        if (t < t0) t0 = t;
                        if (t > t1) t1 = t;
                        if (pp < perp) perp = pp;
                    }
                // 通過帯から遠い足は邪魔しない
                if (perp > c.assembly_block_perp_mm) continue;
                double nlo[8], nhi[8]; int nn = 0;
                for (int s2 = 0; s2 < nfree && nn < 7; s2++) {
                    if (t1 <= lo[s2] || t0 >= hi[s2]) { nlo[nn] = lo[s2]; nhi[nn++] = hi[s2]; continue; }
                    if (t0 > lo[s2]) { nlo[nn] = lo[s2]; nhi[nn++] = (t0 < hi[s2] ? t0 : hi[s2]); }
                    if (t1 < hi[s2] && nn < 7) { nlo[nn] = (t1 > lo[s2] ? t1 : lo[s2]); nhi[nn++] = hi[s2]; }
                }
                nfree = nn;
                for (int s2 = 0; s2 < nn; s2++) { lo[s2] = nlo[s2]; hi[s2] = nhi[s2]; }
            }
        }
        double widest = 0.0;
        for (int s2 = 0; s2 < nfree; s2++) if (hi[s2] - lo[s2] > widest) widest = hi[s2] - lo[s2];
        if (widest < open_min) open_min = widest;
    }
    if (worst_contact_mm) *worst_contact_mm = worst;
    if (min_opening_mm) *min_opening_mm = open_min;
    return worst <= c.assembly_contact_mm && open_min >= c.assembly_opening_mm;
}
