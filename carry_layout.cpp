#include "carry_layout.h"
#include <cmath>
#include <cstdio>

namespace {
constexpr double PI = 3.141592653589793;
CarrySolveCounters g_cnt;

double len(CarryPoint a) { return std::sqrt(a.x * a.x + a.y * a.y); }
CarryPoint sub(CarryPoint a, CarryPoint b) { return {a.x - b.x, a.y - b.y}; }
CarryPoint unit(CarryPoint a) { const double L = len(a); return L < 1e-9 ? CarryPoint{0, 0} : CarryPoint{a.x / L, a.y / L}; }
CarryPoint mid(CarryPoint a, CarryPoint b) { return {(a.x + b.x) / 2, (a.y + b.y) / 2}; }

/* 3点を通る円。3点が一直線に並んでいると解けない。 */
bool circumcircle(CarryPoint a, CarryPoint b, CarryPoint c, CarryPoint* o, double* r)
{
    const double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::fabs(d) < 1e-6) return false;
    const double aa = a.x * a.x + a.y * a.y, bb = b.x * b.x + b.y * b.y, cc = c.x * c.x + c.y * c.y;
    o->x = (aa * (b.y - c.y) + bb * (c.y - a.y) + cc * (a.y - b.y)) / d;
    o->y = (aa * (c.x - b.x) + bb * (a.x - c.x) + cc * (b.x - a.x)) / d;
    *r = len(sub(a, *o));
    return std::isfinite(o->x) && std::isfinite(o->y) && std::isfinite(*r);
}

/* 線分が円周と何回交わるか。1回のときだけ、交点と両端までの距離を返す。 */
int seg_circle(CarryPoint a, CarryPoint b, CarryPoint c, double r,
               CarryPoint* hit, double* to_a, double* to_b)
{
    const CarryPoint d = sub(b, a);
    const double L = len(d);
    if (L < 1e-6) return 0;
    const CarryPoint u = {d.x / L, d.y / L};
    const CarryPoint f = sub(a, c);
    const double B = 2 * (f.x * u.x + f.y * u.y), C = f.x * f.x + f.y * f.y - r * r;
    const double disc = B * B - 4 * C;
    if (disc < 0) return 0;
    const double s = std::sqrt(disc);
    const double t0 = (-B - s) / 2, t1 = (-B + s) / 2;
    int n = 0; double t = 0;
    if (t0 >= 0 && t0 <= L) { n++; t = t0; }
    if (t1 >= 0 && t1 <= L) { n++; t = t1; }
    if (n == 1) {
        hit->x = a.x + u.x * t; hit->y = a.y + u.y * t;
        *to_a = t; *to_b = L - t;
    }
    return n;
}

/* ============================================================================
   支柱の「足」の長方形
   ----------------------------------------------------------------------------
   足は丸ではなく 73x20mm の長方形で、長辺はゲートの通過方向、つまり
   「2本の支柱を結ぶ線と直角」に向いている。

   これが効くのは3か所。
     (1) 押して当たって止まる位置。中心間距離は足の向き次第で 20mm〜93mm
         まで変わる。固定40mmだと最大50mmもずれる。
     (2) 3つ目のゲートを寄せるとき、狙った支柱より先に【別のゲートの足】に
         当たって止まることがある。理想は3つの長方形が60度ずつで隣接する形
         だが、配置によってはそう組めない。
     (3) 周回の円が足をかすらないかの判定。
   ============================================================================ */
struct Foot {
    CarryPoint c;      // 中心＝支柱の位置
    CarryPoint u;      // 長辺の向き（単位ベクトル）
    double hu, hv;     // 長辺・短辺の半分
};
CarryPoint perp(CarryPoint a) { return {-a.y, a.x}; }

/* gate_axis は2本の支柱を結ぶ向き。足の長辺はそれと直角。 */
Foot foot_of(const CarryConfig& c, CarryPoint post, CarryPoint gate_axis)
{
    const CarryPoint a = unit(gate_axis);
    return {post, perp(a), c.post_foot_long_mm / 2, c.post_foot_short_mm / 2};
}
void feet_of_gate(const CarryConfig& c, CarryGate g, Foot* out)
{
    const CarryPoint axis = sub(g.b, g.a);
    out[0] = foot_of(c, g.a, axis);
    out[1] = foot_of(c, g.b, axis);
}
/* 中心から、向き v の側の端までの距離（支え関数）。 */
double foot_support(const Foot& f, CarryPoint v)
{
    const CarryPoint n = perp(f.u);
    return std::fabs(v.x * f.u.x + v.y * f.u.y) * f.hu +
           std::fabs(v.x * n.x + v.y * n.y) * f.hv;
}
/* 足 m を向き u へ動かしたとき、止まっている足 s に当たるまでの距離。
   当たらないなら 1e18。

   2つの長方形は、中心の差がミンコフスキー和 M+(-S) の中に入ったときに重なる。
   長方形は点対称なので -S = S。M+(-S) は両方の辺の法線(4方向)を法線に持つ凸多角形で、
   法線 v についての切片は h_M(v)+h_S(v)。そこへ向き u の半直線を通し、
   入る所を求める（半直線 vs 凸多角形）。 */
double foot_contact_travel(const Foot& m, const Foot& s, CarryPoint u)
{
    const CarryPoint axes[4] = {m.u, perp(m.u), s.u, perp(s.u)};
    const CarryPoint D = sub(s.c, m.c);
    double t_in = 0.0, t_out = 1e18;
    for (int k = 0; k < 4; k++) {
        for (int sg = 0; sg < 2; sg++) {
            const CarryPoint v = sg ? CarryPoint{-axes[k].x, -axes[k].y} : axes[k];
            const double o = foot_support(m, v) + foot_support(s, v);
            const double dv = D.x * v.x + D.y * v.y, uv = u.x * v.x + u.y * v.y;
            if (std::fabs(uv) < 1e-12) { if (dv > o) return 1e18; continue; }
            const double t = (dv - o) / uv;
            if (uv > 0) { if (t > t_in) t_in = t; }
            else        { if (t < t_out) t_out = t; }
        }
    }
    return (t_in <= t_out) ? t_in : 1e18;
}
/* 2つの長方形の隙間。重なっていれば0。分離軸での下限なので、
   角どうしが向き合う形では実際よりやや小さく出る（安全側）。 */
double foot_gap(const Foot& a, const Foot& b)
{
    const CarryPoint axes[4] = {a.u, perp(a.u), b.u, perp(b.u)};
    const CarryPoint D = sub(b.c, a.c);
    double best = 0.0;
    for (int k = 0; k < 4; k++) {
        const double sep = std::fabs(D.x * axes[k].x + D.y * axes[k].y) -
                           foot_support(a, axes[k]) - foot_support(b, axes[k]);
        if (sep > best) best = sep;
    }
    return best;
}
/* 足と円周（中心 cc・半径 rr）の隙間。0 なら円が足を横切っている。 */
double foot_circle_gap(const Foot& f, CarryPoint cc, double rr)
{
    const CarryPoint n = perp(f.u);
    const CarryPoint d = sub(cc, f.c);
    const double du = std::fabs(d.x * f.u.x + d.y * f.u.y);
    const double dv = std::fabs(d.x * n.x + d.y * n.y);
    const double eu = du > f.hu ? du - f.hu : 0.0, ev = dv > f.hv ? dv - f.hv : 0.0;
    const double dmin = std::sqrt(eu * eu + ev * ev);
    const double fu = du + f.hu, fv = dv + f.hv;
    const double dmax = std::sqrt(fu * fu + fv * fv);
    if (dmin > rr) return dmin - rr;
    if (dmax < rr) return rr - dmax;
    return 0.0;                       // 円が足を横切っている
}
/* 機体が通る帯を長方形として作る。tail から front まで、幅は半幅 half。 */
Foot body_band(CarryPoint tail, CarryPoint front, double half)
{
    const CarryPoint d = sub(front, tail);
    const double L = len(d);
    const CarryPoint u = L < 1e-9 ? CarryPoint{1, 0} : CarryPoint{d.x / L, d.y / L};
    return {mid(tail, front), u, L / 2, half};
}

/* 押している間、機体の通る帯が他のゲートの足に当たらないか。
   コの字の横棒は「くぐる所」なので障害物にしない。床の足だけを見る。
   運んでいるゲート自身は、もう一方の支柱が機体の真後ろに来る設計なので除く。
   （支柱どうしの当たりは straight_push が接触計算で見ているので、ここでは見ない） */
/* 2段押しの1段目の帯を見る（2段目は push_is_clear が見る）。 */
bool stage1_is_clear(const CarryConfig& c, const CarryPushPlan& p,
                     const Foot* stat, int nstat)
{
    if (!p.two_stage) return true;
    const CarryPoint u = unit(sub(p.mid, p.from));
    const double blen = c.whole_robot_front_mm + c.whole_robot_rear_mm;
    const CarryPoint tail = {p.from.x - blen * u.x, p.from.y - blen * u.y};
    const double half = c.body_half_width_mm + c.catch_margin_mm;
    const Foot band = body_band(tail, p.mid, half);
    for (int i = 0; i < nstat; i++)
        if (foot_gap(band, stat[i]) <= 0.0) return false;
    return true;
}
bool push_is_clear(const CarryConfig& c, const CarryPushPlan& p,
                   const Foot* stat, int nstat)
{
    const CarryPoint u = unit(sub(p.inner, p.from));
    const double blen = c.whole_robot_front_mm + c.whole_robot_rear_mm;
    const CarryPoint tail = {p.from.x - blen * u.x, p.from.y - blen * u.y};
    // 経路を組む側は押している間も足から catch_margin_mm を要求する。
    //   ここを余裕ゼロで通すと、1mm 台の差で経路が組めない解を選んでしまう。
    const Foot band = body_band(tail, p.inner, c.body_half_width_mm + c.catch_margin_mm);
    for (int i = 0; i < nstat; i++)
        if (foot_gap(band, stat[i]) <= 0.0) return false;
    return true;
}

/* 集めたあと、各ゲートの開口に残る「通れる幅」の最小。
   他のゲートの足や支柱が開口に食い込むと、周回で通れる幅が狭まる。
   円と足の距離（clearance）だけではこれを捉えられない。 */
double opening_width(const CarryConfig& c, const CarryGate* g)
{
    double worst = 1e18;
    for (int k = 0; k < 3; k++) {
        const CarryPoint a = g[k].a, b = g[k].b;
        const CarryPoint d = sub(b, a);
        const double L = len(d);
        if (L < 1.0) return 0.0;
        const CarryPoint u = {d.x / L, d.y / L};
        double lo[16], hi[16]; int nf = 0;
        lo[0] = c.post_radius_mm; hi[0] = L - c.post_radius_mm; nf = 1;
        for (int j = 0; j < 3; j++) {
            if (j == k) continue;
            const CarryPoint aj = g[j].a, bj = g[j].b;
            const CarryPoint dj = sub(bj, aj);
            const double Lj = len(dj);
            if (Lj < 1.0) continue;
            const CarryPoint uj = {dj.x / Lj, dj.y / Lj};
            const CarryPoint wj = perp(uj);
            for (int kk = 0; kk < 2; kk++) {
                const CarryPoint post = kk ? bj : aj;
                for (int ci = 0; ci < 5; ci++) {
                    CarryPoint q = post; double r = 0;
                    if (ci < 4) {
                        const double su = (ci & 1) ? 1 : -1, sv = (ci & 2) ? 1 : -1;
                        q = {post.x + wj.x * su * c.post_foot_long_mm / 2
                                    + uj.x * sv * c.post_foot_short_mm / 2,
                             post.y + wj.y * su * c.post_foot_long_mm / 2
                                    + uj.y * sv * c.post_foot_short_mm / 2};
                    } else r = c.post_radius_mm;
                    const CarryPoint rel = sub(q, a);
                    const double t = rel.x * u.x + rel.y * u.y;
                    const double sdev = std::fabs(-rel.x * u.y + rel.y * u.x);
                    if (sdev > c.body_half_width_mm) continue;
                    double nlo[16], nhi[16]; int nn = 0;
                    for (int i = 0; i < nf && nn < 14; i++) {
                        if (t - r > lo[i]) { nlo[nn] = lo[i];
                            nhi[nn] = (hi[i] < t - r) ? hi[i] : t - r; nn++; }
                        if (t + r < hi[i]) { nlo[nn] = (lo[i] > t + r) ? lo[i] : t + r;
                            nhi[nn] = hi[i]; nn++; }
                    }
                    nf = 0;
                    for (int i = 0; i < nn; i++)
                        if (nhi[i] > nlo[i]) { lo[nf] = nlo[i]; hi[nf] = nhi[i]; nf++; }
                }
            }
        }
        double w = 0;
        for (int i = 0; i < nf; i++) if (hi[i] - lo[i] > w) w = hi[i] - lo[i];
        if (w < worst) worst = w;
    }
    return worst;
}
/* 3つの開口を横切る位置 t[3]∈[0,1] から、その3点を通る円を作る。 */
bool circle_from_params(const CarryGate* placed, const double* t, CarryPoint* cc, double* rr)
{
    CarryPoint q[3];
    for (int g = 0; g < 3; g++)
        q[g] = {placed[g].a.x + t[g] * (placed[g].b.x - placed[g].a.x),
                placed[g].a.y + t[g] * (placed[g].b.y - placed[g].a.y)};
    return circumcircle(q[0], q[1], q[2], cc, rr);
}
/* その円の点数＝6つの足との最小隙間。半径が範囲外なら、外れた量を負の点にして
   「近づけば改善する」ようにする（山登りが範囲へ戻れるように）。 */
double circle_score(const CarryConfig& c, const CarryGate* placed, const Foot* all,
                    const double* t, CarryPoint* cc, double* rr, CarryPoint* hit)
{
    *cc = {0, 0}; *rr = 0;
    for (int g = 0; g < 3; g++) hit[g] = {0, 0};
    if (!circle_from_params(placed, t, cc, rr)) return -1e9;
    if (*rr < c.circle_radius_min_mm) return -(c.circle_radius_min_mm - *rr);
    if (*rr > c.circle_radius_max_mm) return -(*rr - c.circle_radius_max_mm);
    for (int g = 0; g < 3; g++) {
        double ta, tb;
        if (seg_circle(placed[g].a, placed[g].b, *cc, *rr, &hit[g], &ta, &tb) != 1) return -1e9;
    }
    double worst = 1e18;
    for (int i = 0; i < 6; i++) {
        const double gap = foot_circle_gap(all[i], *cc, *rr);
        if (gap < worst) worst = gap;
    }
    return worst;
}
/* 開口の【中点】を通る円は、支柱を点として見ていたときは最善だった
   （どの開口でも余裕125mmで最大）。足が 73x20mm の長方形だと話が変わる。
   足の長辺は通過方向に張り出すので、中点を通る円では足をかすることがある。
   そこで中点を出発点にして、横切る位置を少し動かし、6つの足との最小隙間が
   いちばん大きくなる円を探す（座標ごとの山登り）。 */
double best_circle(const CarryConfig& c, const CarryGate* placed, const Foot* all,
                   CarryPoint* cc, double* rr, CarryPoint* hit)
{
    // 出発点は中点。山登りは近くの山にしか登らないので、少しずらした点からも
    // 始めて、いちばん良かった円を採る。
    static const double seeds[5][3] = {{0.50, 0.50, 0.50}, {0.40, 0.50, 0.60},
                                       {0.60, 0.50, 0.40}, {0.50, 0.40, 0.60},
                                       {0.50, 0.60, 0.40}};
    const int nseed = c.foot_rect_enabled ? 5 : 1;
    double best = -1e9;
    bool have = false;
    for (int sd = 0; sd < nseed; sd++) {
        double t[3] = {seeds[sd][0], seeds[sd][1], seeds[sd][2]};
        CarryPoint lc; double lr; CarryPoint lh[3];
        double local = circle_score(c, placed, all, t, &lc, &lr, lh);
        if (c.foot_rect_enabled) {
            const double steps[3] = {0.15, 0.06, 0.025};
            for (int level = 0; level < 3; level++) {
                for (int pass = 0; pass < 3; pass++) {
                    bool improved = false;
                    for (int g = 0; g < 3; g++) {
                        for (int sg = 0; sg < 2; sg++) {
                            double trial[3] = {t[0], t[1], t[2]};
                            trial[g] += (sg ? -1.0 : 1.0) * steps[level];
                            if (trial[g] < 0.30 || trial[g] > 0.70) continue;
                            CarryPoint tc; double tr; CarryPoint th[3];
                            const double sc = circle_score(c, placed, all, trial, &tc, &tr, th);
                            if (sc <= local + 1e-9) continue;
                            local = sc; t[g] = trial[g];
                            lc = tc; lr = tr; for (int k = 0; k < 3; k++) lh[k] = th[k];
                            improved = true;
                        }
                    }
                    if (!improved) break;
                }
            }
        }
        if (!have || local > best) {
            have = true; best = local;
            *cc = lc; *rr = lr; for (int g = 0; g < 3; g++) hit[g] = lh[g];
        }
    }
    return best;
}

/* 狙う点。支柱ぴったりだけでなく、そこから左右へずらした点も試す。
   足が長方形なので、支柱の真芯を狙うと3つの足がうまく隣接しないことがある。
     少し横を狙うと、足が 60度ずつに近い並びになって余裕が出る配置がある。 */
constexpr int AIM_COUNT = 9;
CarryPoint aim_point(const CarryConfig& c, CarryPoint from, CarryPoint post, int k)
{
    // 0, ±1/4, ±1/2, ±3/4, ±1 倍。1点だけに頼ると、aim_offset_mm を
    // 少し変えただけで解けなくなる配置が出る。
    static const double scale[AIM_COUNT] = {0, 0.25, -0.25, 0.5, -0.5,
                                            0.75, -0.75, 1.0, -1.0};
    if (k == 0) return post;
    const CarryPoint u = unit(sub(post, from));
    const double off = scale[k] * c.aim_offset_mm;
    return {post.x - u.y * off, post.y + u.x * off};
}

/* target の方向へ一直線に押したときの結果。もう一方の支柱は真後ろに引きずられ、
   押し終わりにはゲート全体が押した向きに並ぶ（＝足の長辺は押した向きと直角）。

   止まる位置は「狙った支柱まであと何mm」ではなく、【最初にどれかの足に
     当たった所】。狙った支柱より先に別のゲートの足に当たることがあるため。
     足を無効にしたときだけ push_touch_mm の固定値を使う。

   ゲートは押した向きに「少しずつ引きずられて」並ぶ。
   短い押しでは真後ろまで来ない。
   掴んだ支柱が直線を進み、もう1本が pitch 後方を追従する動きは
   トラクトリックス（追跡曲線）そのもので、解析解がある。
       tan(θ/2) = tan(θ0/2) * exp(-s / pitch)
   θ0=押し始めのズレ角、s=押した距離。 */
static double trail_angle_deg(double th0_deg, double s_mm, double pitch_mm)
{
    if (pitch_mm < 1.0) return 0.0;
    const double t = std::tan(std::fabs(th0_deg) * PI / 360.0) *
                     std::exp(-s_mm / pitch_mm);
    const double th = 2.0 * std::atan(t) * 180.0 / PI;
    return th0_deg >= 0.0 ? th : -th;
}

bool straight_push(const CarryConfig& c, CarryPoint from, CarryPoint other_from,
                   CarryPoint target, const Foot* stat, int nstat, CarryPushPlan* out)
{
    const CarryPoint d = sub(target, from);
    const double L = len(d);
    if (L < 1.0) return false;
    const CarryPoint u = unit(d);
    // もう一方の支柱は「真後ろ(-u)」に回り込むものとしている。回る角度が
    //   大きすぎる案は、その支柱が最初から前にいる形で、実際にはそうならない。
    //   90度で、引きずられる支柱は 2*250*sin(45度)=354mm 横へ動く。
    {
        const CarryPoint back = sub(other_from, from);
        const double dot = -(back.x * u.x + back.y * u.y);
        const double cosmax = std::cos(c.max_push_rotation_deg * PI / 180.0);
        if (dot < len(back) * cosmax - 1e-9) return false;
    }
    out->from = from; out->other_from = other_from; out->target = target;
    out->heading_deg = std::atan2(u.x, u.y) * 180.0 / PI;

    // 押し始めのズレ角（符号つき）。引きずられる支柱は -u から θ の側にいる。
    // 「-u(mu) から 相方(back0) へ回る角」。下の 2箇所が ar = 向き(mu) + th
    //   として相方の向きを作るので、外積の引数の順を逆にすると鏡像になる。
    //   1段目(風車型)は carry_pinwheel.cpp が目標を直接作るので影響しない。
    //   影響するのは2段目3段目（形も探す探索）。
    const CarryPoint back0 = unit(sub(other_from, from));   // 掴んだ支柱→相方
    const CarryPoint mu = {-u.x, -u.y};
    const double th0 = std::atan2(back0.x * mu.y - back0.y * mu.x,
                                  mu.x * back0.x + mu.y * back0.y) * 180.0 / PI;
    // 残り角 θ(s) と travel は互いに依存する。2回まわして十分収束する。
    double travel = 0.0, th = th0;
    for (int it = 0; it < 2; it++) {
        // 押し終わりのゲート軸（掴んだ支柱 → 引きずられる支柱の逆向き）
        const double a2r = (std::atan2(mu.x, mu.y) * 180.0 / PI + th) * PI / 180.0;
        const CarryPoint tail = {std::sin(a2r), std::cos(a2r)};   // 相方のいる向き
        const CarryPoint axis = {-tail.x, -tail.y};               // 並ぶ向き
        if (!c.foot_rect_enabled) { travel = L - c.push_touch_mm; break; }
        Foot mv[2] = {foot_of(c, from, axis),
                      foot_of(c, {from.x + c.pitch_mm * tail.x,
                                  from.y + c.pitch_mm * tail.y}, axis)};
        double t_min = 1e18;
        for (int m = 0; m < 2; m++)
            for (int i = 0; i < nstat; i++) {
                const double t = foot_contact_travel(mv[m], stat[i], u);
                if (t < t_min) t_min = t;
            }
        if (t_min > 1e17) return false;                  // 何にも当たらない＝止まらない
        travel = t_min;
        th = trail_angle_deg(th0, travel, c.pitch_mm);
    }
    if (travel < c.min_push_mm) return false;            // 負荷の基準を学習できない
    out->distance_mm = travel;
    out->inner = {from.x + travel * u.x, from.y + travel * u.y};
    // 並び切らずに残る角度ぶん、引きずられる支柱は真後ろから外れる。
    {
        const double ar = (std::atan2(mu.x, mu.y) * 180.0 / PI + th) * PI / 180.0;
        out->outer = {out->inner.x + c.pitch_mm * std::sin(ar),
                      out->inner.y + c.pitch_mm * std::cos(ar)};
        out->heading_deg = std::atan2(u.x, u.y) * 180.0 / PI;
    }
    return true;
}
/* 2段押し。ゲートを【離さず】に u1 へ d1 押してから、
   向きを変えて target へ押す。1段目は距離で、2段目は足の接触で止まる。
   1段目の途中で何かに当たってしまう案は捨てる（そこで止まってしまう）。 */
bool two_stage_push(const CarryConfig& c, CarryPoint from, CarryPoint other_from,
                    CarryPoint u1, double d1, CarryPoint target,
                    const Foot* stat, int nstat, CarryPushPlan* out)
{
    if (d1 < c.min_push_mm) return false;
    // 1段目の回転量を見る
    {
        const CarryPoint back = sub(other_from, from);
        const double dot = -(back.x * u1.x + back.y * u1.y);
        const double cosmax = std::cos(c.max_push_rotation_deg * PI / 180.0);
        if (dot < len(back) * cosmax - 1e-9) return false;
    }
    // 1段目で何かに当たるなら、そこで止まるので d1 まで行けない
    {
        Foot mv[2] = {foot_of(c, from, u1),
                      foot_of(c, {from.x - c.pitch_mm * u1.x,
                                  from.y - c.pitch_mm * u1.y}, u1)};
        for (int m = 0; m < 2; m++)
            for (int i = 0; i < nstat; i++)
                if (foot_contact_travel(mv[m], stat[i], u1) <= d1) return false;
    }
    // 1段目も「まっすぐ押してから曲げる」ための距離を確保する。
    if (d1 < c.push_min_lead_mm - 0.001) return false;
    const CarryPoint mid = {from.x + d1 * u1.x, from.y + d1 * u1.y};
    const CarryPoint mid_other = {mid.x - c.pitch_mm * u1.x, mid.y - c.pitch_mm * u1.y};
    CarryPushPlan second{};
    if (!straight_push(c, mid, mid_other, target, stat, nstat, &second)) return false;
    const int keep_gate = out->gate;   // gate 番号を潰さない
    *out = second;
    out->gate = keep_gate;
    out->from = from;                 // 掴むのは最初の位置
    out->other_from = other_from;
    out->two_stage = true;
    out->mid = mid;
    out->stage1_heading_deg = std::atan2(u1.x, u1.y) * 180.0 / PI;
    out->stage1_mm = d1;
    return true;
}
}


static double g_cost_floor = -1e18;
static bool   g_two_stage = false;   // この回で2段押しを探すか
static double g_width_w   = 0.0;     // 2段の比較で使う開口幅の加点
bool carry_solve_layout_above(const CarryConfig& c, CarryPoint entry, double cost_floor,
                              CarryLayoutSolution& out)
{
    g_cost_floor = cost_floor;
    const bool r = carry_solve_layout(c, entry, out);
    g_cost_floor = -1e18;
    return r;
}
static bool solve_pass(const CarryConfig& c, CarryPoint entry, CarryLayoutSolution& out)
{
    g_cnt = CarrySolveCounters{};
    out = CarryLayoutSolution{};
    // 余裕は足の長方形の面からの距離で測るので、要るのは機体の半幅だけ。
    // （足を無効にしたときは支柱を点で見るので post_radius_mm を足す）
    const double need = c.foot_rect_enabled ? c.body_half_width_mm + c.foot_margin_mm
                                            : c.body_half_width_mm + c.post_radius_mm;
    bool found = false;
    double best_cost = 1e18;
    const double floor_cost = g_cost_floor;

    for (int anvil = 0; anvil < 3; anvil++) {
        int rest[2], n = 0;
        for (int g = 0; g < 3; g++) if (g != anvil) rest[n++] = g;
        for (int order = 0; order < 2; order++) {
            const int g0 = rest[order], g1 = rest[1 - order];
            // 1つ目: 当て台の支柱2本のどちらかへ
            for (int cp0 = 0; cp0 < 2; cp0++) {
                const CarryPoint f0 = cp0 ? c.initial[g0].b : c.initial[g0].a;
                const CarryPoint o0 = cp0 ? c.initial[g0].a : c.initial[g0].b;
                for (int t0 = 0; t0 < 2 * AIM_COUNT; t0++) {
                    const CarryPoint tg0 = aim_point(c, f0,
                        (t0 & 1) ? c.initial[anvil].b : c.initial[anvil].a, t0 / 2);
                    CarryPushPlan p0{};
                    p0.gate = g0;
                    g_cnt.tried++;
                    // 1つ目を押すとき動かないのは、当て台と、まだ運んでいない g1。
                    Foot stat0[4];
                    feet_of_gate(c, c.initial[anvil], stat0);
                    feet_of_gate(c, c.initial[g1], stat0 + 2);
                    if (!straight_push(c, f0, o0, tg0, stat0, 4, &p0)) { g_cnt.bad_push++; continue; }
                    if (!push_is_clear(c, p0, stat0, 4)) { g_cnt.bad_push++; continue; }

                    // 2つ目: 当て台の2本 ＋ 1つ目で置いたゲートの2本
                    CarryPoint cand[4] = {c.initial[anvil].a, c.initial[anvil].b, p0.inner, p0.outer};
                    for (int cp1 = 0; cp1 < 2; cp1++) {
                        const CarryPoint f1 = cp1 ? c.initial[g1].b : c.initial[g1].a;
                        const CarryPoint o1 = cp1 ? c.initial[g1].a : c.initial[g1].b;
                        // st<0 は1段押し。st>=0 は2段押しの候補。
                        //   1段目の向きは「狙える支柱のどれかへ向かう向き」、
                        //   距離はそこまでの 40% / 70% を使う。これで
                        //   「右へ振ってから上へ押し上げる」形が作れる。
                        //   4つの狙える支柱 × 向きの振り(-30/0/+30度) × 距離(40/60/80%)
                        const int NST = g_two_stage ? 4 * 3 * 3 : 0;
                        for (int st = -1; st < NST; st++) {
                        const int t1max = (st < 0) ? 4 * AIM_COUNT : 4;
                        for (int t1 = 0; t1 < t1max; t1++) {
                            CarryPushPlan p1{};
                            p1.gate = g1;
                            g_cnt.tried++;
                            // 2つ目を押すときには、1つ目はもう置かれている
                            Foot stat1[4];
                            feet_of_gate(c, c.initial[anvil], stat1);
                            feet_of_gate(c, CarryGate{p0.inner, p0.outer}, stat1 + 2);
                            const CarryPoint tg1 = aim_point(c, f1, cand[t1 % 4], t1 / 4);
                            if (st < 0) {
                                if (!straight_push(c, f1, o1, tg1, stat1, 4, &p1)) { g_cnt.bad_push++; continue; }
                            } else {
                                const CarryPoint way = cand[st / 9];
                                const CarryPoint dv = sub(way, f1);
                                const double dl = len(dv);
                                if (dl < 1.0) continue;
                                static const double ROT[3] = {-30, 0, 30};
                                static const double FRA[3] = {0.40, 0.60, 0.80};
                                const double th = ROT[(st / 3) % 3] * PI / 180.0;
                                const CarryPoint u1 = {(dv.x * std::cos(th) - dv.y * std::sin(th)) / dl,
                                                       (dv.x * std::sin(th) + dv.y * std::cos(th)) / dl};
                                const double d1 = dl * FRA[st % 3];
                                if (!two_stage_push(c, f1, o1, u1, d1, tg1, stat1, 4, &p1)) {
                                    g_cnt.bad_push++; continue;
                                }
                                if (!stage1_is_clear(c, p1, stat1, 4)) { g_cnt.bad_push++; continue; }
                            }
                            if (!push_is_clear(c, p1, stat1, 4)) { g_cnt.bad_push++; continue; }

                            CarryGate placed[3];
                            placed[anvil] = c.initial[anvil];
                            placed[g0] = {p0.inner, p0.outer};
                            placed[g1] = {p1.inner, p1.outer};

                            // 余裕は【足の長方形】と円周の隙間で見る。支柱を点で見ると、
                            //   足の長辺(36.5mm)がはみ出しているぶんを見落とす。
                            Foot all[6];
                            for (int g = 0; g < 3; g++) feet_of_gate(c, placed[g], all + g * 2);
                            // 置いた足どうしが重なる配置は、そもそも組めていない
                            bool okc = true;
                            for (int i = 0; i < 6 && okc; i++)
                                for (int j = i + 1; j < 6; j++)
                                    if (i / 2 != j / 2 && foot_gap(all[i], all[j]) <= 0.0) {
                                        okc = false; break;
                                    }
                            if (!okc) { g_cnt.bad_clearance++; continue; }
                            CarryPoint cc{0, 0}; double rr = 0; CarryPoint hit[3]{};
                            const double worst = best_circle(c, placed, all, &cc, &rr, hit);
                            if (worst <= -1e8) { g_cnt.no_circle++; continue; }
                            if (rr < c.circle_radius_min_mm || rr > c.circle_radius_max_mm) {
                                g_cnt.bad_radius++; continue;
                            }
                            if (worst > g_cnt.best_clearance) { g_cnt.best_clearance = worst; g_cnt.best_radius = rr; }
                            if (worst < need) { g_cnt.bad_clearance++; continue; }

                            // 赤→青→黄 の順に並ぶ回り方があるか
                            double ang[3];
                            for (int g = 0; g < 3; g++) ang[g] = std::atan2(hit[g].y - cc.y, hit[g].x - cc.x);
                            const double d_rb = std::fmod(ang[1] - ang[0] + 4 * PI, 2 * PI);
                            const double d_ry = std::fmod(ang[2] - ang[0] + 4 * PI, 2 * PI);
                            const bool increasing = (d_rb < d_ry);
                            if (std::fabs(d_rb) < 1e-6 || std::fabs(d_ry) < 1e-6 ||
                                std::fabs(d_rb - d_ry) < 1e-6) { g_cnt.bad_order++; continue; }

                            // 押す距離だけでなく、空荷で動く分も入れて選ぶ。
                            // 押す順を間違えるとコースを往復するので、ここが効く。
                            const CarryPoint u0 = unit(sub(p0.target, p0.from));
                            const CarryPoint u1 = unit(sub(p1.target, p1.from));
                            const CarryPoint hold0 = {p0.from.x - c.contact_forward_mm * u0.x,
                                                      p0.from.y - c.contact_forward_mm * u0.y};
                            const CarryPoint end0  = {p0.inner.x - c.contact_forward_mm * u0.x,
                                                      p0.inner.y - c.contact_forward_mm * u0.y};
                            const CarryPoint hold1 = {p1.from.x - c.contact_forward_mm * u1.x,
                                                      p1.from.y - c.contact_forward_mm * u1.y};
                            const CarryPoint end1  = {p1.inner.x - c.contact_forward_mm * u1.x,
                                                      p1.inner.y - c.contact_forward_mm * u1.y};
                            const double travel = len(sub(hold0, entry)) + len(sub(hold1, end0)) +
                                                  std::fabs(len(sub(cc, end1)) - rr);
                            // 距離だけで選ぶと、できるだけ密に集める解になり、
                            //   他のゲートの足が開口に食い込んで通れる幅が 171mm まで
                            //   狭まる（機体 140mm）。また押し終わりが足に囲まれて、
                            //   周回の入口へ向き直れず往復する解も選ばれる。
                            //   余裕と「回れる広さ」を加点して、ちょうどよい集め方を選ぶ。
                            double room = 1e18;
                            for (int gg = 0; gg < 3; gg++)
                                for (int kk = 0; kk < 2; kk++) {
                                    const CarryPoint pp = kk ? placed[gg].b : placed[gg].a;
                                    const double dd = len(sub(end1, pp));
                                    if (dd < room) room = dd;
                                }
                            if (room > c.pivot_room_cap_mm) room = c.pivot_room_cap_mm;
                            const double cost =
                                c.push_cost_weight * (p0.distance_mm + p1.distance_mm) + travel
                                - c.clearance_weight * worst
                                - c.pivot_room_weight * room
                                + c.circle_radius_weight * rr
                                - c.opening_weight * opening_width(c, placed)
                                - g_width_w * opening_width(c, placed);
                            g_cnt.accepted++;
                            // 経路が組めない解を捨てて次善を試せるように、
                            //   「この値より高いものの中での最良」を返せるようにする。
                            //   置いた先が機体を閉じ込める解が、まれにある。
                            if (cost > floor_cost + 1e-9 && cost < best_cost) {
                                best_cost = cost;
                                out.ok = true; out.error = nullptr;
                                out.anvil = anvil;
                                out.push[0] = p0; out.push[1] = p1;
                                for (int g = 0; g < 3; g++) { out.placed[g] = placed[g]; out.crossing[g] = hit[g]; }
                                out.circle_center = cc; out.circle_radius_mm = rr;
                                out.circle_increasing = increasing;
                                out.clearance_mm = worst;
                                out.total_push_mm = p0.distance_mm + p1.distance_mm;
                                out.total_travel_mm = cost;
                                found = true;
                            }
                        }
                        }
                    }
                }
            }
        }
    }
    if (!found) {
        if (g_cnt.bad_clearance > 0)   out.error = "circle too close to a post";
        else if (g_cnt.bad_cross > 0)  out.error = "circle does not cross every gate once";
        else if (g_cnt.bad_radius > 0) out.error = "circle radius out of range";
        else if (g_cnt.no_circle > 0)  out.error = "the three openings are collinear";
        else                           out.error = "no straight push is possible";
    }
    return found;
}

/* まず1段押しだけで解く。それで得られる開口の
   「通れる幅」が two_stage_width_mm を下回るときだけ、2段押しを許して
   もう一度解く。幅が two_stage_gain_mm 以上広がったときだけ採る。
   （全配置でかけると候補が数十倍になり、広く取れている配置にも
   無駄な押しを足すことになる） */

bool carry_solve_layout(const CarryConfig& c, CarryPoint entry, CarryLayoutSolution& out)
{
    g_two_stage = false; g_width_w = 0.0;
    const bool ok1 = solve_pass(c, entry, out);
    if (!c.two_stage_enabled) return ok1;
    // 1段で解けなかったときも2段を試す。大きく回したい押しは、
    //   1段あたりの回転を小さくして2段に分ければ届く。
    if (!ok1) {
        g_two_stage = true; g_width_w = 0.0;
        const bool ok2 = solve_pass(c, entry, out);
        g_two_stage = false;
        return ok2;
    }
    const double w1 = opening_width(c, out.placed);
    if (w1 >= c.two_stage_width_mm) return true;

    CarryLayoutSolution two{};
    g_two_stage = true; g_width_w = c.two_stage_width_weight;
    const bool ok2 = solve_pass(c, entry, two);
    g_two_stage = false; g_width_w = 0.0;
    if (ok2) {
        const double w2 = opening_width(c, two.placed);
        if (w2 >= w1 + c.two_stage_gain_mm) { out = two; return true; }
    }
    // 2段で良くならなければ1段のまま（解き直しておく）
    const bool again = solve_pass(c, entry, out);
    return again || ok1;
}
