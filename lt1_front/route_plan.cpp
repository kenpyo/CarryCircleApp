/* ============================================================================
 *  近道の走り方の表（route_plan.h）を実行する
 * ========================================================================== */
#include "route_plan.h"
#include "shortcut_config.h"
#include "genchi.h"
#include <math.h>

/* GENCHI_CUT_X_MM が使える範囲の外だと、走る位置が入力と違ってしまう → ビルドを止める（「なし」は除く） */
static_assert(GENCHI_CUT_X_MM == GENCHI_CUT_NONE || cutplan::in_range((float)GENCHI_CUT_X_MM),
              "GENCHI_CUT_X_MM が範囲外です（−350〜50 または 75〜650。genchi.h を見る）");
/* GENCHI_CUT_X2_MM の範囲の歯止めは外した（終点はどこでも作れる。route_plan.h の CUT_X2 の説明） */

namespace {

const float PI_F = 3.14159265F;

const float DT   = 0.010F;

float wrap180(float a)
{
    while (a > 180.0F)   a -= 360.0F;
    while (a <= -180.0F) a += 360.0F;
    return a;
}

int   ct_k  = -1;      /* 線を追う直進の番（−1 ＝ なし） */
float ct_x0 = 0.0F, ct_y0 = 0.0F;   /* その線の始まり [mm] */

/* 次の番へ進む */
void next_step(route_state_t& st, float h_end)
{
    st.k++;
    if (st.k >= st.n) st.k = st.n - 1;
    st.dist       = 0.0F;
    st.h_prev     = h_end;
    st.herr_ready = false;
    st.seen_black = false;
}

bool is_trace(route_step_type_t t)
{
    return t == RS_TRACE_TO_END;
}

/* 「線を横切れなかったときだけ」使う番（ADJ_S_BACK）は、ふつうに進むときは飛ばす */
void skip_back_steps(route_state_t& st)
{
    while (st.k < st.n - 1 && st.plan[st.k].adj == ADJ_S_BACK) st.k++;
}

/* genchi.h の S（横にずらす）・A（向きを回す）を、印のついた番に足す。
 * 「右」「左」は走っている向きから見た本当の右・左（Rコースでも同じ意味になるようにする） */
void adjusted(const route_step_t& c, float* deg, float* mm)
{
    *deg = c.deg;
    *mm  = c.mm;
    const float lr    = SC_COURSE_IS_L ? 1.0F : -1.0F;
    const float a_deg = lr * (float)GENCHI_S_ANGLE_X10 * 0.1F;
    const float sh_mm = lr * (float)GENCHI_S_SHIFT_MM;
    switch (c.adj) {
    case ADJ_S_ARC:
        /* 左に曲がるカーブ: 半径を 2mm 大きくすると、その先の直線が約 1mm 右へ動く */
        *mm  = c.mm + 2.0F * sh_mm;
        if (*mm < 100.0F) *mm = 100.0F;
        *deg = c.deg + a_deg;
        break;
    case ADJ_S_STRAIGHT:
        *deg = c.deg + a_deg;
        break;
    case ADJ_S_EXIT:
        *deg = c.deg - a_deg;
        break;
    case ADJ_S_BACK:
        if (c.type == RS_TURN) *deg = c.deg - a_deg;   /* 戻る曲がりも A の分だけ戻す */
        break;
    default:
        break;
    }
}

/* ---- 表（横 mm・距離 mm）から、プログラムの中で使う表（向き・角度）を作る ---- */
route_step_t g_plan[ROUTE_MAX_STEPS];

bool is_straight_row(route_step_type_t t)
{
    return t == RS_STRAIGHT || t == RS_S_CROSS || t == RS_FIND_LINE;
    /* RS_BACK_TO / RS_S_LINE は build_plan で別に扱う */
}

/* 「距離 走る間に 横 寄る」→ コースの向きからのずれ [deg] */
float offset_deg(const route_row_t& r)
{
    if (r.b <= 1.0F) return 0.0F;
    float s = r.a / r.b;
    if (s >  0.99F) s =  0.99F;
    if (s < -0.99F) s = -0.99F;
    return asinf(s) * 180.0F / PI_F;
}

/* 細切れの「直進→小さく曲がる→直進→…」を1本の直進にまとめる。
 *
 * なぜ要るか
 *   白に出たあと、あらかじめ決まっている帯の形（cut_plan_params の v[5..8]）の末尾が
 *   必ず付くので、合流の端数と合わせて 20〜60mm の行が3〜4個ならぶことがある。
 *   実測（CUT_X=450・CUT_X2=0）では 19/23/36/60mm の4つが続き、向きが ±7度 揺れていた。
 *   両端を結ぶ直線は通れる（タイヤ幅で余裕 +2mm）ので、1本にすれば素直に走れる。
 *
 * 安全側の条件（どれかを外れたらまとめない）
 *   ・まとめる区間は RS_STRAIGHT で始まり RS_STRAIGHT で終わる（向きの基準が決まる）
 *   ・間にある RS_TURN は 1つあたり CUT_MERGE_DEG_MAX 以下（大きく曲がる所は触らない）
 *   ・区間の合計の長さが CUT_MERGE_MM_MAX 以下（長い所は曲がりが効くので触らない）
 *   ・ADJ_NONE の行だけ（S字の出入りなど、特別な意味を持つ行は触らない）
 *   まとめた直進の向きは【区間の終わりの直進の向き】。そこから先の行の前提が変わらない。 */
static int merge_short_steps(int n)
{
#if CUT_MERGE_SHORT
    const float D2R = 3.14159265F / 180.0F;
    int w = 0;
    for (int i = 0; i < n; ) {
        if (g_plan[i].type != RS_STRAIGHT || g_plan[i].adj != ADJ_NONE) {
            if (w != i) g_plan[w] = g_plan[i];
            w++; i++; continue;
        }
        /* i から、直進で終わる最長の区間を探す */
        int end = i; float len = g_plan[i].mm; int turns = 0;
        for (int j = i + 1; j < n; j++) {
            const route_step_t& q = g_plan[j];
            if (q.adj != ADJ_NONE) break;
            if (q.type == RS_TURN) {
                const float ad = (q.deg < 0.0F) ? -q.deg : q.deg;
                if (ad > CUT_MERGE_DEG_MAX) break;
                const float al = q.mm * ad * D2R;          /* 円弧の長さ */
                if (len + al > CUT_MERGE_MM_MAX) break;
                len += al; turns++;
            } else if (q.type == RS_STRAIGHT) {
                if (len + q.mm > CUT_MERGE_MM_MAX) break;
                len += q.mm; end = j;
            } else break;
        }
        if (end > i && turns > 0) {                        /* まとめる価値がある */
            float sum = 0.0F;
            for (int k = i; k <= end; k++) {
                const route_step_t& q = g_plan[k];
                if (q.type == RS_TURN) {
                    const float ad = (q.deg < 0.0F) ? -q.deg : q.deg;
                    sum += q.mm * ad * D2R;
                } else sum += q.mm;
            }
            g_plan[w] = g_plan[end];                       /* 向きは区間の終わりに合わせる */
            g_plan[w].mm   = sum;
            g_plan[w].note = "細切れをまとめた直進";
            w++; i = end + 1; continue;
        }
        if (w != i) g_plan[w] = g_plan[i];
        w++; i++;
    }
    return w;
#else
    return n;
#endif
}

int build_plan(const route_row_t* rows, int n_rows)
{
    if (n_rows > ROUTE_MAX_STEPS) n_rows = ROUTE_MAX_STEPS;
    float base    = 0.0F;   /* いまの区間のコースの向き */
    float h_now   = 0.0F;   /* いまの機体の向き（予定） */
    float h_cross = 0.0F;   /* S字の直線（RS_S_CROSS）の向き。ADJ_S_BACK の番はここから曲がる */
    for (int i = 0; i < n_rows; i++) {
        const route_row_t& r = rows[i];
        route_step_t& o = g_plan[i];
        o.type = r.type;
        o.note = r.note;
        o.adj  = r.adj;
        o.mm   = r.b;
        o.deg  = 0.0F;
        if (r.adj == ADJ_S_BACK && (i == 0 || rows[i - 1].adj != ADJ_S_BACK)) {
            h_now = h_cross;            /* 8番から直接ここへ来る */
            base  = 0.0F;
        }
        if (is_straight_row(r.type)) {
            o.deg = base + offset_deg(r);
            h_now = o.deg;
            if (r.type == RS_S_CROSS) h_cross = o.deg;
        } else if (r.type == RS_TURN) {
            base = r.a;
            float h_end = base;
            if (i + 1 < n_rows && is_straight_row(rows[i + 1].type)) h_end = base + offset_deg(rows[i + 1]);
            o.deg = wrap180(h_end - h_now);   /* 本当に曲がる角度 */
            h_now = h_end;
        } else if (r.type == RS_FWD_TO) {
            o.deg = h_now;                    /* 向きはそのまま、前進で戻る */
        } else if (r.type == RS_BACK_TO) {
            o.deg = h_now;                    /* 向きはそのまま、バックで下がる */
        } else if (r.type == RS_S_LINE) {
            o.deg = r.a;                      /* S字の直線の向き [deg] */
            base  = 0.0F;
            h_now = r.a;
            h_cross = r.a;
        } else if (r.type == RS_SET_HEADING) {
            o.deg = r.a;                      /* 置いた向き [deg]（緑ショートカットは 180 ＝逆向き） */
            base  = r.a;
            h_now = r.a;
        } else {
            o.deg = r.a;
        }
    }
    return merge_short_steps(n_rows);
}


} /* namespace */

/* 黒線をつかみに行って（RS_FIND_LINE）見えないとき、内側の車輪を遅くして線の方へ曲がりながら探す（route_plan.h の ROUTE_FIND_SEEK） */
namespace {
int   fs_k  = -1;      /* 見ている番 */
bool  fs_on = false;   /* 曲がりながら探している */
float fs_mm = 0.0F;    /* 探し始めてから走った距離 [mm] */
float fs_h0 = 0.0F;    /* 探し始めの向き [deg] */
float fs_gr = 0.0F;    /* この番で緑の上を走った長さ [mm] */
bool  fa_on = false;   /* 黒が見えたあと、曲がって線の向きにそろえている */
float fa_h0 = 0.0F;    /* そろえ始めの向き [deg] */
float fa_r  = 0.0F;    /* そろえる円の半径 [mm] */
float fa_sg = 0.0F;    /* そろえる向き（＋1 時計回り ／ −1 反時計回り） */
float fa_d0 = 0.0F;    /* そろえ始めの st.dist */
float fs_up = 0.0F;    /* 前の周期の操舵（探す・そろえる間に、急に変えないため） */
bool  fs_uok = false;
bool  fc_seen = false; /* 線の右から黒が見えた（ROUTE_FIND_CROSS。越えるのを待っている） */
int   fc_min  = 255;   /* 黒が見えてからの一番暗い値 */
float fc_mm   = 0.0F;  /* 黒が見えてから走った距離 [mm] */
bool  sa_on = false;   /* S字の直線の終わりで黒に入ったあと、線の向きにそろえている（ROUTE_S_ALIGN） */
int   sa_k  = -1;      /* そろえている番 */
float sa_h0 = 0.0F;    /* そろえ始めの向き [deg] */
float sa_r  = 0.0F;    /* そろえる円の半径 [mm] */
float sa_d0 = 0.0F;    /* そろえ始めの st.dist */
/* 後ろ向きスタートの速さの山（ROUTE_GB_SMOOTH） */
bool  gb_on = false;   /* 使っている（バックの始め 〜 前進が全速になるまで） */
float gb_v  = 0.0F;    /* 指示している速さ [mm/s]（バックは −） */
float gb_a  = 0.0F;    /* 指示している加速 [mm/s²] */
float gb_ve = 0.0F;    /* 実際の速さの見込み [mm/s]（指示をモーターの遅れでならした値） */
bool  gb_brake = false;/* バックの減速に入った */
float gb_d  = 0.0F;    /* 下がる長さ [mm] */
float gb_p  = 0.0F;    /* 指示した速さで下がった長さ [mm] */

/* 今（指示の速さ v ＜ 0・加速 a）から減速を始めたとき、止まるまでに下がる長さ [mm]（下の減速と同じ計算をなぞる） */
float gb_brake_len(float v, float a)
{
    float s = 0.0F;
    for (int i = 0; i < 200 && v < 0.0F; i++) {
        a += ROUTE_GB_JERK_MMPS3 * DT;
        if (a > ROUTE_GB_ACC_MMPS2) a = ROUTE_GB_ACC_MMPS2;
        v += a * DT;
        if (v < 0.0F) s += -v * DT;
    }
    return s;
}

/* 目標の速さ vt へ、加速 A・加速の変え方 J を超えないように近づける */
void gb_track(float vt, float A, float J)
{
    const float dv = vt - gb_v;
    /* 今の加速のまま、加速を 0 に戻し終わるまでに変わる速さ（行き過ぎないうちに戻し始める） */
    const float stop_dv = gb_a * fabsf(gb_a) / (2.0F * J);
    float a_want;
    if (fabsf(dv) < 1e-3F) a_want = 0.0F;
    else if ((dv > 0.0F && stop_dv >= dv) || (dv < 0.0F && stop_dv <= dv)) a_want = 0.0F;   /* そろそろ加速をやめる */
    else a_want = (dv > 0.0F) ? A : -A;
    if (a_want > gb_a + J * DT) gb_a += J * DT;
    else if (a_want < gb_a - J * DT) gb_a -= J * DT;
    else gb_a = a_want;
    float v = gb_v + gb_a * DT;
    if ((dv > 0.0F && v > vt) || (dv < 0.0F && v < vt)) { v = vt; gb_a = 0.0F; }   /* 目標を越えない */
    gb_v = v;
}
}

/* S字の直線で、内側の角の障害物をよける量 [mm]（線の右が＋）。
 *   S字の直線は 3つの内側の角をかすめる（1つ目の角＝左・2つ目の△＝右・3つ目の△＝左。どこも余裕は 13〜20mm）。
 *   genchi.h の GENCHI_AVOID1〜3_MM の分だけ、その角から離れる向き（白の真ん中の方）へ寄る。0 の角は寄らない（直線のまま）。
 *   角と角の間は、なめらかにつなぐ（急に曲がらない）。はじめと終わり（線をつかむ所）は寄らない */
float s_avoid_offset(float s)
{
    static const float KS[5] = { ROUTE_AVOID_S0, ROUTE_AVOID_S1, ROUTE_AVOID_S2, ROUTE_AVOID_S3, ROUTE_AVOID_S4 };
    const float KO[5] = { 0.0F, (float)GENCHI_AVOID1_MM, -(float)GENCHI_AVOID2_MM, (float)GENCHI_AVOID3_MM, 0.0F };
    if (s <= KS[0] || s >= KS[4]) return 0.0F;
    for (int i = 0; i < 4; i++) {
        if (s <= KS[i + 1]) {
            const float t = (s - KS[i]) / (KS[i + 1] - KS[i]);
            return KO[i] + (KO[i + 1] - KO[i]) * t * t * (3.0F - 2.0F * t);   /* なめらかにつなぐ（両端で傾き 0） */
        }
    }
    return 0.0F;
}

/* 先に作っておく表のキャッシュ（route_prepare のコメント参照） */
static bool  g_prep_done = false;
static int   g_prep_n    = 0;
static int   g_prep_ct_k = -1;
static float g_prep_ct_x0 = 0.0F, g_prep_ct_y0 = 0.0F;

void route_prepare(void)
{
    if (g_prep_done) return;
    if (GENCHI_START_MODE == MODE_GREEN) {
        route_row_t cut_rows[CUT_PLAN_MAX_ROWS];
        cut_track_t trk = { -1, 0.0F, 0.0F };
        const int cut_n = cut_plan_build(cut_rows, (float)GENCHI_CUT_X_MM, &trk);
        g_prep_ct_k = trk.k; g_prep_ct_x0 = trk.x0; g_prep_ct_y0 = trk.y0;
        g_prep_n = build_plan(cut_rows, cut_n);        /* g_plan に書き込む */
    }
#if GENCHI_ROUTE_VARIANT == 1
    else g_prep_n = build_plan(ROUTE_PLAN_WHITE_B, ROUTE_PLAN_WHITE_B_N);
#else
    else g_prep_n = build_plan(ROUTE_PLAN_WHITE, ROUTE_PLAN_WHITE_N);
#endif
    g_prep_done = true;
}

void route_begin(route_state_t& st, bool enable)
{
    st.k          = 0;
    st.dist       = 0.0F;
    st.psi_off    = 0.0F;
    st.h_prev     = 0.0F;
    st.prev_herr  = 0.0F;
    st.herr_ready = false;
    st.found_fail = false;
    st.seen_black = false;
    st.soft_left  = 0.0F;
    fs_k          = -1;
    fs_on         = false;
    fa_on         = false;
    fs_uok        = false;
    sa_on         = false;
    fc_seen       = false;
    sa_k          = -1;
    gb_on         = false;
    gb_v          = 0.0F;
    gb_a          = 0.0F;
    gb_ve         = 0.0F;
    gb_brake      = false;
    ct_k          = -1;
    st.x         = ROUTE_GREEN_SIDE_MM;                 /* 置いた場所（緑ショートカットで使う） */
    st.y          = -(float)GENCHI_GREEN_PLACE_MM;
    /* 表は route_prepare() で先に作ってある（押す前に呼ぶ）。
     *   呼ばれていなければここで作る（そのぶん走り出しに待ちが出る）。 */
    route_prepare();
    ct_k = (GENCHI_START_MODE == MODE_GREEN && ROUTE_CUT_TRACK) ? g_prep_ct_k : -1;
    ct_x0 = g_prep_ct_x0; ct_y0 = g_prep_ct_y0;
    st.n  = g_prep_n;
    st.plan       = g_plan;
    /* MODE_WHITE（白から）・MODE_GREEN（緑ショートカット）だけ表で走る。MODE_LINE はふつうのライントレース */
    st.enabled    = enable && (GENCHI_START_MODE == MODE_WHITE || GENCHI_START_MODE == MODE_GREEN);
}

bool route_step(route_state_t& st, float dist_mm, float heading_deg, int ref, bool green,
                float* steer, int* drive, bool* rejoined, bool* lost_now)
{
    *rejoined = false;
    *lost_now = false;
    if (!st.enabled) return false;

    /* D: 曲がり始めを遅らせる（＋なら、進んだ距離を少なめに数える＝どれも少し長く走る） */
    const float d_corr = dist_mm * (1.0F - (float)GENCHI_TURN_LATER_PCT * 0.01F);
    st.dist += d_corr;
    const float psi = heading_deg - st.psi_off;            /* コースの向き [deg] */
    {
        /* 今どこにいるか（コースの座標 mm）。バック中は後ろへ進む */
        const route_step_type_t ty = st.plan[st.k].type;
        float sg = (ty == RS_BACK_TO) ? -1.0F : 1.0F;   /* RS_FWD_TO は前進 */
        if (ROUTE_GB_SMOOTH && gb_on) {
            /* 指示の速さをモーターの遅れでならした値（実際の速さの見込み）の向きで、前か後ろかを決める
             *   （前進に切り替えた直後は、まだ少し下がっている） */
            gb_ve += (gb_v - gb_ve) * (DT / (ROUTE_GB_LAG_S + DT));
            sg = (gb_ve < 0.0F) ? -1.0F : 1.0F;
            if (ty != RS_BACK_TO && sg < 0.0F) st.dist -= 2.0F * d_corr;   /* 前進の番の距離は、下がった分を引く */
        }
        const float pr = psi * PI_F / 180.0F;
        st.x += sg * d_corr * sinf(pr);
        st.y += sg * d_corr * cosf(pr);
    }
    const route_step_t& s = st.plan[st.k];
    const bool line_found = (ref < ROUTE_FOUND_REF) && !green;

    float href = 0.0F;   /* 目標の向き */
    bool  reverse = false;   /* RS_BACK_TO: バックで走る */
    float back_scale = 1.0F; /* RS_BACK_TO: バックの速さの割合（始めと終わりはゆっくり） */
    float steer_max  = ROUTE_STEER_MAX;
    float fwd_scale  = 1.0F;     /* RS_FWD_TO: 終わりに近づいたら遅くする */
    float ff   = 0.0F;   /* 曲がるための操舵（先回り） */
    bool  gb_ticked = false;   /* この周期に、もう速さの山を1歩進めた（バックの番で前進に切り替えた周期に、2回進めない） */

    switch (s.type) {
    case RS_TRACE_TO_END:
        return false;

    case RS_SET_HEADING:
        /* 置いた向きを基準にする（線と平行に置いてあれば、その向きが s.deg） */
        st.psi_off = heading_deg - s.deg;
        next_step(st, s.deg);
        return route_step(st, 0.0F, heading_deg, ref, green, steer, drive, rejoined, lost_now);

    default:
        break;
    }

    /* ---- ここから先は「自分で走る」番 ---- */
    const route_step_t& c = st.plan[st.k];
    float c_deg, c_mm;
    adjusted(c, &c_deg, &c_mm);   /* genchi.h の S・A を足した値 */

    switch (c.type) {
    case RS_STRAIGHT:
        href = c_deg;
        if (st.k == ct_k) {
            /* 緑の斜めの直進。今いる所（走ってきた道から計算）から、直進の終わり（予定）の点へ向かう。
             *   曲がりで行き過ぎたり、場所がずれたりしても、終点の方へまっすぐ向かい直す。
             *   長さは線の上で数える（終わる所は同じ）。終わりの近く（残り ROUTE_CUT_AIM_END_MM）は線の向きにそろえる */
            const float hr = c_deg * PI_F / 180.0F;
            const float ux = sinf(hr), uy = cosf(hr);        /* 線の向き */
            const float ex = ct_x0 + c_mm * ux, ey = ct_y0 + c_mm * uy;   /* 直進の終わり（予定） */
            const float s_on = (st.x - ct_x0) * ux + (st.y - ct_y0) * uy; /* 線の上での位置 [mm] */
            const float rem  = c_mm - s_on;
            if (rem > ROUTE_CUT_AIM_END_MM) {
                float d = wrap180(atan2f(ex - st.x, ey - st.y) * 180.0F / PI_F - c_deg);   /* 終わりの点の向き − 線の向き */
                if (d >  ROUTE_CUT_TRACK_MAX_DEG) d =  ROUTE_CUT_TRACK_MAX_DEG;
                if (d < -ROUTE_CUT_TRACK_MAX_DEG) d = -ROUTE_CUT_TRACK_MAX_DEG;
                href = c_deg + d;
            }
            if (s_on >= c_mm || st.dist >= c_mm + 150.0F) next_step(st, c_deg);
            break;
        }
        if (st.dist >= c_mm) next_step(st, c_deg);
        break;

    case RS_BACK_TO: {
        /* 向きはそのまま、車体の中心が y = 距離の欄 になるまでバック（置いた場所が変わっても同じ所まで下がる） */
        href    = c_deg;
        reverse = true;
        const float lo  = (float)ROUTE_BACK_MIN_PCT * 0.01F;
        /* 後ろ向き: 車体の後ろの端（バックで先頭になる端）がスタートラインを ROUTE_GREEN_BACK_OVER_MM 越えるまでだけバックする
         * （少しでも越えればスタートなので、それ以上は下がらない）。
         * 緑へ曲がる所（スタートラインの手前 GENCHI_GREEN_MINUS_MM）がそれより先なら、そこまでバックしてそのまま曲がる */
        float goal_y = -SC_ROBOT_REAR_MM + ROUTE_GREEN_BACK_OVER_MM;
        {
            float turn_y = -(float)GENCHI_GREEN_MINUS_MM;
            if (turn_y > ROUTE_GREEN_BACK_MAX_MM) turn_y = ROUTE_GREEN_BACK_MAX_MM;
            if (turn_y > goal_y) goal_y = turn_y;
        }
        if (c_mm != 0.0F) goal_y = c_mm;
        const float rem = goal_y - st.y;
        if (ROUTE_GB_SMOOTH) {
            /* その場所で速さがちょうど 0 になるように減速し（同じ強さのまま）、0 になった所で前進の加速へつなぐ。
             *   減速と前進の加速は同じ向きの力なので、切り替えで力が段にならない（止まってから押し直さない） */
            if (!gb_on) {
                /* 下がる長さを、始めに決める。曲がる所まで下がるときは ROUTE_GB_BACK_EXTRA_MM を足す
                 * （曲がり始めてもしばらく下がり続けるので、その分を足して、緑を横切る線を x に合わせる） */
                gb_on = true;
                gb_d  = ((rem > 0.0F) ? rem : 0.0F) + ((c_mm != 0.0F) ? ROUTE_GB_BACK_EXTRA_MM : 0.0F);
                gb_p  = 0.0F;
                /* 走り出しは ROUTE_GB_BACK_START_PCT からいきなり出す（0 から少しずつだと、モーターが動き出す出力に
                 *   届くまで止まったままで遅い） */
                gb_v  = -ROUTE_GB_V100_MMPS * ROUTE_GB_BACK_START_PCT * 0.01F;
                gb_a  = 0.0F;
            }
            const float vmax = ROUTE_GB_V100_MMPS * ROUTE_GB_BACK_MAX_PCT * 0.01F;
            const float A    = ROUTE_GB_ACC_MMPS2;
            /* 下がった長さは車輪の回転（st.dist）で数える。指示の積分で数えると、動き出すまでの分だけ実際は下がり足りない。
             *   モーターの遅れの分（見込みの速さ × 遅れ）と、ここから減速したときに止まるまでの長さを足して、減速を始める所を決める */
            if (gb_brake || st.dist + fabsf(gb_ve) * ROUTE_GB_LAG_S + gb_brake_len(gb_v, gb_a) >= gb_d) {
                /* 減速: 前向きの加速を ACC まで上げて、そのまま保つ（0 を過ぎたら前進の加速になる） */
                gb_brake = true;
                gb_a += ROUTE_GB_JERK_MMPS3 * DT;
                if (gb_a > A) gb_a = A;
                gb_v += gb_a * DT;
            } else {
                gb_track(-vmax, ROUTE_GB_BACK_ACC_MMPS2, ROUTE_GB_BACK_JERK_MMPS3);   /* 浮かない強さで、できるだけ速くバック */
            }
            if (gb_v < 0.0F) gb_p += -gb_v * DT;
            gb_ticked = true;
            reverse = true;
            if ((gb_brake && gb_v >= 0.0F) || st.dist > ROUTE_GREEN_BACK_MAX_MM + 30.0F) {   /* 減速して指示の速さが 0 を過ぎた ＝ 下がり終わり */
                next_step(st, c_deg);
                st.soft_left = 0.0F;
                reverse = false;
            }
            break;
        }
        const float lo0 = (float)ROUTE_BACK_START_PCT * 0.01F;   /* 走り出し側 */
        float g1 = lo0 + (1.0F - lo0) * (st.dist / ROUTE_BACK_ACCEL_MM);
        float g2 = lo + (1.0F - lo) * (rem / ROUTE_BACK_DECEL_MM);
        back_scale = (g1 < g2) ? g1 : g2;
        if (back_scale > 1.0F) back_scale = 1.0F;
        if (back_scale < lo)   back_scale = lo;
        if (rem <= 0.0F || st.dist > ROUTE_GREEN_BACK_MAX_MM + 30.0F) {
            next_step(st, c_deg);
            st.soft_left = ROUTE_SOFT_START_MM;
            reverse = false;
        }
        break;
    }

    case RS_FWD_TO: {
        /* バックのあと、向きはそのまま前進して、スタートラインの手前 GENCHI_GREEN_MINUS_MM まで戻る */
        href = c_deg;
        float back_to = (float)GENCHI_GREEN_MINUS_MM;
        if (back_to > ROUTE_GREEN_FWD_MAX_MM) back_to = ROUTE_GREEN_FWD_MAX_MM;
        if (back_to < 0.0F) back_to = 0.0F;
        float goal_y = -back_to;
        if (c_mm < -0.5F) goal_y = (c_mm > -ROUTE_GREEN_FWD_MAX_MM) ? c_mm : -ROUTE_GREEN_FWD_MAX_MM;   /* 表に書いた所まで */
        if (st.y <= goal_y || st.dist > 900.0F) {
            next_step(st, c_deg);
            st.soft_left  = gb_on ? 0.0F : ROUTE_SOFT_START_MM;   /* 止まりかけから、ゆっくり向きを変えて走り出す（速さの山のときは不要） */
            break;
        }
        if (gb_on) break;   /* 速さの山のまま、そのまま曲がる所まで（減速しないで曲がり始める） */
        {
            /* 終わりに近づいたら遅くする（そのあと大きく向きを変えるので、行き過ぎないように） */
            const float lo = (float)ROUTE_BACK_MIN_PCT * 0.01F;
            float g = lo + (1.0F - lo) * ((st.y - goal_y) / ROUTE_FWD_DECEL_MM);
            if (g > 1.0F) g = 1.0F;
            if (g < lo)   g = lo;
            fwd_scale = g;
        }
        break;
    }

    case RS_TURN: {
        const float sg    = (c_deg >= 0.0F) ? 1.0F : -1.0F;
        const float h_end = st.h_prev + c_deg;
        const float d_arc = st.dist;
        href = st.h_prev + sg * (d_arc / c_mm) * 180.0F / PI_F;   /* 進んだ距離ぶんだけ向きを変える */
        if ((sg > 0.0F && href > h_end) || (sg < 0.0F && href < h_end)) href = h_end;
        ff = sg * 100.0F * (CFG_LT1_SC_TREAD_MM * 0.5F) / (c_mm + CFG_LT1_SC_TREAD_MM * 0.5F);
        const bool reached = (sg > 0.0F) ? (psi >= h_end - 1.0F) : (psi <= h_end + 1.0F);
        const bool too_far = d_arc > fabsf(c_deg) * PI_F / 180.0F * c_mm + 80.0F;
        if (reached || too_far) next_step(st, h_end);
        break;
    }

    case RS_FIND_LINE: {
        href = c_deg;
        if (fs_k != st.k) { fs_k = st.k; fs_on = false; fs_mm = 0.0F; fs_gr = 0.0F; fa_on = false; fc_seen = false; fc_min = 255; fc_mm = 0.0F; }
        /* 線の右から線をつかみに行く番（向きが左＝マイナス）。線の右の縁で黒が見えた所でライントレースにすると、
         *   左の縁をなぞる PID が右の縁をなぞろうとして、右の白へ外れる（GENCHI_CUT_X_MM −160 など）。
         *   → 黒が見えたら、センサーが線の真ん中の黒（ROUTE_FIND_DEEP_REF 未満）に入るか、線を越えて左の縁に着くまで待ってから切り替える */
        const bool cross_mode = ROUTE_FIND_CROSS && c_deg < 0.0F && !ROUTE_TRACE_RIGHT;   /* 右の縁をなぞるときは、右の縁で見えた所がそのままなぞる縁 */
        if (cross_mode && fc_seen) {
            fc_mm += d_corr;
            if (!green && ref < fc_min) fc_min = ref;
            const bool at_left = fc_min < ROUTE_FIND_DEEP_REF && ref >= ROUTE_FOUND_REF && !green;   /* 黒を越えて左の縁に着いた */
            const bool in_mid  = !fa_on && ref < ROUTE_FIND_DEEP_REF && !green;                       /* 向きがそろっていて、真ん中の黒の上 */
            if (at_left || in_mid || fc_mm > ROUTE_FIND_CROSS_MAX_MM) {
                fa_on = false;
                fs_on = false;
                fc_seen = false;
                next_step(st, 0.0F);
                skip_back_steps(st);
                if (is_trace(st.plan[st.k].type)) { *rejoined = true; return false; }
                break;
            }
            if (!fa_on && fc_min >= ROUTE_FIND_DEEP_REF && ref >= ROUTE_PASSED_REF && !green) {
                fc_seen = false;   /* 右の縁をかすっただけで白に戻った → もう一度探す */
            }
        }
        if (fa_on) {
            /* 黒が見えたあと、センサーが線の左の縁に着くように曲がって、線の向き（0度）にそろえる（PID は使わない） */
            const float d = st.dist - fa_d0;
            float h = fa_h0 + fa_sg * (d / fa_r) * 180.0F / PI_F;
            if ((fa_sg > 0.0F && h > 0.0F) || (fa_sg < 0.0F && h < 0.0F)) h = 0.0F;
            href = h;
            ff = fa_sg * 100.0F * (CFG_LT1_SC_TREAD_MM * 0.5F) / (fa_r + CFG_LT1_SC_TREAD_MM * 0.5F);
            if (fabsf(psi) < ROUTE_FIND_ALIGN_EASE_DEG) ff *= fabsf(psi) / ROUTE_FIND_ALIGN_EASE_DEG;   /* 終わりは曲がる強さを少しずつ 0 に */
            steer_max = ROUTE_STEER_MAX;
            const bool done = fabsf(psi) < ROUTE_FIND_ALIGN_DONE_DEG || (fa_sg > 0.0F ? psi > 0.0F : psi < 0.0F) ||
                              d > fabsf(fa_h0) * PI_F / 180.0F * fa_r + 150.0F;
            if (done) {
                fa_on = false;
                if (!cross_mode) {
                    next_step(st, 0.0F);
                    skip_back_steps(st);
                    if (is_trace(st.plan[st.k].type)) { *rejoined = true; return false; }
                }
                /* cross_mode: 向きはそろった。まだ線を越えていなければ、下で少し左を向いて越えるのを待つ */
            }
            break;
        }
        if (cross_mode && fc_seen) {
            href = -ROUTE_FIND_CROSS_DEG;   /* 少し左を向いて、センサーが黒の真ん中か左の縁に着くまで進む */
            break;
        }
        if (ROUTE_FIND_SEEK) {
            /* ROUTE_FIND_SEEK_AFTER_MM 走っても黒が見えない、または緑に出た（線の外側の緑の方にいる）
             *   → 外側の車輪は 100 のまま、内側の車輪を遅くして、線の方へ曲がりながら早めに線をつかむ（黒が見えたら下でライントレースへ）。
             *   （まっすぐ探し続けると、青の手前でやっと線に乗ったり、外側の緑の縁をなぞったりする） */
            const float sg = (c_deg > 0.0F) ? 1.0F : -1.0F;   /* 線のある側へ曲がる（ふつうは左） */
            if (green) fs_gr += d_corr;
            const float after = (ROUTE_FIND_SEEK_AFTER_MM < c_mm) ? ROUTE_FIND_SEEK_AFTER_MM : c_mm;
            if (!fs_on && (st.dist > after || fs_gr > 15.0F)) {
                fs_on = true;
                fs_mm = 0.0F;
                fs_h0 = psi;
            }
            if (fs_on && !line_found) {
                fs_mm += d_corr;
                const float r = ROUTE_FIND_SEEK_R_MM;
                float h = fs_h0 + sg * (fs_mm / r) * 180.0F / PI_F;
                const float lim = sg * ROUTE_FIND_SEEK_MAX_DEG;   /* 線の向き（0度）からこの角度まで */
                const bool at_lim = (sg < 0.0F) ? (h <= lim) : (h >= lim);
                if (at_lim) h = lim;
                href = h;
                ff = at_lim ? 0.0F : sg * 100.0F * (CFG_LT1_SC_TREAD_MM * 0.5F) / (r + CFG_LT1_SC_TREAD_MM * 0.5F);
                steer_max = ROUTE_STEER_MAX;
            }
        }
        if (ROUTE_FIND_SEEK && fs_on && line_found && fabsf(psi) >= ROUTE_FIND_ALIGN_MIN_DEG) {
            /* 曲がって探していて黒が見えた（センサーは線の右の縁＝入ってきた側の縁）。急な角度のままライントレースにすると
             *   左右に大きく振れるので、曲がって線の向きにそろえてから始める。
             *   センサーが「入ってきた側の縁」から「反対側の縁」に着いたときに向きが 0度になる半径
             *     R ＝ (線の幅 ＋ センサーの前の長さ × sin 角度) ÷ (1 − cos 角度) */
            const float th = fabsf(psi) * PI_F / 180.0F;
            const float shift = ROUTE_TRACE_RIGHT ? 0.0F : 2.0F * ROUTE_LINE_HALF_MM;   /* 右の縁をなぞるときは、見えた右の縁に残す */
            float r = (shift + ROUTE_SENSOR_AHEAD_MM * sinf(th)) / (1.0F - cosf(th));
            if (r < ROUTE_FIND_ALIGN_R_MIN) r = ROUTE_FIND_ALIGN_R_MIN;
            if (r > ROUTE_FIND_ALIGN_R_MAX) r = ROUTE_FIND_ALIGN_R_MAX;
            fa_on = true; fa_h0 = psi; fa_r = r; fa_sg = (psi < 0.0F) ? 1.0F : -1.0F; fa_d0 = st.dist;
            fs_on = false;
            if (cross_mode) { fc_seen = true; fc_min = ref; fc_mm = 0.0F; }
            href = psi;
            break;
        }
        if (line_found && st.dist > 30.0F && cross_mode) {
            /* 線の右の縁で黒が見えた。まだ切り替えない（上で、黒の真ん中か左の縁に着いたら切り替える） */
            fc_seen = true; fc_min = ref; fc_mm = 0.0F;
            if (psi > -ROUTE_FIND_CROSS_DEG) href = -ROUTE_FIND_CROSS_DEG;
            else                              href = psi;
            break;
        }
        if (line_found && st.dist > 30.0F) {
            next_step(st, c_deg);
            skip_back_steps(st);
            /* 次がライントレースなら切り替える。次が「直進・曲がる」なら、
             * 線を見つけた場所を目印にして、そのまま次の番を走る（線には乗らない） */
            if (is_trace(st.plan[st.k].type)) {
                *rejoined = true;
                return false;
            }
        }
        else if ((ROUTE_FIND_SEEK ? (fs_mm > ROUTE_FIND_SEEK_MAX_MM) : (st.dist > c_mm)) ||
                 st.dist > c_mm + ROUTE_FIND_SEEK_MAX_MM + ROUTE_FIND_CROSS_MAX_MM) {   /* かすって探し直しを繰り返しても、ここで終わる */
            /* 見つからなかった（ROUTE_FIND_SEEK のときは、曲がりながら ROUTE_FIND_SEEK_MAX_MM 探しても見えなかったとき） */
            next_step(st, c_deg);
            skip_back_steps(st);
            st.found_fail = true;
            if (is_trace(st.plan[st.k].type)) {
                *rejoined = true;
                *lost_now = true;
                return false;
            }
        }
        break;
    }

    case RS_S_CROSS:
    case RS_S_LINE: {
        /* S字の直線。途中で線を2回横切るが無視し、
         * 終わりの ROUTE_S_WINDOW_MM で最後の黒線を「横切り終わったら」（黒→白）次の番へ
         * （＝線の右に出た。次の番で左に曲がって、右から線をつかむ）。
         * 距離 まで行っても黒を見なかったら、線の手前（右）で外れている →
         * ADJ_S_BACK の番（大きく左に曲がって線を探す）へ。前の版のように緑へ真っすぐ出ていかない。
         * RS_S_LINE: 決まった「見えない線」（点 ROUTE_S_LINE_X/Y・向き）に乗って走る。
         *   どこから来ても、その線に寄っていく。距離は線の上での位置で数える。 */
        float s_now = st.dist;
        href = c_deg;
        if (sa_k != st.k) { sa_k = st.k; sa_on = false; }
        if (sa_on) {
            /* 黒に入ったあと、左（反時計回り）に曲がって線の向き（0度）にそろえる。そろったらライントレースへ（ROUTE_S_ALIGN） */
            const float d = st.dist - sa_d0;
            float h = sa_h0 - (d / sa_r) * 180.0F / PI_F;
            if (h < 0.0F) h = 0.0F;
            href = h;
            ff = -100.0F * (CFG_LT1_SC_TREAD_MM * 0.5F) / (sa_r + CFG_LT1_SC_TREAD_MM * 0.5F);
            if (fabsf(psi) < ROUTE_FIND_ALIGN_EASE_DEG) ff *= fabsf(psi) / ROUTE_FIND_ALIGN_EASE_DEG;   /* 終わりは曲がる強さを少しずつ 0 に */
            steer_max = ROUTE_STEER_MAX;
            const bool done = psi < ROUTE_FIND_ALIGN_DONE_DEG ||
                              d > sa_h0 * PI_F / 180.0F * sa_r + 150.0F;
            if (done) {
                sa_on = false;
                next_step(st, 0.0F);
                while (st.k < st.n - 1 && !is_trace(st.plan[st.k].type)) st.k++;
                if (is_trace(st.plan[st.k].type)) { *rejoined = true; return false; }
            }
            break;
        }
        if (c.type == RS_S_LINE) {
            const float hr = c_deg * PI_F / 180.0F;
            const float ddx = sinf(hr), ddy = cosf(hr);       /* 線の向き */
            const float nx  = cosf(hr), ny = -sinf(hr);       /* 線の右 */
            const float sh  = (SC_COURSE_IS_L ? 1.0F : -1.0F) * (float)GENCHI_S_SHIFT_MM;   /* S: 右へずらす */
            const float px  = ROUTE_S_LINE_X + nx * sh;
            const float py  = ROUTE_S_LINE_Y + ny * sh;
            const float e   = (st.x - px) * nx + (st.y - py) * ny;   /* 線から右へのずれ [mm] */
            s_now = (st.x - px) * ddx + (st.y - py) * ddy;          /* 線の上での位置 [mm] */
            /* 障害物をよける（genchi.h の GENCHI_AVOID1〜3_MM）。先読みした所のよける量を目標にして追う */
            const float o_look = s_avoid_offset(s_now + ROUTE_S_LINE_LOOK_MM);
            float corr = atan2f(e - o_look, ROUTE_S_LINE_LOOK_MM) * 180.0F / PI_F;
            if (corr >  60.0F) corr =  60.0F;
            if (corr < -60.0F) corr = -60.0F;
            href = c_deg - corr;
        }
        if (s_now >= c_mm - ROUTE_S_WINDOW_MM) {
            /* 直線は線を左から右へ横切る。なぞる縁に着いた所で、そのままライントレースへ
             *   左の縁（ROUTE_TRACE_RIGHT 0）＝ 黒に入った所 ／ 右の縁（ROUTE_TRACE_RIGHT 1）＝ 黒を越えて白に戻りかけた所 */
            const bool s_hit = ROUTE_S_DIRECT_TRACE &&
                               (ROUTE_TRACE_RIGHT ? (st.seen_black && !line_found && ref >= ROUTE_FOUND_REF && !green)
                                                  : line_found);
            if (s_hit) {
                /* 前は線を右へ越え終わってから左へ曲がり、もう一度線をつかみに行っていた（その切り替えでぶれていた） */
                if (ROUTE_S_ALIGN && psi >= ROUTE_FIND_ALIGN_MIN_DEG) {
                    /* 直進の角度のままライントレースにすると、次の周期にはセンサーが線の右の白に出ていることがあるので、
                     *   先に左へ曲がって線の向きにそろえる。センサーが黒に入った所に残る半径にする（route_plan.h の ROUTE_S_ALIGN） */
                    const float th = psi * PI_F / 180.0F;
                    float r = (ROUTE_S_ALIGN_SHIFT_MM + ROUTE_SENSOR_AHEAD_MM * sinf(th)) / (1.0F - cosf(th));
                    if (r < ROUTE_FIND_ALIGN_R_MIN) r = ROUTE_FIND_ALIGN_R_MIN;
                    if (r > ROUTE_FIND_ALIGN_R_MAX) r = ROUTE_FIND_ALIGN_R_MAX;
                    sa_on = true; sa_h0 = psi; sa_r = r; sa_d0 = st.dist;
                    st.seen_black = true;
                    href = psi;
                    break;
                }
                next_step(st, c_deg);
                while (st.k < st.n - 1 && !is_trace(st.plan[st.k].type)) st.k++;
                if (is_trace(st.plan[st.k].type)) { *rejoined = true; return false; }
                break;
            }
            if (line_found) {
                st.seen_black = true;
            } else if (st.seen_black && ref >= ROUTE_PASSED_REF && !green) {
                next_step(st, c_deg);              /* ふつうはここ */
                break;
            }
        }
        if ((s_now >= c_mm && !st.seen_black) || s_now >= c_mm + 150.0F || st.dist > c_mm + 2000.0F) {
            next_step(st, c_deg);
            while (st.k < st.n - 1 && st.plan[st.k].adj != ADJ_S_BACK && !is_trace(st.plan[st.k].type)) st.k++;
            st.found_fail = true;                  /* 結果に「N」が出る＝S字で線を横切れなかった */
            if (is_trace(st.plan[st.k].type)) { *rejoined = true; *lost_now = true; return false; }
        }
        break;
    }

    default:
        /* ライントレースの番に入った（最後の番など） */
        *rejoined = true;
        return false;
    }

    /* 番が変わってライントレースになった直後 */
    if (is_trace(st.plan[st.k].type)) {
        *rejoined = true;
        return false;
    }

    /* ---- 向きの制御（外側の車輪がちょうど100になる） ---- */
    const float herr = wrap180(href - psi);
    const float dh   = st.herr_ready ? (herr - st.prev_herr) / DT : 0.0F;
    st.prev_herr  = herr;
    st.herr_ready = true;
    float u = ROUTE_KH * herr + ROUTE_KD * dh + ff;
    /* 直進の番（RS_STRAIGHT と、S字の直線の RS_S_LINE）で、向きのずれが ROUTE_STRAIGHT_DB_DEG より小さいときは操舵 0
     *   （左右の車輪とも 100。ジャイロの細かい揺れで内側の車輪が下がらない）。S字の直線は、横のずれも向きに入っているので、
     *   線から離れれば寄せる */
    if ((c.type == RS_STRAIGHT || (c.type == RS_S_LINE && !sa_on)) && st.plan[st.k].type == c.type &&
        ff == 0.0F && fabsf(herr) < ROUTE_STRAIGHT_DB_DEG) u = 0.0F;
    if (u >  steer_max) u =  steer_max;
    if (u < -steer_max) u = -steer_max;
    if (ROUTE_FIND_SEEK && fs_uok && (fs_on || fa_on)) {
        /* 探す・そろえる間は、操舵を少しずつ変える（反時計回りに探している所から、時計回りにそろえるときに、かくっとしない） */
        if (u > fs_up + ROUTE_FIND_U_STEP) u = fs_up + ROUTE_FIND_U_STEP;
        if (u < fs_up - ROUTE_FIND_U_STEP) u = fs_up - ROUTE_FIND_U_STEP;
    }
    fs_up  = u;
    fs_uok = true;
    if (reverse) {
        /* バック: 左右とも後ろへ。向きの直し方（左右の差）は前進と同じ */
        const float pw = gb_on ? (-gb_v / ROUTE_GB_V100_MMPS * 100.0F)        /* 速さの山 */
                               : (float)ROUTE_BACK_POWER * back_scale;
        if (u >  pw) u =  pw;
        if (u < -pw) u = -pw;
        *steer = u;
        *drive = -(int)(pw - fabsf(u));
    } else if (gb_on) {
        /* 前進（バックの減速から続けて）: 速さを 0 から上げる。曲がる強さも同じ割合にして、円の大きさを変えない */
        if (!gb_ticked) gb_track(ROUTE_GB_V100_MMPS, ROUTE_GB_ACC_MMPS2, ROUTE_GB_JERK_MMPS3);
        const float f = gb_v / ROUTE_GB_V100_MMPS;
        *steer = u * f;
        *drive = (int)((float)(100 - (int)fabsf(u)) * f);
        if (gb_v >= ROUTE_GB_V100_MMPS - 0.5F) gb_on = false;   /* 全速になったら、ふだんの走りへ */
    } else {
        u *= fwd_scale;
        float drv = (float)(100 - (int)fabsf(u)) * fwd_scale;
        if (st.soft_left > 0.0F) {
            /* バックのあと: 速さを少しずつ上げる（操舵も同じ割合にして、曲がる半径は変えない） */
            const float lo = (float)ROUTE_SOFT_MIN_PCT * 0.01F;
            const float f  = lo + (1.0F - lo) * (1.0F - st.soft_left / ROUTE_SOFT_START_MM);
            drv *= f;
            u   *= f;
            st.soft_left -= dist_mm;
        }
        *steer = u;
        *drive = (int)drv;
    }
    return true;
}