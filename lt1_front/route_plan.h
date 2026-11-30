#ifndef ROUTE_PLAN_H
#define ROUTE_PLAN_H

/* ============================================================================
 *  近道の走り方（スタート〜青#1）を「直進・曲がる・線をなぞる」の表で書く  10/8 夜 mm 版
 * ----------------------------------------------------------------------------
 *  下の表を上から順に実行する。直進は「何mm走る間に、横へ何mm寄るか」で書く（角度は書かない）。
 *
 *  【直進の行】（RS_STRAIGHT / RS_S_CROSS / RS_FIND_LINE）
 *      横 [mm] : 距離 を走る間に、横へ何mm寄るか。右が＋、左が−。0 ならコースの向きにまっすぐ。
 *      距離 [mm]: 走る長さ。
 *      「横」の基準は、その区間のコースの向き（すぐ上の「曲がる行」の向き。最初の行は 0 ＝スタートの線の向き）。
 *      右・左は、その区間を走っているロボットから見た右・左。
 *  【曲がる行】（RS_TURN）
 *      向き [度]: 曲がったあとのコースの向き（0 / 90 / 180）。コースの形なので触らない。
 *                 本当に曲がる角度は、次の直進の「横」から自動で決まる。
 *      半径 [mm]: 曲がる円の半径。小さいほど角の内側ぎりぎりを回る。
 *  【向き】スタート直後の直線の向きが 0 度、右回りが＋（1回目の右折のあと 90、2回目のあと 180）。
 *
 *  【症状 → どこを何mm変えるか】（10mmずつ。1回に1つ）
 *    ・1番の直進で、右（ピンク側・内側の緑）に寄る    → 1番の 横 を −
 *    ・1回目の右折が早い（内側の緑に乗る）            → 1番の 距離 を ＋
 *    ・3番（右折のあとの直進）が内側の緑に寄る        → 3番の 横 を −
 *      3番が全体に内側の緑に近い                      → 1番の 距離 を ＋（右折が遅くなり、3番が外へ）
 *    ・2回目の右折で内側の緑に乗る                    → 3番の 距離 を ＋
 *    ・5番（斜めの直進）が進行方向の右に寄る          → 5番の 横 を −
 *    ・1つ目の左折（6番）で内側の緑に乗る              → 5番の 距離 を ＋
 *    ・S字の直線                                      → genchi.h の S（mm）と A をそのまま使う
 *  ※ 横を変えると、そのあとの道も少しずつ動く（向きが変わるため）。
 *    大きく変えるときは、次の区間の 横 か 距離 で戻す。
 *
 *  【スタートの置き方：白から（genchi.h で MODE_WHITE）】
 *    右のタイヤの外側を、ピンクの START の縁に合わせる（すき間 0〜5mm）。ピンクの縁と平行に。
 *    センサーはスタートラインの20〜30mm手前。置いたら1〜2秒動かさない（ジャイロの準備）。
 *    競技規約: スタートエリア＝スタートライン手前の白と黒線の部分。はみ出さないこと。
 *    置く場所は「初期情報」としてソフトと一緒に提出が必要（規約 3.5 / 関連文書 2.10.1）。
 *  【線から（genchi.h で MODE_LINE）】この表は使わない。最初から最後までライントレース。
 *    センサーを左エッジ（表示51付近）、スタートラインの20mm手前に置く。
 *
 *  【番号】結果表示の「P」と同じ。白から（表 A）は最後の 13、緑（表 C）は最後の 11 まで行けば正常。
 * ========================================================================== */

#include <stdint.h>
#include <math.h>   /* fabsf（cut_plan_build で使う） */
#include "genchi.h"   /* 現地調整（スタートのしかた・S字の直線のずらし など） */

enum route_step_type_t {
    RS_STRAIGHT,        /* 直進（横 mm・距離 mm） */
    RS_TURN,            /* 曲がる（向き 度・半径 mm） */
    RS_FIND_LINE,       /* 直進しながら線を探す（横 mm・距離 mm＝探す上限）。見つけたら次の番へ */
    RS_TRACE_TO_END,    /* 最後まで（青#1で止まるまで）ライントレース */
    RS_SET_HEADING,     /* 走り出す前に「今の機体の向き＝ 0度」とジャイロに教える（線に平行に置くこと） */
    RS_S_CROSS,         /* S字の直線。終わりの350mmで線を横切り終わったら（黒→白）次の番へ。
                           横切れなかったら ADJ_S_BACK の番（左へ戻る）へ */
    RS_BACK_TO,         /* バックで、車体の中心が y = 距離の欄 [mm] になるまで下がる。距離の欄が 0 なら genchi.h の BACK だけ下がる */
    RS_S_LINE,          /* S字の直線（向き [度]・距離 [mm]）。決まった「見えない線」に乗って走る。あとは RS_S_CROSS と同じ */
    RS_FWD_TO           /* 向きはそのまま前進して、スタートラインの手前 genchi.h の GENCHI_GREEN_MINUS_MM まで戻る */
};

/* genchi.h の S・A で動かす番の印（ふつうは書かない＝ADJ_NONE） */
enum route_adj_t {
    ADJ_NONE = 0,
    ADJ_S_ARC,          /* S字の直線につなぐカーブ（S で半径、A で終わりの向きが変わる） */
    ADJ_S_STRAIGHT,     /* S字の直線（A で向きが変わる） */
    ADJ_S_EXIT,         /* S字の直線のあとのカーブ（A の分だけ曲がる量を戻す） */
    ADJ_S_BACK          /* S字で線を横切れなかったときだけ使う番（ふつうは飛ばす。曲がりは A の分を戻す） */
};

/* 表の1行（ここに書く） */
struct route_row_t {
    route_step_type_t type;
    float a;            /* 直進: 横 [mm]（右＋）／ 曲がる: 向き [度] */
    float b;            /* 直進: 距離 [mm]       ／ 曲がる: 半径 [mm] */
    const char* note;
    route_adj_t adj;    /* ふつうは ADJ_NONE */
};

/* 走り方の表（ここを書き換える） 
 *  走り方は genchi.h の GENCHI_START_MODE で選ぶ（ここでは選ばない）:
 *    MODE_WHITE : 線の右側（内側）の白から、ライントレースせずにスタート（表 A）
 *    MODE_GREEN : 緑ショートカット（逆向きに置いてバックでスタート、緑の上を1つ目のラップへ）（表 C）
 *    MODE_LINE  : 線から、ふつうのライントレース（表は使わない）
 *  表 A と表 C は別々（表 C は置いた場所から自動で道を計算する）。 */

/* 表 A：白からスタート（MODE_WHITE）。実機で決めた値 */
static const route_row_t ROUTE_PLAN_WHITE[] = {
    /*  種類                   横/向き   距離/半径   説明 */
    { RS_SET_HEADING,          0.0F,     0.0F, "0 置いた向き（ピンクの縁と平行）を0度にする。ライントレースはしない", ADJ_NONE },
    { RS_STRAIGHT,             0.0F,   550.0F, "1 550mm まっすぐ", ADJ_NONE },
    { RS_TURN,                90.0F,   160.0F, "2 1回目の右折。ちょうど90度（半径160の円で曲がる。走る長さは約250mm）", ADJ_NONE },
    { RS_STRAIGHT,             0.0F,   390.0F, "3 390mm まっすぐ（線と平行）", ADJ_NONE },
    { RS_TURN,               180.0F,   120.0F, "4 2回目の右折（約57度。半径120）", ADJ_NONE },
    { RS_STRAIGHT,          -300.0F,   550.0F, "5 斜めの直進。550mm 走る間に左へ300mm（約33度）", ADJ_NONE },
    { RS_TURN,                90.0F,   120.0F, "6 1つ目の左折（コースの向き 90度へ。半径120）", ADJ_NONE },
    { RS_TURN,                 0.0F,   630.0F, "7 そのまま内側の緑に沿って大きく左に回る（コースの向き 0度へ。半径630）", ADJ_S_ARC },
    { RS_S_CROSS,            648.0F,  1300.0F, "8 S字の直線。1300mm 走る間に右へ648mm（約29.9度）。950〜1300mmで最後の黒線を横切ったら9番へ、横切れなければ11番へ", ADJ_S_STRAIGHT },
    { RS_TURN,                 0.0F,   120.0F, "9 線の右に出たら、左に曲がる（約35度）", ADJ_S_EXIT },
    { RS_FIND_LINE,          -22.2F,   250.0F, "10 250mm 走る間に左へ22.2mm（約5.1度）。右から線をつかんでライントレースへ", ADJ_NONE },
    { RS_TURN,                 0.0F,   120.0F, "11 （8番で線を横切れなかったときだけ）大きく左に曲がる（約55度）", ADJ_S_BACK },
    { RS_FIND_LINE,         -212.1F,   500.0F, "12 （8番で線を横切れなかったときだけ）500mm 走る間に左へ212.1mm（約25.1度）。右から線をつかむ", ADJ_S_BACK },
    { RS_TRACE_TO_END,         0.0F,     0.0F, "13 そこからライントレース（青#1まで）", ADJ_NONE },
};

/* 表 B：白の帯の中だけを通る経路（シミュレーションで探した案。genchi.h の GENCHI_ROUTE_VARIANT=1 で使う）
 *  表 A との違い: 帯の縁からの余裕を広げた（規約の見本マップ＋ラリーの機体寸法でのシミュレーションで、
 *  表 A は5〜8番で緑に最大約65mm乗るのに対し、表 B は通常時で約4mm・向き1度やジャイロ1%の誤差があっても約15mm）。
 *  青まで約0.4秒遅くなる（推定 9.8秒 → 10.2秒）。完全に白の中に収まる保証はない。実機で
 *  どの行で縁に寄るかを確かめてから採用すること。 */
static const route_row_t ROUTE_PLAN_WHITE_B[] = {
    /*  種類                   横/向き   距離/半径   説明 */
    { RS_SET_HEADING,          0.0F,     0.0F, "0 置いた向きを0度にする", ADJ_NONE },
    { RS_STRAIGHT,            -2.8F,   561.9F, "1 まっすぐ（少し左へ）", ADJ_NONE },
    { RS_TURN,                90.0F,   136.2F, "2 1回目の右折。ちょうど90度（半径136）", ADJ_NONE },
    { RS_STRAIGHT,             0.0F,   417.3F, "3 まっすぐ", ADJ_NONE },
    { RS_TURN,               180.0F,   119.1F, "4 2回目の右折（半径119）", ADJ_NONE },
    { RS_STRAIGHT,          -204.0F,   561.3F, "5 斜めの直進（表 A より角度をゆるく）", ADJ_NONE },
    { RS_TURN,                90.0F,   115.6F, "6 1つ目の左折（半径116）", ADJ_NONE },
    { RS_TURN,                 0.0F,   608.4F, "7 大きく左に回る（半径608）", ADJ_S_ARC },
    { RS_S_CROSS,            639.4F,  1253.9F, "8 S字の直線。黒線を横切ったら9番へ、横切れなければ11番へ", ADJ_S_STRAIGHT },
    { RS_TURN,                 0.0F,   155.0F, "9 線の右に出たら、左に曲がる", ADJ_S_EXIT },
    { RS_FIND_LINE,          -16.7F,   250.0F, "10 右から線をつかんでライントレースへ", ADJ_NONE },
    { RS_TURN,                 0.0F,   120.0F, "11 （8番で線を横切れなかったときだけ）左に曲がる", ADJ_S_BACK },
    { RS_FIND_LINE,         -212.1F,   500.0F, "12 （8番で線を横切れなかったときだけ）右から線をつかむ", ADJ_S_BACK },
    { RS_TRACE_TO_END,         0.0F,     0.0F, "13 そこからライントレース（青#1まで）", ADJ_NONE },
};

/* 表 D：緑ショートカット（MODE_GREEN のとき）。
 *  genchi.h の GENCHI_CUT_X_MM（緑を横切る位置 x）から、ロボットの中（route_begin のとき）で自動で作る。手で表を書く必要はない。
 *   ① 置き方（x で決まる）… x が 0〜50 は前向き、−175〜0 くらいは後ろ向きに置く（後ろ向きは少しバックしてスタートを成立させる）。②（x=75〜650）は前向き
 *   ② 緑へ曲がる → 緑を横切る直進（ここだけ緑に入ってよい）→ 直進のあとは緑に出ない形（曲がり→直進→曲がり→直進。x ごとの数字 CUT_KNOT_V）
 *      → 見えない線に乗る（RS_S_LINE）→ 9番以降は表 A と同じ（S字以降は x によらず同じ動き）
 *  x ごとの数字は、シミュレーションで探した値。 */
#define CUT_PLAN_MAX_ROWS (20)   /* 作る表の行数の上限（ROUTE_MAX_STEPS と同じ） */
/* 緑の中で寄る（genchi.h の GENCHI_CUT_X2_MM・GENCHI_CUT_SHIFT_X_MM。書かなければ寄らない）
 * 始点（GENCHI_CUT_X_MM）と終点（GENCHI_CUT_X2_MM）の2つだけでもよい。SHIFT_X を書かなければ、
 *        緑に入ったらすぐ、終点へ向かってまっすぐ斜めに進む（中継点なし）。SHIFT_X を書くと、その X で寄る（中継点あり） */
#ifndef GENCHI_CUT_X2_MM
#define GENCHI_CUT_X2_MM      GENCHI_CUT_NONE   /* 終点（出る所）。GENCHI_CUT_NONE ＝ 入る所と同じ（まっすぐ横切る） */
#endif
#ifndef GENCHI_CUT_SHIFT_X_MM
#define GENCHI_CUT_SHIFT_X_MM GENCHI_CUT_NONE   /* 中継点: 寄る所（寄るのの真ん中）の X [mm]。NONE ＝ 中継点なし（始点から終点へまっすぐ） */
#endif
#define CUT_SHIFT_R_MM        (58.5F)           /* 寄るときと、白に出てから戻るときに曲がる円の半径 [mm]。
                                                 * 58.5 はトレッド117の半分＝内輪が止まる最小半径。
                                                 *   白側の戻り（cut_edge_plan）もこの半径を使う。鋭く曲がるほど回り込みが減る */
#define CUT_SHIFT_DEG_MAX     (45.0F)           /* 寄るときに曲がるいちばん大きい角度 [度] */

/* 帯の経路（x>=75）で、緑へ入る最初の右折の半径 [mm]。
 *   当てるのは「const float rf = is_band(x) ? … 」の3か所だけ。斜めに寄る枝などで使う
 *     ほかの3か所（rf2・rin）まで変えると、x=100 と x=600 が遅くなり（+0.14s / +0.12s）、
 *     x=600 では緑への余裕も -40.3 → -51.5mm に悪化する。実測で確認。
 *   4.0 の帯の表の値（vin[9]。x=450 なら160mm）を使っていたが、大きく回り込むぶん
 *   外側のタイヤが早く緑に乗っていた。最小半径（トレッド117の半分＝内輪が止まる）にすると、
 *   タイヤが緑に触れ始める位置を 86〜91mm 遅らせられる＝空けておく範囲がそのぶん短くなる。
 *   障害物をよける安全性を優先して採用。x=200/300 では 0.05秒ほど遅くなる。
 *   CUT_BAND_ENTRY_R_NONE を 1 にすると表の値（vin[9]）に戻る。 */
/* まっすぐ横切るとき（X2 なし、または X2 ＝ X）、緑を横切る直進を X ＝ この値 [mm] まで延ばしてから曲がる。
 *   書かなければ 706（内側の緑と白の境目の直線の延長）。GENCHI_CUT_X_MM・X2_MM を変えるだけで、
 *   いつも境目の延長の上で曲がり始める。シミュでは X −350〜−100 で緑への余裕が増え（例 −200: 最悪 −11 → +10mm）、
 *   タイムは 0.01〜0.07 秒遅くなるだけ。もっと手前で曲がる形にするときは GENCHI_CUT_NONE を書く。
 *   効くのは後ろ向きに置くとき（GENCHI_CUT_X_MM が 0 より小さい）だけ。前向き（0 以上）では何もしない。
 *     X ≥ 75 で 706 まで延ばすと、白い帯の中の道がずれて緑に 3〜22cm 出た（シミュレーション） */
#ifndef GENCHI_CUT_TURN_AT_X_MM
#define GENCHI_CUT_TURN_AT_X_MM (706)
#endif
#ifndef CUT_BAND_ENTRY_R_NONE
#define CUT_BAND_ENTRY_R_NONE (0)
#endif
#if CUT_BAND_ENTRY_R_NONE
#define CUT_BAND_ENTRY_R(vv)  (vv)
#else
#define CUT_BAND_ENTRY_R(vv)  (58.5F)
#endif
/* 細切れの行を1本の直進にまとめる（route_plan.cpp の merge_short_steps）。0 でまとめない */
#ifndef CUT_MERGE_SHORT
#define CUT_MERGE_SHORT       (1)
#endif
#define CUT_MERGE_DEG_MAX     (12.0F)           /* まとめてよい曲がりの大きさ [度]（1つあたり） */
#define CUT_MERGE_MM_MAX      (300.0F)          /* まとめてよい区間の合計の長さ [mm] */
#define CUT_SHIFT_LD_MIN_MM   (30.0F)           /* 斜めの直進のいちばん短い長さ [mm] */
#ifndef CUT_DIRECT_SETTLE_MM
#define CUT_DIRECT_SETTLE_MM  (2.0F)            /* 中継点なしのとき、終点で向き 90度に戻ったあとの直進 [mm]（2 以上。1 以下だと向きが使われない） */
#endif
#define CUT_SHIFT_SIDE_MM     (92.0F)           /* 置いた横の位置（ROUTE_GREEN_SIDE_MM と同じ値） */
#define CUT_GREEN_EDGE_MM     (161.0F)          /* ピンクの縁（緑に入る所）の X [mm] */
#ifndef CUT_END_AT_EDGE
#define CUT_END_AT_EDGE       (1)               /* 中継点なしのとき、終点を緑と白の境目 (X 700, X2) にして、そこまで緑の中はまっすぐ（0 ＝ 使わない） */
#endif
#define CUT_TIRE_HALF_MM      (80.0F)           /* 車軸の真ん中から、タイヤの外側まで [mm]（白の中で曲がるとき、タイヤが緑に出ないか見る） */
#define CUT_EDGE_PAST_MM      (0.0F)            /* 終点を境目からさらに白の側へずらす量 [mm] */
#ifndef CUT_EDGE_TURN_W
#define CUT_EDGE_TURN_W       (400.0F)
#endif
#define CUT_EDGE_AFTER_MM     ((GENCHI_CUT_TURN_AT_X_MM != GENCHI_CUT_NONE) ? 0.0F : 30.0F)   /* 境目の延長の線を使うときは 0（④をちょうど線の上に）。前は 30 */           /* 境目を越えてから曲がり始めるまで、少なくともまっすぐ進む長さ [mm] */
#ifndef CUT_X2_AT_EDGE
#define CUT_X2_AT_EDGE        (1)               /* GENCHI_CUT_X2_MM を「緑と白の境目を通る所の y」にする（0 ＝ 「緑の中で y ＝ X2 になる」） */
#endif
#define CUT_WHITE_EDGE_MM     (700.0F)          /* 内側の緑と白い帯の境目の X [mm] */
#ifndef CUT_BACK_PIVOT_R_MM
#define CUT_BACK_PIVOT_R_MM   (58.5F)           /* 58.5 は内側のタイヤが止まる半径。後ろ向き・中継点なしで、y ＝ x の所で左に曲がる円の半径 [mm]（小さいほど回り込まない） */
#endif
/* 後ろ向きで緑へ左折する円の半径 [mm]。半径が大きいと、曲がり始める所まで長く速くバックすることになり、
 *   止まり際に滑って、緑を横切る線がずれる。バックはスタートが成立する所まで（短く・遅く）にして、
 *   そこから曲がっても y ＝ x を通るように半径を小さくする（60〜120） */
static inline float cut_back_arc_r(float x)
{
    const float y_over = -cutplan::REAR_MM + cutplan::BACK_OVER_MM;   /* 後ろの端がスタートラインを越える所（車軸の y） */
    if (cutplan::y_stop_back(x) <= y_over) return cutplan::ARC_R_MM;  /* もともと短いバック（または前進して戻る） */
    float r = y_over - x + cutplan::TRIM_MM;                          /* y_over から曲がると y ＝ x を通る半径 */
    if (r < CUT_BACK_PIVOT_R_MM) r = CUT_BACK_PIVOT_R_MM;             /* これより小さくはしない（x が −145 より先なら少し長くバック） */
    if (r > cutplan::ARC_R_MM)   r = cutplan::ARC_R_MM;
    return r;
}

/* 直進のあとの形の数字（x の刻みごと。間は直線で補う）。1行 = x, [緑直進の長さ, 1つ目の曲がりの向き, その半径, 次の直進の横, その長さ,
 *  2つ目の曲がりの向き, その半径, 次の直進の横, その長さ, 最初の右折の半径（②だけ）]。シミュレーションで作った値。手で書き換えない */
/* BEGIN KNOTS */
#define CUT_KNOTS_N (130)
static const float CUT_KNOT_X[CUT_KNOTS_N] = { -350.0F, -340.0F, -330.0F, -325.0F, -320.0F, -310.0F, -300.0F, -290.0F, -280.0F, -270.0F, -260.0F, -250.0F, -240.0F, -230.0F, -220.0F, -210.0F, -200.0F, -190.0F, -180.0F, -175.0F, -170.0F, -165.0F, -160.0F, -155.0F, -150.0F, -145.0F, -140.0F, -135.0F, -130.0F, -125.0F, -120.0F, -115.0F, -110.0F, -105.0F, -100.0F, -95.0F, -90.0F, -85.0F, -80.0F, -75.0F, -70.0F, -65.0F, -60.0F, -55.0F, -50.0F, -45.0F, -40.0F, -35.0F, -30.0F, -25.0F, -20.0F, -15.0F, -10.0F, -5.0F, -1.0F, 0.0F, 10.0F, 20.0F, 30.0F, 40.0F, 50.0F, 75.0F, 80.0F, 90.0F, 100.0F, 110.0F, 120.0F, 130.0F, 140.0F, 150.0F, 160.0F, 170.0F, 180.0F, 190.0F, 200.0F, 210.0F, 220.0F, 230.0F, 240.0F, 250.0F, 260.0F, 270.0F, 280.0F, 290.0F, 300.0F, 310.0F, 320.0F, 330.0F, 340.0F, 350.0F, 360.0F, 370.0F, 380.0F, 390.0F, 400.0F, 410.0F, 420.0F, 425.0F, 430.0F, 440.0F, 450.0F, 460.0F, 470.0F, 480.0F, 490.0F, 500.0F, 510.0F, 520.0F, 525.0F, 530.0F, 540.0F, 550.0F, 555.0F, 560.0F, 562.0F, 563.0F, 564.0F, 565.0F, 568.0F, 570.0F, 575.0F, 580.0F, 585.0F, 590.0F, 600.0F, 610.0F, 620.0F, 630.0F, 640.0F, 650.0F };
static const float CUT_KNOT_V[CUT_KNOTS_N][10] = {
    { 359.4F, 140.6F, 203.5F, -392.5F, 391.4F, 131.6F, 682.8F, -238.5F, 259.1F, 153.4F },
    { 341.8F, 139.9F, 213.8F, -398.7F, 416.8F, 135.4F, 687.0F, -232.2F, 240.4F, 153.7F },
    { 331.4F, 138.3F, 213.8F, -395.8F, 407.7F, 134.7F, 687.0F, -241.4F, 259.3F, 153.6F },
    { 312.3F, 140.4F, 183.4F, -409.4F, 429.9F, 121.0F, 689.0F, -224.0F, 256.1F, 155.9F },
    { 331.4F, 138.3F, 213.8F, -395.8F, 413.3F, 132.8F, 690.8F, -239.7F, 259.3F, 153.0F },
    { 342.1F, 137.3F, 213.8F, -395.8F, 413.3F, 132.8F, 690.8F, -239.7F, 259.3F, 153.0F },
    { 342.1F, 145.9F, 214.0F, -395.8F, 404.9F, 131.0F, 692.0F, -239.7F, 256.2F, 153.1F },
    { 289.4F, 150.1F, 205.7F, -471.8F, 462.3F, 130.3F, 625.3F, -288.2F, 322.9F, 157.4F },
    { 255.6F, 155.7F, 174.0F, -520.0F, 418.8F, 131.7F, 693.8F, -300.0F, 323.0F, 160.0F },
    { 282.9F, 155.7F, 195.3F, -451.4F, 389.4F, 132.2F, 585.6F, -300.0F, 323.0F, 158.5F },
    { 329.0F, 149.8F, 222.5F, -384.3F, 390.2F, 129.3F, 694.3F, -223.5F, 264.5F, 153.3F },
    { 329.0F, 149.8F, 222.5F, -384.3F, 390.2F, 128.0F, 700.0F, -223.5F, 264.5F, 153.3F },
    { 324.7F, 147.7F, 224.5F, -390.3F, 405.2F, 126.5F, 700.0F, -225.0F, 257.6F, 152.3F },
    { 255.5F, 159.5F, 158.7F, -395.7F, 352.2F, 134.0F, 662.1F, -287.0F, 314.7F, 156.8F },
    { 177.4F, 162.9F, 208.7F, -451.8F, 421.0F, 128.1F, 622.1F, -300.0F, 342.6F, 141.8F },
    { 289.0F, 139.6F, 223.8F, -370.6F, 416.6F, 127.1F, 693.7F, -230.5F, 269.1F, 152.8F },
    { 263.9F, 140.3F, 223.8F, -360.0F, 412.3F, 127.1F, 693.7F, -230.5F, 269.1F, 152.6F },
    { 286.4F, 152.3F, 224.1F, -394.7F, 412.3F, 127.7F, 693.7F, -230.5F, 269.1F, 152.6F },
    { 326.4F, 149.5F, 225.3F, -390.6F, 412.3F, 127.7F, 695.4F, -230.5F, 292.5F, 152.4F },
    { 326.4F, 149.5F, 225.3F, -387.4F, 412.3F, 127.7F, 695.4F, -236.0F, 276.0F, 152.3F },
    { 326.4F, 149.5F, 225.0F, -387.4F, 412.3F, 127.7F, 698.0F, -222.2F, 276.0F, 152.3F },
    { 318.1F, 145.4F, 225.6F, -390.1F, 431.9F, 127.0F, 698.0F, -224.2F, 266.3F, 152.8F },
    { 330.3F, 145.4F, 226.0F, -390.6F, 431.9F, 128.6F, 698.0F, -224.2F, 257.6F, 152.7F },
    { 308.7F, 148.7F, 224.6F, -394.1F, 432.1F, 130.1F, 695.4F, -224.3F, 245.1F, 152.6F },
    { 215.1F, 170.6F, 184.5F, -487.7F, 340.3F, 133.6F, 615.2F, -300.0F, 342.0F, 147.3F },
    { 297.8F, 151.6F, 224.5F, -397.4F, 428.8F, 128.2F, 697.5F, -221.1F, 254.1F, 153.0F },
    { 272.4F, 159.3F, 224.5F, -402.7F, 421.0F, 128.7F, 700.0F, -227.0F, 273.3F, 152.8F },
    { 266.8F, 159.3F, 221.9F, -402.7F, 421.0F, 125.4F, 700.0F, -230.3F, 273.3F, 152.8F },
    { 263.6F, 159.3F, 222.1F, -402.7F, 421.0F, 125.4F, 700.0F, -228.4F, 273.3F, 152.8F },
    { 292.8F, 167.2F, 231.5F, -406.4F, 410.1F, 127.6F, 700.0F, -222.1F, 304.8F, 152.7F },
    { 316.1F, 166.3F, 231.5F, -406.4F, 403.7F, 129.8F, 700.0F, -221.9F, 304.8F, 152.7F },
    { 361.7F, 166.3F, 231.1F, -406.4F, 388.2F, 129.8F, 700.0F, -220.4F, 304.8F, 152.4F },
    { 361.7F, 166.3F, 233.9F, -406.4F, 370.9F, 129.8F, 693.7F, -220.4F, 314.8F, 152.4F },
    { 361.7F, 167.6F, 231.5F, -394.4F, 355.4F, 130.7F, 693.7F, -220.5F, 314.8F, 152.4F },
    { 361.7F, 167.6F, 228.7F, -394.4F, 355.4F, 130.7F, 693.7F, -220.5F, 314.8F, 152.4F },
    { 308.7F, 153.2F, 224.6F, -375.3F, 416.8F, 128.2F, 693.4F, -192.0F, 216.5F, 152.6F },
    { 100.0F, 169.5F, 180.7F, -326.3F, 12.1F, 119.4F, 700.0F, -260.4F, 490.1F, 139.0F },
    { 267.6F, 154.7F, 229.9F, -375.3F, 417.8F, 125.1F, 670.0F, -168.8F, 204.4F, 152.8F },
    { 277.3F, 154.7F, 229.8F, -375.3F, 417.8F, 123.4F, 674.4F, -168.8F, 208.5F, 152.8F },
    { 507.4F, 171.2F, 241.9F, -354.6F, 68.9F, 110.6F, 423.5F, -33.4F, 90.0F, 150.1F },
    { 426.9F, 171.2F, 231.5F, -357.2F, 75.3F, 110.6F, 433.6F, -37.0F, 93.1F, 148.2F },
    { 604.9F, 171.2F, 244.5F, -293.8F, 3.7F, 121.8F, 305.1F, -37.0F, 66.8F, 145.5F },
    { 714.6F, 171.1F, 262.1F, -404.1F, 24.2F, 129.3F, 239.9F, -39.0F, 62.0F, 139.5F },
    { 833.2F, 173.2F, 268.6F, -437.8F, 24.2F, 121.7F, 265.3F, -35.8F, 45.1F, 142.4F },
    { 807.4F, 177.6F, 274.3F, -398.9F, 45.1F, 112.4F, 265.3F, -35.8F, 45.1F, 141.3F },
    { 266.3F, 154.4F, 233.2F, -373.3F, 417.8F, 132.2F, 679.8F, -152.6F, 228.9F, 152.3F },
    { 759.7F, 182.1F, 169.9F, -347.7F, 29.0F, 112.4F, 265.3F, -47.9F, 67.9F, 139.5F },
    { 756.0F, 186.4F, 136.5F, -38.3F, 6.1F, 86.1F, 312.9F, -26.8F, 76.4F, 160.0F },
    { 756.0F, 185.6F, 106.7F, -77.2F, 23.6F, 82.6F, 339.7F, -39.3F, 103.5F, 160.0F },
    { 756.0F, 185.6F, 106.7F, -245.5F, 50.2F, 74.4F, 274.8F, -22.8F, 103.5F, 158.8F },
    { 691.5F, 185.6F, 115.6F, -241.8F, 87.5F, 74.4F, 265.6F, -22.8F, 133.5F, 160.0F },
    { 691.5F, 185.6F, 115.6F, -241.8F, 87.5F, 74.4F, 265.6F, -22.8F, 133.5F, 160.0F },
    { 630.3F, 188.9F, 138.3F, -387.3F, 122.2F, 82.4F, 196.4F, -42.8F, 169.4F, 153.9F },
    { 624.1F, 185.5F, 145.7F, -372.6F, 159.1F, 82.4F, 242.0F, -45.3F, 169.4F, 159.0F },
    { 624.1F, 185.5F, 124.5F, -500.4F, 159.1F, 81.1F, 242.0F, -45.3F, 169.4F, 157.3F },
    { 454.7F, 197.6F, 159.0F, -87.2F, 25.8F, 118.4F, 535.3F, -278.2F, 1.0F, 151.4F },
    { 528.3F, 200.0F, 174.3F, -115.0F, 11.8F, 135.5F, 505.8F, -295.9F, 25.7F, 141.1F },
    { 528.3F, 196.7F, 247.3F, -42.1F, 35.1F, 134.0F, 506.8F, -250.8F, 28.8F, 130.3F },
    { 528.3F, 196.7F, 247.3F, -38.1F, 35.1F, 139.1F, 506.8F, -272.6F, 44.2F, 130.3F },
    { 486.8F, 200.0F, 209.9F, -38.1F, 35.7F, 130.5F, 536.1F, -300.0F, 15.2F, 128.6F },
    { 477.3F, 200.0F, 234.1F, -44.1F, 35.7F, 143.2F, 519.0F, -300.0F, 46.2F, 131.2F },
    { 440.0F, 161.9F, 208.9F, -266.9F, 330.5F, 86.6F, 215.1F, 12.2F, 1.0F, 160.0F },
    { 440.0F, 161.9F, 172.1F, -273.1F, 341.8F, 89.5F, 125.9F, 86.4F, 1.0F, 160.0F },
    { 427.8F, 163.1F, 214.0F, -266.4F, 333.3F, 85.4F, 210.5F, 3.8F, 1.0F, 160.0F },
    { 423.6F, 163.1F, 214.0F, -250.3F, 316.8F, 86.2F, 210.5F, -0.0F, 1.0F, 160.0F },
    { 400.7F, 167.0F, 197.6F, -273.1F, 331.8F, 76.6F, 278.8F, 104.3F, 1.0F, 160.0F },
    { 333.1F, 164.9F, 172.5F, -253.9F, 328.1F, 98.5F, 195.1F, 126.6F, 1.0F, 149.6F },
    { 379.0F, 167.1F, 222.5F, -258.2F, 324.1F, 99.1F, 227.6F, 71.6F, 1.0F, 149.6F },
    { 196.9F, 163.5F, 244.1F, -262.6F, 349.5F, 99.1F, 192.0F, 72.1F, 1.0F, 149.5F },
    { 239.3F, 163.7F, 220.3F, -275.4F, 365.9F, 95.0F, 276.9F, 91.7F, 1.0F, 160.0F },
    { 437.1F, 167.5F, 152.4F, -230.8F, 319.1F, 99.9F, 101.9F, -115.1F, 1.0F, 160.0F },
    { 377.5F, 172.4F, 213.7F, -247.6F, 313.5F, 82.5F, 207.9F, 3.4F, 18.7F, 160.0F },
    { 377.5F, 173.7F, 212.3F, -247.6F, 313.5F, 83.1F, 207.9F, 3.4F, 18.7F, 160.0F },
    { 391.4F, 172.1F, 211.0F, -241.1F, 319.0F, 83.1F, 207.9F, -0.1F, 13.1F, 159.8F },
    { 311.7F, 162.9F, 212.4F, -184.2F, 300.7F, 99.0F, 221.8F, -126.9F, 1.0F, 160.0F },
    { 403.4F, 160.8F, 182.3F, -204.2F, 342.2F, 93.6F, 175.2F, -122.2F, 1.0F, 147.2F },
    { 283.4F, 146.1F, 218.5F, -206.7F, 442.2F, 82.2F, 264.8F, -36.7F, 1.0F, 146.3F },
    { 283.4F, 144.7F, 251.7F, -177.0F, 421.7F, 77.2F, 265.7F, -36.7F, 1.0F, 139.7F },
    { 363.1F, 168.7F, 209.7F, -222.3F, 334.7F, 85.2F, 201.8F, -0.1F, 8.5F, 160.0F },
    { 355.5F, 168.7F, 209.4F, -218.6F, 337.4F, 86.5F, 201.8F, -0.1F, 8.5F, 160.0F },
    { 355.5F, 168.7F, 210.8F, -213.5F, 337.4F, 86.5F, 201.8F, -0.1F, 7.6F, 159.9F },
    { 349.8F, 168.7F, 210.8F, -196.6F, 326.3F, 87.3F, 202.2F, 0.7F, 7.6F, 160.0F },
    { 356.5F, 168.0F, 213.5F, -196.6F, 334.5F, 87.3F, 198.7F, 0.7F, 6.5F, 160.0F },
    { 357.7F, 168.2F, 214.4F, -194.6F, 334.5F, 87.3F, 209.6F, 0.7F, 1.0F, 158.7F },
    { 345.1F, 168.2F, 211.8F, -208.6F, 355.6F, 87.3F, 208.4F, 0.9F, 1.0F, 159.0F },
    { 345.1F, 168.2F, 207.7F, -205.1F, 360.8F, 87.3F, 206.1F, 0.9F, 1.0F, 159.0F },
    { 347.5F, 170.1F, 209.6F, -205.1F, 360.2F, 87.5F, 196.4F, 0.9F, 1.0F, 160.0F },
    { 352.7F, 166.5F, 199.5F, -179.0F, 360.2F, 86.6F, 192.2F, 0.9F, 1.0F, 160.0F },
    { 358.8F, 166.5F, 199.5F, -168.6F, 360.2F, 88.8F, 194.0F, 0.9F, 1.0F, 160.0F },
    { 350.0F, 168.7F, 201.3F, -178.9F, 357.8F, 88.8F, 198.3F, 0.2F, 1.0F, 159.8F },
    { 333.1F, 168.2F, 200.9F, -185.5F, 372.3F, 88.6F, 197.7F, 0.2F, 1.0F, 160.0F },
    { 333.1F, 165.3F, 199.1F, -164.4F, 372.3F, 88.2F, 197.7F, -14.2F, 1.0F, 160.0F },
    { 328.2F, 175.5F, 209.5F, -194.8F, 354.0F, 87.8F, 189.2F, 8.7F, 1.0F, 160.0F },
    { 328.2F, 173.4F, 213.1F, -194.8F, 369.9F, 87.8F, 195.6F, 9.1F, 1.0F, 159.8F },
    { 324.5F, 172.3F, 211.2F, -200.2F, 386.7F, 87.7F, 192.5F, 9.1F, 1.0F, 159.7F },
    { 324.5F, 174.4F, 211.6F, -213.4F, 395.2F, 85.6F, 187.2F, 8.4F, 1.0F, 160.0F },
    { 327.0F, 174.4F, 212.9F, -201.5F, 390.1F, 86.9F, 190.5F, 10.8F, 1.0F, 160.0F },
    { 189.0F, 173.6F, 218.7F, -288.7F, 474.5F, 95.1F, 217.4F, 10.8F, 1.0F, 158.0F },
    { 100.0F, 179.7F, 234.3F, -231.3F, 320.9F, 125.9F, 205.4F, -19.0F, 267.0F, 157.5F },
    { 317.6F, 171.1F, 212.4F, -174.8F, 397.9F, 84.0F, 183.4F, 10.8F, 1.0F, 160.0F },
    { 317.6F, 171.1F, 212.4F, -172.2F, 397.5F, 84.0F, 183.4F, 10.8F, 1.0F, 160.0F },
    { 320.8F, 170.3F, 213.0F, -165.6F, 402.4F, 83.6F, 189.4F, 10.8F, 1.0F, 160.0F },
    { 100.0F, 151.6F, 142.4F, -83.6F, 463.3F, 73.9F, 251.1F, 72.3F, 202.8F, 150.2F },
    { 100.0F, 151.0F, 164.4F, -83.6F, 463.3F, 73.9F, 263.6F, 72.3F, 186.1F, 150.4F },
    { 100.0F, 151.0F, 209.8F, -88.4F, 463.3F, 67.6F, 346.1F, -4.9F, 154.6F, 159.1F },
    { 100.0F, 149.8F, 228.6F, -88.4F, 463.3F, 67.8F, 370.1F, -8.5F, 62.5F, 160.0F },
    { 103.7F, 149.6F, 219.8F, -88.4F, 482.7F, 57.1F, 349.9F, 12.3F, 98.6F, 157.5F },
    { 100.0F, 149.5F, 233.9F, -68.1F, 465.7F, 48.3F, 349.9F, 26.1F, 99.6F, 159.2F },
    { 100.0F, 149.5F, 218.2F, -68.1F, 464.9F, 50.1F, 359.1F, 28.1F, 103.4F, 157.7F },
    { 248.1F, 188.4F, 122.3F, -355.7F, 525.9F, 96.0F, 217.7F, -178.4F, 1.0F, 160.0F },
    { 228.5F, 178.0F, 148.1F, -355.7F, 593.9F, 98.8F, 190.5F, -192.1F, 1.0F, 160.0F },
    { 139.5F, 181.2F, 114.1F, -370.4F, 593.9F, 97.8F, 214.5F, -170.6F, 1.0F, 160.0F },
    { 139.5F, 181.2F, 114.1F, -370.4F, 593.9F, 97.8F, 214.5F, -170.6F, 1.0F, 160.0F },
    { 246.8F, 178.1F, 119.2F, -334.5F, 583.1F, 92.6F, 250.9F, -182.5F, 1.0F, 150.5F },
    { 237.0F, 177.6F, 125.0F, -334.5F, 583.1F, 85.1F, 264.0F, -182.5F, 1.0F, 146.4F },
    { 237.0F, 177.6F, 118.9F, -334.5F, 583.1F, 68.7F, 264.0F, -52.3F, 1.0F, 157.6F },
    { 237.0F, 177.6F, 145.3F, -334.5F, 583.1F, 82.4F, 255.2F, -52.3F, 1.0F, 160.0F },
    { 237.0F, 177.6F, 145.3F, -334.5F, 583.1F, 82.4F, 255.2F, -52.3F, 1.0F, 160.0F },
    { 342.2F, 182.9F, 218.1F, -154.1F, 370.8F, 88.3F, 215.5F, 2.0F, 1.0F, 160.0F },
    { 342.2F, 182.9F, 218.3F, -154.1F, 370.8F, 88.3F, 215.5F, 2.0F, 1.0F, 160.0F },
    { 342.2F, 182.9F, 219.7F, -154.1F, 370.8F, 88.7F, 222.7F, 5.9F, 1.0F, 160.0F },
    { 349.1F, 182.8F, 214.6F, -175.6F, 411.6F, 86.7F, 191.1F, -3.9F, 1.0F, 159.9F },
    { 383.6F, 189.1F, 215.6F, -171.9F, 380.0F, 88.3F, 187.0F, 4.5F, 1.0F, 160.0F },
    { 383.6F, 196.2F, 216.8F, -184.1F, 355.8F, 89.5F, 193.4F, 6.5F, 1.0F, 160.0F },
    { 473.2F, 184.8F, 100.0F, -177.9F, 490.6F, 99.2F, 156.2F, 59.7F, 1.0F, 160.0F },
    { 460.0F, 181.5F, 100.0F, -177.9F, 522.7F, 99.2F, 138.4F, 87.0F, 1.0F, 159.6F },
    { 445.9F, 180.7F, 100.0F, -192.4F, 572.8F, 99.2F, 100.0F, 38.6F, 1.0F, 160.0F },
    { 424.8F, 178.2F, 100.0F, -193.8F, 584.3F, 99.7F, 121.7F, 14.7F, 1.0F, 160.0F },
    { 403.4F, 180.1F, 147.7F, -174.1F, 507.9F, 75.2F, 184.5F, -23.0F, 124.4F, 157.7F },
    { 403.4F, 183.7F, 132.3F, -220.5F, 529.0F, 113.7F, 199.5F, -99.7F, 126.5F, 149.3F }
};
/* END KNOTS */

/* 表のうち、x に合わせて補う数字 v[10] を作る。後ろ向き(x<0)・前向き(0〜50)・②(75〜)は別々に補う */
static inline void cut_plan_params(float x, float* v)
{
    int k0 = -1, k1 = -1;                                           /* x を挟む2つの刻みの番号（同じ組の中から探す） */
    for (int i = 0; i < CUT_KNOTS_N; i++) {
        if (cutplan::group(CUT_KNOT_X[i]) != cutplan::group(x)) continue;
        if (CUT_KNOT_X[i] <= x) k0 = i;                             /* x 以下で最大の刻み */
        if (CUT_KNOT_X[i] >= x && k1 < 0) k1 = i;                   /* x 以上で最小の刻み */
    }
    if (k0 < 0) k0 = k1;
    if (k1 < 0) k1 = k0;
    float t = (CUT_KNOT_X[k1] > CUT_KNOT_X[k0]) ? (x - CUT_KNOT_X[k0]) / (CUT_KNOT_X[k1] - CUT_KNOT_X[k0]) : 0.0F;
    /* 刻みの間は補わず、近いほうの刻みの数字をそのまま使う。
     *   刻みはそれぞれ別々に探した経路なので、形の違う2つを混ぜると、間の x で変な経路になる
     *   （x=165 で、2回目の曲がりが緑の内側の線の方まで回ってから戻った。余裕も −4〜−17mm になる x があった）。
     *   近いほうを使うと、緑を横切る線は x のまま、その先の形が最大 5mm ずれるだけ（シミュレーションで余裕は全 x で +7.9mm 以上） */
    const int kn = (t < 0.5F) ? k0 : k1;
    for (int i = 0; i < 10; i++) v[i] = CUT_KNOT_V[kn][i];
}

/* 2つの円に接する直線（一般形）。1つ目の円（中心 (c1x, c1y)・半径 r1・向き s1 に曲がる。曲がり始めの向き h0 [rad]）から、
 *   2つ目の円（中心 (c2x, c2y)・半径 r2・向き s2 に曲がる。曲がり終わりの向き ht [rad]）へ。直線の向き h と長さ L を返す */
static inline bool cut_csc_gen(float c1x, float c1y, float s1, float r1, float h0,
                               float c2x, float c2y, float s2, float r2, float ht, float* h_out, float* L_out)
{
    const float PI = 3.14159265F;
    const float dx = c2x - c1x, dy = c2y - c1y;
    const float rho = sqrtf(dx * dx + dy * dy);
    const float k = s2 * r2 - s1 * r1;
    if (rho < 1.0F || fabsf(k) >= rho) return false;
    const float al = atan2f(dy, dx), c = acosf(k / rho);
    bool found = false; float best = 0.0F;
    for (int i = 0; i < 2; i++) {
        float h = (i == 0) ? (-al + c) : (-al - c);
        while (h >= PI) h -= 2.0F * PI;
        while (h < -PI) h += 2.0F * PI;
        const float L = dx * sinf(h) + dy * cosf(h);
        float t1 = h - h0, t2 = ht - h;
        while (t1 >= PI) t1 -= 2.0F * PI;
        while (t1 < -PI) t1 += 2.0F * PI;
        while (t2 >= PI) t2 -= 2.0F * PI;
        while (t2 < -PI) t2 += 2.0F * PI;
        if (L < 2.0F || t1 * s1 < -1e-4F || t2 * s2 < -1e-4F) continue;
        const float cost = fabsf(t1) + fabsf(t2);
        if (!found || cost < best) { found = true; best = cost; *h_out = h; *L_out = L; }
    }
    return found;
}

/* 出る所 yk の形で走ったとき、緑と白の境目（X ＝ CUT_WHITE_EDGE_MM）を通る所の y（車軸。予定の道から計算） */
static inline float cut_y_at_edge(float yk)
{
    using namespace cutplan;
    const float D2R = 3.14159265F / 180.0F, HP = 1.57079633F;
    float v[10];
    cut_plan_params(yk, v);
    const float rf2 = is_fwd(yk) ? (is_band(yk) ? v[9] : R_FWD_MM) : ARC_R_MM;
    const float x_end = CUT_SHIFT_SIDE_MM + rf2 + v[0];             /* 白い帯へ曲がり始める所の X */
    const float E = CUT_WHITE_EDGE_MM;
    if (x_end >= E) return yk;                                      /* 曲がる前に境目を通る */
    float ht = v[1];
    if (v[4] > 1.0F) { float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F; ht = v[1] + asinf(q) / D2R; }
    const float hq = ht * D2R;
    const float st = (hq > HP) ? 1.0F : -1.0F;
    const float r = v[2];
    const float cx = x_end, cy = yk - st * r;                       /* 白い帯へ曲がる円の中心 */
    const float c = (x_end - E) / (st * r);                          /* 境目での cos（向き） */
    if (c >= -1.0F && c <= 1.0F) {
        const float ph = acosf(c);                                  /* 0〜π */
        if ((st > 0.0F && ph >= HP && ph <= hq) || (st < 0.0F && ph <= HP && ph >= hq)) return cy + st * r * sinf(ph);
    }
    /* 円を過ぎてから、まっすぐ進む間に境目を通る */
    const float px = cx - st * r * cosf(hq), py = cy + st * r * sinf(hq);
    const float sx = sinf(hq);
    if (sx < 0.05F) return py;
    return py + (E - px) / sx * cosf(hq);
}

/* 境目を y ＝ want で通るように、出る所（形を選ぶ y）を探す。見つからないときは want のまま */
static inline float cut_x2_for_edge(float want)
{
    float best = want, bd = 1e9F;
    for (int i = -200; i <= 200; i++) {
        const float yk = want + (float)i;
        if (!cutplan::in_range(yk)) continue;
        const float d = fabsf(cut_y_at_edge(yk) - want) + 0.05F * fabsf((float)i);   /* 同じくらいなら want に近い方（遠い形は選びにくく） */
        if (d < bd) { bd = d; best = yk; }
    }
    return (bd < 10.0F) ? best : want;
}

/* 終点を緑と白の境目にする道（中継点なし）。始点の円（中心 (c1x, c1y)・半径 r1・向き s1 に、向き h0 から曲がる）から
 *   まっすぐ境目の点 E ＝ (CUT_WHITE_EDGE_MM, want) を通り、白い帯に入ってから半径 CUT_SHIFT_R_MM で曲がって、
 *   白い帯の形（出る所 yk の「帯の中を進む」直線）に乗る。yk は、その直線に無理なく乗れるものを探す。
 *   返すもの: 斜めの向き h、円の終わりから曲がり始めまでの直進 Ld、乗る形 yk、乗ったあとの直進 Lr、その向き ht */
struct cut_edge_t { float h, Ld, yk, hs, Ls, Lr, ht, t1x, t1y; };

/* 内側の緑と白の境目の X [mm]（y によって違う。y が 100 より小さい所は、コースの角で外へふくらむ）。コースの絵から測った値 */
static inline float cut_edge_x(float y)
{
    static const float YY[] = { -250.0F, -200.0F, -150.0F, -100.0F, -50.0F, 0.0F, 50.0F, 100.0F };
    static const float XX[] = {  978.0F,  870.0F,  808.0F,  772.0F, 740.0F, 722.0F, 710.0F, 706.0F };
    if (y <= YY[0]) return XX[0];
    for (int i = 0; i < 7; i++) {
        if (y <= YY[i + 1]) return XX[i] + (XX[i + 1] - XX[i]) * (y - YY[i]) / (YY[i + 1] - YY[i]);
    }
    return XX[7];
}
/* 終点と、そのあとの曲がりの「白の側か」を見る境目。GENCHI_CUT_TURN_AT_X_MM（既定 706）を書いていれば、
 *   内側の緑と白の境目のまっすぐな所を、そのまま延ばした線（X ＝ 706）を境目にする（終点は (706, X2)）。
 *   GENCHI_CUT_NONE を書くと、曲がっている境目そのものを使う */
static inline float cut_edge_line(float y)
{
    return (GENCHI_CUT_TURN_AT_X_MM != GENCHI_CUT_NONE) ? (float)GENCHI_CUT_TURN_AT_X_MM : cut_edge_x(y);
}

/* 円弧の上を走るとき、タイヤが緑と白の境目より白い側にあるか（円弧を少しずつ見る）。始めの skip [mm] は見ない（境目を越えたばかり） */
static inline bool cut_arc_in_white(float cx, float cy, float s, float r, float h1, float h2, float skip)
{
    for (int i = 0; i <= 12; i++) {
        const float hh = h1 + (h2 - h1) * (float)i / 12.0F;
        if (r * fabsf(hh - h1) < skip) continue;
        const float px = cx - s * r * cosf(hh), py = cy + s * r * sinf(hh);   /* 車軸の場所 */
        const float tx = CUT_TIRE_HALF_MM * cosf(hh), ty = -CUT_TIRE_HALF_MM * sinf(hh);   /* 車軸からタイヤの外側へ（横向き） */
        if (px + tx < cut_edge_line(py + ty) || px - tx < cut_edge_line(py - ty)) return false;   /* 左右のタイヤ */
    }
    return true;
}

static inline bool cut_edge_plan(float c1x, float c1y, float s1, float r1, float h0, float want, cut_edge_t* o)
{
    using namespace cutplan;
    const float PI = 3.14159265F, HP = 1.57079633F, D2R = 3.14159265F / 180.0F;
    const float ex = cut_edge_line(want) + CUT_EDGE_PAST_MM, ey = want;   /* 終点 ＝ 境目（既定は境目の延長の線 X 706 の上） */
    const float R = CUT_SHIFT_R_MM;
    /* 始点の円から E への接線 */
    const float dx = c1x - ex, dy = c1y - ey;
    const float rho = sqrtf(dx * dx + dy * dy);
    if (rho <= r1 + 1.0F) return false;
    const float al = atan2f(dy, dx), c = acosf(s1 * r1 / rho);
    bool okh = false; float h = 0.0F, L1 = 0.0F, bt = 0.0F;
    for (int i = 0; i < 2; i++) {
        float hh = (i == 0) ? (-al + c) : (-al - c);
        while (hh >= PI) hh -= 2.0F * PI;
        while (hh < -PI) hh += 2.0F * PI;
        const float LL = (ex - c1x) * sinf(hh) + (ey - c1y) * cosf(hh);
        float t1 = hh - h0;
        while (t1 >= PI) t1 -= 2.0F * PI;
        while (t1 < -PI) t1 += 2.0F * PI;
        if (LL < 2.0F || t1 * s1 < -1e-4F) continue;
        if (!okh || fabsf(t1) < bt) { okh = true; bt = fabsf(t1); h = hh; L1 = LL; }
    }
    if (!okh || fabsf(h - HP) > 80.0F * D2R) return false;
    const float ux = sinf(h), uy = cosf(h);
    const float ax = ex + CUT_EDGE_AFTER_MM * ux, ay = ey + CUT_EDGE_AFTER_MM * uy;   /* 境目を越えて少し進んだ所 */
    /* 乗る形 yk と、その「帯の中を進む」直線の上の乗る所 bb を探す。曲がる → まっすぐ → 曲がる で乗る（白の中だけ） */
    /* 探す幅は ±400mm・5mm刻み（161通り。route_begin で1回だけ）。狭いと帯の形 CUT_KNOT_X の
     *   一部しか見られず、遠回りな形しか見つからないことがある。これより広げても結果は変わらない。 */
    bool found = false; float best = 1e9F;
    for (int i = -400; i <= 400; i += 5) {
        const float yk = want + (float)i;
        if (!in_range(yk)) continue;
        float v[10];
        cut_plan_params(yk, v);
        if (v[4] <= 1.0F) continue;
        const float rf2 = is_fwd(yk) ? (is_band(yk) ? v[9] : R_FWD_MM) : ARC_R_MM;
        const float x_end = CUT_SHIFT_SIDE_MM + rf2 + v[0];
        float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F;
        const float hq = (v[1] + asinf(q) / D2R) * D2R;
        if (fabsf(hq - HP) > 80.0F * D2R) continue;
        const float st = (hq > HP) ? 1.0F : -1.0F;
        const float px = x_end - st * v[2] * cosf(hq), py = (yk - st * v[2]) + st * v[2] * sinf(hq);
        const float wx = sinf(hq), wy = cosf(hq);
        for (float bb = 0.0F; bb <= v[4] - 20.0F; bb += 10.0F) {
            const float bx = px + bb * wx, by = py + bb * wy;
            if (bx < ex) continue;
            for (int sa = 0; sa < 2; sa++) {
                const float sA = sa ? -1.0F : 1.0F;
                for (int sb = 0; sb < 2; sb++) {
                    const float sB = sb ? -1.0F : 1.0F;
                    const float cAx = ax + sA * R * cosf(h),  cAy = ay - sA * R * sinf(h);
                    const float cBx = bx + sB * R * cosf(hq), cBy = by - sB * R * sinf(hq);
                    float hs = 0.0F, Ls = 0.0F;
                    if (!cut_csc_gen(cAx, cAy, sA, R, h, cBx, cBy, sB, R, hq, &hs, &Ls)) continue;
                    if (hs < -10.0F * D2R || hs > 250.0F * D2R) { if (hs < 0.0F) hs += 2.0F * PI; if (hs > 250.0F * D2R) continue; }
                    float t1 = hs - h, t2 = hq - hs;
                    while (t1 >= PI) t1 -= 2.0F * PI;
                    while (t1 < -PI) t1 += 2.0F * PI;
                    while (t2 >= PI) t2 -= 2.0F * PI;
                    while (t2 < -PI) t2 += 2.0F * PI;
                    if (!cut_arc_in_white(cAx, cAy, sA, R, h, h + t1, 150.0F - CUT_EDGE_AFTER_MM)) continue;
                    if (!cut_arc_in_white(cBx, cBy, sB, R, hs, hs + t2, 0.0F)) continue;
                    const float len = R * (fabsf(t1) + fabsf(t2)) + Ls;
                    const float score = len + CUT_EDGE_TURN_W * (fabsf(t1) + fabsf(t2)) + 0.3F * fabsf(cut_y_at_edge(yk) - want) + 0.5F * bb;   /* 短く、曲がりが少ない道 */
                    if (score < best) {
                        best = score; found = true;
                        o->h = h; o->Ld = L1 + CUT_EDGE_AFTER_MM; o->yk = yk; o->hs = hs; o->Ls = Ls; o->Lr = v[4] - bb; o->ht = hq;
                        o->t1x = c1x - s1 * r1 * cosf(h); o->t1y = c1y + s1 * r1 * sinf(h);
                    }
                }
            }
        }
    }
    return found;
}

/* x から表 D を作って out に入れる。行数を返す。x が「なし」（9999）のときは「ライントレースだけ」の1行（使われない） */
/* 中継点なしのとき、始点（向き 90度）から斜めにまっすぐ進んで、終点のあとの最初の曲がり（白い帯へ曲がる円）に
 *   そのまま乗る道を作る（いったん向き 90度に戻ってから、また曲がり直す「迷うような動き」をなくす）。
 *   始点 (px, py)・向き 90度から半径 R で曲がる → 直進 → 半径 R2 で曲がって、(qx, qy) に向き hq [rad] で着く。
 *   直進の向き h [rad] と長さ L を返す。作れないときは false。向きは +Y が 0、+X が π/2、時計回りが＋ */
static inline bool cut_csc(float px, float py, float R, float qx, float qy, float hq, float R2, float* h_out, float* L_out)
{
    const float PI = 3.14159265F, HP = 1.57079633F;
    bool found = false; float best = 0.0F;
    for (int a = 0; a < 2; a++) {
        const float s1 = (a == 0) ? 1.0F : -1.0F;                 /* 1つ目の曲がり（＋＝向きが増える＝右） */
        for (int b = 0; b < 2; b++) {
            const float s2 = (b == 0) ? 1.0F : -1.0F;             /* 2つ目の曲がり */
            const float c1x = px, c1y = py - s1 * R;               /* 1つ目の円の中心（向き 90度の右は −Y） */
            const float c2x = qx + s2 * R2 * cosf(hq), c2y = qy - s2 * R2 * sinf(hq);   /* 2つ目の円の中心 */
            const float dx = c2x - c1x, dy = c2y - c1y;
            const float rho = sqrtf(dx * dx + dy * dy);
            const float k = s2 * R2 - s1 * R;
            if (rho < 1.0F || fabsf(k) >= rho) continue;
            const float al = atan2f(dy, dx), c = acosf(k / rho);
            for (int r = 0; r < 2; r++) {
                float h = (r == 0) ? (-al + c) : (-al - c);
                while (h >= PI) h -= 2.0F * PI;
                while (h < -PI) h += 2.0F * PI;
                const float L = dx * sinf(h) + dy * cosf(h);      /* 直進の長さ（中心どうしの向き分） */
                float t1 = h - HP, t2 = hq - h;                     /* 曲がる量 */
                while (t1 >= PI) t1 -= 2.0F * PI;
                while (t1 < -PI) t1 += 2.0F * PI;
                while (t2 >= PI) t2 -= 2.0F * PI;
                while (t2 < -PI) t2 += 2.0F * PI;
                if (L < 2.0F || t1 * s1 < -1e-4F || t2 * s2 < -1e-4F) continue;
                if (fabsf(t1) > 1.4F || fabsf(t2) > 2.6F) continue;   /* 1つ目は 80度まで（表の書き方の上限） */
                const float cost = fabsf(t1) + fabsf(t2);
                if (!found || cost < best) { found = true; best = cost; *h_out = h; *L_out = L; }
            }
        }
    }
    return found;
}

/* 2つの円に接する直線（前向き・中継点なしの斜め）。1つ目の円（中心 (c1x, c1y)・半径 r1）は右回りで、向き 0度から曲がる。
 *   2つ目の円（中心 (c2x, c2y)・半径 r2）には向き s2（＋1 右 ／ −1 左）で入って、向き ht [rad] まで曲がる。
 *   直線の向き h [rad]（+Y が 0、+X が π/2）と長さ L を返す。作れないときは false */
static inline bool cut_two_circle(float c1x, float c1y, float r1, float c2x, float c2y, float r2, float s2, float ht, float* h_out, float* L_out)
{
    const float PI = 3.14159265F;
    const float dx = c2x - c1x, dy = c2y - c1y;
    const float rho = sqrtf(dx * dx + dy * dy);
    const float k = s2 * r2 - r1;
    if (rho < 1.0F || fabsf(k) >= rho) return false;
    const float al = atan2f(dy, dx), c = acosf(k / rho);
    bool found = false; float best = 0.0F;
    for (int i = 0; i < 2; i++) {
        float h = (i == 0) ? (-al + c) : (-al - c);
        while (h >= PI) h -= 2.0F * PI;
        while (h < -PI) h += 2.0F * PI;
        const float L = dx * sinf(h) + dy * cosf(h);
        float t = ht - h;
        while (t >= PI) t -= 2.0F * PI;
        while (t < -PI) t += 2.0F * PI;
        if (L < 2.0F || h <= 0.0F || t * s2 < -1e-4F) continue;
        if (!found || fabsf(t) < best) { found = true; best = fabsf(t); *h_out = h; *L_out = L; }
    }
    return found;
}

/* 斜めの直進を「線」として追う（大きく曲がったあとで場所がずれても、決めた線に戻る）。cut_plan_build が書く */
struct cut_track_t {
    int   k;          /* 追う直進の行の番号（−1 ＝ なし） */
    float x0, y0;     /* 線の始まり（予定）[mm] */
};

static inline int cut_plan_build(route_row_t* out, float x, cut_track_t* trk = nullptr)
{
    if (trk) { trk->k = -1; trk->x0 = 0.0F; trk->y0 = 0.0F; }
    using namespace cutplan;
    int n = 0;                                                      /* ここまでに作った行数 */
    float ext_d = 0.0F;                                             /* 緑を横切る直進を延ばした長さ（GENCHI_CUT_TURN_AT_X_MM） */
    if (x == (float)GENCHI_CUT_NONE || !in_range(x)) {
        out[n++] = { RS_TRACE_TO_END, 0.0F, 0.0F, "0 緑ショートカットは使わない（GENCHI_CUT_X_MM が なし）", ADJ_NONE };
        return n;
    }
    /* 緑の中で寄る（genchi.h の GENCHI_CUT_X2_MM）。入る所は x、出る所は x2。そのあとの形は x2 の数字を使う */
    float x2 = (GENCHI_CUT_X2_MM == GENCHI_CUT_NONE) ? x : (float)GENCHI_CUT_X2_MM;
    /* GENCHI_CUT_X2_MM は「緑と白の境目（X 700）を通る所の y」。境目でちょうどその y になる形を選ぶ（CUT_X2_AT_EDGE） */
    if (CUT_X2_AT_EDGE && x2 != x) x2 = cut_x2_for_edge(x2);
    float v[10];
    cut_plan_params(x2, v);                                         /* v: 直進のあとの形の数字（上の説明の順。出る所 x2 の数字） */
    float vin[10];
    cut_plan_params(x, vin);                                        /* 入る所 x の数字（最初の右折の半径だけ使う） */
    /* 前向きで、中継点なし（SHIFT_X を書かない）とき: 緑に入るときに向き 90度にしないで、最初の右折を
     *   ふつうの所で始め、終点の方を向いた所で止めて、そのまま斜めにまっすぐ進む（x2 ＝ x なら斜めにならない）。
     *   終点は、y ＝ x2・向き 90度になる所 (x_end, x2)。終点のあとすぐ白い帯へ逆向きに曲がるときは、その円に直接乗る */
    /* 中継点なしのときは、終点を緑と白の境目 (X 700, GENCHI_CUT_X2_MM) にする（CUT_END_AT_EDGE）。
     *   緑の中は始点から境目の点までまっすぐ。境目を越えてから曲がって、白い帯の形に乗る */
    bool ed = false;
    cut_edge_t eg = { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F };
    /* 後ろ向きなら X2 ＝ X でも同じ（y ＝ x で半径 58.5 で左に曲がり、終点（境目）までまっすぐ） */
    if (CUT_END_AT_EDGE && GENCHI_CUT_X2_MM != GENCHI_CUT_NONE && ((float)GENCHI_CUT_X2_MM != x || !is_fwd(x)) && GENCHI_CUT_SHIFT_X_MM == GENCHI_CUT_NONE) {
        const float want = (float)GENCHI_CUT_X2_MM;
        if (is_fwd(x)) {
            const float rf = is_band(x) ? CUT_BAND_ENTRY_R(vin[9]) : R_FWD_MM;
            ed = cut_edge_plan(CUT_SHIFT_SIDE_MM + rf, x - rf, 1.0F, rf, 0.0F, want, &eg);
        } else {
            ed = cut_edge_plan(CUT_SHIFT_SIDE_MM + CUT_BACK_PIVOT_R_MM, x, -1.0F, CUT_BACK_PIVOT_R_MM, 3.14159265F, want, &eg);
        }
        if (ed) cut_plan_params(eg.yk, v);                         /* そのあとの形は、乗る形 yk の数字 */
    }
    bool  fd = false, fd_join = false;
    float fd_h = 0.0F, fd_L = 0.0F;
    if (!ed && is_fwd(x) && x2 != x && GENCHI_CUT_SHIFT_X_MM == GENCHI_CUT_NONE) {
        const float PI = 3.14159265F, HP = 1.57079633F, D2R = 3.14159265F / 180.0F;
        const float rf  = is_band(x) ? vin[9] : R_FWD_MM;
        const float rf2 = is_fwd(x2) ? (is_band(x2) ? v[9] : R_FWD_MM) : ARC_R_MM;
        const float x_end = CUT_SHIFT_SIDE_MM + rf2 + v[0];
        const float R = CUT_SHIFT_R_MM;
        float ht = v[1];
        if (v[4] > 1.0F) { float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F; ht = v[1] + asinf(q) / D2R; }
        const float hq = ht * D2R;
        const float st = (hq > HP) ? 1.0F : -1.0F;
        const float dyy = x2 - x;
        const bool wig = ((dyy < 0.0F) == (st > 0.0F)) && (fabsf(hq - HP) > 2.0F * D2R);
        const float c1x = CUT_SHIFT_SIDE_MM + rf, c1y = x - rf;     /* 最初の右折の円 */
        float h = 0.0F, L = 0.0F;
        bool ok;
        if (wig) {
            ok = cut_two_circle(c1x, c1y, rf, x_end, x2 - st * v[2], v[2], st, hq, &h, &L);   /* 白い帯へ曲がる円に直接乗る */
        } else {
            const float sw = (dyy > 0.0F) ? 1.0F : -1.0F;
            ok = cut_two_circle(c1x, c1y, rf, x_end, x2 - sw * R, R, sw, HP, &h, &L);       /* 終点で向き 90度に戻る円 */
        }
        if (ok && h > 10.0F * D2R && h < PI - 10.0F * D2R && fabsf(h - HP) < 80.0F * D2R) {
            fd = true; fd_join = wig; fd_h = h; fd_L = L;
        }
    }
    /* 後ろ向きで、中継点なし（SHIFT_X を書かない）とき: スタートラインを越えるまでバックしたあと、車軸が y ＝ x の所で
     *   小さく左に曲がって、そのまま終点の方を向き、まっすぐ進む（大きく回り込まない）。
     *   x が −100 より手前なら、いったん −100 までバックしてスタートを成立させてから、y ＝ x まで前進して曲がる */
    bool  bd = false, bd_join = false;
    float bd_h = 0.0F, bd_L = 0.0F, bd_tx = 0.0F, bd_ty = 0.0F;
    if (!ed && !is_fwd(x) && x2 != x && GENCHI_CUT_SHIFT_X_MM == GENCHI_CUT_NONE) {
        const float PI = 3.14159265F, HP = 1.57079633F, D2R = 3.14159265F / 180.0F;
        const float rs  = CUT_BACK_PIVOT_R_MM;
        const float rf2 = is_fwd(x2) ? (is_band(x2) ? v[9] : R_FWD_MM) : ARC_R_MM;
        const float x_end = CUT_SHIFT_SIDE_MM + rf2 + v[0];
        const float R = CUT_SHIFT_R_MM;
        float ht = v[1];
        if (v[4] > 1.0F) { float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F; ht = v[1] + asinf(q) / D2R; }
        const float hq = ht * D2R;
        const float st = (hq > HP) ? 1.0F : -1.0F;
        const float dyy = x2 - x;
        const float c1x = CUT_SHIFT_SIDE_MM + rs, c1y = x;           /* 左に曲がる円（向き 180度から） */
        float h = 0.0F, L = 0.0F;
        bool ok, wig = false;
        /* 終点で向き 90度に戻るか、白い帯へ曲がる円に直接乗るか（切り返しになるときは直接乗る） */
        float hl90 = 0.0F, L90 = 0.0F;
        const float sw = (dyy > 0.0F) ? 1.0F : -1.0F;
        ok = cut_csc_gen(c1x, c1y, -1.0F, rs, PI, x_end, x2 - sw * R, sw, R, HP, &hl90, &L90);
        if (ok) { h = hl90; L = L90; wig = ((dyy < 0.0F) == (st > 0.0F)); }
        if (ok && wig && fabsf(hq - HP) > 2.0F * D2R) {
            float hj = 0.0F, Lj = 0.0F;
            if (cut_csc_gen(c1x, c1y, -1.0F, rs, PI, x_end, x2 - st * v[2], st, v[2], hq, &hj, &Lj)) { h = hj; L = Lj; bd_join = true; }
        }
        if (ok && h > 10.0F * D2R && h < PI - 10.0F * D2R && fabsf(h - HP) < 80.0F * D2R) {
            bd = true; bd_h = h; bd_L = L;
            bd_tx = c1x + rs * cosf(h); bd_ty = c1y - rs * sinf(h);  /* 左に曲がり終わる所 ＝ 線の始まり */
        }
    }
    if (ed) {
        const float HP = 1.57079633F;
        float q = sinf(eg.h - HP), qr = sinf(eg.ht - HP);
        if (q > 0.99F) q = 0.99F;
        if (q < -0.99F) q = -0.99F;
        if (qr > 0.99F) qr = 0.99F;
        if (qr < -0.99F) qr = -0.99F;
        if (is_fwd(x)) {
            const float rf = is_band(x) ? CUT_BAND_ENTRY_R(vin[9]) : R_FWD_MM;
            out[n++] = { RS_SET_HEADING, 0.0F, 0.0F, "0 置いた向きを基準にする（前向き 0度）。ライントレースはしない", ADJ_NONE };
            out[n++] = { RS_STRAIGHT, 0.0F, (x - rf + TRIM_FWD_MM) + PLACE_FWD_MM, "1 前へ（緑へ曲がり始める所まで）", ADJ_NONE };
            out[n++] = { RS_TURN, 90.0F, rf, "2 右折して、そのまま終点（緑と白の境目）の方へ向く", ADJ_NONE };
        } else {
            const float y_over = -REAR_MM + BACK_OVER_MM;
            out[n++] = { RS_SET_HEADING, 180.0F, 0.0F, "0 置いた向きを基準にする（後ろ向き 180度）。ライントレースはしない", ADJ_NONE };
            if (x >= y_over) {
                out[n++] = { RS_BACK_TO, 0.0F, (fabsf(x) > 0.5F ? x : 0.5F), "1 曲がる所（y ＝ GENCHI_CUT_X_MM）までバック（スタート成立）", ADJ_NONE };
            } else {
                out[n++] = { RS_BACK_TO, 0.0F, y_over, "1 後ろの端がスタートラインを越えるまでバック（スタート成立）", ADJ_NONE };
                out[n++] = { RS_FWD_TO, 0.0F, x, "2 曲がる所（y ＝ GENCHI_CUT_X_MM）まで前進", ADJ_NONE };
            }
            out[n++] = { RS_TURN, 90.0F, CUT_BACK_PIVOT_R_MM, "3 小さく左に曲がって、そのまま終点（緑と白の境目）の方へ向く", ADJ_NONE };
        }
        if (trk) { trk->k = n; trk->x0 = eg.t1x; trk->y0 = eg.t1y; }
        out[n++] = { RS_STRAIGHT, eg.Ld * q, eg.Ld, "緑をまっすぐ、終点（X 700・y ＝ GENCHI_CUT_X2_MM）を通って白へ", ADJ_NONE };
        const float bs = (fabsf(eg.hs - HP) <= 75.0F * 3.14159265F / 180.0F) ? 90.0F : 180.0F;   /* 向きの基準（表の書き方で ±80度まで） */
        float qs = sinf(eg.hs - bs * 3.14159265F / 180.0F);
        if (qs > 0.99F) qs = 0.99F;
        if (qs < -0.99F) qs = -0.99F;
        out[n++] = { RS_TURN, bs, CUT_SHIFT_R_MM, "白に入ってから曲がる", ADJ_NONE };
        out[n++] = { RS_STRAIGHT, eg.Ls * qs, (eg.Ls > 2.0F ? eg.Ls : 2.0F), "白の中をまっすぐ", ADJ_NONE };
        out[n++] = { RS_TURN, 90.0F, CUT_SHIFT_R_MM, "白い帯の形に乗る", ADJ_NONE };
        out[n++] = { RS_STRAIGHT, eg.Lr * qr, eg.Lr, "帯の中を進む（緑に出ない）", ADJ_NONE };
    } else if (bd) {
        float q = sinf(bd_h - 1.57079633F);
        if (q > 0.99F) q = 0.99F;
        if (q < -0.99F) q = -0.99F;
        const float y_over = -REAR_MM + BACK_OVER_MM;               /* 後ろの端がスタートラインを越える所（車軸の y） */
        out[n++] = { RS_SET_HEADING, 180.0F, 0.0F, "0 置いた向きを基準にする（後ろ向き 180度）。ライントレースはしない", ADJ_NONE };
        if (x >= y_over) {
            out[n++] = { RS_BACK_TO, 0.0F, (fabsf(x) > 0.5F ? x : 0.5F), "1 曲がる所（y ＝ GENCHI_CUT_X_MM）までバック（スタート成立）", ADJ_NONE };
        } else {
            out[n++] = { RS_BACK_TO, 0.0F, y_over, "1 後ろの端がスタートラインを越えるまでバック（スタート成立）", ADJ_NONE };
            out[n++] = { RS_FWD_TO, 0.0F, x, "2 曲がる所（y ＝ GENCHI_CUT_X_MM）まで前進", ADJ_NONE };
        }
        out[n++] = { RS_TURN, 90.0F, CUT_BACK_PIVOT_R_MM, "3 小さく左に曲がって、そのまま終点の方へ向く", ADJ_NONE };
        if (trk) { trk->k = n; trk->x0 = bd_tx; trk->y0 = bd_ty; }
        out[n++] = { RS_STRAIGHT, bd_L * q, bd_L, "緑を斜めにまっすぐ（終点へ）", ADJ_NONE };
        if (!bd_join) {
            out[n++] = { RS_TURN, 90.0F, CUT_SHIFT_R_MM, "終点で向き 90度に戻る（y ＝ GENCHI_CUT_X2_MM）", ADJ_NONE };
            out[n++] = { RS_STRAIGHT, 0.0F, 2.0F, "（向きを決めるための行）", ADJ_NONE };
        }
    } else if (fd) {
        const float rf = is_band(x) ? CUT_BAND_ENTRY_R(vin[9]) : R_FWD_MM;
        float q = sinf(fd_h - 1.57079633F);
        if (q > 0.99F) q = 0.99F;
        if (q < -0.99F) q = -0.99F;
        out[n++] = { RS_SET_HEADING, 0.0F, 0.0F, "0 置いた向きを基準にする（前向き 0度）。ライントレースはしない", ADJ_NONE };
        out[n++] = { RS_STRAIGHT, 0.0F, (x - rf + TRIM_FWD_MM) + PLACE_FWD_MM, "1 前へ（緑へ曲がり始める所まで）", ADJ_NONE };
        out[n++] = { RS_TURN, 90.0F, rf, "2 右折して、そのまま終点の方へ向く（向き 90度にしない）", ADJ_NONE };
        if (trk) {   /* 右折が終わる所 ＝ 線の始まり */
            trk->k = n; trk->x0 = CUT_SHIFT_SIDE_MM + rf - rf * cosf(fd_h); trk->y0 = (x - rf) + rf * sinf(fd_h);
        }
        out[n++] = { RS_STRAIGHT, fd_L * q, fd_L, "緑を斜めにまっすぐ（終点へ。決めた線を追う）", ADJ_NONE };
        if (!fd_join) {
            out[n++] = { RS_TURN, 90.0F, CUT_SHIFT_R_MM, "終点で向き 90度に戻る（y ＝ GENCHI_CUT_X2_MM）", ADJ_NONE };
            out[n++] = { RS_STRAIGHT, 0.0F, 2.0F, "（向きを決めるための行）", ADJ_NONE };
        }
    } else if (is_fwd(x)) {
        /* 前向き: そのまま前へ → 右へ曲がって（向き90度）緑を横切る。②は最初の右折の半径を x ごとに変える */
        float rf = is_band(x) ? vin[9] : R_FWD_MM;
        float y_stop = x - rf + TRIM_FWD_MM;                        /* 曲がり始める所の車軸の y（曲がり終わりが y = x） */
        out[n++] = { RS_SET_HEADING, 0.0F, 0.0F, "0 置いた向きを基準にする（前向き 0度）。ライントレースはしない", ADJ_NONE };
        out[n++] = { RS_STRAIGHT, 0.0F, y_stop + PLACE_FWD_MM, "1 前へ（緑へ曲がり始める所まで）", ADJ_NONE };
        out[n++] = { RS_TURN, 90.0F, rf, "2 緑へ右折（向き90度）", ADJ_NONE };
    } else {
        /* 後ろ向き: 後ろの端がスタートラインを越えるまでバック → 左へ曲がって緑を横切る */
        const float rb = cut_back_arc_r(x);
        float y_stop = x + rb - TRIM_MM;                            /* 曲がり始める所（半径 rb で曲がり終わりが y = x） */
        out[n++] = { RS_SET_HEADING, 180.0F, 0.0F, "0 置いた向きを基準にする（後ろ向き 180度）。ライントレースはしない", ADJ_NONE };
        if (!back_needs_fwd(x)) {
            /* 曲がる所が、後ろの端がスタートを越える所より手前 → そこまでバックして、そのまま曲がる */
            out[n++] = { RS_BACK_TO, 0.0F, (fabsf(y_stop) > 0.5F ? y_stop : 0.5F), "1 後ろの端がスタートラインを越えるまでバック（スタート成立）。曲がる所まで下がる", ADJ_NONE };
        } else {
            out[n++] = { RS_BACK_TO, 0.0F, 0.0F, "1 後ろの端がスタートラインを越えるまでバック（スタート成立）", ADJ_NONE };
            out[n++] = { RS_FWD_TO, 0.0F, 0.0F, "2 前進して、緑へ曲がる所（スタートラインの手前 MINUS_MM）まで戻る", ADJ_NONE };
        }
        out[n++] = { RS_TURN, 90.0F, rb, "3 緑へ左折（向き90度）", ADJ_NONE };
    }
    /* 緑を横切る直進（ここだけ緑に入ってよい）。そのあとは、白い帯の中を走る */
    if (ed || fd || bd) {
        /* 上で作った（中継点なし） */
    } else if (x2 == x) {
        /* 緑を横切る直進を、X ＝ GENCHI_CUT_TURN_AT_X_MM まで延ばす（書かなければ v[0]） */
        const float L0 = v[0] + (is_fwd(x) ? 0.0F : (ARC_R_MM - cut_back_arc_r(x)));   /* 左折の半径が小さい分だけ長く（終わりの X は同じ） */
        float Lc = L0;
        if (GENCHI_CUT_TURN_AT_X_MM != GENCHI_CUT_NONE && !is_fwd(x)) {   /* 後ろ向き（X < 0）のときだけ。前向き・帯（X ≥ 0）は延ばすと緑に出る（シミュで確認） */
            const float rin_c = is_fwd(x) ? (is_band(x) ? CUT_BAND_ENTRY_R(vin[9]) : R_FWD_MM) : cut_back_arc_r(x);
            const float xb = CUT_SHIFT_SIDE_MM + rin_c;              /* 直進の始まりの X */
            const float want = (float)GENCHI_CUT_TURN_AT_X_MM - xb;
            if (want > Lc) Lc = want;
        }
        ext_d = Lc - L0;
        out[n++] = { RS_STRAIGHT, 0.0F, Lc, "緑を横切る直進（ここに障害物が無い所を GENCHI_CUT_X_MM に決める）", ADJ_NONE };
    } else {
        /* 緑の中で y = x から y = x2 へ寄る。直進 → 曲がる → 斜めの直進 → 曲がって戻る → 直進。
         *   寄り終わった所から先は、x2 でまっすぐ横切ったときと同じ所（同じ X）まで直進するので、そのあとの形は x2 のまま */
        const float rf2   = is_fwd(x2) ? (is_band(x2) ? v[9] : R_FWD_MM) : ARC_R_MM;
        const float rin   = is_fwd(x)  ? (is_band(x) ? vin[9] : R_FWD_MM) : cut_back_arc_r(x);
        const float x_beg = CUT_SHIFT_SIDE_MM + rin;                /* 緑を横切る直進の始まりの X（入る所） */
        const float x_end = CUT_SHIFT_SIDE_MM + rf2 + v[0];         /* x2 でまっすぐ横切ったときの、直進の終わりの X */
        const float dy    = x2 - x;                                 /* 寄る量（＋＝コースの先の方＝進む向きの左） */
        const float ady   = fabsf(dy);
        const float R     = CUT_SHIFT_R_MM, LD_MIN = CUT_SHIFT_LD_MIN_MM;
        if (GENCHI_CUT_SHIFT_X_MM == GENCHI_CUT_NONE) {
            /* 中継点なし。始点（X ＝ x_beg、y ＝ x）で曲がり始め、斜めにまっすぐ進んで、
             *   終点（X ＝ x_end、y ＝ x2）でちょうど向き 90度に戻る。斜めの角度 θ と長さ L は、曲がる円（半径 R）2つと合わせて決める:
             *     X の長さ  2R sinθ ＋ L cosθ ＝ x_end − x_beg ／ 横の長さ  2R (1 − cosθ) ＋ L sinθ ＝ |x2 − x| */
            const float dX = x_end - CUT_DIRECT_SETTLE_MM - x_beg;   /* 終点の手前 CUT_DIRECT_SETTLE_MM で向き 90度に戻り終わる */
            float lo = 0.0F, hi = 70.0F * 3.14159265F / 180.0F;
            for (int i = 0; i < 40; i++) {
                const float m = 0.5F * (lo + hi);
                if (dX * sinf(m) - 2.0F * R * (1.0F - cosf(m)) < ady * cosf(m)) lo = m; else hi = m;
            }
            const float th = 0.5F * (lo + hi);
            float L = (dX - 2.0F * R * sinf(th)) / cosf(th);        /* 斜めの直進の長さ */
            if (L < 2.0F) L = 2.0F;                                  /* 1mm 以下だと向きが使われないので 2mm 以上 */
            const float lat = ((dy > 0.0F) ? -1.0F : 1.0F) * L * sinf(th);
            /* 終点のあとの最初の曲がり（白い帯へ）の円に、斜めの直進からそのまま乗れるときは、向き 90度に戻らない。
             *   その円は、終点 (x_end, x2)・向き 90度から半径 v[2] で曲がって向き h_t になる円（もともとの道と同じ円）。
             *   斜めの直進をその円に接するように向けて、円の終わり (qx, qy) からは、もともとの道と同じに走る */
            const float HP = 1.57079633F, D2R = 3.14159265F / 180.0F;
            float ht = v[1];
            if (v[4] > 1.0F) { float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F; ht = v[1] + asinf(q) / D2R; }
            const float hq = ht * D2R;
            const float st = (hq > HP) ? 1.0F : -1.0F;              /* 白い帯へ曲がる向き */
            const float ctx = x_end, cty = x2 - st * v[2];            /* その円の中心 */
            const float qx = ctx - st * v[2] * cosf(hq), qy = cty + st * v[2] * sinf(hq);   /* 円の終わり */
            float hl = 0.0F, Lc = 0.0F;
            /* 向き 90度に戻る曲がりと、白い帯へ曲がる向きが逆のとき（左→右、右→左）だけ。同じ向きなら、もともと続けて曲がるのでそのまま */
            const bool wiggle = (dy < 0.0F) == (st > 0.0F);
            const bool join = wiggle && (fabsf(hq - HP) > 2.0F * D2R) && cut_csc(x_beg, x, R, qx, qy, hq, v[2], &hl, &Lc);
            if (join) {
                float q = sinf(hl - HP);
                if (q > 0.99F) q = 0.99F;
                if (q < -0.99F) q = -0.99F;
                out[n++] = { RS_TURN, 90.0F, R, "始点から終点の方へ向く", ADJ_NONE };
                if (trk) {
                    const float sgn = (hl > HP) ? 1.0F : -1.0F;
                    trk->k = n; trk->x0 = x_beg - sgn * R * cosf(hl); trk->y0 = x - sgn * R + sgn * R * sinf(hl);
                }
                out[n++] = { RS_STRAIGHT, Lc * q, Lc, "斜めにまっすぐ（そのまま白い帯へ曲がる円に乗る。決めた線を追う）", ADJ_NONE };
            } else {
                out[n++] = { RS_TURN, 90.0F, R, "始点から終点へ向く", ADJ_NONE };
                if (trk) {
                    const float hd = HP + asinf(lat / L);
                    const float sgn = (hd > HP) ? 1.0F : -1.0F;
                    trk->k = n; trk->x0 = x_beg - sgn * R * cosf(hd); trk->y0 = x - sgn * R + sgn * R * sinf(hd);
                }
                out[n++] = { RS_STRAIGHT, lat, L, "終点へまっすぐ（斜め。決めた線を追う）", ADJ_NONE };
                out[n++] = { RS_TURN, 90.0F, R, "終点で向き 90度に戻る（y ＝ GENCHI_CUT_X2_MM）", ADJ_NONE };
                out[n++] = { RS_STRAIGHT, 0.0F, CUT_DIRECT_SETTLE_MM, "y ＝ x2 でまっすぐ（向きを落ち着かせてから、白い帯へ）", ADJ_NONE };
            }
        } else {
            const float TH_MAX = CUT_SHIFT_DEG_MAX * 3.14159265F / 180.0F;
            float th, ld;
            if (ady >= 2.0F * R * (1.0F - cosf(TH_MAX)) + LD_MIN * sinf(TH_MAX)) {
                th = TH_MAX;
                ld = (ady - 2.0F * R * (1.0F - cosf(th))) / sinf(th);
            } else {
                /* 2R(1−cosθ) ＋ LD_MIN・sinθ ＝ |寄る量| になる θ を、半分ずつ狭めて探す */
                float lo = 0.0F, hi = TH_MAX;
                for (int i = 0; i < 30; i++) {
                    const float m = 0.5F * (lo + hi);
                    if (2.0F * R * (1.0F - cosf(m)) + LD_MIN * sinf(m) < ady) lo = m; else hi = m;
                }
                th = 0.5F * (lo + hi);
                ld = LD_MIN;
            }
            const float x_lc = 2.0F * R * sinf(th) + ld * cosf(th);    /* 寄るのに使う X の長さ */
            float a = (float)GENCHI_CUT_SHIFT_X_MM - 0.5F * x_lc - x_beg;   /* 寄り始めるまでの直進 */
            if (a < 0.0F) a = 0.0F;
            if (x_beg + a + x_lc > x_end - 1.0F) a = x_end - 1.0F - x_beg - x_lc;   /* 直進の終わりまでに寄り終わる */
            if (a < 0.0F) a = 0.0F;
            float b = x_end - (x_beg + a + x_lc);                       /* 寄り終わってからの直進 */
            if (b < 1.0F) b = 1.0F;
            const float lat = ((dy > 0.0F) ? -1.0F : 1.0F) * ld * sinf(th);   /* 進む向き（+X）の左が y の＋。横は右が＋ */
            if (a > 1.0F) out[n++] = { RS_STRAIGHT, 0.0F, a, "緑を横切る直進（入る所 GENCHI_CUT_X_MM）", ADJ_NONE };
            out[n++] = { RS_TURN, 90.0F, R, "緑の中で寄る（曲がる）", ADJ_NONE };
            out[n++] = { RS_STRAIGHT, lat, ld, "緑の中で寄る（斜めの直進）", ADJ_NONE };
            out[n++] = { RS_TURN, 90.0F, R, "緑の中で寄る（曲がって戻る）", ADJ_NONE };
            out[n++] = { RS_STRAIGHT, 0.0F, b, "緑を横切る直進（出る所 GENCHI_CUT_X2_MM）", ADJ_NONE };
        }
    }
    if (!ed) {   /* 終点を境目にしたときは、上で「帯の中を進む」直線まで作った */
        out[n++] = { RS_TURN, v[1], v[2], "白い帯の中へ曲がる（緑に出ない）", ADJ_NONE };
        float L4 = (v[4] > 1.0F ? v[4] : 1.0F), lat4 = v[3];
        if (ext_d > 0.5F && v[4] > 1.0F) {
            /* 直進を延ばしたぶん、帯の中を進む直線を短くして、そのあとの所を変えない */
            float q = v[3] / v[4]; if (q > 0.99F) q = 0.99F; if (q < -0.99F) q = -0.99F;
            const float sx = sinf((v[1] + asinf(q) * 180.0F / 3.14159265F) * 3.14159265F / 180.0F);   /* その直線が X に進む割合 */
            if (sx > 0.3F) {
                float Ln = v[4] - ext_d / sx;
                if (Ln < 2.0F) Ln = 2.0F;
                lat4 = v[3] * Ln / v[4]; L4 = Ln;
            }
        }
        out[n++] = { RS_STRAIGHT, lat4, L4, "帯の中を進む（緑に出ない）", ADJ_NONE };
    }
    out[n++] = { RS_TURN, v[5], v[6], "帯に沿って曲がる（緑に出ない）", ADJ_NONE };
    out[n++] = { RS_STRAIGHT, v[7], (v[8] > 1.0F ? v[8] : 1.0F), "帯の中を進む（緑に出ない）", ADJ_NONE };
    /* 見えない線に乗って S字の直線へ。ここから先は x によらず同じ（表 A の9番以降） */
    out[n++] = { RS_S_LINE, 29.5F, 1511.0F, "S字の直線（見えない線に乗って走る）。最後の黒線を横切ったら次へ", ADJ_S_STRAIGHT };
    out[n++] = { RS_TURN, 0.0F, 120.0F, "線の右に出たら、左に曲がる（約35度）", ADJ_S_EXIT };
    out[n++] = { RS_FIND_LINE, -22.2F, 250.0F, "250mm走る間に左へ22.2mm。右から線をつかんでライントレースへ", ADJ_NONE };
    out[n++] = { RS_TURN, 0.0F, 120.0F, "（S字で線を横切れなかったときだけ）大きく左に曲がる", ADJ_S_BACK };
    out[n++] = { RS_FIND_LINE, -212.1F, 500.0F, "（S字で線を横切れなかったときだけ）右から線をつかむ", ADJ_S_BACK };
    out[n++] = { RS_TRACE_TO_END, 0.0F, 0.0F, "そこからライントレース（青#1まで）", ADJ_NONE };
    return n;
}

/* 表の長さ */
static const int ROUTE_PLAN_WHITE_N = (int)(sizeof(ROUTE_PLAN_WHITE) / sizeof(ROUTE_PLAN_WHITE[0]));
static const int ROUTE_PLAN_WHITE_B_N = (int)(sizeof(ROUTE_PLAN_WHITE_B) / sizeof(ROUTE_PLAN_WHITE_B[0]));

/* 【横と角度】横 = 距離 × sin(コースの向きからのずれ)。
 *   例: 459mm 走る間にコースの向きから +4.7度 → 459 × sin4.7度 ＝ 右へ37.6mm。
 * 【5番の斜めの直進】2回目の右折のあとは、コースの白い帯が真上（180度）に約30cm続く（帯の幅は約32cm）。
 *   斜めを40〜45度にすると約20cmで帯から出て緑に入る。左へ寄せすぎると5番か角3で左の緑に寄る。
 *   ※1番を横 0 にすると、右のタイヤがピンクの縁の延長（内側の緑の縁）の上を走る（すき間 約1mm）。
 *     緑に乗るときは、1番の横を −10 くらいにする。
 * 【S字のあと（9〜12番）】曲がる行の向き 0 ＝ S字の下の線の向き。曲がる量は 10番・12番の 横 で決まる
 *   （10番の横を −22.2 → 0 にすると、9番は約30度の左折になり、線とまっすぐに戻る）。
 */

/* ---- プログラムの中で使う形（表から作る。書き換えなくてよい） ---- */
struct route_step_t {
    route_step_type_t type;
    float deg;          /* 直進: 向き [deg] ／ 曲がる: 曲がる角度 [deg]（＋右 −左） */
    float mm;           /* 距離 または 半径 [mm] */
    const char* note;
    route_adj_t adj;
};

#define ROUTE_MAX_STEPS     (20)

/* ---- 走らせ方の定数（基本は触らない） ---- */
#define ROUTE_KH            (2.0F)    /* 向きのずれ1度あたりの操舵量 */
#define ROUTE_KD            (0.05F)   /* 向きのずれの変化に対するブレーキ */
#define ROUTE_STEER_MAX     (85.0F)   /* その場で回らないよう操舵を制限 */
#define ROUTE_STRAIGHT_DB_DEG (0.5F)  /* 直進の番で、向きのずれがこれより小さいときは操舵 0（左右とも 100）[度]。0 ＝ 使わない */
#define ROUTE_FOUND_REF     (60)      /* これ未満（緑以外）なら線を見つけた（換算後の反射光） */
#define ROUTE_PASSED_REF    (80)      /* 8番など: 黒のあと、これ以上で白に出た＝線を横切り終わった */
#define ROUTE_S_WINDOW_MM   (350.0F)  /* 8番: 終わりのこの距離だけ線を見る */
#define ROUTE_TRACE_RIGHT    (1)      /* LT1（スタート→青）のライントレースでなぞる縁。0 ＝ 左の縁 ／ 1 ＝ 右の縁。
                                        *   緑ショートカットはどちらでも使う。ショートカットのあと線に乗る所も、なぞる縁に合わせて変わる
                                        *     左: S字の直線で黒に入った所 ／ 線の右から戻るときは、黒の中に入ってから（ROUTE_FIND_CROSS）
                                        *     右: S字の直線で黒を越え終わる所 ／ 線の右から戻るときは、右の縁で黒が見えた所
                                        *   MODE_LINE（ショートカットなし）でもこの縁でなぞるので、置く位置を合わせる */
#define ROUTE_S_DIRECT_TRACE (1)      /* 1 ＝ S字の直線の終わりの ROUTE_S_WINDOW_MM で黒線に入ったら、その場でライントレースへ
                                        *   （直線は線を左から右へ横切るので、入った所はちょうど線の左の縁＝なぞる縁）。
                                        *   左へ曲がって線をつかみ直す動きはしない。0 ＝ 4.1 と同じ（線を越えてから左へ曲がってつかむ） */
#define ROUTE_S_ALIGN        (1)      /* 1 ＝ 上で黒に入ったら、すぐライントレースにせず、左（反時計回り）に曲がって線の向き（0度）にそろえてから始める。
                                        *   直進のまま線に入るので、すぐ始めると次の周期にはセンサーが線の右の白に出ていることがあり、
                                        *   左の縁をなぞる PID がさらに右へ曲げて線から外れる。
                                        *   曲がる円の半径は、そろえ終わったときセンサーが黒に入った所（線の左の縁）に残るように、入った角度から決める
                                        *     R ＝ (ROUTE_S_ALIGN_SHIFT_MM ＋ センサーの前の長さ × sin 角度) ÷ (1 − cos 角度)   （約 30度なら R ≒ 230mm）
                                        *   半径の上下限・終わりの角度・曲がる強さを 0 に戻す角度は ROUTE_FIND_ALIGN_* と同じものを使う。0 ＝ すぐライントレース */
#define ROUTE_S_ALIGN_SHIFT_MM (-6.0F) /* そろえ終わったときのセンサーの位置。黒に入った所から右へ何 mm か（＋で線の中へ、−で左の白の方へ）。
                                        *   そろえたあとセンサーが線の右の白にいたらマイナスへ、左の白で線を探しすぎるならプラスへ（5mm ずつ） */
#define ROUTE_BACK_POWER    (100)      /* RS_BACK_TO: バックの強さ（100が最大） */
/* 緑ショートカットの最初をなめらかにする
 *   バックの始め ROUTE_BACK_ACCEL_MM で少しずつ速く、終わり ROUTE_BACK_DECEL_MM で少しずつ遅くして止まる。
 *   バックから前進に切り替えたあと ROUTE_SOFT_START_MM は、速さを ROUTE_SOFT_MIN_PCT % から少しずつ上げる。
 *   （急に −70 → ＋100 に切り替えると、タイヤが空回りして機体がガクッと揺れ、距離もずれる） */
#define ROUTE_BACK_ACCEL_MM   (20.0F)
#define ROUTE_BACK_DECEL_MM   (40.0F)
#define ROUTE_BACK_START_PCT  (60)     /* バックの「走り出し」の速さ [%] */
#define ROUTE_BACK_MIN_PCT    (40)      /* バックの「終わり」（止まる手前）の速さ [%]。行き過ぎ防止なので下げたまま */
#define ROUTE_SOFT_START_MM   (40.0F)
#define ROUTE_SOFT_MIN_PCT    (60)      /* 前進に切り替えた直後の速さ [%]（ここで全力にすると空回りする） */
/* 後ろ向きスタートを「加速の強さ」で決める（ROUTE_GB_SMOOTH 1）
 *   バック → 前進して緑へ曲がる、を 1本のなめらかな速さの変化で走る。
 *   ・加速も減速も ROUTE_GB_ACC_MMPS2 を超えない（機体が浮かない強さで、いちばん早く）。
 *   ・加速の強さそのものも ROUTE_GB_JERK_MMPS3 で少しずつ変える（ガクッと押さない）。
 *   ・バックは「その場所でちょうど止まれる速さ」で走るので、止まる手前でのろのろ進まない。
 *   ・バックの減速と前進の加速は同じ向きの力なので、止まった所で力を抜かずにそのまま前進へつなぐ（押し直さない）。
 *     前進は曲がる強さも速さと同じ割合にするので、曲がる円の大きさは変わらない。
 *   バックの走り出しで浮くときは ROUTE_GB_BACK_ACC_MMPS2 を、切り替え・前進で浮く／滑るときは ROUTE_GB_ACC_MMPS2 を下げる。遅いときは上げる。ROUTE_GB_SMOOTH 0 ＝ 前の動き（BACK_START / MIN / SOFT） */
#define ROUTE_GB_SMOOTH        (1)
#define ROUTE_GB_ACC_MMPS2     (7000.0F)  /* 加速・減速の上限 [mm/s²]（3000〜9000） */
#define ROUTE_GB_JERK_MMPS3    (200000.0F) /* 加速の強さの変え方の上限 [mm/s³]（0.035秒かけて上限の強さにする。ガクッとするなら下げる） */
#define ROUTE_GB_BACK_START_PCT  (60.0F)    /* バックの走り出しの出力 [%]。遅いなら上げる、浮くなら下げる（10 ずつ） */
#define ROUTE_GB_BACK_ACC_MMPS2  (4000.0F)  /* バックの走り出しのあとの加速の上限 [mm/s²]。
                                            *   浮くなら 500 ずつ下げる。減速と前進の加速は ROUTE_GB_ACC_MMPS2 のまま */
#define ROUTE_GB_BACK_JERK_MMPS3 (200000.0F) /* バックで加速の強さを上げる速さ [mm/s³]（ROUTE_GB_JERK_MMPS3 と同じ）。ガクッとするなら下げる */
#define ROUTE_GB_V100_MMPS     (525.0F)   /* 出力 100% のときの速さ [mm/s]（ラリーの実測） */
#define ROUTE_GB_BACK_MAX_PCT  (100.0F)   /* バックのいちばん速い出力 [%] */
#define ROUTE_GB_LAG_S         (0.05F)    /* モーターの遅れ [s]（前進に切り替えた直後、まだ下がっている間を見込む） */
#define ROUTE_GB_BACK_EXTRA_MM (15.0F)    /* 曲がる所までバックするとき、余分に下がる長さ [mm]。緑を横切る線が x より手前（スタートライン側から遠い方）に
                                           *   ずれるなら大きく、先にずれるなら小さく（5mm ずつ）。−205 より手前の x（前進して戻るとき）には効かない */
#define ROUTE_GREEN_SIDE_MM   (92.0F)   /* 緑: 置いた横の位置（タイヤの外側をピンクの縁に合わせると、車体の真ん中は黒線の右92mm） */
#define ROUTE_GREEN_BACK_MAX_MM (470.0F) /* 緑（後ろ向き）: バックする距離の上限（念のため） */
#define ROUTE_GREEN_BACK_OVER_MM (10.0F) /* 緑（後ろ向き）: 車体の後ろの端が、スタートラインをこれだけ越えるまでバックする（少しでも越えればスタート） */
#define ROUTE_GREEN_FWD_MAX_MM  (350.0F) /* 緑（後ろ向き）: 前進して戻る所の上限（スタートラインの手前） */
#define ROUTE_S_LINE_X        (1507.0F) /* RS_S_LINE: S字の直線が通る点 [mm] */
#define ROUTE_S_LINE_Y        (131.0F)
#ifndef ROUTE_CUT_TRACK
#define ROUTE_CUT_TRACK       (1)        /* 緑の斜めの直進で、今いる所から終点へ向かう（1）／ 決めた向きで進むだけ（0） */
#endif
#define ROUTE_CUT_AIM_END_MM    (60.0F)  /* 直進の終わりのこの長さは、終点へ向かわずに線の向きにそろえる [mm] */
#define ROUTE_CUT_TRACK_MAX_DEG (30.0F)  /* 終点へ向かい直すために、線の向きから変える一番大きい角度 [度] */
#define ROUTE_S_LINE_LOOK_MM  (150.0F)  /* RS_S_LINE: 線に寄るときの先読み距離（大きいほどゆっくり寄る） */
/* S字の直線で、内側の角の障害物をよける（よける量は genchi.h に GENCHI_AVOID1〜3_MM を書く。書かなければ 0 ＝ 直線のまま）
 *   1 ＝ 1つ目の角（CP1 のあと、左の内側の緑）  → 右へよける
 *   2 ＝ 2つ目の△（CP2 の所、右の外側の緑）    → 左へよける
 *   3 ＝ 3つ目の△（CP3 の手前、左の緑）        → 右へよける
 *   どの角も、反対側は 150mm ほど空いている。よける量の上限（シミュレーションで、置いた向き±1度・ジャイロ±1%でも完走する所）:
 *     1・2 は 80mm まで、3 は 40mm まで（3 を大きくすると、CP3 の手前で黒線を早く越えてしまい、線をつかみ損ねることがある） */
#ifndef GENCHI_AVOID1_MM
#define GENCHI_AVOID1_MM (0)
#endif
#ifndef GENCHI_AVOID2_MM
#define GENCHI_AVOID2_MM (0)
#endif
#ifndef GENCHI_AVOID3_MM
#define GENCHI_AVOID3_MM (0)
#endif
#define ROUTE_AVOID_S0        (-300.0F)  /* よけ始める所（見えない線の上の位置 [mm]。(1507,131) が 0） */
#define ROUTE_AVOID_S1        (150.0F)   /* 1つ目の角（いちばん寄る所） */
#define ROUTE_AVOID_S2        (690.0F)   /* 2つ目の△ */
#define ROUTE_AVOID_S3        (1180.0F)  /* 3つ目の△ */
#define ROUTE_AVOID_S4        (1450.0F)  /* よけ終わり（ここから先は直線のまま、線をつかむ） */
/* RS_FIND_LINE で黒線が見えないとき（S字の直線のあと、線の右の外側にいる）の動き。genchi.h ではなくここで決める
 *   ・見えないまま ROUTE_FIND_SEEK_AFTER_MM 走ったら（または緑に出たら）、外側の車輪は 100 のまま内側を遅くして、
 *     半径 ROUTE_FIND_SEEK_R_MM で線の方へ（反時計回りに）曲がりながら探す。線の向きから ROUTE_FIND_SEEK_MAX_DEG まで
 *   ・黒が見えたら、すぐにライントレースにしない（急な角度で入ると左右に大きく振れて、ぎこちなかった）。
 *     線に入った角度から、センサーが線の左の縁に着くちょうどの半径を計算して、時計回りに曲がって線の向き（0度）にそろえ、
 *     そろった所でライントレースへ（線の左の縁から、まっすぐな向きで始まる）
 *   ・線に入った角度が ROUTE_FIND_ALIGN_MIN_DEG より浅いときは、そのままライントレースへ */
#define ROUTE_FIND_SEEK           (1)       /* 1 ＝ 使う ／ 0 ＝ まっすぐ探して、見えなければライントレース */
#define ROUTE_FIND_SEEK_AFTER_MM  (120.0F)  /* これだけ走っても黒が見えなければ、曲がって探し始める [mm]（前は 250） */
#define ROUTE_FIND_SEEK_R_MM      (250.0F)  /* 探すときに曲がる円の半径 [mm]。小さいほど早く線に着く */
#define ROUTE_FIND_SEEK_MAX_DEG   (45.0F)   /* 線の向きから、ここまでしか曲がらない [度] */
#define ROUTE_FIND_SEEK_MAX_MM    (700.0F)  /* これだけ探しても見えなければ、ライントレースにする */
#define ROUTE_FIND_ALIGN_MIN_DEG  (12.0F)   /* 線に入った角度がこれ以上なら、曲がって線の向きにそろえてからライントレース [度] */
#define ROUTE_FIND_ALIGN_R_MIN    (110.0F)  /* そろえるときの円の半径の下限 [mm]（小さいと内側の車輪が止まりかけて不安定） */
#define ROUTE_FIND_ALIGN_R_MAX    (600.0F)  /* 上限 [mm]（大きいとそろうまでに時間がかかる） */
#define ROUTE_FIND_ALIGN_DONE_DEG (3.0F)    /* 線の向きとの差がこれより小さくなったらライントレースへ [度] */
#define ROUTE_FIND_ALIGN_EASE_DEG (12.0F)   /* そろえる終わりのこの角度で、曲がる強さを少しずつ 0 にする（ライントレースに切り替えた瞬間に操舵が段にならない）[度] */
#define ROUTE_FIND_U_STEP         (6.0F)    /* 探す・そろえる間は、操舵を 1周期（10ms）にこれだけしか変えない（反時計回り → 時計回りに急に切り替わらない） */
#define ROUTE_LINE_HALF_MM        (10.0F)   /* 黒線の幅の半分 [mm]（線は約 20mm） */
#define ROUTE_SENSOR_AHEAD_MM     (60.0F)   /* 車輪の軸からカラーセンサーまで、前へ何 mm（違っていたらメジャーで測って直す） */
#define ROUTE_FIND_CROSS          (1)       /* 1 ＝ 線の右から線をつかむとき（S字で線を越えたあと・横切れなかったとき）、右の縁で黒が見えてもすぐライントレースにしない。
                                             *   センサーが黒の真ん中（ROUTE_FIND_DEEP_REF 未満）に入るか、線を越えて左の縁に着いてから切り替える。
                                             *   右の縁で切り替えると、左の縁をなぞる PID が右の縁をなぞろうとして右の白へ外れるため。
                                             *   0 ＝ 右の縁で黒が見えたらすぐ切り替える */
#define ROUTE_FIND_DEEP_REF       (30)      /* これより暗ければ「黒の真ん中」（黒 5・白 98・なぞる値 51.5 の換算後）。真ん中まで入らずに切り替わるなら下げる */
#define ROUTE_FIND_CROSS_DEG      (8.0F)    /* 黒が見えたあと、向きが線とほぼ同じなら、この角度だけ左を向いて黒の中へ入る [度] */
#define ROUTE_FIND_CROSS_MAX_MM   (400.0F)  /* 黒が見えてからこれだけ走っても入れなかったら、そのままライントレースへ [mm] */
#define ROUTE_FWD_DECEL_MM    (80.0F)   /* RS_FWD_TO: 終わりのこの距離で遅くする */

struct route_state_t {
    int   k;            /* いま何番を実行中か */
    float dist;         /* その番で進んだ距離 [mm] */
    float psi_off;      /* ジャイロ − コースの向き [deg] */
    float h_prev;       /* 直前の番の終わりの向き（予定）[deg] */
    float prev_herr;
    bool  herr_ready;
    bool  enabled;
    bool  found_fail;   /* 線を見つけられずに次へ進んだことがある */
    bool  seen_black;   /* 8番: 黒を見た */
    float soft_left;    /* バックのあと、ゆっくり走り出す残りの距離 [mm] */
    float x, y;         /* 今いる場所（コースの座標 [mm]。緑ショートカットで使う） */
    const route_step_t* plan;   /* 表から作った、プログラムの中で使う表 */
    int   n;                    /* 表の長さ */
};

/* 走行の最初に1回（genchi.h の GENCHI_START_MODE で表を選ぶ。MODE_WHITE＝表 A、MODE_GREEN＝表 D、MODE_LINE なら使わない） */
/* 表づくり（cut_plan_build＋build_plan）だけを先に済ませる。
 *   探索範囲を ±400 に広げてから、route_begin が呼ばれる最初の制御周期で待ちが出た。
 *   フォースセンサーを押す前にこれを呼んでおけば、押した瞬間から走り出せる。
 *   中身は GENCHI_CUT_X_MM（コンパイル時の定数）だけに依存する純粋な計算なので、
 *   いつ呼んでも結果は同じ。2回目以降は何もしない。 */
void route_prepare(void);
void route_begin(route_state_t& st, bool enable);

/* 10msごとに1回。
 *   dist_mm     : 前回から進んだ距離 [mm]（前進が＋）
 *   heading_deg : ジャイロの向き（右回りが＋）
 *   ref         : 換算後の反射光（黒≒5、白≒98）
 *   green       : いま緑の上か
 * 戻り値 true  : steer と drive で走る（左=drive+steer、右=drive−steer）
 *        false : ライントレースで走る
 * *rejoined     : この周期でライントレースに切り替えた（PIDの状態を作り直すこと）
 * *lost_now     : 線を見つけられないまま切り替えた（見失い時の操舵保持をしないこと） */
bool route_step(route_state_t& st, float dist_mm, float heading_deg, int ref, bool green,
                float* steer, int* drive, bool* rejoined, bool* lost_now);

#endif /* ROUTE_PLAN_H */