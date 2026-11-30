/* ============================================================================
 *  緑ショートカットの「置き方」と「通る場所」を、x（緑を横切る位置）から決める計算 ― 定数と判定だけ
 * ----------------------------------------------------------------------------
 *   使い方は何もない。genchi.h の GENCHI_CUT_X_MM に数字を入れてビルドするだけ（表はロボットの中で自動で作られる）。
 *   表を作る本体は route_plan.h の cut_plan_build()。ここは、その計算に使う数字（定数）と、
 *   ビルドのとき（コンパイル時）に決まる値（前向きか後ろ向きか・置く場所）を持つ。
 *
 *   【用語】 constexpr … 「ビルドのときに答えが決まる」という印。実行中に計算しないので、ロボットの動きに影響しない。
 *            x … スタートラインを 0 として、前（コースの進む向き）が＋、手前が−。機体の車軸の中心が緑を横切る線 [mm]
 * ========================================================================== */
#ifndef CUT_PLAN_H
#define CUT_PLAN_H

namespace cutplan {

constexpr float ARC_R_MM          = 120.0F;   /* 後ろ向きのとき、緑へ曲がる円の半径（車軸中心）[mm]。
                                               * 輪距の半分(58.5)にすると内輪が止まる＝片輪固定になる。
                                               * 両輪とも前進させるほうが揺れが収まり速いので、それより大きくする */
constexpr float REAR_MM           = 110.0F;   /* 車軸から後ろの端まで [mm]（実測 11cm） */
constexpr float FRONT_MM          = 100.0F;   /* 車軸から前の端まで [mm]（ケーブル・突起も含む。10cm） */
constexpr float BACK_OVER_MM      = 10.0F;    /* 後ろの端がスタートラインをこれだけ越えるまでバック */
constexpr float TRIM_MM           = 16.0F;    /* 後ろ向き: 曲がる所を手前にずらす量 [mm]（実機で測って直す） */
constexpr float R_FWD_MM          = 90.0F;    /* 前向き(x<75): 緑へ曲がる円の半径 [mm]（内輪は約22%で前進する） */
constexpr float TRIM_FWD_MM       = 9.0F;     /* 前向き: 曲がり始めを先へずらす量 [mm]（実機で測って直す） */
constexpr float FRONT_SAFETY_MM   = 9.0F;     /* 前の端がスタートラインを越えてから曲がり始めるまでの余裕 [mm] */
/* 置く場所は端の位置から決まる。直書きすると FRONT_MM / REAR_MM を直したときに
 * 食い違うので、必ず計算で出すこと。 */
constexpr float PLACE_FWD_MM      = FRONT_MM;   /* 前向き: 前の端をラインちょうどに置く → 車軸はラインの手前 100mm */
constexpr float PLACE_BACK_MM     = REAR_MM;    /* 後ろ向き: 後ろの端をラインちょうどに → 車軸はラインの手前 110mm */

constexpr float X_MIN_MM          = -350.0F;  /* ①前向き/後ろ向きの短い経路で使える x の範囲（旋回半径を 58.5mm にして下限を拡張） */
constexpr float X_MAX_MM          = 50.0F;
constexpr float BAND_X_MIN_MM     = 75.0F;    /* ②白い帯を上ってチェックポイント1を通る経路で使える x の範囲 */
constexpr float BAND_X_MAX_MM     = 650.0F;   /*   （x=650 は表 A の動きで緑を横切る線にあたる） */

/* ②の経路か（x が 75〜650） */
constexpr bool is_band(float x) { return x >= BAND_X_MIN_MM && x <= BAND_X_MAX_MM; }

/* 使える x か（範囲外はビルドが止まる。route_plan.cpp の static_assert） */
constexpr bool in_range(float x) { return (x >= X_MIN_MM && x <= X_MAX_MM) || is_band(x); }

/* 数字を補う組: 0 = 後ろ向き(x<0) ／ 1 = 前向き(0〜50) ／ 2 = ②(75〜650)。置き方が違うと形が違うので、組の中だけで補う */
constexpr int group(float x) { return x < 0.0F ? 0 : (x < BAND_X_MIN_MM ? 1 : 2); }

/* 前向きに置くか。②は必ず前向き。①は、前の端がスタートラインを越えてから曲がれる（x がおよそ 0 以上）なら前向き、
 * それより手前（スタートラインより後ろ側）を通るときだけ後ろ向き */
constexpr bool is_fwd(float x)
{
    return is_band(x) || (x - R_FWD_MM + TRIM_FWD_MM >= -FRONT_MM + BACK_OVER_MM + FRONT_SAFETY_MM);
}

/* 後ろ向きのとき、曲がり始める所の車軸の y [mm] */
constexpr float y_stop_back(float x) { return x + ARC_R_MM - TRIM_MM; }

/* 後ろ向きで「いったんスタートを越えるまでバック → 前進して戻る」が必要か */
constexpr bool back_needs_fwd(float x) { return y_stop_back(x) < -REAR_MM + BACK_OVER_MM; }

/* 前進して戻る所（スタートラインの手前 mm）。使わないときは 0 */
constexpr int minus_mm(float x) { return (!is_fwd(x) && back_needs_fwd(x)) ? (int)(-y_stop_back(x) + 0.5F) : 0; }

/* 置く場所（車軸がスタートラインの手前に何mm）。前向き 110 ／ 後ろ向き 170 */
constexpr int place_mm(float x) { return is_fwd(x) ? (int)PLACE_FWD_MM : (int)PLACE_BACK_MM; }

}  /* namespace cutplan */

/* genchi.h が使う名前（x は genchi.h の GENCHI_CUT_X_MM。マクロはここで書いても、使われる所で展開される） */
#define CUT_PLAN_MINUS_MM  (cutplan::minus_mm((float)GENCHI_CUT_X_MM))   /* 前進して戻る所（使わないときは 0） */
#define CUT_PLAN_PLACE_MM  (cutplan::place_mm((float)GENCHI_CUT_X_MM))   /* 置く場所 */

#endif /* CUT_PLAN_H */