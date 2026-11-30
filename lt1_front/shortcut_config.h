#ifndef SHORTCUT_CONFIG_H
#define SHORTCUT_CONFIG_H

/* ============================================================================
 *  LT1（スタート〜LAP の青）の近道の設定
 * ----------------------------------------------------------------------------
 *  走り方そのもの（直進・曲がる・線をなぞるの順番と、距離・角度）は
 *  route_plan.h の表に書いてある。ここは機体の寸法と緑の判定。
 *  スタートの置き方・S字の直線のずらし・ジャイロのずれ・白黒の値は genchi.h（現地調整）。
 *
 *  試す前に
 *    1) スタートの置き方を毎回そろえる（genchi.h と route_plan.h の【スタートの置き方】）。
 *    2) 車輪の直径と輪距は course_config.h の値（運搬と同じ実測値）を使う。
 *    3) 緑の色を測って CFG_LT1_SC_GREEN_* を合わせる（H・S と換算後の反射光）。
 *  SC_ENABLE を 0 にすると、近道を使わないふつうのライントレースになる。
 * ========================================================================== */

#include "../course_config.h"

/* 使うかどうか（1=使う / 0=使わない） */
#define SC_ENABLE              (1)

/* 走るコース（1=Lコース / 0=Rコース）。course_config.h の CFG_COURSE_IS_L に連動する。
 * R コースは表の右と左を入れ替えて使う。 */
#define SC_COURSE_IS_L         (CFG_COURSE_IS_L ? 1 : 0)

/* 車輪の直径 [mm]（走った距離の計算に使う）と、左右のタイヤの間隔 [mm]（曲がるときに
 * 最初に左右の速さの差をどれだけつけるかに使う。ずれはジャイロが直す）。 */
#define SC_WHEEL_DIAMETER_MM   ((float)CFG_WHEEL_DIAMETER_MM)
constexpr float CFG_LT1_SC_TREAD_MM = (float)CFG_RALLY_TREAD_MM;

/* 向きは pbio_imu_get_heading の 3D（重力基準）で読むので、ハブの傾き（約51度）による
 * 倍率の誤差は出ない。傾きの値は course_config.h の CFG_IMU_TILT_DEG。
 * 止まっているのに増えていく分の補正は genchi.h の J。 */

/* 車輪の軸から車体の後ろの端までの長さ [mm]（後ろ向きに置いてバックするとき先頭になる端）。
 * 緑ショートカットを後ろ向きに置くとき、この端がスタートラインを越えるまでだけバックする。 */
constexpr float SC_ROBOT_REAR_MM = 110.0F;

/* 緑の判定（色相・彩度と、換算後の反射光）。布の上で実測して合わせること。
 *   緑は反射光が黒に近いので、線を探すときに緑の縁を線と間違えないよう色で見分ける。
 *   換算後の反射光 = 5 + (生の値 − GENCHI_BLACK) × 93 ÷ (GENCHI_WHITE − GENCHI_BLACK) */
constexpr int   CFG_LT1_SC_GREEN_H_MIN = 90;
constexpr int   CFG_LT1_SC_GREEN_H_MAX = 180;
constexpr int   CFG_LT1_SC_GREEN_S_MIN = 25;
constexpr int   CFG_LT1_SC_GREEN_REF_MIN = 6;
constexpr int   CFG_LT1_SC_GREEN_REF_MAX = 60;

#endif /* SHORTCUT_CONFIG_H */
