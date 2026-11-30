// ============================================================================
// lt_simple.h — 黒線・青線のライントレースの制御だけを行う部品
// ----------------------------------------------------------------------------
// 1周期（4ms）の中身:
//   ・目標反射光を「黒 41 / 青 43.5」の間で 1周期 0.5 ずつ切り替える（青の判定は lts_is_blue）
//   ・反射光を直近3回の整数移動平均で平滑化
//   ・PID（KP 0.45 / KI 0 / KD 2.50、時間係数なし＝4ms周期前提）
//   ・操舵を ±40 に制限して一次フィルタ（α=0.35）
//   ・左 = 速度 + 操舵 / 右 = 速度 − 操舵 を ±100 に制限して setPower
// 止まる判断（青マーカー・タイムアウト）と周期の管理は呼び出し側（carry_front.cpp）が行う。
// 定数はすべて lap_exit_config.h の CFG_LTS_*。
//
// 【左右のエッジ】（Lコース基準。Rコースは全体が鏡像になるので、ここで書き分けない）
//   左エッジ: 線の左の縁をなぞる（センサの左が白・右が黒）。誤差 = 平均 − 目標。
//             白に寄る（反射光が上がる）→ 誤差が正 → 左を速く → 右へ曲がって線へ戻る
//   右エッジ: 線の右の縁をなぞる。誤差 = 目標 − 平均（符号が逆になるだけ）
// ============================================================================
#ifndef LT_SIMPLE_H
#define LT_SIMPLE_H

#include <stdint.h>
#include "robot_context.h"
#include "course_config.h"
#include "lap_exit_config.h"   // CFG_LTS_*

// 1周期ぶんのセンサ値（反射光・RGB・HSV を1回ずつ読む）
struct lts_sample_t {
    int                         reflection;
    spikeapi::ColorSensor::RGB  rgb;
    spikeapi::ColorSensor::HSV  hsv;
};

// ライントレースの状態。区間ごとに lts_begin で作り直す。
struct lts_state_t {
    lt_edge_t edge;               // なぞるエッジ
    int       speed;              // 速度[%]
    int32_t   ref_hist[3];        // 直近3回の反射光
    float     target;             // いまの目標反射光（黒 41 ⇔ 青 43.5 を 0.5 ずつ動く）
    float     integral;           // 積分（±CFG_LTS_INTEGRAL_MAX）
    float     prev_error;         // 前回の誤差
    float     smoothed_steering;  // 平滑操舵
};

// センサを1回ずつ読む（getRGB / getHSV / getReflection の順）
void lts_read(RobotContext& ctx, lts_sample_t& s);

// 青の判定（HSV か RGB のどちらかが青で、かつ反射光 > CFG_LTS_BLUE_MIN_REFLECTION）
bool lts_is_blue(const lts_sample_t& s);

// 開始。いま見ている色の目標反射光から始め、いまの反射光で平均の履歴を埋める。
// 積分・操舵フィルタは 0、前回誤差は「いまの誤差」（最初の周期の微分が 0 になる）。
void lts_begin(lts_state_t& st, lt_edge_t edge, int speed, const lts_sample_t& s);

// 速度だけ変える（PID の状態はそのまま）
void lts_set_speed(lts_state_t& st, int speed);

// 1周期ぶん: 目標を動かす → 平滑化 → PID → 操舵フィルタ → setPower
void lts_step(RobotContext& ctx, lts_state_t& st, const lts_sample_t& s);

#endif // LT_SIMPLE_H
