// ============================================================================
// lap_exit_config.h — LAP の青を確定してから、青の終わりまでなぞって止まる部分の設定
// ----------------------------------------------------------------------------
// LT1 が LAP の青を確定したら、止まらずに lt_simple で線をなぞったまま青の終わりまで
// 進み、hold で止める（carry_front.cpp）。そこが運搬の原点になる。
// ============================================================================
#ifndef LAP_EXIT_CONFIG_H
#define LAP_EXIT_CONFIG_H
#include <stdint.h>

// ---- lt_simple（黒線・青線のライントレースの制御） ----
constexpr uint32_t CFG_LTS_PERIOD_US      = 4 * 1000;  // 制御周期 4ms（ゲインはこの周期が前提）
constexpr float    CFG_LTS_BLACK_TARGET   = 41.0F;     // 黒線の縁の目標の反射光
constexpr float    CFG_LTS_BLUE_TARGET    = 43.5F;     // 青の上での目標の反射光
constexpr float    CFG_LTS_TARGET_STEP    = 0.5F;      // 目標を切り替えるときの1周期の変化
constexpr float    CFG_LTS_KP             = 0.45F;
constexpr float    CFG_LTS_KI             = 0.0F;
constexpr float    CFG_LTS_KD             = 2.50F;
constexpr float    CFG_LTS_INTEGRAL_MAX   = 100.0F;
constexpr float    CFG_LTS_STEER_MAX      = 40.0F;
constexpr float    CFG_LTS_STEER_ALPHA    = 0.35F;     // 操舵量の一次遅れ
// 青の判定（HSV と RGB の両方で見る）
constexpr int      CFG_LTS_BLUE_H_MIN          = 180;
constexpr int      CFG_LTS_BLUE_H_MAX          = 260;
constexpr int      CFG_LTS_BLUE_S_MIN          = 55;
constexpr int      CFG_LTS_BLUE_V_MIN          = 15;
constexpr int      CFG_LTS_BLUE_RGB_B_MIN      = 100;
constexpr int      CFG_LTS_BLUE_RGB_CHROMA_MIN = 25;
constexpr int      CFG_LTS_BLUE_MIN_REFLECTION = 8;

// ---- 青の終わりで止まる ----
constexpr int CFG_LAP_MARKER_EXIT_SPEED_PCT = 60;   // 青を確定してからの速さ [%]（止まる位置の誤差を小さくする）
constexpr int CFG_LAP_MARKER_EXIT_CONFIRM   = 5;    // 「青でない」がこの回数続いたら青の終わり（4ms ごと）
constexpr int CFG_LAP_MARKER_EXIT_MIN_MM    = 10;   // 青を確定してから、最低これだけは進む [mm]
constexpr int CFG_LAP_OVERRUN_MAX_MM        = 200;  // 青の終わりを見つけられないときの打ち切り [mm]
constexpr int CFG_LAP_EXIT_TIMEOUT_MS       = 8000; // 同じく時間の打ち切り [ms]
constexpr int CFG_LAP_HOLD_WAIT_MS          = 200;  // hold で止めたあと、滑ったぶんを戻し終えるまでの待ち [ms]

#endif
