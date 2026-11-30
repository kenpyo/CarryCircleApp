// ============================================================================
// robot_context.h — デバイスの参照をまとめた RobotContext と、共通の小さな関数
// ----------------------------------------------------------------------------
// デバイスは main_task で一度だけ作り、各モジュールへは RobotContext の参照を
// 渡す。モジュールの中でデバイスを作り直さない。
//
// 【ジャイロの扱い】
//   基準はスタート時に1回だけ張る（rc_set_heading）。走行中は張り直さない。
//   ジャイロ角は必ず rc_imu_heading() / rc_heading_raw_deg() / dr_yaw_deg() で読む
//   （imu.getHeading() を直接呼ぶと、Rコースで鏡像にならない）。
//
// 【Lコース／Rコース（鏡像）の扱い】
//   プログラムはすべて「Lコース」の動きとして書く。Rコースでは次の2か所だけで
//   左右を反転し、機体の動きをLコースの鏡像にする。
//     1) 左右の車輪モーターを入れ替える（app.cpp のデバイス生成）
//     2) ジャイロ角の符号を反転する（rc_imu_heading / rc_set_heading）
//   左右2輪の車は「左右の車輪を入れ替える」と曲がる向きだけが逆になり、軌跡が
//   ちょうど鏡に映した形になる。ライントレースの縁・旋回の向き・運搬の経路も、
//   個別に書き分けずに反転する。
//   各モジュールで CFG_COURSE_IS_L を見て左右を書き分けないこと
//   （二重に反転して、Rコースで元に戻ってしまう）。
// ============================================================================
#ifndef ROBOT_CONTEXT_H
#define ROBOT_CONTEXT_H

#include <stdint.h>

#include <libcpp/spike/Motor.h>
#include <libcpp/spike/ColorSensor.h>
#include <libcpp/spike/ForceSensor.h>
#include <libcpp/spike/UltrasonicSensor.h>
#include <libcpp/spike/IMU.h>
#include <libcpp/spike/Clock.h>
#include <libcpp/spike/Display.h>
#include <libcpp/spike/Light.h>

#include "course_config.h"   // CFG_COURSE_IS_L

struct RobotContext {
    // 左右の車輪は「Lコースで見た左右」。Rコースでは物理的なモーターが入れ替わる。
    //   Lコース: left=PORT_B(COUNTERCLOCKWISE) / right=PORT_A(CLOCKWISE)
    //   Rコース: left=PORT_A(CLOCKWISE)        / right=PORT_B(COUNTERCLOCKWISE)
    spikeapi::Motor&            left_wheel;
    spikeapi::Motor&            right_wheel;
    spikeapi::Motor&            arm_motor;     // PORT_C, COUNTERCLOCKWISE
    spikeapi::ColorSensor&      color_sensor;  // PORT_E
    spikeapi::ForceSensor&      force_sensor;  // PORT_D（スタート操作だけに使う）
    spikeapi::UltrasonicSensor& ultrasonic;    // PORT_F（使っていない）
    spikeapi::IMU&              imu;
    spikeapi::Clock&            clock;
    spikeapi::Display&          display;
    spikeapi::Light&            light;
};

// Lコース基準の角度 [deg] を、いま走っているコースの物理的な角度に変換する
// （Lコースはそのまま、Rコースは符号反転）。変換は往復とも同じ式。
inline float rc_mirror_deg(float deg) { return CFG_COURSE_IS_L ? deg : -deg; }

// ジャイロ角 [deg]（pbio: 時計回りが正）を「Lコース基準」で返す。
float rc_imu_heading(spikeapi::IMU& imu);
// rc_imu_heading(ctx.imu) と同じ（LT1 が使う）。
float rc_heading_raw_deg(RobotContext& ctx);

// ジャイロの基準を張る。「いまの向き＝deg（Lコース基準）」とし、反映を待つ。
void rc_set_heading(RobotContext& ctx, float deg, int settle_ms = 500);

// 左右の車輪の角度の平均から、進んだ距離 [mm]（絶対値）。
double rc_moved_mm(RobotContext& ctx, int32_t start_left, int32_t start_right);

void rc_sleep_ms(RobotContext& ctx, int ms);

// 両輪を止める（brake） / 止めたまま保持する（hold）
void rc_stop(RobotContext& ctx);
void rc_hold(RobotContext& ctx);

// 出力 [%] を車輪の速度 [deg/s] に直す（100% = CFG_MAX_SPEED_DPS）。
int  rc_pct_to_dps(int pct);

// ディスプレイに1文字出す
void rc_show(RobotContext& ctx, char c);

#endif // ROBOT_CONTEXT_H
