// ============================================================================
// course_config.h — コース・ゲート配置・ロボットの寸法など、当日に触る値
// ----------------------------------------------------------------------------
// 当日に書き換えるのは、ふつうは次の3つだけ:
//   1) CFG_COURSE_IS_L          … L コースなら true、R コースなら false
//   2) CFG_RALLY_L_* / R_*      … ゲート配置（規約のゲート番号をそのまま書く）
//   3) carry_nudge.h            … 走らせてみて、ずれた所だけ目標点を手で動かす
// ゲート配置などを変えると、次のビルドで経路が自動で焼き直される（bake_plan.sh）。
// 運搬・周回の細かい設定は carry_config.h と carry_plan.h、スタートから LAP までの
// ライントレース（LT1）の設定は lt1_front/ にある。
// ============================================================================
#ifndef COURSE_CONFIG_H
#define COURSE_CONFIG_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// コース
// ---------------------------------------------------------------------------
// プログラムはすべて L コースの動きとして書いてある。false にすると、左右の
// 車輪モーターの入れ替えとジャイロの符号反転によって、走り全体が L コースの
// 鏡像になる（robot_context.h）。LT1 の L/R（lt1_front/shortcut_config.h）も連動する。
// このファイルのほかの値（座標・角度・距離）は L コース基準のまま書き換えない。
constexpr bool CFG_COURSE_IS_L = true;

// ---------------------------------------------------------------------------
// ゲート配置（規約のゲート番号 G<列>-<行>。列・行は 1〜5）
// ---------------------------------------------------------------------------
// 赤と黄は横置き（COL1〜COL2 の 2 列、ROW の行）、青は縦置き（COL の列、ROW1〜ROW2）。
// R コースは規約の番号がすでに鏡像の位置を指しているので、読み替えずにそのまま書く。
// L コースの例: 赤(1-2,5) 青(3,1-2) 黄(4-5,1)
constexpr int CFG_RALLY_L_RED_COL1    = 1;
constexpr int CFG_RALLY_L_RED_COL2    = 2;
constexpr int CFG_RALLY_L_RED_ROW     = 5;
constexpr int CFG_RALLY_L_BLUE_COL    = 3;
constexpr int CFG_RALLY_L_BLUE_ROW1   = 1;
constexpr int CFG_RALLY_L_BLUE_ROW2   = 2;
constexpr int CFG_RALLY_L_YELLOW_COL1 = 4;
constexpr int CFG_RALLY_L_YELLOW_COL2 = 5;
constexpr int CFG_RALLY_L_YELLOW_ROW  = 1;
// R コースの例: 赤(1-2,2) 青(3,4-5) 黄(4-5,1)
constexpr int CFG_RALLY_R_RED_COL1    = 1;
constexpr int CFG_RALLY_R_RED_COL2    = 2;
constexpr int CFG_RALLY_R_RED_ROW     = 2;
constexpr int CFG_RALLY_R_BLUE_COL    = 3;
constexpr int CFG_RALLY_R_BLUE_ROW1   = 4;
constexpr int CFG_RALLY_R_BLUE_ROW2   = 5;
constexpr int CFG_RALLY_R_YELLOW_COL1 = 4;
constexpr int CFG_RALLY_R_YELLOW_COL2 = 5;
constexpr int CFG_RALLY_R_YELLOW_ROW  = 1;

// 実際に使う値（CFG_COURSE_IS_L で切り替わる）。
constexpr int CFG_RALLY_RED_COL1    = CFG_COURSE_IS_L ? CFG_RALLY_L_RED_COL1    : CFG_RALLY_R_RED_COL1;
constexpr int CFG_RALLY_RED_COL2    = CFG_COURSE_IS_L ? CFG_RALLY_L_RED_COL2    : CFG_RALLY_R_RED_COL2;
constexpr int CFG_RALLY_RED_ROW     = CFG_COURSE_IS_L ? CFG_RALLY_L_RED_ROW     : CFG_RALLY_R_RED_ROW;
constexpr int CFG_RALLY_BLUE_COL    = CFG_COURSE_IS_L ? CFG_RALLY_L_BLUE_COL    : CFG_RALLY_R_BLUE_COL;
constexpr int CFG_RALLY_BLUE_ROW1   = CFG_COURSE_IS_L ? CFG_RALLY_L_BLUE_ROW1   : CFG_RALLY_R_BLUE_ROW1;
constexpr int CFG_RALLY_BLUE_ROW2   = CFG_COURSE_IS_L ? CFG_RALLY_L_BLUE_ROW2   : CFG_RALLY_R_BLUE_ROW2;
constexpr int CFG_RALLY_YELLOW_COL1 = CFG_COURSE_IS_L ? CFG_RALLY_L_YELLOW_COL1 : CFG_RALLY_R_YELLOW_COL1;
constexpr int CFG_RALLY_YELLOW_COL2 = CFG_COURSE_IS_L ? CFG_RALLY_L_YELLOW_COL2 : CFG_RALLY_R_YELLOW_COL2;
constexpr int CFG_RALLY_YELLOW_ROW  = CFG_COURSE_IS_L ? CFG_RALLY_L_YELLOW_ROW  : CFG_RALLY_R_YELLOW_ROW;

// ---------------------------------------------------------------------------
// 運搬: 経路の選び方の上書き（当日、目で見て別の形にしたいとき）
// ---------------------------------------------------------------------------
// いま選ばれている形は carry_baked_plan.h の見出しに出る。-1 は自動。
// 指定に合う形が1つも組めなければ経路は作れない（黙って別の形には落ちない）。
//   PIN_ANVIL … 動かさないゲート（風車型の当て台）。0=赤 1=青 2=黄
//   PIN_FIRST … 先に運ぶゲート。0=赤 1=青 2=黄
//   PIN_INNER … 当て台のどちらの支柱を中心側にするか。0=a 1=b
//   PIN_SHAPE … 集める形。0=開き角120度固定 1=角度可変（端に寄った配置の逃げ道）
constexpr int CFG_CARRY_PIN_ANVIL = -1;
constexpr int CFG_CARRY_PIN_FIRST = -1;
constexpr int CFG_CARRY_PIN_INNER = -1;
constexpr int CFG_CARRY_PIN_SHAPE = -1;
// どちらの支柱をどう掴むか。1本目=GRAB1/SIDE1、2本目=GRAB2/SIDE2。
//   GRAB … 0=押す側の支柱 1=相方の支柱
//   SIDE … 0=押す向きから -45 度 1=+45 度（構える向き）
constexpr int CFG_CARRY_PIN_GRAB1 = -1;
constexpr int CFG_CARRY_PIN_SIDE1 = -1;
constexpr int CFG_CARRY_PIN_GRAB2 = -1;
constexpr int CFG_CARRY_PIN_SIDE2 = -1;

// 1本目を運んだあとの位置調整（押しは負荷で止めるので位置に誤差が残る。
// 2本目を掴みに行く前に、縦の黒線を横切って x、線の上の目印で y を取り直す）。
//   FIX_LINE … 0=左の線（団子線） 1=右の黒線 -1=自動
//   FIX_MARK_BY_HEIGHT=true … 1本目を押し終わった高さにいちばん近い目印を1つだけ読む
//   FIX_MARK / FIX_MARK2   … BY_HEIGHT=false のときだけ使う。線に入る目印と、線の上を
//                            走って最後に読む目印（0起点。左は4つ、右は3つ。-1=自動）
constexpr int  CFG_CARRY_PIN_FIX_LINE       = 0;
constexpr bool CFG_CARRY_FIX_MARK_BY_HEIGHT = true;
constexpr int  CFG_CARRY_PIN_FIX_MARK       = -1;
constexpr int  CFG_CARRY_PIN_FIX_MARK2      = -1;

// コース上の障害物（通れない区域）。L コースの座標 [mm]（x0,y0,x1,y1）。
// R コースは鏡像なので同じ値のままでよい。機体は KEEPOUT_MARGIN_MM 以上離れて通る。
constexpr int    CFG_CARRY_KEEPOUT_N = 1;
constexpr double CFG_CARRY_KEEPOUT[4][4] = {
    {-580, 485, -480, 580},   // LAP の青帯の右にある黄色の三角
};
constexpr double CFG_CARRY_KEEPOUT_MARGIN_MM = 20;

// ---------------------------------------------------------------------------
// 運搬: 走り方
// ---------------------------------------------------------------------------
// 原点（LAP の青帯の終わり）でのカラーセンサの x [mm]。LT1 がなぞる縁と同じにする
// （右の縁なら -725、左の縁なら -747.4。carry_front.cpp の static_assert で確かめる）。
constexpr double CFG_CARRY_ENTRY_SENSOR_X_MM = -725.0;

// どんな失敗でも走りを打ち切らず、その段を諦めて次へ進む（本番用）。止まった時点で
// 得点が終わるので、多少おかしくても最後まで走らせる。周回の入り方が外れていても入る。
// 調べるときは false にすると、おかしくなった所で止まって原因が表示に残る。
constexpr bool CFG_CARRY_NEVER_STOP = true;
// 動けなくなった段（1.2 秒で 2mm 進まない）を諦めて次へ進む。
constexpr bool CFG_CARRY_STALL_CONTINUE = true;
// 段の境目で止まらずに次の段へ流す。止まるのは次の段でその場旋回が要るときと、
// 止まった状態から始める段（掴み・位置調整・離す・周回）の前だけ。
constexpr bool CFG_CARRY_FLOW_STEPS = true;

// 部分走行（経路の一部だけを走らせて動きを見る）。-1 / -1 で通常走行。
// 段の番号は carry_baked_plan.h の行末のコメント。機体は「段 FROM の1つ前の段の終わり」の
// 位置・向きに置く。ジャイロは起動時の向きが基準なので、ふつうのスタートの向き
// （図の下向き＝+y）で電源を入れてから運んで置く。
constexpr int CFG_CARRY_PARTIAL_FROM = -1;
constexpr int CFG_CARRY_PARTIAL_TO   = -1;

// 縦線の黒で止まってから、滑りが収まるまで待つ時間 [ms]。
constexpr int CFG_LINE_JOIN_SETTLE_MS = 100;

// ---------------------------------------------------------------------------
// ロボットの寸法・センサ
// ---------------------------------------------------------------------------
// 車輪の直径 [mm]。直線を走らせた実測で合わせる（新しい値 = 今の値 × 実際の距離 / 指示した距離）。
// 走行面が変わると車輪の沈み込みが変わるので、当日の面で取り直す。
constexpr double CFG_WHEEL_DIAMETER_MM = 56.25;
// 輪距 [mm]（LT1 の円弧の左右差と、carry_plan.h の wheel_tread_mm に同じ値を使う）
#define CFG_RALLY_TREAD_MM 117.0
// ハブの取り付けの傾き [度]（IMU に教える）
constexpr float CFG_IMU_TILT_DEG = 51.0F;
// 出力 100% に当たる車輪の速さ [deg/s]
constexpr int CFG_MAX_SPEED_DPS = 720;
// 止める前のブレーキ（carry_turn の ct_brake）の1周期 [ms]
constexpr int CFG_CONTROL_PERIOD_MS = 10;
// スタートで置く向き [度]。後ろ向きに置く緑ショートカットでは、app.cpp が 180 度を足す。
constexpr float CFG_START_HEADING_DEG = 0.0F;
// 黒線の縁をなぞるときの目標の反射光（黒と白の境目の実測）
constexpr float CFG_LINE_TARGET_BRIGHTNESS = 41.0F;
// LT1 で、マーカーを数えたあと次を数え始めるまでの距離 [mm]
constexpr double CFG_MARKER_REARM_MM = 110.0;

// ---------------------------------------------------------------------------
// 移動のためのその場旋回（carry_turn.cpp）
// ---------------------------------------------------------------------------
// 出力 = KP × 残り角 [度] を、下限〜上限に収める。周期は POLL_US。
constexpr float CFG_DRIVE_TURN_POWER     = 85.0F;
constexpr float CFG_DRIVE_TURN_POWER_MIN = 40.0F;
constexpr float CFG_DRIVE_TURN_KP        = 3.5F;
constexpr int   CFG_DRIVE_TURN_POLL_US   = 2000;

// ライントレースのなぞる縁
enum lt_edge_t { LT_EDGE_LEFT, LT_EDGE_RIGHT };

#endif // COURSE_CONFIG_H
