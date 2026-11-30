// ============================================================================
// carry_run.h — 運搬（ゲートを集めてから周回へ入るまで）を走る
// ============================================================================
#ifndef CARRY_RUN_H
#define CARRY_RUN_H
#include "robot_context.h"
#include "carry_plan.h"

// 経路を読み込み、段を順に走る。最後の段（周回）は circle_run が受け持つ。
bool carry_run(RobotContext& ctx,const CarryConfig& config,uint64_t run_start_us);
// 原点（LAP の青帯の終わり）から、実際に止まった所までの距離 [mm]。carry_front が渡す。
void carry_set_entry_overrun(double mm);

// ---- 走り終わりの表示に使う記録（実機ではシリアルが見えないため） ----
char   carry_failure_detail();    // 止まった原因の文字（app.cpp の finish() の表を参照）
int    carry_failure_step();      // 止まった段の番号（0起点。-1=走り始める前）
char   carry_failure_kind();      // 止まった段の種類 T移動 C掴み P押し R離し V旋回 L位置調整 O周回
int    carry_failure_gate();      // そのとき相手にしていたゲート 0赤 1青 2黄 -1なし
double carry_failure_cross();     // 止まった瞬間の横ずれ [mm]。正=予定線より右
int    carry_stall_count();       // 段を諦めて先へ進んだ回数（never_stop / stall_continue）
char   carry_stall_first();       // 最初に諦めた段の原因の文字
int    carry_pivot_measured_deg();// 離脱のその場旋回が実際に回った角度（最初の1回）
int    carry_pivot_wanted_deg();  // 同じく、回るはずだった角度
char   carry_catch_gate();        // 最後に掴みに行ったゲート R/B/Y。無ければ '-'
double carry_catch_lateral_mm();  // 掴みに入る直前の横ずれ [mm]。正=予定線より右
int    carry_catch_grey_count();  // そこまでに効いた灰色の目印の数
int    carry_nudge_applied();     // 当日の手直し（carry_nudge.h）が効いた行数
double carry_push_snap_mm();      // 最後の押しが計画からどれだけ離れて終わったか [mm]
bool   carry_push_on_contact();   // その押しが「当たって」止まったか
#endif
