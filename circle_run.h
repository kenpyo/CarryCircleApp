// ============================================================================
// circle_run.h — 集めたゲートのまわりを周回する
// ============================================================================
#ifndef CARRY_CIRCLE_RUN_H
#define CARRY_CIRCLE_RUN_H
#include "robot_context.h"
#include "carry_tracking.h"
// 経路の円（中心・半径・向き）を回り続ける。戻るのは異常で止まったときだけ
// （never_stop のときは異常でも回り続けるので戻らない）。
bool carry_circle_run(RobotContext& ctx,const CarryConfig& config,
                      const CarryPlan& route,CarryOdom& pose,uint64_t run_start_us);
char carry_circle_failure_detail();  // 止まった原因の文字
double carry_circle_plan_gap_mm();   // 周回に入った場所から引いた円の中心と、計画の中心との差 [mm]
double carry_circle_laps_done();     // 実際に回れた周回数
#endif
