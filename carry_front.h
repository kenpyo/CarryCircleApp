// ============================================================================
// carry_front.h — スタートから LAP の青の終わりまで（LT1 と青の終わりで止まる部分）
// ============================================================================
#ifndef CARRY_FRONT_H
#define CARRY_FRONT_H
#include "robot_context.h"

// LT1 で LAP の青まで走り、青の終わりで止まる。止まった所までの距離を carry_run に渡す。

bool carry_front_run(RobotContext& ctx, uint64_t run_start_us);
#endif
