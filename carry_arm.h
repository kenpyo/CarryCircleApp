// ============================================================================
// carry_arm.h — アームを決めた角度まで動かす
// ============================================================================
#ifndef CARRY_ARM_H
#define CARRY_ARM_H
#include "robot_context.h"
#include "carry_plan.h"

// 車輪を止めてから、アームのモーターを target [度] まで power で回して保持する。
// ±3 度に入ったら成功。0.8 秒動かない・arm_timeout_ms を超えたら失敗。
bool carry_move_arm(RobotContext& ctx,int32_t target,int power,
                    const CarryConfig& config,uint64_t run_start);
#endif
