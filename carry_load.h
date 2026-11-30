// ============================================================================
// carry_load.h — 押している間の車輪の速さと負荷を読む
// ============================================================================
#ifndef CARRY_LOAD_H
#define CARRY_LOAD_H
#include "carry_load_detector.h"

struct RobotContext;
// 左右の車輪の速さ [deg/s] と負荷 [mNm] を読む。読めなければ false。
bool carry_read_push_load(RobotContext& ctx,carry_load::Reading& reading);
#endif
