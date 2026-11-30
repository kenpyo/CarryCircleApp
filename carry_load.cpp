// ============================================================================
// carry_load.cpp — 押している間の車輪の速さと負荷を読む
// ----------------------------------------------------------------------------
// spikeapi の Motor は負荷を返さないので、pbio のサーボを直接読む。
// サーボは app.cpp で作った Motor のものを借りるだけで、作り直しや設定はしない。
// ポートは物理的な配線で決まるので、ここだけは Lコース／Rコースで左右を入れ替える
// （app.cpp のモーターの入れ替えと同じ対応）。
// ============================================================================
#include "carry_load.h"
#include "robot_context.h"

bool carry_read_push_load(RobotContext&,carry_load::Reading& reading) {
    pbio_servo_t *left=nullptr,*right=nullptr;
    const auto left_port=CFG_COURSE_IS_L ? PBIO_PORT_ID_B : PBIO_PORT_ID_A;
    const auto right_port=CFG_COURSE_IS_L ? PBIO_PORT_ID_A : PBIO_PORT_ID_B;
    if (pbio_servo_get_servo(left_port,&left)!=PBIO_SUCCESS ||
        pbio_servo_get_servo(right_port,&right)!=PBIO_SUCCESS || !left || !right) return false;
    int32_t angle=0,left_speed=0,right_speed=0,left_load=0,right_load=0;
    if (pbio_servo_get_state_user(left,&angle,&left_speed)!=PBIO_SUCCESS ||
        pbio_servo_get_state_user(right,&angle,&right_speed)!=PBIO_SUCCESS ||
        pbio_servo_get_load(left,&left_load)!=PBIO_SUCCESS ||
        pbio_servo_get_load(right,&right_load)!=PBIO_SUCCESS) return false;
    reading={(double)left_speed,(double)right_speed,(double)left_load,(double)right_load};
    return true;
}
