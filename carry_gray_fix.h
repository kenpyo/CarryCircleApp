// ============================================================================
// carry_gray_fix.h — カラーセンサの読み値と、灰色の目印の判定
// ============================================================================
#ifndef CARRY_GRAY_FIX_H
#define CARRY_GRAY_FIX_H

struct CarryGrayReading { int reflection,h,s,v; };

// センサの値が範囲内か（範囲外ならセンサの異常として扱う）。
inline bool carry_gray_valid(const CarryGrayReading& r) {
    return r.reflection>=0 && r.reflection<=100 && r.h>=0 && r.h<=360 &&
        r.s>=0 && r.s<=100 && r.v>=0 && r.v<=100;
}
// 灰色の目印の上か。コースで測った値（反射 59/H199/S36/V87、反射 41/H200/S39/V77）から決めた。
inline bool carry_is_gray(const CarryGrayReading& r) {
    return carry_gray_valid(r) && r.reflection>=30 && r.reflection<=68 &&
        r.s<=60 && r.v>=65 && (r.s<=15 || (r.h>=170 && r.h<=230));
}
#endif
