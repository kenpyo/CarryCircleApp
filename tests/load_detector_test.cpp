#include "../carry_load_detector.h"
#include <cassert>
#include <cstdio>
#include <limits>
#include <initializer_list>

using namespace carry_load;
Reading normal{320,400,-20,30};

void arm(Detector& d) {
    for (uint64_t t=0;t<=1200000;t+=10000) d.update(t,normal);
    assert(d.phase==Phase::ARMED);
    assert(std::fabs(d.base_speed[0]-320)<0.1 && std::fabs(d.base_speed[1]-400)<0.1);
    assert(std::fabs(d.base_load[0]-20)<0.1 && std::fabs(d.base_load[1]-30)<0.1);
}
int main() {
    assert(MOVING_CONTACT_CONFIRM_US==40000 && CONFIRM_US==30000);
    assert(LOAD_RISE_MNM==7 && LOAD_RATIO==1.20);
    {
        Detector d;
        for (uint64_t t=0;t<=390000;t+=10000) {
            const bool high=(t/50000)%2;
            d.update(t,{320,400,high ? -80.0 : -10.0,high ? 90.0 : 15.0},true,true);
            assert(d.phase!=Phase::ARMED && d.phase!=Phase::CONTACT);
        }
        for (uint64_t t=400000;t<=900000;t+=10000) d.update(t,normal,true,true);
        assert(d.phase==Phase::ARMED);
        assert(std::fabs(d.base_load[0]-20)<1 && std::fabs(d.base_load[1]-30)<1);
        for (uint64_t t=910000;t<=1100000;t+=10000) d.update(t,{130,400,-55,30},true,true);
        assert(d.phase==Phase::CONTACT);
    }
    {
        Detector d;
        for (uint64_t t=0;t<=BASELINE_DEADLINE_US;t+=10000) {
            const bool high=(t/50000)%2;
            d.update(t,{320,400,high ? -80.0 : -10.0,high ? 90.0 : 15.0},true,true);
        }
        assert(d.phase==Phase::FAILED); // Do not learn a noisy load indefinitely.
    }
    // Real reads/logging add time to the 10 ms sleep; learning must tolerate it.
    for (uint64_t period : {12000u,15000u,20000u}) {
        Detector d;
        for (uint64_t t=0;t<=800000;t+=period) d.update(t,normal);
        assert(d.phase==Phase::ARMED);
        for (uint64_t t=820000;t<=1200000;t+=period) d.update(t,{130,400,-55,30});
        assert(d.phase==Phase::CONTACT && d.hit_mask==1);
    }
    {
        Detector d;
        for (uint64_t t=0;t<=BASELINE_DEADLINE_US;t+=40000) d.update(t,normal);
        assert(d.phase==Phase::FAILED); // Too few observations must still fail learning.
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=3000000;t+=10000) d.update(t,normal);
        assert(d.phase==Phase::ARMED);
    }
    for (int wheel=0;wheel<2;++wheel) {
        Detector d; arm(d);
        Reading contact=wheel==0 ? Reading{130,400,-55,30} : Reading{320,160,-20,75};
        for (uint64_t t=1210000;t<=1500000;t+=10000) d.update(t,contact);
        assert(d.phase==Phase::CONTACT && d.hit_mask==(1u<<wheel));
    }
    {
        Detector d; arm(d);
        const Reading contact{130,400,-55,30};
        d.update(1210000,contact);
        assert(d.phase==Phase::ARMED && d.candidate);
        for (uint64_t t=1220000;t<=1230000;t+=10000) d.update(t,contact);
        assert(d.phase==Phase::ARMED);
        d.update(1240000,contact);
        assert(d.phase==Phase::CONTACT && d.hit_mask==1);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=3000000;t+=10000) d.update(t,{320,400,-80,100});
        assert(d.phase==Phase::ARMED); // Load-only detection needs explicit near-target permission.
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=1240000;t+=10000) d.update(t,{320,400,-80,100},true);
        assert(d.phase==Phase::ARMED);
        d.update(1250000,{320,400,-80,100},true);
        assert(d.phase==Phase::CONTACT && d.load_only_contact && d.hit_mask==3);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=1240000;t+=10000) d.update(t,{320,400,-80,30},true);
        d.update(1250000,{320,400,-80,30},false);
        for (uint64_t t=1260000;t<=1290000;t+=10000) d.update(t,{320,400,-80,30},true);
        assert(d.phase==Phase::ARMED); // Leaving the placement window resets confirmation.
        d.update(1300000,{320,400,-80,30},true);
        assert(d.phase==Phase::CONTACT && d.load_only_contact && d.hit_mask==1);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=1240000;t+=10000) d.update(t,{320,400,-80,30},true);
        d.update(2000000,{320,400,-80,30},true);
        d.update(2010000,{320,400,-80,30},true);
        d.update(2020000,{320,400,-80,30},true);
        d.update(2030000,{320,400,-80,30},true);
        assert(d.phase==Phase::ARMED); // Missing samples must not count as sustained load.
        d.update(2040000,{320,400,-80,30},true);
        assert(d.phase==Phase::CONTACT && d.load_only_contact);
    }
    {
        Detector d; arm(d);
        d.update(1210000,{320,400,-500,30},true);
        for (uint64_t t=1220000;t<=1600000;t+=10000) d.update(t,normal,true);
        assert(d.phase==Phase::ARMED);
    }
    for (int wheel=0;wheel<2;++wheel) {
        Detector d; arm(d);
        const Reading contact=wheel==0 ? Reading{320,400,-80,30} : Reading{320,400,-20,100};
        for (uint64_t t=1210000;t<=1240000;t+=10000) d.update(t,contact,true);
        assert(d.phase==Phase::ARMED);
        d.update(1250000,normal,true); // A 30 ms rise no longer stops; raw load must remain high.
        for (uint64_t t=1260000;t<=1400000;t+=10000) d.update(t,normal,true);
        assert(d.phase==Phase::ARMED);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=2000000;t+=10000) {
            const bool left=((t-1210000)/40000)%2==0;
            d.update(t,left ? Reading{320,400,-80,30} : Reading{320,400,-20,100},true);
        }
        assert(d.phase==Phase::ARMED); // Alternating wheels do not accumulate confirmation.
    }
    for (int wheel=0;wheel<2;++wheel) {
        Detector d; arm(d);
        const Reading contact=wheel==0 ? Reading{320,400,-29,30} : Reading{320,400,-20,39};
        for (uint64_t t=1210000;t<=1270000;t+=10000) d.update(t,contact,true);
        assert(d.phase==Phase::CONTACT && d.load_only_contact && d.hit_mask==(1u<<wheel));
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=2000000;t+=10000) d.update(t,{320,400,-26,36},true);
        assert(d.phase==Phase::ARMED); // A sustained +6 rise triggered the previous sensitive setting.
    }
    {
        Detector d;
        for (uint64_t t=0;t<=1200000;t+=10000) d.update(t,{320,400,-100,100});
        assert(d.phase==Phase::ARMED);
        for (uint64_t t=1210000;t<=1400000;t+=10000) d.update(t,{320,400,-115,115},true);
        assert(d.phase==Phase::ARMED); // The 1.20x bound still applies at high baseline load.
        for (uint64_t t=1410000;t<=1500000;t+=10000) d.update(t,{320,400,-125,125},true);
        assert(d.phase==Phase::CONTACT && d.load_only_contact);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=3000000;t+=10000) d.update(t,{100,100,-20,30});
        assert(d.phase==Phase::ARMED); // Slowdown alone cannot prove contact.
    }
    {
        Detector d; arm(d);
        d.update(1210000,{0,0,-500,500});
        for (uint64_t t=1220000;t<=1600000;t+=10000) d.update(t,normal);
        assert(d.phase==Phase::ARMED); // One noisy sample must not stop the robot.
    }
    {
        Detector d;
        for (uint64_t t=0;t<=100000;t+=10000) d.update(t,{0,0,-100,100});
        assert(d.phase==Phase::WARMUP); // Startup resistance is not contact.
        for (uint64_t t=110000;t<=1200000;t+=10000) d.update(t,normal);
        assert(d.phase==Phase::ARMED);
    }
    {
        Detector d;
        for (uint64_t t=0;t<=BASELINE_DEADLINE_US;t+=10000) d.update(t,{0,0,-50,50});
        assert(d.phase==Phase::FAILED);
    }
    {
        Detector d; arm(d);
        d.update(1200000,normal);
        assert(d.phase==Phase::FAILED); // Reject repeated or reversed clock samples.
    }
    {
        Detector d; arm(d);
        d.update(1210000,{std::numeric_limits<double>::quiet_NaN(),400,20,30});
        assert(d.phase==Phase::FAILED);
    }
    {
        Detector d; arm(d);
        for (uint64_t t=1210000;t<=1230000;t+=10000) d.update(t,{0,0,-100,100});
        assert(d.phase==Phase::ARMED);
        d.update(2000000,{0,0,-100,100});
        assert(d.phase==Phase::ARMED); // A missing sample interval does not count as confirmation.
        for (uint64_t t=2010000;t<=2090000;t+=10000) d.update(t,{0,0,-100,100});
        assert(d.phase==Phase::CONTACT);
    }
    std::puts("contact detector: baseline, both wheels, joint thresholds, startup, noise, gaps, invalid input PASS");
}
