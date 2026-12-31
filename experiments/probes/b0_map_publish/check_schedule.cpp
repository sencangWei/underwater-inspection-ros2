#include <cassert>
#include <cstdint>
#include <iostream>
#include "schedule.h"

int main()
{
    SnapshotSchedule s;
    constexpr int64_t sec = 1000000000;
    int map, other;
    assert(s.due(&map, sec, false));
    s.sent(sec);
    assert(!s.due(&map, sec + sec/2, false));
    assert(!s.due(&map, 3*sec, false));
    assert(s.due(&map, 4*sec, false));
    // A skipped or failed delivery cannot consume the next slot.
    assert(s.due(&map, 4*sec + 1, false));
    s.sent(4*sec + 1);
    assert(s.due(&map, 5*sec, true));
    s.sent(5*sec);
    assert(s.due(&map, sec, false)); // clock regression
    s.sent(sec);
    assert(s.due(&other, sec, false));
    s.sent(sec);
    assert(!s.due(&other, sec, false));
    assert(!s.due(&other, 2*sec, false, false));
    assert(!s.due(&other, 3*sec, false, true));
    assert(s.due(&other, 4*sec, false, false));
    assert(s.stamp()==3*sec); // Never refresh the timestamp of a deferred map.
    s.sent(4*sec);
    assert(!s.due(&other, 8*sec, false, false));
    SnapshotSchedule replay;
    int frames=0, snapshots=0;
    int64_t t;
    while(std::cin>>t){
        ++frames;
        if(replay.due(&map,t,false)){++snapshots;replay.sent(t);}
    }
    if(frames){
        std::cout << "input " << frames << " snapshots " << snapshots << std::endl;
        assert(snapshots>0 && snapshots<frames/2);
    }
}
