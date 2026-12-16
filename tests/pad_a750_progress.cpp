// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadA750Progress.h"
#include <cassert>
#include <cstdio>

int main() {
    PadA750Progress worker{};
    unsigned seen=0,sub=0,done=0,ticks=0;
    auto poll=[&](bool busy) {
        ticks=PadA750Progress::lockSamples(ticks,busy,worker.read(seen,sub,done));
        return ticks;
    };
    for (unsigned i=1;i<=128;++i) {
        worker.publish(32*i,32*i-1);
        assert(poll(true)==1 && sub==32*i && done==32*i-1);
    }
    assert(poll(false)==0);
    // Each sample misses the same stalled scheduler. The fourth miss
    // still triggers the original 4 x 4s protection.
    for(unsigned i=1;i<=4;++i) assert(poll(true)==i);
    worker.publish(UINT32_MAX,UINT32_MAX-1);
    assert(poll(true)==1 && sub==UINT32_MAX && done==UINT32_MAX-1);
    worker.sequence=seen=UINT32_MAX;
    worker.publish(1,0);
    assert(poll(true)==1 && seen==0 && sub==1 && done==0);
    puts("A750 lock contention, stalled lock and sequence rollover OK");
}
