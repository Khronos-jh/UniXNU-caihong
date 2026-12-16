// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadDpuUbwc.h"
#include <cassert>
#include <cstdio>
class IOMemoryDescriptor {};
using namespace pad_dpu;

int main() {
    UbwcEntry slots[2]{};
    IOMemoryDescriptor descriptor;
    UbwcEntry a{4096,nullptr,3026944,12288,4096,64,1};
    UbwcEntry b{8192,&descriptor,3026944,12288,4096,64,1};
    assert(ubwcCovers(a.totalBytes,a.pixelOffset,a.pixelPitch,a.flagPitch,1024,724));
    assert(!ubwcCovers(3026944,8192,4096,64,1024,724));
    assert(!ubwcCovers(3026944,12288,4096,64,1025,724));
    assert(!ubwcCovers(3026944,12288,4096,64,1024,737));
    assert(!ubwcCovers(3026944,12288,65536,64,1024,16));
    assert(!ubwcCovers(3026944,12288,8192,64,1400,320));
    assert(registerUbwc(slots,a)==Registration::Added);
    assert(registerUbwc(slots,a)==Registration::Shared);
    assert(registerUbwc(slots,b)==Registration::Added);
    assert(registerUbwc(slots,b)==Registration::Shared);
    assert(slots[0].users==2 && slots[1].users==1);
    auto c=a;
    c.physical=12288;
    assert(registerUbwc(slots,c)==Registration::Rejected);
    c=a;
    c.flagPitch=128;
    assert(registerUbwc(slots,c)==Registration::Rejected);
    releaseDirect(slots,a.physical);
    releaseDirect(slots,b.physical);
    assert(slots[0].users==1 && slots[1].compDesc==&descriptor);
    releaseDirect(slots,a.physical);
    c=b;
    c.physical=12288;
    assert(registerUbwc(slots,c)==Registration::Rejected);
    assert(!slots[0].physical && slots[1].physical==b.physical);
    assert(registerUbwc(slots,a)==Registration::Added);
    puts("UBWC bounds, duplicate registration, failed replacement and release OK");
}
