// SPDX-License-Identifier: BSD-2-Clause-Patent
// Diagnostic for scanout companions explicitly logged by a controlled
// Metal client. Does not emit image data or write to either surface.
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#include <stdio.h>
#include <stdlib.h>

static int readCompanion(unsigned id_, unsigned width, unsigned height, unsigned bytes) {
    IOSurfaceRef s=IOSurfaceLookup(id_);
    if (!s) return 2;
    const unsigned pitch=(unsigned)IOSurfaceGetBytesPerRow(s);
    const size_t alloc=IOSurfaceGetAllocSize(s);
    const unsigned mp=((width+15)/16+63)&~63u;
    const unsigned mh=((height+3)/4+15)&~15u;
    const unsigned metadata=(mp*mh+4095)&~4095u;
    if (!width || width>4096 || !height || height>4096 || IOSurfaceGetWidth(s)!=width ||
        IOSurfaceGetHeight(s)!=height || alloc<bytes || (uint64_t)pitch*height+metadata>bytes ||
        IOSurfaceGetPixelFormat(s)!=0x42475241u) {CFRelease(s);return 3;}
    uint32_t seed=0;
    IOReturn result=IOSurfaceLock(s,kIOSurfaceLockReadOnly,&seed);
    if (result) {CFRelease(s);return 4;}
    const uint8_t *p=IOSurfaceGetBaseAddress(s);
    if (!p) {IOSurfaceUnlock(s,kIOSurfaceLockReadOnly,NULL);CFRelease(s);return 5;}
    uint32_t payload=2166136261u,flags=2166136261u,histogram[256]={},tail=0;
    for (unsigned i=0;i<metadata;++i) {
        flags=(flags^p[i])*16777619u;
        ++histogram[p[i]];
        if (i>=metadata-1024 && p[i]==0xff) ++tail;
    }
    for (size_t i=metadata;i<bytes;i+=193) payload=(payload^p[i])*16777619u;
    IOSurfaceUnlock(s,kIOSurfaceLockReadOnly,NULL);
    CFRelease(s);
    printf("companion=%u pitch=%u metadata=%u seed=%u flag_hash=%08x data_hash=%08x zero=%u ff=%u tail_ff=%u top=",
           id_,pitch,metadata,seed,flags,payload,histogram[0],histogram[255],tail);
    for (unsigned n=0;n<6;++n) {
        unsigned best=0;
        for (unsigned i=1;i<256;++i) if(histogram[i]>histogram[best])best=i;
        if(!histogram[best])break;
        printf("%02x/%u,",best,histogram[best]);
        histogram[best]=0;
    }
    puts("");
    return 0;
}
int main(int argc, char **argv) {
    if (argc<5) return 1;
    @autoreleasepool {
        for (int n=4;n<argc;++n) {
            const int rc=readCompanion(atoi(argv[n]),atoi(argv[1]),atoi(argv[2]),atoi(argv[3]));
            if(rc) {printf("lookup=%s rc=%d\n",argv[n],rc);return rc;}
        }
    }
    return 0;
}
