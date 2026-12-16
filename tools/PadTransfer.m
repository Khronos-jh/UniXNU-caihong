// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the 504-dword transfer shape observed during game loading.
// Use NATIVE_METAL_DUMP_COMMIT=1 on a short run to check the packet count.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <time.h>
#include <unistd.h>

static uint64_t nowNs(void) {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

static int run(id<MTLDevice> gpu, unsigned rounds, unsigned gapUs) {
    enum { count=4, bytes=16384 };
    id<MTLCommandQueue> queue=[gpu newCommandQueue];
    id<MTLBuffer> targets[count]={};
    if (!queue) return 3;
    for (unsigned j=0;j<count;++j) {
        targets[j]=[gpu newBufferWithLength:bytes options:MTLResourceStorageModePrivate];
        if (!targets[j]) return 4;
    }
    uint64_t start=nowNs(), longest=0;
    for (unsigned i=0;i<rounds;++i) @autoreleasepool {
        const uint64_t before=nowNs();
        id<MTLCommandBuffer> cb=[queue commandBuffer];
        id<MTLBlitCommandEncoder> enc=[cb blitCommandEncoder];
        if (!enc) return 5;
        for (unsigned j=0;j<count;++j)
            [enc fillBuffer:targets[j] range:NSMakeRange(0,bytes) value:(i+j)&255];
        [enc endEncoding];
        [cb commit];
        [cb waitUntilCompleted];
        const uint64_t elapsed=nowNs()-before;
        if (cb.error || cb.status!=MTLCommandBufferStatusCompleted || elapsed>1000000000ull) {
            NSLog(@"transfer %u status=%lu elapsed_ms=%.2f %@",i,(unsigned long)cb.status,elapsed/1e6,cb.error);
            return 6;
        }
        if (elapsed>longest) longest=elapsed;
        if (gapUs) usleep(gapUs);
    }
    const uint64_t finished=nowNs();
    id<MTLBuffer> result=[gpu newBufferWithLength:bytes*count options:MTLResourceStorageModeShared];
    id<MTLCommandBuffer> check=[queue commandBuffer];
    id<MTLBlitCommandEncoder> copy=[check blitCommandEncoder];
    if (!result || !copy) return 7;
    for (unsigned j=0;j<count;++j)
        [copy copyFromBuffer:targets[j] sourceOffset:0 toBuffer:result destinationOffset:j*bytes size:bytes];
    [copy endEncoding];
    [check commit];
    [check waitUntilCompleted];
    if (check.status!=MTLCommandBufferStatusCompleted || check.error || !result.contents) return 8;
    const uint8_t *p=result.contents;
    unsigned wrong=0;
    for (unsigned j=0;j<count;++j) {
        const uint8_t expected=(rounds-1+j)&255;
        for (unsigned k=0;k<bytes;++k) wrong+=(p[j*bytes+k]!=expected);
    }
    printf("transfer completed=%u seconds=%.3f max_ms=%.2f verified_bytes=%u mismatch=%u\n",
           rounds,(finished-start)/1e9,longest/1e6,bytes*count,wrong);
    return wrong?9:0;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc<2 || argc>3) return 1;
        const unsigned rounds=(unsigned)strtoul(argv[1],NULL,10);
        const unsigned gapUs=argc==3?(unsigned)strtoul(argv[2],NULL,10):0;
        id<MTLDevice> gpu=MTLCreateSystemDefaultDevice();
        if (!gpu || ![gpu.name containsString:@"Adreno 750"] || !rounds || gapUs>20000) return 2;
        return run(gpu,rounds,gapUs);
    }
}
