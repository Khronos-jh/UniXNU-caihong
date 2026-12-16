// SPDX-License-Identifier: BSD-2-Clause-Patent
// The timed control keeps two independent overlapping buffers mapped.
// The scanout controls use only this client's own test drawables.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <AppKit/AppKit.h>
#import <QuartzCore/QuartzCore.h>
#import <IOSurface/IOSurface.h>
#include <sys/mman.h>
#include <unistd.h>

static int overlapScanout(id<MTLDevice> device, bool writePrevious) {
    [NSApplication sharedApplication];
    [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
    NSWindow *window=[[NSWindow alloc] initWithContentRect:NSScreen.mainScreen.frame
        styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO];
    window.level=NSScreenSaverWindowLevel;
    window.opaque=YES;
    window.hasShadow=NO;
    window.backgroundColor=NSColor.blackColor;
    CAMetalLayer *layer=[CAMetalLayer layer];
    layer.device=device;
    layer.opaque=YES;
    layer.displaySyncEnabled=NO;
    layer.framebufferOnly=NO;
    layer.pixelFormat=MTLPixelFormatBGRA8Unorm;
    layer.drawableSize=CGSizeMake(1024,724);
    window.contentView.wantsLayer=YES;
    layer.frame=[window convertRectFromBacking:NSMakeRect(64,0,2872,2030)];
    layer.contentsScale=window.backingScaleFactor;
    [window.contentView.layer addSublayer:layer];
    [NSApp finishLaunching];
    [NSApp activate];
    [window orderFrontRegardless];
    NSMutableDictionary *aliases=[NSMutableDictionary dictionary];
    id<MTLCommandQueue> q=[device newCommandQueue];
    id<MTLBuffer> previous=nil;
    id<MTLBuffer> color=[device newBufferWithLength:256 options:MTLResourceStorageModeShared];
    if (!color.contents || !q) return 5;
    for (unsigned i=0;i<64;++i) ((uint32_t *)color.contents)[i]=0xff996633;
    unsigned errors=0,writes=0;
    for (unsigned frame=0;frame<540;++frame) @autoreleasepool {
        NSEvent *ev;
        while ((ev=[NSApp nextEventMatchingMask:NSEventMaskAny untilDate:nil
                     inMode:NSDefaultRunLoopMode dequeue:YES])) [NSApp sendEvent:ev];
        [CATransaction flush];
        id<CAMetalDrawable> d=[layer nextDrawable];
        if (!d) return 7;
        id<MTLTexture> t=d.texture;
        IOSurfaceRef s=t.iosurface;
        if (!s || IOSurfaceGetAllocSize(s)<65536) return 8;
        NSNumber *key=@(IOSurfaceGetID(s));
        if (!aliases[key]) {
            if (IOSurfaceLock(s,kIOSurfaceLockReadOnly,NULL)) return 9;
            char *base=IOSurfaceGetBaseAddress(s);
            IOSurfaceUnlock(s,kIOSurfaceLockReadOnly,NULL);
            if (!base) return 9;
            id<MTLBuffer> alias=[device newBufferWithBytesNoCopy:base+32768 length:16384
                         options:MTLResourceStorageModeShared deallocator:nil];
            if (!alias) return 10;
            aliases[key]=@[alias,(__bridge id)s];
            printf("interior alias sid=%u %zux%zu\n",IOSurfaceGetID(s),IOSurfaceGetWidth(s),IOSurfaceGetHeight(s));
        }
        MTLRenderPassDescriptor *p=[MTLRenderPassDescriptor renderPassDescriptor];
        p.colorAttachments[0].texture=t;
        p.colorAttachments[0].loadAction=MTLLoadActionClear;
        p.colorAttachments[0].storeAction=MTLStoreActionStore;
        p.colorAttachments[0].clearColor=MTLClearColorMake(0.2,0.4,0.6,1);
        id<MTLCommandBuffer> cb=[q commandBuffer];
        [[cb renderCommandEncoderWithDescriptor:p] endEncoding];
        [cb presentDrawable:d afterMinimumDuration:1.0/120];
        [cb commit];
        [cb waitUntilCompleted];
        if (cb.error) { ++errors;break; }
        id<MTLBuffer> current=aliases[key][0];
        if (writePrevious && previous && previous!=current && frame>16) {
            // The replacement is submitted first. Reproduce a write to the
            // preceding frame via a separate interior mapping. Reuse the
            // same pixel value to keep the displayed image constant.
            id<MTLCommandBuffer> update=[q commandBuffer];
            id<MTLBlitCommandEncoder> enc=[update blitCommandEncoder];
            [enc copyFromBuffer:color sourceOffset:0 toBuffer:previous destinationOffset:0 size:256];
            [enc endEncoding];
            [update commit]; [update waitUntilCompleted];
            if (!enc || update.error) { ++errors;break; }
            ++writes;
        }
        previous=current;
    }
    [window orderOut:nil];
    printf("aliases=%lu writes=%u errors=%u\n",(unsigned long)aliases.count,writes,errors);
    return errors ? 11 : 0;
}

int main(int argc,char **argv) {
    @autoreleasepool {
        setbuf(stdout,NULL);
        if (getpagesize()!=16384) return 2;
        id<MTLDevice> device=MTLCreateSystemDefaultDevice();
        if (![device.name containsString:@"Adreno 750"]) return 3;
        if (argc==2 && !strcmp(argv[1],"scanout")) return overlapScanout(device,false);
        if (argc==2 && !strcmp(argv[1],"writer")) {
            const char *linear=getenv("NM_DISABLE_UBWC_SCANOUT");
            if (!linear || strcmp(linear,"1")) return 12;
            return overlapScanout(device,true);
        }
        unsigned seconds=argc==2 ? (unsigned)atoi(argv[1]) : 20;
        if (!seconds || seconds>240) return 2;
        size_t page=(size_t)getpagesize();
        char *p=mmap(NULL,page*7,PROT_READ|PROT_WRITE,MAP_ANON|MAP_PRIVATE,-1,0);
        if (p==MAP_FAILED) return 4;
        memset(p,0,7*page);
        id<MTLBuffer> __attribute__((objc_precise_lifetime)) a =
            [device newBufferWithBytesNoCopy:p length:page*4 options:MTLResourceStorageModeShared deallocator:nil];
        id<MTLBuffer> __attribute__((objc_precise_lifetime)) b =
            [device newBufferWithBytesNoCopy:p+3*page length:4*page options:MTLResourceStorageModeShared deallocator:nil];
        if (!a || !b) return 5;
        id<MTLCommandQueue> q=[device newCommandQueue];
        id<MTLCommandBuffer> cb=[q commandBuffer];
        id<MTLBlitCommandEncoder> blit=[cb blitCommandEncoder];
        [blit fillBuffer:a range:NSMakeRange(0,64) value:19];
        [blit fillBuffer:b range:NSMakeRange(page,64) value:67];
        [blit endEncoding];
        [cb commit]; [cb waitUntilCompleted];
        if (cb.error || p[0]!=19 || p[4*page]!=67) return 6;
        printf("two 64 KiB imports overlap on one native page for %us\n",seconds);
        fflush(stdout);
        sleep(seconds);
        // The mappings must outlive the two no-copy objects. Process
        // teardown releases the remaining anonymous memory.
    }
    return 0;
}
