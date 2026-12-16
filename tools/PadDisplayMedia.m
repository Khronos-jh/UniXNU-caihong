// SPDX-License-Identifier: BSD-2-Clause-Patent
// Creates real CVPixelBuffers, presents them with AVFoundation, and leaves
// routing to the compositor. The DPU counters determine whether it detached.
#import <AppKit/AppKit.h>
#import <AVFoundation/AVFoundation.h>
#import <QuartzCore/QuartzCore.h>
#import <CoreVideo/CoreVideo.h>
#import <CoreMedia/CoreMedia.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#include <time.h>

static void pumpUntil(double t) {
    while (CACurrentMediaTime() < t) @autoreleasepool {
        NSEvent *e = [NSApp nextEventMatchingMask:NSEventMaskAny untilDate:[NSDate dateWithTimeIntervalSinceNow:0.001]
                                          inMode:NSDefaultRunLoopMode dequeue:YES];
        if (e) [NSApp sendEvent:e];
        [CATransaction flush];
    }
}

static void drawBars(CVPixelBufferRef b, unsigned n, bool ten) {
    static const uint8_t bars[][3] = {
        {235,128,128},{219,16,138},{188,154,16},{173,42,26},
        {78,214,230},{63,102,240},{32,240,118},{16,128,128}
    };
    CVPixelBufferLockBaseAddress(b,0);
    unsigned w=(unsigned)CVPixelBufferGetWidth(b), h=(unsigned)CVPixelBufferGetHeight(b);
    for (unsigned plane=0; plane<2; ++plane) {
        uint8_t *base=CVPixelBufferGetBaseAddressOfPlane(b,plane);
        size_t row=CVPixelBufferGetBytesPerRowOfPlane(b,plane);
        for (unsigned x=0; x<w; ++x) {
            unsigned idx=(8*x/w+n/24)%8;
            unsigned v=bars[idx][plane ? 1+(x&1) : 0];
            if(ten) ((uint16_t*)base)[x]=(uint16_t)(v<<8); else base[x]=(uint8_t)v;
        }
        for(unsigned y=1; y<(h>>plane); ++y)
            memcpy(base+y*row,base,w*(ten?2:1));
    }
    CVPixelBufferUnlockBaseAddress(b,0);
}

int main(int argc, char **argv) {
    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
        NSArray *modes=CFBridgingRelease(CGDisplayCopyAllDisplayModes(CGMainDisplayID(),NULL));
        for(id item in modes) {
            CGDisplayModeRef mode=(__bridge CGDisplayModeRef)item;
            printf("mode %zux%zu %.3f Hz id=%d\n",CGDisplayModeGetPixelWidth(mode),
                   CGDisplayModeGetPixelHeight(mode),CGDisplayModeGetRefreshRate(mode),
                   CGDisplayModeGetIODisplayModeID(mode));
        }
        if(argc<2)return 0;
        bool ten=strcmp(argv[1],"p010")==0;
        // In "single" the only imported subrange misses all three
        // samples. "alias" additionally overlaps that range by one page.
        bool single=strcmp(argv[1],"single")==0;
        bool alias=single || strcmp(argv[1],"alias")==0;
        id<MTLDevice> device=alias ? MTLCreateSystemDefaultDevice() : nil;
        NSMutableDictionary *held=alias ? [NSMutableDictionary dictionary] : nil;
        NSRect screen = NSScreen.mainScreen.frame;
        NSWindow *window = [[NSWindow alloc] initWithContentRect:screen styleMask:NSWindowStyleMaskBorderless
                                                      backing:NSBackingStoreBuffered defer:NO];
        window.level = NSScreenSaverWindowLevel;
        window.opaque = YES;
        window.hasShadow = NO;
        window.backgroundColor=NSColor.blackColor;
        window.contentView.wantsLayer=YES;
        AVSampleBufferDisplayLayer *layer=[AVSampleBufferDisplayLayer layer];
        layer.frame=NSMakeRect(0,0,screen.size.width,screen.size.height);
        layer.videoGravity=AVLayerVideoGravityResize;
        layer.opaque=YES;
        [window.contentView.layer addSublayer:layer];
        [NSApp finishLaunching];
        [NSApp activate];
        [window orderFrontRegardless];
        [CATransaction flush];
        NSDictionary *options=@{(id)kCVPixelBufferIOSurfacePropertiesKey:@{},
                                (id)kCVPixelBufferMetalCompatibilityKey:@YES};
        const OSType fmt = ten ? kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange :
                                  kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
        CVPixelBufferPoolRef pool=NULL;
        NSMutableDictionary *props=options.mutableCopy;
        props[(id)kCVPixelBufferPixelFormatTypeKey]=@(fmt);
        props[(id)kCVPixelBufferWidthKey]=@1920;
        props[(id)kCVPixelBufferHeightKey]=@1080;
        if(CVPixelBufferPoolCreate(NULL,NULL,(__bridge CFDictionaryRef)props,&pool))return 2;
        double start=CACurrentMediaTime();
        int delivered=0;
        for(unsigned i=0; i<150; ++i) @autoreleasepool {
            pumpUntil(start+i/30.0);
            if(!layer.readyForMoreMediaData)continue;
            CVPixelBufferRef buf=NULL;
            if (CVPixelBufferPoolCreatePixelBuffer(NULL,pool,&buf))return 3;
            CVBufferSetAttachment(buf,kCVImageBufferYCbCrMatrixKey,kCVImageBufferYCbCrMatrix_ITU_R_709_2,kCVAttachmentMode_ShouldPropagate);
            CVBufferSetAttachment(buf,kCVImageBufferTransferFunctionKey,kCVImageBufferTransferFunction_ITU_R_709_2,kCVAttachmentMode_ShouldPropagate);
            if (!i) printf("format=%08x planes=%zu stride=%zu/%zu allocation=%zu\n",fmt,CVPixelBufferGetPlaneCount(buf),
                CVPixelBufferGetBytesPerRowOfPlane(buf,0),CVPixelBufferGetBytesPerRowOfPlane(buf,1),
                IOSurfaceGetAllocSize(CVPixelBufferGetIOSurface(buf)));
            drawBars(buf,i,ten);
            if (alias) {
                IOSurfaceRef s=CVPixelBufferGetIOSurface(buf);
                if (!s || IOSurfaceGetAllocSize(s)<7*16384) return 8;
                NSNumber *key=@(IOSurfaceGetID(s));
                if (!held[key] && held.count<12) {
                    if (IOSurfaceLock(s,kIOSurfaceLockReadOnly,NULL)) return 9;
                    char *base=IOSurfaceGetBaseAddress(s);
                    IOSurfaceUnlock(s,kIOSurfaceLockReadOnly,NULL);
                    if (!base) return 9;
                    id<MTLBuffer> a=single ? nil : [device newBufferWithBytesNoCopy:base length:65536
                                       options:MTLResourceStorageModeShared deallocator:nil];
                    id<MTLBuffer> b=[device newBufferWithBytesNoCopy:base+3*16384 length:65536
                                       options:MTLResourceStorageModeShared deallocator:nil];
                    if ((!single && !a) || !b) return 10;
                    held[key]=single ? @[b,(__bridge id)s] : @[a,b,(__bridge id)s];
                    printf("interior %s sid=%u\n",single?"single":"alias",IOSurfaceGetID(s));
                }
            }
            CMVideoFormatDescriptionRef desc=NULL;
            if(CMVideoFormatDescriptionCreateForImageBuffer(NULL,buf,&desc))return 4;
            CMSampleTimingInfo timing={CMTimeMake(1,30),CMTimeMake(i,30),kCMTimeInvalid};
            CMSampleBufferRef sb=NULL;
            if(CMSampleBufferCreateReadyWithImageBuffer(NULL,buf,desc,&timing,&sb))return 5;
            CFArrayRef atts=CMSampleBufferGetSampleAttachmentsArray(sb,YES);
            CFDictionarySetValue((CFMutableDictionaryRef)CFArrayGetValueAtIndex(atts,0),
                                 kCMSampleAttachmentKey_DisplayImmediately,kCFBooleanTrue);
            [layer enqueueSampleBuffer:sb];
            ++delivered;
            CFRelease(sb);CFRelease(desc);CVPixelBufferRelease(buf);
            if(layer.error){NSLog(@"AV %@",layer.error);return 6;}
        }
        printf("delivered=%d status=%ld\n",delivered,(long)layer.status);
        [layer flushAndRemoveImage];
        [window orderOut:nil];CFRelease(pool);
        return delivered>10?0:7;
    }
}
