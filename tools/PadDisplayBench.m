// SPDX-License-Identifier: BSD-2-Clause-Patent
// On-device measurement only. Reads the board latch counter as well as the application clock.
#import <AppKit/AppKit.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>
#import <QuartzCore/CATransaction.h>
#include <sys/sysctl.h>
#include <time.h>

static double now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9; }
static unsigned latches(void) {
    char buf[2048] = {};
    size_t len = sizeof(buf);
    if (sysctlbyname("hw.opd2404_display_pacing", buf, &len, NULL, 0)) return 0;
    char *p = strstr(buf, "latches=");
    return p ? (unsigned)strtoul(p+8, NULL, 10) : 0;
}

static void pump(void) {
    NSEvent *e;
    while ((e = [NSApp nextEventMatchingMask:NSEventMaskAny untilDate:nil
                       inMode:NSDefaultRunLoopMode dequeue:YES])) [NSApp sendEvent:e];
    [CATransaction flush];
}
// A repeatable scaled opaque layer lets linear and UBWC runs use the same
// pixels. Keep the image still so asynchronous dual-link captures can be
// compared regardless of the exact vblank at which they were requested.
static int cmp64(const void *, const void *);
static int animate(id<MTLDevice> gpu, id<MTLCommandQueue> q, unsigned frames, unsigned hz,
                   int pattern, bool separate) {
    double scheduled[720], completed[720], intervals[720], previous=0;
    unsigned gaps=0;
    if (!frames || frames>720) return 2;
    [NSApplication sharedApplication];
    [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
    NSRect rect=pattern ? NSScreen.mainScreen.frame : NSMakeRect(0,0,760,440);
    NSWindow *w = [[NSWindow alloc] initWithContentRect:rect
                    styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO];
    if (!pattern) [w center];
    w.level = pattern ? NSScreenSaverWindowLevel : NSFloatingWindowLevel;
    if (pattern) { w.hasShadow=NO; w.opaque=YES; w.backgroundColor=NSColor.blackColor; }
    CAMetalLayer *layer = [CAMetalLayer layer];
    layer.device = gpu;
    layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
    layer.displaySyncEnabled = !pattern;
    if (pattern) { layer.opaque=YES; layer.framebufferOnly=NO; }
    layer.drawableSize = pattern ? CGSizeMake(1024,724) : CGSizeMake(1520,880);
    w.contentView.wantsLayer = YES;
    if (pattern) {
        CGRect dst=w.contentView.bounds;
        CGSize physical=[w convertRectToBacking:dst].size;
        layer.frame=[w convertRectFromBacking:CGRectMake(64,0,2872,2030)];
        layer.contentsScale=w.backingScaleFactor;
        printf("fixture frame=%.0fx%.0f scale=%.1f size=%.0fx%.0f\n",dst.size.width,dst.size.height,
               layer.contentsScale,physical.width,physical.height);
        [w.contentView.layer addSublayer:layer];
    } else w.contentView.layer = layer;
    id<MTLRenderPipelineState> pipeline=nil;
    if (pattern) {
        NSString *src=@"#include <metal_stdlib>\nusing namespace metal;\n"
            "vertex float4 v(uint i [[vertex_id]]) { return float4(i==1?3.f:-1.f,i==2?3.f:-1.f,0,1); }"
            "fragment float4 f(float4 p [[position]], constant uint& mode [[buffer(0)]]) {"
            "uint2 xy=uint2(p.xy); uint a=xy.x+1024u*xy.y; a=(a^(a>>16))*0x7feb352du;"
            "a=(a^(a>>15))*0x846ca68bu; a^=a>>16;"
            "uint3 c=mode==1 ? uint3(xy.x/4,xy.y/3,(xy.x/32^xy.y/32)*11) : uint3(a,a>>8,a>>16);"
            "return float4(float3(c&255u)/255.f,1.f); }";
        NSError *err=nil;
        id<MTLLibrary> library=[gpu newLibraryWithSource:src options:nil error:&err];
        if (!library) { NSLog(@"library %@",err); return 5; }
        MTLRenderPipelineDescriptor *pd=[MTLRenderPipelineDescriptor new];
        pd.vertexFunction=[library newFunctionWithName:@"v"];
        pd.fragmentFunction=[library newFunctionWithName:@"f"];
        pd.colorAttachments[0].pixelFormat=layer.pixelFormat;
        pipeline=[gpu newRenderPipelineStateWithDescriptor:pd error:&err];
        if (!pipeline) { NSLog(@"pipeline %@",err); return 6; }
    }
    if (pattern) { [NSApp finishLaunching]; [NSApp activate]; }
    [w orderFrontRegardless];
    pump();
    double start=0;
    unsigned count=0;
    __block unsigned errors=0;
    for(unsigned i=0; i<frames+36; ++i) @autoreleasepool {
        pump();
        if(i==36) { count=latches(); previous=start=now(); }
        id<CAMetalDrawable> d = [layer nextDrawable];
        if(!d) return 3;
        id<MTLCommandBuffer> cb = [q commandBuffer];
        MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
        rp.colorAttachments[0].texture = d.texture;
        rp.colorAttachments[0].loadAction = MTLLoadActionClear;
        rp.colorAttachments[0].clearColor = MTLClearColorMake(0.06+0.04*sin(i/14.),0.2,0.36+0.12*cos(i/11.),1);
        rp.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> enc=[cb renderCommandEncoderWithDescriptor:rp];
        if (pipeline) {
            [enc setRenderPipelineState:pipeline];
            // Every alternating capture must match one complete static pair
            // of half-frame hashes, even across a concurrent page flip.
            const unsigned mode=pattern==3 ? 1u+(i&1u) : (unsigned)pattern;
            [enc setFragmentBytes:&mode length:sizeof(mode) atIndex:0];
            [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        }
        [enc endEncoding];
        [cb addCompletedHandler:^(id<MTLCommandBuffer> b) {
            if(b.error) __atomic_add_fetch(&errors,1,__ATOMIC_RELAXED);
        }];
        // Measure the standalone present after the renderer has finished.
        // Exclude the drawable acquisition, draw and display waits.
        double begin=0;
        if (separate) {
            [cb commit];
            [cb waitUntilCompleted];
            if (cb.error) return 4;
            cb=[q commandBuffer];
            begin=now();
        }
        if (hz) [cb presentDrawable:d afterMinimumDuration:1.0/hz];
        else [cb presentDrawable:d];
        [cb commit];
        if (separate) {
            [cb waitUntilScheduled];
            const double submit=now();
            [cb waitUntilCompleted];
            const double finish=now();
            if (!cb || cb.error) return 4;
            if (i>=36) {
                scheduled[i-36]=(submit-begin)*1e6;
                completed[i-36]=(finish-begin)*1e6;
            }
        } else if (i+1 == frames+36) [cb waitUntilCompleted];
        if (i>=36) {
            const double stamp=now();
            const double dt=stamp-previous;
            intervals[i-36]=dt*1000.;
            if (hz && dt*hz>1.5) ++gaps;
            previous=stamp;
        }
    }
    double t=now()-start;
    unsigned delta=latches()-count;
    [w orderOut:nil];
    qsort(intervals,frames,sizeof(double),cmp64);
    printf("client_intervals_ms p50=%.3f p99=%.3f max=%.3f gaps=%u\n",
           intervals[frames/2],intervals[frames*99/100],intervals[frames-1],gaps);
    if (separate) {
        qsort(scheduled,frames,sizeof(double),cmp64);
        qsort(completed,frames,sizeof(double),cmp64);
        printf("standalone samples=%u scheduled_us=%.2f/%.2f completed_us=%.2f/%.2f (p50/p95)\n",
               frames,scheduled[frames/2],scheduled[frames*95/100],
               completed[frames/2],completed[frames*95/100]);
    }
    printf("present hz=%u frames=%u wall=%.4f app_fps=%.2f latches=%u latch_hz=%.2f errors=%u\n",
            hz,frames,t,frames/t,delta,delta/t,errors);
    return errors?4:0;
}

static int cmp64(const void *a, const void *b) {
    double x=*(const double *)a, y=*(const double *)b;
    return (x>y)-(x<y);
}
static int encode(id<MTLDevice> gpu, id<MTLCommandQueue> q, unsigned draws, bool verify) {
    NSString *src = @"#include <metal_stdlib>\nusing namespace metal;\n"
    "vertex float4 vs(uint i [[vertex_id]], constant float4 &off [[buffer(0)]]) {"
    "return float4((float2(i==1,i==2)*0.02f+off.xy),0,1);}"
    "fragment float4 fs(){return float4(0.15,0.35,0.6,1);}";
    NSError *err = nil;
    id<MTLLibrary> lib = [gpu newLibraryWithSource:src options:nil error:&err];
    if (!lib) { NSLog(@"library %@",err); return 5; }
    MTLRenderPipelineDescriptor *pd=[MTLRenderPipelineDescriptor new];
    pd.vertexFunction=[lib newFunctionWithName:@"vs"];
    pd.fragmentFunction=[lib newFunctionWithName:@"fs"];
    pd.colorAttachments[0].pixelFormat=MTLPixelFormatBGRA8Unorm;
    id<MTLRenderPipelineState> p=[gpu newRenderPipelineStateWithDescriptor:pd error:&err];
    if(!p){ NSLog(@"pipeline %@",err);return 6; }
    id<MTLBuffer> ib=[gpu newBufferWithLength:256 options:MTLResourceStorageModeShared];
    uint16_t *ind=ib.contents; ind[0]=0; ind[1]=1; ind[2]=2;
    id<MTLBuffer> ub=[gpu newBufferWithLength:draws*256 options:MTLResourceStorageModeShared];
    float *ptr=ub.contents;
    for(unsigned i=0;i<draws;++i){ptr[i*64]=(i%32)/16.f-1;ptr[i*64+1]=((i/32)%32)/16.f-1;}
    MTLTextureDescriptor *td=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                           width:256 height:256 mipmapped:NO];
    td.usage=MTLTextureUsageRenderTarget;
    if (verify) td.storageMode=MTLStorageModeShared;
    id<MTLTexture> tex=[gpu newTextureWithDescriptor:td];
    double record[120],schedule[120],total[120];
    for(int j=-20;j<120;++j) @autoreleasepool {
        double a=now();
        id<MTLCommandBuffer> cb=[q commandBuffer];
        MTLRenderPassDescriptor *rp=[MTLRenderPassDescriptor renderPassDescriptor];
        rp.colorAttachments[0].texture=tex;
        rp.colorAttachments[0].loadAction=MTLLoadActionClear;
        rp.colorAttachments[0].storeAction=MTLStoreActionStore;
        id<MTLRenderCommandEncoder> e=[cb renderCommandEncoderWithDescriptor:rp];
        [e setRenderPipelineState:p];
        [e setVertexBuffer:ub offset:0 atIndex:0];
        for(unsigned i=0;i<draws;++i){
            [e setVertexBufferOffset:i*256 atIndex:0];
            [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:3 indexType:MTLIndexTypeUInt16 indexBuffer:ib indexBufferOffset:0];
        }
        [e endEncoding];
        double b=now();
        [cb commit];
        [cb waitUntilScheduled];
        double c=now();
        [cb waitUntilCompleted];
        double t=now();
        if(cb.error){NSLog(@"command %@",cb.error);return 7;}
        if(j>=0){record[j]=(b-a)*1000;schedule[j]=(c-b)*1000;total[j]=(t-a)*1000;}
    }
    if (verify) {
        uint32_t *data=calloc(256*256,sizeof(*data));
        if (!data) return 8;
        [tex getBytes:data bytesPerRow:1024 fromRegion:MTLRegionMake2D(0,0,256,256) mipmapLevel:0];
        unsigned failed=0,lit=0;
        uint32_t hash=2166136261u;
        for (unsigned y=0;y<32;++y) for (unsigned x=0;x<32;++x) {
            unsigned count=0;
            for (unsigned j=0;j<8;++j) for (unsigned i=0;i<8;++i) {
                uint32_t pixel=data[(8*y+j)*256+8*x+i];
                count+=(pixel&0xffffffu)!=0;
                hash=(hash^pixel)*16777619u;
            }
            failed+=count!=3;
            lit+=count;
        }
        printf("grid triangles=%u mismatched_cells=%u lit_pixels=%u checksum=%08x\n",draws,failed,lit,hash);
        free(data);
        if(failed)return 9;
    }
    qsort(record,120,sizeof(double),cmp64);
    qsort(schedule,120,sizeof(double),cmp64);
    qsort(total,120,sizeof(double),cmp64);
    printf("indexed draws=%u record_ms=%.3f scheduled_ms=%.3f total_ms=%.3f p95_ms=%.3f\n",
            draws,record[60],schedule[60],total[60],total[114]);
    return 0;
}
int main(int argc,char **argv) {
    @autoreleasepool {
        id<MTLDevice> gpu=MTLCreateSystemDefaultDevice();
        if(!gpu||![gpu.name containsString:@"Adreno 750"])return 2;
        id<MTLCommandQueue> q=[gpu newCommandQueue];
        if(!q)return 2;
        if(argc>1 && !strcmp(argv[1],"encode"))return encode(gpu,q,1024,false);
        if(argc>1 && !strcmp(argv[1],"verify"))return encode(gpu,q,1024,true);
        if(argc>1 && (!strcmp(argv[1],"scaled") || !strcmp(argv[1],"standalone")))
            return animate(gpu,q,720,120,argc>2 && !strcmp(argv[2],"alternate")?3:
                           argc>2 && !strcmp(argv[2],"noise")?2:1,
                           !strcmp(argv[1],"standalone"));
        return animate(gpu,q,360,argc>1?atoi(argv[1]):120,0,false);
    }
}
