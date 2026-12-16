// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <stdio.h>

// Test fresh dispatch dimensions on the same encoder and verify every texel.
static id<MTLTexture> output(id<MTLDevice> device, unsigned scale, MTLPixelFormat format) {
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                            width:32/scale height:16/scale mipmapped:NO];
    td.storageMode = MTLStorageModeShared;
    td.usage = MTLTextureUsageShaderWrite | MTLTextureUsageShaderRead;
    return [device newTextureWithDescriptor:td];
}
static id<MTLComputePipelineState> pipeline(id<MTLDevice> device, NSString *path, NSString *name) {
    NSError *error=nil;
    NSData *data=[NSData dataWithContentsOfFile:path];
    if (!data) return nil;
    dispatch_data_t blob=dispatch_data_create(data.bytes,data.length,dispatch_get_global_queue(0,0),^{ (void)data; });
    id<MTLLibrary> lib=[device newLibraryWithData:blob error:&error];
    if (!lib) { NSLog(@"library %@",error); return nil; }
    id<MTLFunction> fn=[lib newFunctionWithName:name];
    if (!fn) { NSLog(@"function %@",name); return nil; }
    id<MTLComputePipelineState> p=[device newComputePipelineStateWithFunction:fn error:&error];
    if(!p) NSLog(@"pipeline %@",error);
    return p;
}
int main(void) {
    @autoreleasepool {
        setbuf(stdout,NULL);
        id<MTLDevice> d=MTLCreateSystemDefaultDevice();
        if (!d) return 1;
        id<MTLComputePipelineState> real=pipeline(d,
            @"/System/Library/PrivateFrameworks/Portrait.framework/Versions/A/Resources/default.metallib",
            @"relightFullsizeInput");
        if (!real) return 2;
        NSUInteger expected=[real imageblockMemoryLengthForDimensions:MTLSizeMake(16,16,1)];
        printf("system kernel 16x16 bytes=%lu\n",(unsigned long)expected);
        if (expected!=2048) return 3;
        id<MTLComputePipelineState> p=pipeline(d,@"pad_slices.metallib",@"pad_slices");
        if (!p) return 4;
        id<MTLCommandQueue> q=[d newCommandQueue];
        id<MTLCommandBuffer> b=[q commandBuffer];
        id<MTLComputeCommandEncoder> e=[b computeCommandEncoder];
        [e setComputePipelineState:p];
        unsigned widths[]={8,16,4}, heights[]={8,4,16};
        id<MTLTexture> a[3],uv[3];
        for (unsigned pass=0;pass<3;++pass) {
            unsigned w=widths[pass],h=heights[pass];
            MTLSize block=MTLSizeMake(w,h,1);
            if ([p imageblockMemoryLengthForDimensions:block]!=w*h*8) return 5;
            a[pass]=output(d,1,MTLPixelFormatR16Float);
            uv[pass]=output(d,2,MTLPixelFormatRG16Float);
            if (!a[pass] || !uv[pass]) return 6;
            [e setTexture:a[pass] atIndex:0];
            [e setTexture:uv[pass] atIndex:1];
            [e setImageblockWidth:w height:h];
            [e dispatchThreadgroups:MTLSizeMake(32/w,16/h,1) threadsPerThreadgroup:block];
        }
        [e endEncoding];
        [b commit]; [b waitUntilCompleted];
        if (b.status!=MTLCommandBufferStatusCompleted || b.error) {NSLog(@"submission %@",b.error);return 7;}
        int mismatches=0;
        for (unsigned pass=0;pass<3;++pass) {
            __fp16 full[16][32]={},partial[8][16][2]={};
            [a[pass] getBytes:full bytesPerRow:64 fromRegion:MTLRegionMake2D(0,0,32,16) mipmapLevel:0];
            [uv[pass] getBytes:partial bytesPerRow:64 fromRegion:MTLRegionMake2D(0,0,16,8) mipmapLevel:0];
            unsigned w=widths[pass]/2,h=heights[pass]/2;
            unsigned bad=0,wrong=0;
            for (unsigned y=0;y<16;++y) for (unsigned x=0;x<32;++x) {
                if (full[y][x]!=(float)(y*32+x)) {
                    if (bad<4) printf("full %u,%u got %.3f expected %u\n",x,y,(float)full[y][x],y*32+x);
                    ++bad;
                }
            }
            for (unsigned y=0;y<8;++y) for (unsigned x=0;x<16;++x) {
                unsigned sx=2*w*(x/w)+x%w, sy=2*h*(y/h)+y%h;
                if (partial[y][x][0]!=sx || partial[y][x][1]!=sy) {
                    if (wrong<4) printf("partial %u,%u got %.3f/%.3f expected %u/%u\n",
                        x,y,(float)partial[y][x][0],(float)partial[y][x][1],sx,sy);
                    ++wrong;
                }
            }
            printf("%ux%u full_errors=%u/512 partial_errors=%u/128\n",2*w,2*h,bad,wrong);
            mismatches+=bad+wrong;
        }
        return mismatches ? 8 : 0;
    }
}
