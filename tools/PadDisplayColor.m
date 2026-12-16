// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the public display API, preserve the user's original curves.
#import <Foundation/Foundation.h>
#import <CoreGraphics/CoreGraphics.h>
#include <dlfcn.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include <spawn.h>
#include <crt_externs.h>

enum { capacity=4096, samples=257 };
static CGGammaValue saved[3][capacity], curve[3][samples], measured[3][capacity];
static void printRamp(const char *name, CGGammaValue *p, unsigned count) {
    if (count) printf("%s %.5f %.5f %.5f %.5f %.5f\n", name, p[0], p[count/4],
                      p[count/2], p[3*count/4], p[count-1]);
}

// The public ColorSync ramp can be maintained entirely in WindowServer.
// Exercise the actual 26C5035r IOMFB methods independently when available.
static int testFramebuffer(const char *client, bool readOnly) {
    void *lib=dlopen("/System/Library/PrivateFrameworks/IOMobileFramebuffer.framework/IOMobileFramebuffer",RTLD_NOW);
    if (!lib) return 6;
    int (*mainDisplay)(void **)=dlsym(lib,"IOMobileFramebufferGetMainDisplay");
    int (*getGamma)(void *,void *)=dlsym(lib,"IOMobileFramebufferGetGammaTable");
    int (*setGamma)(void *,const void *)=dlsym(lib,"IOMobileFramebufferSetGammaTable");
    int (*getMatrix)(void *,uint32_t,void *)=dlsym(lib,"IOMobileFramebufferGetMatrix");
    int (*setMatrix)(void *,uint32_t,const void *)=dlsym(lib,"IOMobileFramebufferSetMatrix");
    if (!mainDisplay || !getGamma || !setGamma || !getMatrix || !setMatrix) return 7;
    void *fb=NULL;
    int rc=mainDisplay(&fb);
    printf("main=%#x connected=%d\n",rc,!!fb);
    if (rc || !fb) return 8;
    uint32_t before[3][257]={}, test[3][257]={};
    int64_t savedMatrix[9]={}, matrix[9]={};
    int gr=getGamma(fb,before);
    int mr=getMatrix(fb,0,savedMatrix);
    printf("getGamma=%#x [0,128,256]=%u/%u/%u getMatrix=%#x diag=%lld/%lld/%lld\n",
           gr,before[0][0],before[0][128],before[0][256],mr,
           savedMatrix[0],savedMatrix[4],savedMatrix[8]);
    if (gr || mr) return 9;
    for (unsigned i=0;i<=256;++i) {
        test[0][i]=i*(224+i/8);
        test[1][i]=i*(192+i/4);
        test[2][i]=i*(128+i/2);
    }
    matrix[0]=1LL<<32; matrix[4]=15LL<<28; matrix[8]=7LL<<29;
    if (readOnly) {
        int equal=!memcmp(before,test,sizeof(test)) && !memcmp(savedMatrix,matrix,sizeof(matrix));
        printf("independent G=%u B=%u all_samples_and_matrix_equal=%d\n",before[1][128],before[2][128],equal);
        return equal ? 0 : 10;
    }
    int sg=setGamma(fb,test);
    int sm=setMatrix(fb,0,matrix);
    printf("setGamma=%#x setMatrix=%#x\n",sg,sm);
    // The framework caches a connection's first gamma table. Open an
    // independent client and compare every knot and matrix coefficient.
    pid_t child=0;
    int status=0;
    char *args[]={ (char *)client, (char *)"readback", NULL };
    int same=!posix_spawn(&child,client,NULL,NULL,args,*_NSGetEnviron()) &&
             waitpid(child,&status,0)==child && WIFEXITED(status) && WEXITSTATUS(status)==0;
    sleep(2);
    int rm=setMatrix(fb,0,savedMatrix);
    int rg=setGamma(fb,before);
    printf("restoreGamma=%#x restoreMatrix=%#x\n",rg,rm);
    return sg || sm || rg || rm || !same ? 10 : 0;
}
int main(int argc, char **argv) {
    @autoreleasepool {
        setbuf(stdout,NULL);
        if (argc==2 && !strcmp(argv[1],"hardware")) return testFramebuffer(argv[0],false);
        if (argc==2 && !strcmp(argv[1],"readback")) return testFramebuffer(argv[0],true);
        CGDirectDisplayID id_ = CGMainDisplayID();
        uint32_t savedCount = 0, count = 0;
        CGError rc = CGGetDisplayTransferByTable(id_, capacity, saved[0],saved[1],saved[2], &savedCount);
        printf("display=%u capacity=%u initial=%d samples=%u\n", id_, CGDisplayGammaTableCapacity(id_),rc,savedCount);
        if (rc || savedCount < 2 || savedCount > capacity) return 2;
        printRamp("initial",saved[0],savedCount);
        for (unsigned i=0; i<samples; ++i) {
            float x = (float)i / (samples-1);
            curve[0][i] = x;
            curve[1][i] = x * (0.75f + 0.25f*x);
            curve[2][i] = x * (0.50f + 0.50f*x);
        }
        rc=CGSetDisplayTransferByTable(id_,samples,curve[0],curve[1],curve[2]);
        printf("set=%d\n",rc);
        if (rc) return 3;
        usleep(300000);
        rc=CGGetDisplayTransferByTable(id_,capacity,measured[0],measured[1],measured[2], &count);
        printf("read=%d samples=%u\n",rc,count);
        const char *names[] = {"red","green","blue"};
        for (unsigned c=0;c<3;++c) printRamp(names[c],measured[c],count);
        fflush(stdout);
        sleep(2);
        CGError restore=CGSetDisplayTransferByTable(id_,savedCount,saved[0],saved[1],saved[2]);
        printf("restore=%d\n",restore);
        if (restore) CGDisplayRestoreColorSyncSettings();
        if (rc || count < 2 || restore) return 4;
        return measured[0][count/2] > measured[1][count/2] &&
               measured[1][count/2] > measured[2][count/2] ? 0 : 5;
    }
}
