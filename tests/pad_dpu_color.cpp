// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadDpuColor.h"
#include <cassert>
#include <cstring>
#include <cstdio>
using namespace pad_dpu;
int main() {
    Gamma g{};
    linearGamma(g);
    bool linear=false;
    assert(validGamma(g,linear) && linear);
    for (unsigned ch=0;ch<3;++ch) for (unsigned n=0;n<512;++n)
        assert(gcPair(g,ch,n) == (2*n + ((2*n+1)<<16)));
    for (unsigned i=0;i<=256;++i) {
        g.rgb[1][i] = 0;
        g.rgb[2][i] = gammaOne-g.rgb[2][i];
    }
    assert(validGamma(g,linear) && !linear);
    for (unsigned n=0;n<512;++n) {
        assert(gcPair(g,0,n)==0);
        assert(gcPair(g,1,n)==((1023-2*n) | ((1022-2*n)<<16)));
        assert(gcPair(g,2,n)==((2*n) | ((2*n+1)<<16)));
    }
    g.rgb[2][88]=UINT32_MAX;
    assert(!validGamma(g,linear));
    Matrix m=unity,out{};
    m.q[1]=-one/2;
    assert(combine(m,unity,out) && !memcmp(&out,&m,sizeof(m)));
    assert(combine(m,m,out) && out.q[1]==-one);
    assert(pccCoeff(one)==0x8000 && pccCoeff(-one)==0x38000 && pccCoeff(one/2)==0x4000);
    m.q[0]=2*one;
    assert(!combine(m,m,out));
    m.q[0]=INT64_MIN;
    assert(!validMatrix(m));
    puts("DSPP RGB-to-GBR transfer, knots, signed matrix composition and limits OK");
}
