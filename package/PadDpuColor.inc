// SPDX-License-Identifier: BSD-2-Clause-Patent
// CTL0 owns DSPP0..3. Changes to one curve or matrix must reach all
// four slices in the same frame, even when the desktop is idle.
struct PadColor {
    pad_dpu::Gamma table;
    pad_dpu::AffineMatrix base, swap, applied;
    uint32_t originalPcc[4][34], originalGc[4], originalPa[4];
    uint32_t location;
    uint32_t colorId;
    uint32_t ditherMode; // 0=off, 1=spatial, 2=temporal, 3=luma (default 0xff = untouched)
    uint32_t hsicPacked;
    uint32_t igcMode;    // 0=off, 1=identity, 2=gamma2
    uint32_t gamutMode;  // 0=off, 1=identity 17^3, 2=warm 75% B 17^3
    bool saved, gc, pcc, dirty;
    IOMemoryMap *regDmaMap;
    volatile uint32_t *regDma;
    IOBufferMemoryDescriptor *lutMem;
    uint8_t *lutBuf;
    uint32_t lutIova;
};
PadColor *padColor = nullptr;
static constexpr uint32_t padColorFlush = 1u<<29;
static constexpr unsigned padDspp(unsigned i) { return 0x55000 + 0x2000*i; }

bool padPrepareColor() {
    if (!padColor) {
        padColor = static_cast<PadColor *>(IOMallocZero(sizeof(PadColor)));
        if (!padColor) return false;
        pad_dpu::linearGamma(padColor->table);
        padColor->base = padColor->swap = padColor->applied = pad_dpu::unityAffine;
        padColor->colorId = kDisplayColorID;
        padColor->ditherMode = 0xffu;
    }
    return true;
}

void padStopColor() {
    if (!padColor) return;
    if (padColor->lutIova && &native_ufs_dpu_map) (void)native_ufs_dpu_map(14u, nullptr, 0u);
    padColor->lutIova = 0u;
    padColor->lutBuf = nullptr;
    OSSafeReleaseNULL(padColor->lutMem);
    OSSafeReleaseNULL(padColor->regDmaMap);
    padColor->regDma = nullptr;
}

bool padColorIdle() const {
    for (unsigned i=0; i<55; ++i) {
        if (!(padRead(0x16018) & padColorFlush)) return true;
        IOSleep(1);
    }
    ++padColorDiag.timeout;
    return false;
}

void padColorEnsureSaved() {
    auto &s = *padColor;
    if (s.saved) return;
    for (unsigned i=0; i<4; ++i) {
        const unsigned base = padDspp(i)+0x1700;
        for (unsigned n=0; n<34; ++n) s.originalPcc[i][n] = padRead(base+4*n);
        s.originalGc[i] = padRead(base+0xc0);
        s.originalPa[i] = padRead(padDspp(i)+0x800);
    }
    s.saved = true;
}

bool padColorEnsureLutDma() {
    auto &s = *padColor;
    if (s.regDma && s.lutBuf && s.lutIova) return true;
    if (!&native_ufs_dpu_map || !padUseSlots) return false;
    if (!s.regDmaMap) {
        s.regDmaMap = padMapWindow(static_cast<uint32_t>(pad_dpu::lutdma::kPhys),
                                   static_cast<unsigned>(pad_dpu::lutdma::kBytes),
                                   kIOMapInhibitCache);
        if (!s.regDmaMap) return false;
        s.regDma = reinterpret_cast<volatile uint32_t *>(s.regDmaMap->getVirtualAddress());
    }
    if (!s.lutMem) {
        s.lutMem = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task, IOOptionBits(kIODirectionOut) | IOOptionBits(kIOMemoryMapperNone),
            pad_dpu::lutdma::kBufBytes, 16384);
        if (!s.lutMem) return false;
        s.lutBuf = static_cast<uint8_t *>(s.lutMem->getBytesNoCopy());
        if (!s.lutBuf) return false;
    }
    if (!s.lutIova) {
        constexpr unsigned kPages = pad_dpu::lutdma::kBufBytes / 4096u;
        uint64_t pages[kPages]{};
        for (unsigned i = 0; i < kPages; ++i) {
            IOByteCount n = 0;
            const uint64_t pa = s.lutMem->getPhysicalSegment(i * 4096u, &n, kIOMemoryMapperNone);
            if (!pa || (pa & 4095u) || n < 4096u) return false;
            pages[i] = pa;
        }
        s.lutIova = native_ufs_dpu_map(14u, pages, kPages);
        if (!s.lutIova) return false;
    }
    return true;
}

IOReturn padColorSubmitLutDma(uint32_t payloadBytes, uint32_t dsppFlushBit) {
    using namespace pad_dpu::lutdma;
    if (!padColor || !padDpu || !padQualified || !padDisplayBusLive()) return kIOReturnNotReady;
    if (!payloadBytes || payloadBytes > kLastCmdOff) return kIOReturnBadArgument;
    if (!padColorIdle()) return kIOReturnTimeout;
    if (!padColorEnsureLutDma()) return kIOReturnNoMemory;
    auto &s = *padColor;
    emitLastCmd(reinterpret_cast<uint32_t *>(s.lutBuf + kLastCmdOff));
    flush_dcache64(reinterpret_cast<uintptr_t>(s.lutBuf), kBufBytes, false);
    if (!opd2404_dpu_lut_clk(true)) return kIOReturnNotReady;
    const uint32_t oldClk = padRead(kMdpClkCtrlOff);
    padWrite(kMdpClkCtrlOff, oldClk | kMdpClkCtrlBit);
    __asm__ volatile("dsb sy" ::: "memory");
    volatile uint32_t *sb = s.regDma + (kSbBase / 4u);
    sb[kOpModeOff / 4u] = 1u;
    const uint32_t err = sb[kIntr4St / 4u];
    if (err) sb[kIntr4Clr / 4u] = 0x000f0007u;
    sb[kCtl0IntrClr / 4u] = kDoneQ1Mask;
    sb[kCtl0Q1Cmd0 / 4u] = s.lutIova;
    sb[kCtl0Q1Cmd1 / 4u] = cmd1Word(payloadBytes, false);
    __asm__ volatile("dsb sy" ::: "memory");
    sb[kCtl0Q1Cmd0 / 4u] = s.lutIova + static_cast<uint32_t>(kLastCmdOff);
    sb[kCtl0Q1Cmd1 / 4u] = cmd1Word(8u, true);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t fBits = (1u << 31) | dsppFlushBit;
    for (unsigned i = 0; i < 4u; ++i) padWrite(0x1613c + i * 4, fBits);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018, padColorFlush);
    __asm__ volatile("dsb sy" ::: "memory");
    bool done = false;
    uint32_t st = 0u;
    for (unsigned t = 0; t < 80u; ++t) {
        st = sb[kCtl0IntrSt / 4u];
        if ((st & kDoneQ1Mask) && !(padRead(0x16018) & padColorFlush)) { done = true; break; }
        IOSleep(1);
    }
    if (st & kDoneQ1Mask) sb[kCtl0IntrClr / 4u] = kDoneQ1Mask;
    padColorDiag.lutLastSt = st | ((sb[kIntr4St / 4u] & 0xffffu) << 16);
    padWrite(kMdpClkCtrlOff, oldClk);
    __asm__ volatile("dsb sy" ::: "memory");
    (void)opd2404_dpu_lut_clk(false);
    if (done) {
        ++padColorDiag.lutOk;
        ++padColorDiag.flushed;
        return kIOReturnSuccess;
    }
    ++padColorDiag.lutFail;
    return kIOReturnTimeout;
}

IOReturn padColorApply(uint32_t changes, const pad_dpu::Gamma *gamma, const pad_dpu::AffineMatrix *pcc,
                       bool useGc, bool usePcc) {
    if (!padColor || !padDpu || !padQualified || !primary) return kIOReturnNotReady;
    auto &s = *padColor;
    if (padBlanked && padDcsAsleep) {
        s.dirty = true;
        return kIOReturnSuccess;
    }
    if (!padDisplayBusLive()) { s.dirty = true; return kIOReturnNotReady; }
    if (!padColorIdle()) return kIOReturnTimeout;
    padColorEnsureSaved();
    const bool allowOverride = &opd2404_dpu_gc_override &&
        __atomic_load_n(&opd2404_dpu_gc_override, __ATOMIC_RELAXED) != 0;
    if ((changes & 32u) && useGc && !allowOverride)
        for (uint32_t op : s.originalGc) if (op & 1u) return kIOReturnUnsupported;
    for (unsigned i=0; i<4; ++i) {
        const unsigned base = padDspp(i)+0x1700;
        if (changes & 16u) {
            if (usePcc) {
                // PCC v4.0 column-major: term=0 is constant c (PCC_C_OFF=+0x4),
                // term=1..3 are linear RGB columns, term=4..10 are non-linear (0).
                for (unsigned term=0; term<11; ++term) for (unsigned c=0; c<3; ++c) {
                    uint32_t v = 0u;
                    if (term == 0u) v = pad_dpu::pccCoeff(pcc->offset[c]);
                    else if (term <= 3u) v = pad_dpu::pccCoeff(pcc->m.q[3*c+term-1]);
                    padWrite(base+4+term*12+c*4,v);
                }
                padWrite(base,1u);
            } else {
                for (unsigned n=1; n<34; ++n) padWrite(base+4*n, s.originalPcc[i][n]);
                padWrite(base, s.originalPcc[i][0]);
            }
        }
        if (changes & 32u) {
            const unsigned gc = base+0xc0;
            if (useGc) {
                for (unsigned c=0; c<3; ++c) padWrite(gc+8+c*8,0u);
                for (unsigned j=0; j<512; ++j)
                    for (unsigned c=0; c<3; ++c) padWrite(gc+4+c*8,pad_dpu::gcPair(*gamma,c,j));
                padWrite(gc+0x1c,1u);
                padWrite(gc,1u);
            } else padWrite(gc,s.originalGc[i]);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i=0; i<4; ++i) padWrite(0x1613c+i*4,changes);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018,padColorFlush);
    __asm__ volatile("dsb sy" ::: "memory");
    if (!padColorIdle()) { s.dirty=true; return kIOReturnTimeout; }
    ++padColorDiag.flushed;
    for (unsigned i=0; i<4; ++i) {
        const unsigned base = padDspp(i)+0x1700;
        if (((changes & 16u) && (padRead(base)&1u) != (usePcc ? 1u : s.originalPcc[i][0]&1u)) ||
            ((changes & 32u) && (padRead(base+0xc0)&1u) != (useGc ? 1u : s.originalGc[i]&1u))) {
            ++padColorDiag.failed;
            s.dirty=true;
            return kIOReturnIOError;
        }
    }
    return kIOReturnSuccess;
}

IOReturn padSetHsic(uint32_t packed) {
    if (!padColor || !padDpu || !padQualified || !padDisplayBusLive()) return kIOReturnNotReady;
    if (!padColorIdle()) return kIOReturnTimeout;
    padColorEnsureSaved();
    const int32_t hue  = static_cast<int8_t>(packed & 0xffu);
    const int32_t sat  = static_cast<int8_t>((packed >> 8) & 0xffu);
    const int32_t val  = static_cast<int8_t>((packed >> 16) & 0xffu);
    const int32_t cont = static_cast<int8_t>((packed >> 24) & 0xffu);
    const uint32_t hsicMask = (1u<<25) | (1u<<26) | (1u<<27) | (1u<<28);
    for (unsigned i = 0; i < 4u; ++i) {
        const unsigned pa = padDspp(i) + 0x800u;
        uint32_t op = padRead(pa) & ~(hsicMask | (1u<<20));
        uint32_t en = 0u;
        if (hue)  { padWrite(pa + 0x1cu, static_cast<uint32_t>(hue) & 0xfffu); en |= (1u<<25); }
        if (sat)  { padWrite(pa + 0x20u, static_cast<uint32_t>(sat) & 0xffffu); en |= (1u<<26); }
        if (val)  { padWrite(pa + 0x24u, static_cast<uint32_t>(val) & 0xffu); en |= (1u<<27); }
        if (cont) { padWrite(pa + 0x28u, static_cast<uint32_t>(cont) & 0xffu); en |= (1u<<28); }
        if (en) op |= en | (1u<<20);
        padWrite(pa, op);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i = 0; i < 4u; ++i) padWrite(0x1613c + i * 4, 1u << 0);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018, padColorFlush);
    __asm__ volatile("dsb sy" ::: "memory");
    if (!padColorIdle()) return kIOReturnTimeout;
    padColor->hsicPacked = packed;
    padColorDiag.hsic = packed;
    ++padColorDiag.flushed;
    return kIOReturnSuccess;
}

IOReturn padSetDither(uint32_t mode) {
    if (mode > 3u) return kIOReturnBadArgument;
    if (!padColor || !padDpu || !padQualified || !padDisplayBusLive()) return kIOReturnNotReady;
    if (!padColorIdle()) return kIOReturnTimeout;
    for (unsigned i = 0; i < 4u; ++i) {
        const unsigned dd = padDspp(i) + 0x82cu;
        const unsigned pp = 0x6a000u + i * 0x1000u + 0xe0u;
        if (mode == 0u) {
            padWrite(dd, 0u);
            padWrite(pp, 0u);
        } else {
            // Write 4x4 Bayer matrix to both DSPP_PA_DITHER v1.7 and PP_DITHER v2.0.
            for (unsigned r = 0; r < 16u; r += 4u) {
                const uint32_t row = (uint32_t(pad_dpu::kBayer4x4[r + 0u]) << 0) |
                                     (uint32_t(pad_dpu::kBayer4x4[r + 1u]) << 4) |
                                     (uint32_t(pad_dpu::kBayer4x4[r + 2u]) << 8) |
                                     (uint32_t(pad_dpu::kBayer4x4[r + 3u]) << 12);
                padWrite(dd + 4u + r, row);
                padWrite(pp + 8u + r, row);
            }
            const uint32_t ddStrength = (mode == 2u) ? (2u << 4) : 0u;
            padWrite(dd, 1u | 2u | ddStrength);
            // 8 bpc -> dither_depth_map[8] = 3 -> 0xff across 4 channels.
            padWrite(pp + 4u, 0xffu | (mode == 2u ? (1u << 8) : 0u));
            padWrite(pp, (mode == 3u) ? 0x11u : 1u);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i = 0; i < 4u; ++i) padWrite(0x1613c + i * 4, 1u << 0);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018, padColorFlush | 0x3c0u);
    __asm__ volatile("dsb sy" ::: "memory");
    if (!padColorIdle()) return kIOReturnTimeout;
    padColor->ditherMode = mode;
    padColorDiag.dither = mode;
    ++padColorDiag.flushed;
    return kIOReturnSuccess;
}

IOReturn padSetIgc(uint32_t mode) {
    if (mode > 2u) return kIOReturnBadArgument;
    if (!padColor || !padDpu || !padQualified) return kIOReturnNotReady;
    if (mode == 0u && padColor->igcMode == 0u) return kIOReturnSuccess;
    if (!padColorEnsureLutDma()) return kIOReturnNoMemory;
    uint16_t lut[pad_dpu::lutdma::kIgcEntries]{};
    if (mode == 1u) {
        for (unsigned i = 0; i < 257u; ++i)
            lut[i] = (i < 256u) ? static_cast<uint16_t>(i * 16u) : 4095u;
    } else if (mode == 2u) {
        for (unsigned i = 0; i < 257u; ++i)
            lut[i] = (i < 256u) ? static_cast<uint16_t>((i * i * 16u + 127u) / 255u) : 4095u;
    }
    const uint32_t bytes = pad_dpu::lutdma::buildIgc(
        padColor->lutBuf, pad_dpu::lutdma::kLastCmdOff, mode != 0u, lut, lut, lut);
    const IOReturn rc = padColorSubmitLutDma(bytes, 1u << 2);
    if (rc == kIOReturnSuccess) {
        padColor->igcMode = mode;
        padColorDiag.igc = mode;
    }
    return rc;
}

IOReturn padSetGamut(uint32_t mode) {
    if (mode > 2u) return kIOReturnBadArgument;
    if (!padColor || !padDpu || !padQualified) return kIOReturnNotReady;
    if (mode == 0u && padColor->gamutMode == 0u) return kIOReturnSuccess;
    if (!padColorEnsureLutDma()) return kIOReturnNoMemory;
    const uint32_t bytes = pad_dpu::lutdma::buildGamut(
        padColor->lutBuf, pad_dpu::lutdma::kLastCmdOff, mode);
    const IOReturn rc = padColorSubmitLutDma(bytes, 1u << 3);
    if (rc == kIOReturnSuccess) {
        padColor->gamutMode = mode;
        padColorDiag.gamut = mode;
    }
    return rc;
}

bool padPublishColorElements(OSArray *colors, OSArray *timingColors) {
    // 26C5035r IOAVVideoColorimetry: 10=sRGB, 14=DCI-P3 (D65), 16=Default RGB.
    // Keep kDisplayColorID (100, Default RGB 8b) first as default, add sRGB & Display P3.
    struct Spec { uint64_t id; uint32_t depth, colorimetry; };
    static constexpr Spec kSpecs[3] = {
        {kDisplayColorID + 1u,  8u, 10u}, // sRGB 8-bit
        {kDisplayColorID + 2u,  8u, 14u}, // Display P3 (D65) 8-bit
        {kDisplayColorID + 3u, 10u, 14u}, // Display P3 (D65) 10-bit
    };
    for (unsigned i = 0; i < 3u; ++i) {
        OSObject *el = native_legacy_ioav_color(2u, kSpecs[i].depth, 0u, 0u, 0u,
                                                kSpecs[i].colorimetry, false,
                                                nullptr, nullptr, nullptr, nullptr);
        if (!el) return false;
        auto *p = reinterpret_cast<uint8_t *>(el);
        const uint64_t id = kSpecs[i].id;
        const uint32_t score = static_cast<uint32_t>(id);
        memcpy(p + kIOAVElementID, &id, 8);
        memcpy(p + kIOAVElementScore, &score, 4);
        const bool ok = colors->setObject(el) && timingColors->setObject(el);
        el->release();
        if (!ok) return false;
    }
    return true;
}

IOReturn padSelectColorId(uint32_t colorID) {
    if (colorID < kDisplayColorID || colorID > kDisplayColorID + 3u)
        return kIOReturnBadArgument;
    if (padColor) padColor->colorId = colorID;
    padColorDiag.colorId = colorID;
    setProperty("DPColorModeId", colorID, 32);
    return kIOReturnSuccess;
}

bool padRestoreColor(bool handoff=false) {
    if (!padColor) return true;
    PadColor &s = *padColor;
    bool ok = true;
    const uint32_t blocks = (s.pcc || s.dirty ? 16u : 0) | (s.gc || s.dirty ? 32u : 0);
    if (blocks && (!handoff || s.saved)) {
        const IOReturn rc = padColorApply(blocks,&s.table,&s.applied,!handoff && s.gc,!handoff && s.pcc);
        ok &= (rc == kIOReturnSuccess);
    }
    if (!handoff) {
        if (s.hsicPacked) ok &= (padSetHsic(s.hsicPacked) == kIOReturnSuccess);
        if (s.ditherMode <= 3u) ok &= (padSetDither(s.ditherMode) == kIOReturnSuccess);
        if (s.igcMode) ok &= (padSetIgc(s.igcMode) == kIOReturnSuccess);
        if (s.gamutMode) ok &= (padSetGamut(s.gamutMode) == kIOReturnSuccess);
    }
    if (ok) s.dirty = false;
    return ok;
}
enum PadColorOp { PadReadGC, PadWriteGC, PadReadPCC, PadWritePCC, PadSwapPCC };
struct PadColorRequest {
    PadColorOp op;
    const void *input;
    void *output;
    uint32_t location, function;
};
IOReturn padColorChange(const PadColorRequest &req) {
    if (!padColor || !primary) return kIOReturnNotReady;
    auto &s=*padColor;
    if (req.op == PadReadGC || req.op == PadReadPCC) {
        if (!req.output) return kIOReturnBadArgument;
        if (req.op == PadReadGC) memcpy(req.output,&s.table,sizeof(s.table));
        else {
            if (req.location != s.location) return kIOReturnUnsupported;
            memcpy(req.output,&s.base.m,sizeof(s.base.m));
        }
        return kIOReturnSuccess;
    }
    if (req.op == PadWriteGC) {
        const auto *g = static_cast<const pad_dpu::Gamma *>(req.input);
        if (!g) return kIOReturnBadArgument;
        ++padColorDiag.gamma;
        padColorDiag.middle = g->rgb[0][128];
        padColorDiag.end = g->rgb[0][256];
        bool linear=false;
        if (!pad_dpu::validGamma(*g,linear)) { ++padColorDiag.denied; return kIOReturnUnsupported; }
        if (!s.dirty && !memcmp(&s.table,g,sizeof(*g))) return kIOReturnSuccess;
        if (s.gc || !linear || s.dirty) {
            IOReturn rc=padColorApply(32u,g,nullptr,!linear,false);
            if (rc!=kIOReturnSuccess) return rc;
        }
        s.table=*g;
        s.gc=!linear;
        return kIOReturnSuccess;
    }
    const bool swap = req.op == PadSwapPCC;
    ++padColorDiag.matrices;
    padColorDiag.loc=req.location;
    padColorDiag.func=req.function;
    if ((!swap && !req.input) || req.location>3 || req.function>3) return kIOReturnBadArgument;
    pad_dpu::AffineMatrix m = pad_dpu::unityAffine;
    if (req.input) {
        if (swap) {
            pad_dpu::SwapMatrix a;
            memcpy(&a,req.input,sizeof(a));
            memcpy(padColorDiag.last,req.input,sizeof(a));
            if (!pad_dpu::swapToAffine(a, m)) {
                ++padColorDiag.denied;
                return kIOReturnUnsupported;
            }
            if (a.pre[0] || a.pre[1] || a.pre[2] || a.post[0] || a.post[1] || a.post[2])
                ++padColorDiag.offsets;
        } else {
            memcpy(&m.m,req.input,sizeof(m.m));
            m.offset[0] = m.offset[1] = m.offset[2] = 0;
        }
    }
    if (!s.dirty && swap && !memcmp(&s.swap,&m,sizeof(m))) return kIOReturnSuccess;
    pad_dpu::AffineMatrix product{};
    if (!pad_dpu::combineAffine(swap ? m : s.swap, swap ? s.base : m, product)) {
        ++padColorDiag.denied;
        return kIOReturnUnsupported;
    }
    const bool use = !pad_dpu::isUnityAffine(product);
    if (s.dirty || memcmp(&product,&s.applied,sizeof(product))) {
        const auto rc=padColorApply(16u,nullptr,&product,false,use);
        if (rc!=kIOReturnSuccess) return rc;
    }
    s.applied=product;
    s.pcc=use;
    if (swap) s.swap=m;
    else { s.base=m; s.location=req.location; }
    return kIOReturnSuccess;
}
IOReturn padColorRequest(PadColorRequest req) {
    auto *loop=getWorkLoop();
    if (!loop) return kIOReturnNotReady;
    return loop->runAction([](OSObject *o, void *arg, void *, void *, void *) -> IOReturn {
        return static_cast<NativeLegacyDisplay *>(o)->padColorChange(*static_cast<PadColorRequest *>(arg));
    },this,&req);
}
IOReturn getGammaTable(void *t) override { return padColorRequest({PadReadGC,nullptr,t,0,0}); }
IOReturn setGammaTable(void *t) override { return padColorRequest({PadWriteGC,t,nullptr,0,0}); }
IOReturn getDisplayMatrix(uint32_t loc,void *v) const override {
    return const_cast<NativeLegacyDisplay *>(this)->padColorRequest({PadReadPCC,nullptr,v,loc,0});
}
IOReturn setDisplayMatrix(uint32_t loc,const void *v) override {
    return padColorRequest({PadWritePCC,v,nullptr,loc,0});
}
IOReturn swapSetColorMatrix(void *v,uint32_t function,uint32_t index) override {
    return padColorRequest({PadSwapPCC,v,nullptr,index,function});
}
