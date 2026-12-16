// SPDX-License-Identifier: BSD-2-Clause-Patent
// Only the verified internal DSC profile is loadable. DisplayPort and UI
// surfaces cannot supply either command contents or a DMA address.
struct PadDscState {
    pad_dpu::dsc::Lane lane[4];
    pad_dpu::dsc::Packet packet;
    IOBufferMemoryDescriptor *memory;
    uint32_t iova;
    bool verified, busy;
};
PadDscState *padDsc = nullptr;

bool padEnsureDscCold() {
    if (padDsc && padDsc->verified) return true;
    if (!padDsc) {
        padDsc=static_cast<PadDscState *>(IOMallocZero(sizeof(PadDscState)));
        if (!padDsc) return false;
    }
    const auto cfg=pad_dpu::dsc::defaultOpd2404Config();
    for (unsigned i=0;i<4;++i) {
        if (!pad_dpu::dsc::compute(cfg,i,padDsc->lane[i])) return false;
    }
    if (!pad_dpu::dsc::makePacket(padDsc->lane[0],padDsc->packet)) return false;
    padDsc->verified=true;
    padDscDiag.qualified=15u;
    padDscDiag.synthesized=1u;
    return true;
}

void padReadDscHandoff() {
    if (!padUseSlots || !padDpu) return;
    if (!padDsc) {
        padDsc=static_cast<PadDscState *>(IOMallocZero(sizeof(PadDscState)));
        if (!padDsc) return;
    }
    if (padDsc->verified) return;
    uint32_t valid=0, exact=0;
    const auto cfg=pad_dpu::dsc::defaultOpd2404Config();
    if (padQualified) {
        for (unsigned i=0;i<4;++i) {
            auto &lane=padDsc->lane[i];
            lane=pad_dpu::dsc::snapshot([this](unsigned off){return padRead(off);},i);
            pad_dpu::dsc::Lane calc{};
            if (pad_dpu::dsc::compute(cfg,i,calc) && !memcmp(lane.fields,calc.fields,sizeof(lane.fields)) &&
                lane.dataFlow==calc.dataFlow && lane.config==calc.config && lane.mux==calc.mux &&
                lane.cmnMain==calc.cmnMain)
                exact|=1u<<i;
            pad_dpu::dsc::Packet pkt{};
            if (!pad_dpu::dsc::makePacket(lane,pkt)) continue;
            if (!i) padDsc->packet=pkt;
            if (!memcmp(&padDsc->packet,&pkt,sizeof(pkt))) valid|=1u<<i;
        }
    }
    padDscDiag.computedMatch=exact;
    padDscDiag.qualified=valid;
    if (valid==15 && padRead(0x160e8)==15) {
        padDsc->verified=true;
    } else {
        (void)padEnsureDscCold();
    }
}

bool padDscPreparePacket() {
    if (!padDsc || !padDsc->verified || padDsc->busy) return false;
    auto &s=*padDsc;
    if (s.iova) return true;
    if (!s.memory) {
        s.memory=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
            IOOptionBits(kIODirectionOut) | IOOptionBits(kIOMemoryMapperNone),16384,16384);
        if (!s.memory) return false;
    }
    auto *buf=s.memory->getBytesNoCopy();
    IOByteCount n=0;
    const uint64_t pa=s.memory->getPhysicalSegment(0,&n,kIOMemoryMapperNone);
    if (!buf || !pa || (pa&4095) || n<4096) return false;
    bzero(buf,4096);
    memcpy(buf,&s.packet,sizeof(s.packet));
    flush_dcache64(reinterpret_cast<uintptr_t>(buf),4096,false);
    s.iova=native_ufs_dpu_map(13,&pa,1);
    return s.iova!=0;
}

bool padDscRestore() {
    if (!padDsc || !padDsc->verified) return false;
    const unsigned dscFlush=(1u<<22)|(1u<<17);
    for (unsigned i=0;i<4;++i)
        pad_dpu::dsc::program([this](unsigned off,uint32_t value){padWrite(off,value);},i,padDsc->lane[i]);
    padWrite(0x160e8,15);
    padWrite(0x16104,15);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018,dscFlush);
    __asm__ volatile("dsb sy" ::: "memory");
    const auto end=nowUs()+2000000u/padActivePanelHz+2000;
    while (padRead(0x16018)&dscFlush) {
        if (nowUs()>=end) { ++padDscDiag.errors; return false; }
        IOSleep(1);
    }
    for (unsigned i=0;i<4;++i) {
        const auto lane=pad_dpu::dsc::snapshot([this](unsigned off){return padRead(off);},i);
        if (memcmp(&lane,&padDsc->lane[i],sizeof(lane))) { ++padDscDiag.errors; return false; }
    }
    ++padDscDiag.restored;
    return true;
}

bool padDscSendPps() {
    if (!padDscPreparePacket()) { ++padDscDiag.errors; return false; }
    // LP long packet. 132 bytes exceeds both DSI hosts' 64-byte FIFOs.
    padDsc->busy=true;
    const PadDcsPacket pps{0x0a,0,128,{}};
    const bool ok=padSendDcs({&pps,1,true},padDsc->iova);
    if (!ok || (native_ufs_dpu_live && (native_ufs_dpu_live(1)&0xc00001feu))) {
        padDsc->busy=false;
        ++padDscDiag.errors;
        return false;
    }
    padDsc->busy=false;
    ++padDscDiag.sent;
    return true;
}

void padDscRelease() {
    if (!padDsc || padDsc->busy) return;
    if (padDsc->memory && !native_ufs_dpu_map(13,nullptr,0)) return;
    OSSafeReleaseNULL(padDsc->memory);
    IOFree(padDsc,sizeof(PadDscState));
    padDsc=nullptr;
}
