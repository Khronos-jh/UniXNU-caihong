"""Select OPD2404 GPU context and native CPU backing for existing client VMs."""


def native_vm_sources(adreno, compile_view):
    page_header = '#include "PadA750NativePage.h"\n'
    smmu_memory = compile_view(adreno / "NativeAdrenoSmmuMemory.cpp", {
        "4096,(self->limit_-1)&~UINT64_C(4095));":
            "kPadGpuCpuPageBytes, (self->limit_ - 1) & ~kPadGpuCpuPageMask);",
        "if(!at || (at&4095) || at>=self->limit_ || length<4096 || !virt || ((uintptr_t)virt&4095) || findPage(self,at))":
            "if (!at || (at & kPadGpuCpuPageMask) || at >= self->limit_ || length < kPadGpuCpuPageBytes ||\n"
            "        !virt || (reinterpret_cast<uintptr_t>(virt) & kPadGpuCpuPageMask) || findPage(self, at))",
        "    memset(virt,0,4096);": "    memset(virt, 0, kPadGpuCpuPageBytes);",
        "lowerBound(physical>4095?physical-4095:0)":
            "lowerBound(physical > kPadGpuCpuPageMask ? physical - kPadGpuCpuPageMask : 0)",
    }, page_header)
    context = compile_view(adreno / "NativeAdrenoGpuContext.cpp", {
        "#include \"AdrenoPM4.h\"":
            '#include "AdrenoPM4.h"\n\n'
            "// Slots 0..4: kernel SQE/ring/memptrs/pwrup/scratch. Slot 5: shared 64 KiB read-only\n"
            "// zero page at VA 0x0..0xFFFF for D3D12/Metal-Shader-Converter null-CBV reads (Apple AGX\n"
            "// soft-fault parity; null writes and VA >= 0x10000 still trigger SMMU faults).\n"
            "static constexpr unsigned kPadGpuKernelBufferCount = 6;",
        "static const uint64_t kIovas[GpuBufferCount]={GpuSqeIova,GpuRingIova,GpuMemptrsIova,GpuPwrupIova,GpuScratchIova,\n"
        "    GpuPreemptRecordIova,GpuPreemptRecord1Iova,GpuPreemptSmmuIova,GpuPreemptSmmu1Iova,GpuRing1Iova,GpuMemptrs1Iova};":
            "static const uint64_t kIovas[kPadGpuKernelBufferCount] =\n"
            "    {GpuSqeIova, GpuRingIova, GpuMemptrsIova, GpuPwrupIova, GpuScratchIova, 0};",
        "static const size_t kBytes[GpuBufferCount]={GpuSqeBytes,GpuRingBytes,GpuPageBytes,GpuPageBytes,GpuPageBytes,\n"
        "    GpuPreemptRecordBytes,GpuPreemptRecordBytes,GpuPageBytes,GpuPageBytes,GpuRingBytes,GpuPageBytes};":
            "static const size_t kBytes[kPadGpuKernelBufferCount] =\n"
            "    {0x15000, GpuRingBytes, GpuPageBytes, GpuPageBytes, GpuPageBytes, 0x10000};",
        "input_bits_=NativeAdrenoSmmuInputBits(report->id2);":
            "input_bits_ = NativeAdrenoSmmuInputBits(report->id2);\n"
            "        if (input_bits_ > 39) input_bits_ = 39;",
        "unsigned i=0;!status && i<GpuBufferCount;++i":
            ("unsigned i = 0; !status && i < kPadGpuKernelBufferCount; ++i", 3),
        "if(!status)status=buffers_[i].declareSynchronized();":
            "if (!status) status = buffers_[i].declareSynchronized();\n"
            "        if (!status && i > 0 && i < 5) status = buffers_[i].makeWriteCombined();",
        "status=vm_.map(&buffers_[i],0,kIovas[i],i?3u:5u,0,2,&handles_[i]);":
            "status = vm_.map(&buffers_[i], 0, kIovas[i], i == 0 ? 5u : (i == 5 ? 1u : 3u), 0, 2, &handles_[i]);",
        "status=p->vm_.map(&buffers_[i],0,kIovas[i],i?3u:5u,0,2,&p->handles_[i]);":
            "status = p->vm_.map(&buffers_[i], 0, kIovas[i], i == 0 ? 5u : (i == 5 ? 1u : 3u), 0, 2, &p->handles_[i]);",
        "        report->image=p->readback;":
            "        report->image = p->readback;\n"
            "        if (!status) {\n"
            "            constexpr uint32_t kStockActlr = 0x32b;\n"
            "            const size_t offset = p->context_offset + 4;\n"
            "            uint32_t actual = 0;\n"
            "            ArmSmmu4KProgramResult invalidated{};\n"
            "            if (io->write32(io->cookie, offset, kStockActlr) || io->barrier(io->cookie) ||\n"
            "                io->read32(io->cookie, offset, &actual) || actual != kStockActlr ||\n"
            "                ArmSmmu4KInvalidateAllOwnedContext(io, bank, smmu_.configHandle(), 1000, &invalidated))\n"
            "                status = kIOReturnIOError;\n"
            "        }",
        "for(unsigned i=0;i<GpuBufferCount;++i) {":
            "for (unsigned i = 0; i < kPadGpuKernelBufferCount; ++i) {",
    }, "")
    vm_src = adreno / "NativeAdrenoVm.cpp"
    vm_text = vm_src.read_text()
    submit = "if (padPublishMapping(m.memory, m.kind, distrust_write_combined_)) return fail(ArmSmmu4KIoError);"
    acquire = "if (padAcquireMapping(m.memory)) return fail(ArmSmmu4KIoError);"
    acquire_orig = "if(m.memory->acquireDeviceWrites(0,m.memory->bytes(),NativeAdrenoPhaseComplete))return fail(ArmSmmu4KIoError);"
    acquire_count = vm_text.count(acquire_orig)
    if acquire_count not in (2, 3):
        raise SystemExit(f"Review acquireDeviceWrites count in NativeAdrenoVm.cpp: {acquire_count}")
    vm_edits = {
        "static unsigned kindOf(const NativeAdrenoMemory *memory,unsigned permissions)":
            """static IOReturn padPublishMapping(NativeAdrenoMemory *memory, unsigned kind, bool distrust)
{
    const bool readImport = kind == NativeAdrenoKindImportRead;
    // SMMU permissions rule out GPU writes through a read-only mapping.
    const IOReturn status = memory->publishForDevice(0, memory->bytes(), !readImport, distrust, NativeAdrenoPhaseSubmit);
    if (!status && readImport)
        __atomic_fetch_add(&opd2404_read_clean_bytes[memory->readOnly() ? 0 : 1], memory->bytes(), __ATOMIC_RELAXED);
    return status;
}
static IOReturn padAcquireMapping(NativeAdrenoMemory *memory)
{
    const IOReturn status = memory->acquireDeviceWrites(0, memory->bytes(), NativeAdrenoPhaseComplete);
    if (!status && memory->imported() && memory->spanCount() && memory->spans()[0].physical)
        opd2404_note_gpu_cleaned_import(memory->spans()[0].physical, memory->bytes());
    return status;
}
static unsigned kindOf(const NativeAdrenoMemory *memory,unsigned permissions)""",
        "static bool coherentMapping(unsigned writeback) {return writeback && native_adreno_io_coherent;}":
            """static bool coherentMapping(const NativeAdrenoMemory *memory, unsigned writeback, unsigned shareability, unsigned permissions)
{
    return native_adreno_io_coherent && writeback && shareability == 3 &&
           ((memory->system() && !memory->writeCombined()) ||
            padGpuSnoopsReadImport(memory, permissions) ||
            padGpuSnoopsRwHostImport(memory, permissions, writeback, shareability));
}""",
        "coherentMapping(writeback)": "coherentMapping(memory, writeback, shareability, permissions)",
        "coherentMapping(record->writeback)": "coherentMapping(record->memory, record->writeback, record->shareability, record->permissions)",
        "coherentMapping(m->writeback)": "coherentMapping(m->memory, m->writeback, m->shareability, m->permissions)",
        "coherentMapping(m.writeback)": ("coherentMapping(m.memory, m.writeback, m.shareability, m.permissions)", 2),
        acquire_orig: (acquire, acquire_count),
        """ArmSmmu4KStatus NativeAdrenoVm::observe() const
{
    ArmSmmu4KStreamResult routes;
    ArmSmmu4KStatus status=notOurFault(ArmSmmu4KObserveStreams(&io_,streams_,context_,&routes),routes.global_fault);if(status)return status;
    ArmSmmu4KLiveRegion lower=region(0),upper=region(1);ArmSmmu4KLiveResult audit;
    status=ArmSmmu4KLiveAuditContext(context_,lower.arena?&lower:nullptr,upper.arena?&upper:nullptr,&audit);
    if(status)return status;
    return notOurFault(ArmSmmu4KObserveStreams(&io_,streams_,context_,&routes),routes.global_fault);
}
/* Global policy, the context image and the owned routes only. The scan of every other slot for a conflicting route read each
 * SMR/S2CR of the SMMU twice per map and unmap (int-152: 0.75 ms a pass, 1.3 s of the 3.2 s of 807 maps); observe(), which
 * observeCheap runs every 64 operations, keeps that scan. */
ArmSmmu4KStatus NativeAdrenoVm::observeStreamsOnly() const
{
    ArmSmmu4KStreamResult routes;
    return ArmSmmu4KObserveOwnedStreams(&io_,streams_,context_,&routes);
}
/* Every 64th table operation scans the SMMU's routes for a conflict with the owned ones; the ones between read no SMMU register
 * before the table transaction (int-159: a map read the owned routes before and after its transaction, 0.4 ms of its 1.7 ms). The
 * tables are not walked here: attach proved them whole and each transaction proves what it changes (i557u: a whole walk of both
 * regions every 64th operation stalled a map 37 ms). */
ArmSmmu4KStatus NativeAdrenoVm::observeCheap()
{
    if(++since_audit_>=64) {
        since_audit_=0;
        ArmSmmu4KStreamResult routes;
        return notOurFault(ArmSmmu4KObserveStreams(&io_,streams_,context_,&routes),routes.global_fault);
    }
    return ArmSmmu4KSuccess;
}""":
            """/* Transient SMMU observe diagnostics for CP_SMMU_TABLE_UPDATE concurrent read races:
 * [0]=stream_recoveries [1]=stream_total_attempts [2]=stream_max_attempts [3]=last_scr0
 * [4]=last_tcr [5]=last_tcr2 [6]=last_sctlr [7]=last_cbar [8]=last_cba2r [9]=last_mair0
 * [10]=last_streams_verified [11]=last_phase_flags [12]=ctx_recoveries [13]=ctx_last_tcr [14]=ctx_last_sctlr */
extern "C" volatile uint32_t opd2404_smmu_observe_diag[15];
static ArmSmmu4KStatus padObserveStreamsChecked(
    const ArmSmmu4KIo *io, const ArmSmmu4KStreamState *s,
    const ArmSmmu4KContextConfig *c, ArmSmmu4KStreamResult *routes, bool allStreams)
{
    auto run = [&]() -> ArmSmmu4KStatus {
        return allStreams ? ArmSmmu4KObserveStreams(io, s, c, routes)
                          : ArmSmmu4KObserveOwnedStreams(io, s, c, routes);
    };
    ArmSmmu4KStatus st = run();
    if (st != ArmSmmu4KStateMismatch || !c || !c->ttbr0_switched) return st;
    // Adreno 750 CP_SMMU_TABLE_UPDATE (0x53) executes asynchronously on the GPU ring
    // while per-process client VMs call map/unmap/attach, briefly toggling CB0_TCR
    // (e.g. EPD0=1) during TTBR0 switch. Re-observe across a bounded ~200 us window
    // before concluding the SMMU state is genuinely corrupted and poisoning the VM.
    const ArmSmmu4KStreamResult first = *routes;
    unsigned attempts = 0;
    for (attempts = 1; attempts <= 64; ++attempts) {
        IODelay(3);
        st = run();
        if (st != ArmSmmu4KStateMismatch) break;
    }
    opd2404_smmu_observe_diag[3] = first.scr0;
    opd2404_smmu_observe_diag[4] = first.context.readback.tcr;
    opd2404_smmu_observe_diag[5] = first.context.readback.tcr2;
    opd2404_smmu_observe_diag[6] = first.context.readback.sctlr;
    opd2404_smmu_observe_diag[7] = first.context.readback.cbar;
    opd2404_smmu_observe_diag[8] = first.context.readback.cba2r;
    opd2404_smmu_observe_diag[9] = first.context.readback.mair0;
    opd2404_smmu_observe_diag[10] = first.streams_verified;
    opd2404_smmu_observe_diag[11] =
        (first.context.phase & 0xffu) | (allStreams ? 0x100u : 0u) | (st == ArmSmmu4KSuccess ? 0x1000u : 0u);
    if (st == ArmSmmu4KSuccess) {
        const uint32_t n = __atomic_add_fetch(&opd2404_smmu_observe_diag[0], 1u, __ATOMIC_RELAXED);
        __atomic_add_fetch(&opd2404_smmu_observe_diag[1], attempts, __ATOMIC_RELAXED);
        uint32_t prevMax = __atomic_load_n(&opd2404_smmu_observe_diag[2], __ATOMIC_RELAXED);
        while (attempts > prevMax &&
               !__atomic_compare_exchange_n(&opd2404_smmu_observe_diag[2], &prevMax, attempts,
                                            false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
        if (n <= 8) {
            IOLog("OPD2404 A750 SMMU: transient StateMismatch recovered after %u retries "
                  "(scr0=0x%x tcr=0x%x tcr2=0x%x sctlr=0x%x streams=%u phase=%u)\\n",
                  attempts, first.scr0, first.context.readback.tcr, first.context.readback.tcr2,
                  first.context.readback.sctlr, first.streams_verified, first.context.phase);
        }
    } else {
        IOLog("OPD2404 A750 SMMU: persistent StateMismatch after %u retries st=%u "
              "(scr0=0x%x tcr=0x%x tcr2=0x%x sctlr=0x%x streams=%u phase=%u)\\n",
              attempts, unsigned(st), first.scr0, first.context.readback.tcr, first.context.readback.tcr2,
              first.context.readback.sctlr, first.streams_verified, first.context.phase);
    }
    return st;
}
ArmSmmu4KStatus NativeAdrenoVm::observe() const
{
    ArmSmmu4KStreamResult routes;
    ArmSmmu4KStatus status=notOurFault(padObserveStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);if(status)return status;
    ArmSmmu4KLiveRegion lower=region(0),upper=region(1);ArmSmmu4KLiveResult audit;
    status=ArmSmmu4KLiveAuditContext(context_,lower.arena?&lower:nullptr,upper.arena?&upper:nullptr,&audit);
    if(status)return status;
    return notOurFault(padObserveStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);
}
ArmSmmu4KStatus NativeAdrenoVm::observeStreamsOnly() const
{
    ArmSmmu4KStreamResult routes;
    return padObserveStreamsChecked(&io_,streams_,context_,&routes,false);
}
ArmSmmu4KStatus NativeAdrenoVm::observeCheap()
{
    if(++since_audit_>=64) {
        since_audit_=0;
        ArmSmmu4KStreamResult routes;
        return notOurFault(padObserveStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);
    }
    return ArmSmmu4KSuccess;
}""",
    }
    submit_old = (
        "        if(!(m.work&WorkSubmit))continue;\n"
        "        if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))return fail(ArmSmmu4KIoError);"
    )
    submit_m50 = (
        "        if(!(m.work&WorkSubmit))continue;\n"
        "        m.last_cleaned_cpu_tag=0;m.cleaned_lo_page=0;m.cleaned_hi_page=0;\n"
        "        if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))return fail(ArmSmmu4KIoError);"
    )
    if submit_m50 in vm_text:
        vm_edits[submit_m50] = (
            "        if (!(m.work & WorkSubmit)) continue;\n"
            "        m.last_cleaned_cpu_tag = 0; m.cleaned_lo_page = 0; m.cleaned_hi_page = 0;\n"
            "        " + submit
        )
    else:
        vm_edits[submit_old] = "        if (!(m.work & WorkSubmit)) continue;\n        " + submit
    scoped_old = "        ++visited;\n        if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))return fail(ArmSmmu4KIoError);"
    if scoped_old in vm_text:
        vm_edits[scoped_old] = "        ++visited;\n        " + submit
    # The common stall decoder has no DRAM callback on this board. Limit
    # diagnostic reads to an existing wired, owned system BO in this VM.
    # Never use a physical alias of an imported client IOSurface.
    if "static bool dramWord(" in vm_text:
        vm_edits["    if(!native_adreno_dram_read32)return false;"] = """    if (!native_adreno_dram_read32) {
        if (!memory.system() || memory.imported() || !value || (offset & 3) ||
            offset>=memory.bytes() || memory.bytes()-offset<4) return false;
        uint64_t pa=0;
        size_t run=0;
        if (!physicalAt(memory,offset,&pa,&run) || run<4 || !kernelDram(pa)) return false;
        const uintptr_t alias=phystokv(pa);
        if (!alias || (alias&3)) return false;
        *value=*reinterpret_cast<const volatile uint32_t *>(alias);
        return true;
    }"""
        page_header += 'extern "C" uintptr_t phystokv(uint64_t);\n'
    vm = compile_view(vm_src, vm_edits, page_header)
    return [smmu_memory, context, adreno / "NativeAdrenoSmmuContext.cpp", vm]
