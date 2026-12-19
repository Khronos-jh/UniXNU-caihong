"""Select OPD2404 GPU context and native CPU backing for existing client VMs."""


def native_vm_sources(adreno, compile_view):
    page_header = '#include "PadA750NativePage.h"\n'
    smmu_memory = adreno / "NativeAdrenoSmmuMemory.cpp"
    context = compile_view(adreno / "NativeAdrenoGpuContext.cpp", {
        "#include \"AdrenoPM4.h\"":
            '#include "AdrenoPM4.h"\n\n'
            "// Slots 0..4: kernel SQE/ring/memptrs/pwrup/scratch. Upstream PR #39 maps its own\n"
            "// 64 KiB read-only zero_page_ at VA 0x0..0xFFFF (null-CBV soft-fault parity).\n"
            "static constexpr unsigned kPadGpuKernelBufferCount = 5;",
        "static const uint64_t kIovas[GpuBufferCount]={GpuSqeIova,GpuRingIova,GpuMemptrsIova,GpuPwrupIova,GpuScratchIova,\n"
        "    GpuPreemptRecordIova,GpuPreemptRecord1Iova,GpuPreemptSmmuIova,GpuPreemptSmmu1Iova,GpuRing1Iova,GpuMemptrs1Iova};":
            "static const uint64_t kIovas[kPadGpuKernelBufferCount] =\n"
            "    {GpuSqeIova, GpuRingIova, GpuMemptrsIova, GpuPwrupIova, GpuScratchIova};",
        "static const size_t kBytes[GpuBufferCount]={GpuSqeBytes,GpuRingBytes,GpuPageBytes,GpuPageBytes,GpuPageBytes,\n"
        "    GpuPreemptRecordBytes,GpuPreemptRecordBytes,GpuPageBytes,GpuPageBytes,GpuRingBytes,GpuPageBytes};":
            "static const size_t kBytes[kPadGpuKernelBufferCount] =\n"
            "    {0x15000, GpuRingBytes, GpuPageBytes, GpuPageBytes, GpuPageBytes};",
        "input_bits_=NativeAdrenoSmmuInputBits(report->id2);":
            "input_bits_ = NativeAdrenoSmmuInputBits(report->id2);\n"
            "        if (input_bits_ > 39) input_bits_ = 39;",
        "unsigned i=0;!status && i<GpuBufferCount;++i":
            ("unsigned i = 0; !status && i < kPadGpuKernelBufferCount; ++i", 3),
        "if(!status)status=buffers_[i].declareSynchronized();":
            "if (!status) status = buffers_[i].declareSynchronized();\n"
            "        if (!status && i > 0 && i < 5) status = buffers_[i].makeWriteCombined();",
        "status=vm_.map(&buffers_[i],0,kIovas[i],i?3u:5u,0,2,&handles_[i]);":
            "status = vm_.map(&buffers_[i], 0, kIovas[i], i == 0 ? 5u : 3u, 0, 2, &handles_[i]);",
        "status=p->vm_.map(&buffers_[i],0,kIovas[i],i?3u:5u,0,2,&p->handles_[i]);":
            "status = p->vm_.map(&buffers_[i], 0, kIovas[i], i == 0 ? 5u : 3u, 0, 2, &p->handles_[i]);",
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
        "coherentMapping(m.writeback)": ("coherentMapping(m.memory, m.writeback, m.shareability, m.permissions)", vm_text.count("coherentMapping(m.writeback)")),
        acquire_orig: (acquire, acquire_count),
        'extern "C" {volatile uint32_t native_adreno_smmu_observe_diag[12];}':
            'extern "C" volatile uint32_t opd2404_smmu_observe_diag[15];\n'
            '#define native_adreno_smmu_observe_diag opd2404_smmu_observe_diag',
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
