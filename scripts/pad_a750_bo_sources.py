"""Compose the shared Adreno BO implementation for OPD2404 CPU page ownership."""


def native_bo_sources(adreno, compile_view):
    header = '#include "PadA750NativePage.h"\n'
    cpu = compile_view(adreno / "NativeAdrenoCpu.cpp", {
        "IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)":
            '#include "PadA750CacheRanges.inc"\n'
            "IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)",
    }, header)

    memory_source = (adreno / "NativeAdrenoMemory.cpp").read_text()
    cache_start = memory_source.index("IOReturn NativeAdrenoMemory::maintainImported(")
    cache_end = memory_source.index("\n}", cache_start) + len("\n}")
    memory = compile_view(adreno / "NativeAdrenoMemory.cpp", {
        '#include "NativeAdrenoMemory.h"':
            '#include "NativeAdrenoMemory.h"\n'
            'IOReturn padMaintainGpuRanges(const NativeAdrenoPhysicalSpan *, size_t, size_t, size_t, NativeAdrenoCacheOperation, bool);',
        memory_source[cache_start:cache_end]:
            "IOReturn NativeAdrenoMemory::maintainImported(size_t offset, size_t bytes, NativeAdrenoCacheOperation op)\n"
            "{\n    return padMaintainGpuRanges(spans_, span_count_, offset, bytes, op, false);\n}",
        "if(imported_) {NativeAdrenoNotePhase(phase,bytes);return maintainImported(offset,bytes,writes?NativeAdrenoCleanInvalidate:NativeAdrenoClean);}":
            """if (imported_) {
        NativeAdrenoNotePhase(phase, bytes);
        return padMaintainGpuRanges(spans_, span_count_, offset, bytes,
            writes ? NativeAdrenoCleanInvalidate : NativeAdrenoClean, !writes && phase == NativeAdrenoPhaseSubmit);
    }""",
    }, header)
    slab_pool = compile_view(adreno / "NativeAdrenoPool.cpp", {
        (adreno / "NativeAdrenoPool.cpp").read_text(): '#include "PadA750SlabPool.inc"\n',
    })
    return [cpu, memory, slab_pool]
