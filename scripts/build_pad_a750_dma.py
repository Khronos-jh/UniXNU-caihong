#!/usr/bin/env python3
"""Build the shared GMU DMA context objects selected by the OPD2404 profile."""
import json
import os
from pathlib import Path
import subprocess
import sys

from kernel_target import TRIPLE, check_object


tree = Path(__file__).resolve().parents[1]
kernel = tree / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837"
recipes = {
    ".c": kernel / "bsd/DEVELOPMENT/bsd_init.o.json",
    ".cpp": kernel / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json",
}
recipes = {suffix: json.loads(path.read_text().strip().rstrip(",")) for suffix, path in recipes.items()}
device = Path(os.environ["UNIXNU_DEVICE"])
sys.path.insert(0, str(device / "scripts"))
from pad_a750_bo_sources import native_bo_sources
from pad_a750_vm_sources import native_vm_sources

upstream = device / "sources/UniXNU"
smmu = upstream / "kits/ArmSmmu4K"
out = tree / "build/opd2404-a750-dma"
out.mkdir(parents=True, exist_ok=True)
sources = [smmu / f"{name}.c" for name in (
    "ArmSmmu4K", "ArmSmmu4KContext", "ArmSmmu4KMmio", "ArmSmmu4KStreams",
)]
includes = [smmu, tree / ".cache/xnu-work/osfmk"]
assets = {}


def compile_source_view(source, replacements, prefix=""):
    contents = source.read_text()
    for old, replacement in replacements.items():
        new, expected = replacement if isinstance(replacement, tuple) else (replacement, 1)
        if contents.count(old) != expected:
            raise SystemExit(f"Review the updated board inputs in {source.name} at {old}")
        contents = contents.replace(old, new)
    path = out / source.name
    path.write_text(prefix + contents)
    return path


sources.append(compile_source_view(smmu / "ArmSmmu4KProgram.c", {
    """    if(read_image(io,gr1,(size_t)r->context_offset,bank,&r->readback))return ArmSmmu4KIoError;
    r->readback_valid=1;r->enabled=r->readback.sctlr&1;
    status=ArmSmmu4KValidateContextReadback(&actual,&r->readback);
    if(status!=ArmSmmu4KSuccess)return status;""":
        """    if(read_image(io,gr1,(size_t)r->context_offset,bank,&r->readback))return ArmSmmu4KIoError;
    r->readback_valid=1;r->enabled=r->readback.sctlr&1;
    status=ArmSmmu4KValidateContextReadback(&actual,&r->readback);
    if(status==ArmSmmu4KStateMismatch && actual.ttbr0_switched) {
        const uint32_t first_tcr=r->readback.tcr;
        const uint32_t first_sctlr=r->readback.sctlr;
        for(unsigned retry=0;retry<32;++retry) {
            if(io->barrier(io->cookie) || read_image(io,gr1,(size_t)r->context_offset,bank,&r->readback))
                return ArmSmmu4KIoError;
            r->enabled=r->readback.sctlr&1;
            status=ArmSmmu4KValidateContextReadback(&actual,&r->readback);
            if(status!=ArmSmmu4KStateMismatch)break;
        }
        if(status==ArmSmmu4KSuccess) {
            __atomic_add_fetch(&opd2404_smmu_observe_diag[12], 1u, __ATOMIC_RELAXED);
            opd2404_smmu_observe_diag[13]=first_tcr;
            opd2404_smmu_observe_diag[14]=first_sctlr;
        }
    }
    if(status!=ArmSmmu4KSuccess)return status;""",
}, "#include <stdint.h>\nvolatile uint32_t opd2404_smmu_observe_diag[15];\n"))


if os.environ.get("UNIXNU_PAD_A750_GMU_FIRMWARE") == "1":
    subprocess.run([sys.executable, device / "scripts/prepare_pad_a750_gmu.py", "--output", out], check=True)
    platform = device / "sources/UniXNU-sm8550-common/kits/Sm8550Platform"
    sheng = device / "sources/UniXNU-sheng/package"
    firmware_kit = upstream / "kits/AdrenoFirmware"
    pm4 = upstream / "kits/AdrenoPM4"
    adreno = Path(os.environ.get("UNIXNU_PAD_ADRENO_SOURCE", upstream / "drivers/Adreno740"))
    includes += [out, platform, firmware_kit, pm4, sheng, adreno, device / "package"]
    compile_source_view(adreno / "NativeAdrenoMemory.h", {
        "IOBufferMemoryDescriptor *descriptor() const {return descriptor_;}":
            "IOBufferMemoryDescriptor *descriptor() const {return descriptor_;}\n"
            "    IOMemoryDescriptor *importedDescriptor() const {return imported_;}",
    })
    smmu_live = compile_source_view(smmu / "ArmSmmu4KLive.c", {
        """static uint64_t descriptor(const ArmSmmu4KRange *r,uint64_t iova)
{
    uint64_t attrs=(1u<<11)|(1u<<10)|3u|((uint64_t)r->shareability<<8);
    if(!(r->permissions&ArmSmmu4KExecute))attrs|=UINT64_C(3)<<53;
    if(!(r->permissions&ArmSmmu4KPrivileged))attrs|=1u<<6;
    if(!(r->permissions&ArmSmmu4KWrite))attrs|=1u<<7;
    if(r->writeback)attrs|=1u<<2;
    return (r->physical+(iova-r->iova))|attrs;
}""":
            """volatile uint32_t pad_smmu_large_stats[4]; /* [0]=l2_map, [1]=l2_unmap, [2]=l3_contig64k, [3]=l2_fallback_l3 */
static int can_l2_block(const ArmSmmu4KRange *r,uint64_t va)
{
    if((va&UINT64_C(0x1fffff))!=0)return 0;
    const uint64_t off=va-r->iova;
    if(r->bytes-off<UINT64_C(0x200000))return 0;
    return ((r->physical+off)&UINT64_C(0x1fffff))==0;
}
static uint64_t block_descriptor(const ArmSmmu4KRange *r,uint64_t iova)
{
    uint64_t attrs=(1u<<11)|(1u<<10)|1u|((uint64_t)r->shareability<<8);
    if(!(r->permissions&ArmSmmu4KExecute))attrs|=UINT64_C(3)<<53;
    if(!(r->permissions&ArmSmmu4KPrivileged))attrs|=1u<<6;
    if(!(r->permissions&ArmSmmu4KWrite))attrs|=1u<<7;
    if(r->writeback)attrs|=1u<<2;
    return (r->physical+(iova-r->iova))|attrs;
}
static uint64_t descriptor(const ArmSmmu4KRange *r,uint64_t iova)
{
    uint64_t attrs=(1u<<11)|(1u<<10)|3u|((uint64_t)r->shareability<<8);
    if(!(r->permissions&ArmSmmu4KExecute))attrs|=UINT64_C(3)<<53;
    if(!(r->permissions&ArmSmmu4KPrivileged))attrs|=1u<<6;
    if(!(r->permissions&ArmSmmu4KWrite))attrs|=1u<<7;
    if(r->writeback)attrs|=1u<<2;
    const uint64_t pa=r->physical+(iova-r->iova);
    const uint64_t va_blk=iova&~UINT64_C(0xffff);
    if(va_blk>=r->iova && (va_blk-r->iova)+UINT64_C(0x10000)<=r->bytes &&
        ((iova^pa)&UINT64_C(0xffff))==0)
        attrs|=UINT64_C(1)<<52; /* ARMv8 LPAE 4K L3 Contiguous (64 KiB) */
    return pa|attrs;
}""",
        """    if(level==3) {
        uint64_t first=a->upper_region ? prefix|~(limit-1) : prefix;
        range_cursor=first_not_behind(ranges,count,first);change_cursor=first_not_behind(changes,changed,first);
    }""":
            """    if(level==2 || level==3) {
        uint64_t first=a->upper_region ? prefix|~(limit-1) : prefix;
        range_cursor=first_not_behind(ranges,count,first);change_cursor=first_not_behind(changes,changed,first);
    }""",
        """            uint64_t physical=value&PA_MASK;
            if(value!=(physical|3u) || physical>=physical_limit || physical==shape->root_physical)return ArmSmmu4KStateMismatch;""":
            """            if(level==2 && (value&3u)==1u) {
                const ArmSmmu4KRange *c=scan(changes,changed,&change_cursor,va);
                uint64_t want=0;
                if(c) {
                    if(!map || !can_l2_block(c,va))return ArmSmmu4KStateMismatch;
                    want=block_descriptor(c,va);
                } else {
                    const ArmSmmu4KRange *r0=scan(ranges,count,&range_cursor,va);
                    if(!r0 || !can_l2_block(r0,va))return ArmSmmu4KStateMismatch;
                    want=block_descriptor(r0,va);
                }
                if(value!=want)return ArmSmmu4KStateMismatch;
                continue;
            }
            uint64_t physical=value&PA_MASK;
            if(value!=(physical|3u) || physical>=physical_limit || physical==shape->root_physical)return ArmSmmu4KStateMismatch;""",
        """static ArmSmmu4KStatus leaf_entry(const ArmSmmu4KLiveArena *a,ArmSmmu4KLiveState *state,const ArmSmmu4KLiveVisibility *visibility,""":
            """static ArmSmmu4KStatus l2_entry(const ArmSmmu4KLiveArena *a,ArmSmmu4KLiveState *state,const ArmSmmu4KLiveVisibility *visibility,
    uint64_t va,int create,volatile uint64_t **entry,volatile uint64_t **l2table,ArmSmmu4KLiveResult *r)
{
    const ArmSmmu4KResult *shape=&state->tables;
    uint64_t physical_limit=UINT64_C(1)<<a->config.output_bits;
    *entry=*l2table=0;
    if(shape->start_level>2)return ArmSmmu4KStateMismatch;
    volatile uint64_t *table=a->pages->find(a->pages->cookie,shape->root_physical);
    if(!table)return ArmSmmu4KStateMismatch;
    for(unsigned level=shape->start_level;level<2;++level) {
        unsigned shift=39-9*level,width=level==shape->start_level?a->config.input_bits-shift:9;
        size_t slot=(size_t)((va>>shift)&((UINT64_C(1)<<width)-1));
        uint64_t value=table[slot];++r->descriptor_reads;
        if(!value) {
            if(!create)return ArmSmmu4KSuccess;
            uint64_t physical=0;volatile uint64_t *page=0;
            if(a->pages->allocate(a->pages->cookie,&physical,&page))return ArmSmmu4KCapacity;
            if(!page || (physical&4095) || physical>=physical_limit || a->pages->find(a->pages->cookie,physical)!=page)
                return ArmSmmu4KStateMismatch;
            ++state->tables.table_pages;
            for(size_t i=0;i<512;++i) {++r->descriptor_reads;if(page[i])return ArmSmmu4KStateMismatch;}
            if(visibility->publish_table_page(visibility->cookie,page,4096))return ArmSmmu4KIoError;
            ++r->published_pages;
            value=physical|3u;table[slot]=value;++r->descriptor_writes;
            if(visibility->publish_table_page(visibility->cookie,table,4096))return ArmSmmu4KIoError;
            ++r->published_pages;
        }
        uint64_t physical=value&PA_MASK;
        if(value!=(physical|3u))return ArmSmmu4KStateMismatch;
        table=a->pages->find(a->pages->cookie,physical);
        if(!table)return ArmSmmu4KStateMismatch;
    }
    *l2table=table;*entry=&table[(va>>21)&511];
    return ArmSmmu4KSuccess;
}
static ArmSmmu4KStatus leaf_entry(const ArmSmmu4KLiveArena *a,ArmSmmu4KLiveState *state,const ArmSmmu4KLiveVisibility *visibility,""",
        """static ArmSmmu4KStatus verify_changed(const ArmSmmu4KLiveArena *a,ArmSmmu4KLiveState *state,const ArmSmmu4KLiveVisibility *visibility,
    const ArmSmmu4KRange *changes,size_t changed,unsigned map,unsigned after,ArmSmmu4KLiveResult *r)
{
    struct leaf_cache cache={0,0};
    for(size_t i=0;i<changed;++i)for(uint64_t offset=0;offset<changes[i].bytes;offset+=PAGE) {
        const uint64_t va=changes[i].iova+offset;volatile uint64_t *entry,*leaf;
        ArmSmmu4KStatus status=leaf_entry_cached(a,state,visibility,va,&cache,&entry,&leaf,r);if(status!=ArmSmmu4KSuccess)return status;
        const uint64_t want=(map==after)?descriptor(&changes[i],va):0;
        ++r->descriptor_reads;
        if((entry?*entry:0)!=want)return ArmSmmu4KStateMismatch;
    }
    return ArmSmmu4KSuccess;
}""":
            """static ArmSmmu4KStatus verify_changed(const ArmSmmu4KLiveArena *a,ArmSmmu4KLiveState *state,const ArmSmmu4KLiveVisibility *visibility,
    const ArmSmmu4KRange *changes,size_t changed,unsigned map,unsigned after,ArmSmmu4KLiveResult *r)
{
    struct leaf_cache cache={0,0};
    for(size_t i=0;i<changed;++i)for(uint64_t offset=0;offset<changes[i].bytes;) {
        const uint64_t va=changes[i].iova+offset;
        if(can_l2_block(&changes[i],va)) {
            volatile uint64_t *l2e=0,*l2t=0;
            ArmSmmu4KStatus st=l2_entry(a,state,visibility,va,0,&l2e,&l2t,r);
            if(st!=ArmSmmu4KSuccess)return st;
            const uint64_t l2v=l2e?*l2e:0;
            ++r->descriptor_reads;
            if((map==after)) {
                if(l2e && (l2v&3u)==1u) {
                    if(l2v!=block_descriptor(&changes[i],va))return ArmSmmu4KStateMismatch;
                    offset+=UINT64_C(0x200000);continue;
                }
            } else {
                if(!l2e || l2v==0) {
                    offset+=UINT64_C(0x200000);continue;
                }
            }
        }
        volatile uint64_t *entry,*leaf;
        ArmSmmu4KStatus status=leaf_entry_cached(a,state,visibility,va,&cache,&entry,&leaf,r);if(status!=ArmSmmu4KSuccess)return status;
        const uint64_t want=(map==after)?descriptor(&changes[i],va):0;
        ++r->descriptor_reads;
        if((entry?*entry:0)!=want)return ArmSmmu4KStateMismatch;
        offset+=PAGE;
    }
    return ArmSmmu4KSuccess;
}""",
        """    if(map) {
        for(size_t i=0;i<change_count;++i)for(uint64_t offset=0;offset<changes[i].bytes;offset+=PAGE) {
            volatile uint64_t *entry,*leaf;
            status=leaf_entry(a,state,visibility,changes[i].iova+offset,1,&entry,&leaf,r);
            if(status==ArmSmmu4KCapacity)return status;
            if(status!=ArmSmmu4KSuccess)goto poisoned;
            /* Each leaf table holds 512 pages: skip to the next one. */
            const uint64_t next=((changes[i].iova+offset)|(UINT64_C(512)*PAGE-1))+1-changes[i].iova;
            if(next>offset+PAGE)offset=next-PAGE;
        }
    }
    /* All validation precedes the first leaf store. Caller keeps every master
     * quiesced and retains both old/new object references through this call. */
    struct leaf_cache stores={0,0},publishes={0,0};
    for(size_t i=0;i<change_count;++i)for(uint64_t offset=0;offset<changes[i].bytes;offset+=PAGE) {
        uint64_t va=changes[i].iova+offset;volatile uint64_t *entry,*leaf;
        status=leaf_entry_cached(a,state,visibility,va,&stores,&entry,&leaf,r);if(status!=ArmSmmu4KSuccess)goto poisoned;
        if(!entry) {status=ArmSmmu4KStateMismatch;goto poisoned;}
        *entry=map?descriptor(&changes[i],va):0;++r->descriptor_writes;
    }
    /* Sorted changes reach leaf tables in order, so each changed table is published once. */
    const volatile uint64_t *last_leaf=0;
    for(size_t i=0;i<change_count;++i)for(uint64_t offset=0;offset<changes[i].bytes;offset+=PAGE) {
        volatile uint64_t *entry,*leaf;
        status=leaf_entry_cached(a,state,visibility,changes[i].iova+offset,&publishes,&entry,&leaf,r);if(status!=ArmSmmu4KSuccess)goto poisoned;
        if(!leaf) {status=ArmSmmu4KStateMismatch;goto poisoned;}
        if(leaf!=last_leaf) {
            if(visibility->publish_table_page(visibility->cookie,leaf,4096)) {status=ArmSmmu4KIoError;goto poisoned;}
            ++r->published_pages;last_leaf=leaf;
        }
    }
    /* A map of leaves that were invalid needs no TLB invalidation: the TLBs hold no translation of an invalid descriptor (as Linux's
     * io-pgtable maps without one). The unmap invalidates the ASID before it reports the translation removed. */
    if(observed) {
        status=ArmSmmu4KSynchronizeOwnedContext(io,bank,context,budget,&r->synchronization);
        if(status!=ArmSmmu4KSuccess)goto poisoned;
    } else if(!map) {
        /* Up to ArmSmmu4KTlbPageLimit pages are dropped one by one and the rest of the ASID's translations stay cached; a bigger
         * unmap invalidates the ASID (i568: 3622 unmaps each emptied the GPU's TLB). */
        status=changed<=ArmSmmu4KTlbPageLimit?
            ArmSmmu4KSyncContextTlbPages(io,state->context_offset,context->asid,changes,change_count,budget,&r->synchronization):
            ArmSmmu4KSyncContextTlb(io,state->context_offset,context->asid,0,budget,&r->synchronization);
        if(status!=ArmSmmu4KSuccess)goto poisoned;
    }""":
            """    if(map) {
        for(size_t i=0;i<change_count;++i)for(uint64_t offset=0;offset<changes[i].bytes;offset+=PAGE) {
            const uint64_t va=changes[i].iova+offset;
            if(can_l2_block(&changes[i],va)) {
                volatile uint64_t *l2e=0,*l2t=0;
                status=l2_entry(a,state,visibility,va,1,&l2e,&l2t,r);
                if(status==ArmSmmu4KCapacity)return status;
                if(status!=ArmSmmu4KSuccess)goto poisoned;
                if(!l2e || (*l2e!=0 && (*l2e&3u)!=3u)) {status=ArmSmmu4KStateMismatch;goto poisoned;}
                offset+=UINT64_C(0x200000)-PAGE;
                continue;
            }
            volatile uint64_t *entry,*leaf;
            status=leaf_entry(a,state,visibility,va,1,&entry,&leaf,r);
            if(status==ArmSmmu4KCapacity)return status;
            if(status!=ArmSmmu4KSuccess)goto poisoned;
            /* Each leaf table holds 512 pages: skip to the next one. */
            const uint64_t next=((va)|(UINT64_C(512)*PAGE-1))+1-changes[i].iova;
            if(next>offset+PAGE)offset=next-PAGE;
        }
    }
    /* All validation precedes the first leaf store. Caller keeps every master
     * quiesced and retains both old/new object references through this call. */
    struct leaf_cache stores={0,0};
    volatile uint64_t *last_l2=0,*last_leaf=0;
    int unmapped_l2=0;
    for(size_t i=0;i<change_count;++i)for(uint64_t offset=0;offset<changes[i].bytes;) {
        const uint64_t va=changes[i].iova+offset;
        if(can_l2_block(&changes[i],va)) {
            volatile uint64_t *l2e=0,*l2t=0;
            status=l2_entry(a,state,visibility,va,0,&l2e,&l2t,r);if(status!=ArmSmmu4KSuccess)goto poisoned;
            if(map && l2e && *l2e==0) {
                *l2e=block_descriptor(&changes[i],va);++r->descriptor_writes;
                __atomic_fetch_add(&pad_smmu_large_stats[0],1u,__ATOMIC_RELAXED);
                if(l2t!=last_l2) {
                    if(last_l2) {if(visibility->publish_table_page(visibility->cookie,last_l2,4096)) {status=ArmSmmu4KIoError;goto poisoned;} ++r->published_pages;}
                    last_l2=l2t;
                }
                offset+=UINT64_C(0x200000);continue;
            }
            if(!map && l2e && ((*l2e)&3u)==1u) {
                *l2e=0;++r->descriptor_writes;unmapped_l2=1;
                __atomic_fetch_add(&pad_smmu_large_stats[1],1u,__ATOMIC_RELAXED);
                if(l2t!=last_l2) {
                    if(last_l2) {if(visibility->publish_table_page(visibility->cookie,last_l2,4096)) {status=ArmSmmu4KIoError;goto poisoned;} ++r->published_pages;}
                    last_l2=l2t;
                }
                offset+=UINT64_C(0x200000);continue;
            }
            if(map)__atomic_fetch_add(&pad_smmu_large_stats[3],1u,__ATOMIC_RELAXED);
        }
        volatile uint64_t *entry,*leaf;
        status=leaf_entry_cached(a,state,visibility,va,&stores,&entry,&leaf,r);if(status!=ArmSmmu4KSuccess)goto poisoned;
        if(!entry || !leaf) {status=ArmSmmu4KStateMismatch;goto poisoned;}
        const uint64_t desc=map?descriptor(&changes[i],va):0;
        *entry=desc;++r->descriptor_writes;
        if(map && (desc&(UINT64_C(1)<<52)) && ((va&0xffffu)==0))
            __atomic_fetch_add(&pad_smmu_large_stats[2],1u,__ATOMIC_RELAXED);
        if(leaf!=last_leaf) {
            if(last_leaf) {if(visibility->publish_table_page(visibility->cookie,last_leaf,4096)) {status=ArmSmmu4KIoError;goto poisoned;} ++r->published_pages;}
            last_leaf=leaf;
        }
        offset+=PAGE;
    }
    if(last_l2) {
        if(visibility->publish_table_page(visibility->cookie,last_l2,4096)) {status=ArmSmmu4KIoError;goto poisoned;}
        ++r->published_pages;
    }
    if(last_leaf) {
        if(visibility->publish_table_page(visibility->cookie,last_leaf,4096)) {status=ArmSmmu4KIoError;goto poisoned;}
        ++r->published_pages;
    }
    /* A map of leaves that were invalid needs no TLB invalidation: the TLBs hold no translation of an invalid descriptor (as Linux's
     * io-pgtable maps without one). The unmap invalidates the ASID before it reports the translation removed. */
    if(observed) {
        status=ArmSmmu4KSynchronizeOwnedContext(io,bank,context,budget,&r->synchronization);
        if(status!=ArmSmmu4KSuccess)goto poisoned;
    } else if(!map) {
        /* Unmapping an L2 2 MiB block or >512 pages uses TLBIASID; smaller L3 unmaps use per-page TLBIVAL. */
        status=(!unmapped_l2 && changed<=ArmSmmu4KTlbPageLimit)?
            ArmSmmu4KSyncContextTlbPages(io,state->context_offset,context->asid,changes,change_count,budget,&r->synchronization):
            ArmSmmu4KSyncContextTlb(io,state->context_offset,context->asid,0,budget,&r->synchronization);
        if(status!=ArmSmmu4KSuccess)goto poisoned;
    }""",
    })
    sources += [smmu_live]
    board_loader = compile_source_view(platform / "ShengGmu.c", {
        "if(now-start>=10000)return ShengGmuTimeout;":
            "if(now-start>=SHENG_GMU_STARTUP_TIMEOUT_US)return ShengGmuTimeout;",
    })
    board_hfi = compile_source_view(firmware_kit / "AdrenoHfi.c", {
        # Gen7 HFI 2.6 GET_VALUE ACKs put the requested value in word 2 and
        # the command status in word 3. Startup commands use the shared ABI.
        "        if(packet[2]) {*error=packet[2];return poison(h,AdrenoHfiFirmwareError);}":
            """        if ((h->pending_header & 255u) == 12u) {
            if (count < 4 || ((header >> 16) & 3u) != 1u ||
                ((packet[1] ^ h->pending_header) & ~(1u << 19)))
                return poison(h, AdrenoHfiCorrupt);
            *error = packet[3];
            payload[0] = packet[2];
            *payload_words = 1;
            complete(); v[10] = (read + padded) & (WORDS - 1); publish();
            h->pending_header = 0;
            return *error ? AdrenoHfiFirmwareError : AdrenoHfiSuccess;
        }
        if(packet[2]) {*error=packet[2];return poison(h,AdrenoHfiFirmwareError);}""",
        "m[1]!=168": "m[1]!=PAD_HFI_TABLE_DWORDS",
        "h->iova+(q+1)*4096": "h->iova+PAD_HFI_RING_DWORD_OFFSET*4+q*4096",
        "v[2]!=(0xa00|q)": "v[2]!=PAD_HFI_QUEUE_TYPE(q)",
        "*data=m+(q+1)*WORDS": "*data=m+PAD_HFI_RING_DWORD_OFFSET+q*WORDS",
        "shared[1]=168": "shared[1]=PAD_HFI_TABLE_DWORDS",
        "v[1]=(uint32_t)iova+(q+1)*4096": "v[1]=(uint32_t)iova+PAD_HFI_RING_DWORD_OFFSET*4+q*4096",
        "v[2]=0xa00|q": "v[2]=PAD_HFI_QUEUE_TYPE(q)",
        "        v[6]=1;v[7]=1;v[8]=1;\n": "",
        "if(read==write) {v[8]=1;publish();return AdrenoHfiEmpty;}": "if(read==write)return AdrenoHfiEmpty;",
        "(packet[1]>>20)==(h->pending_header>>20)":
            "((header>>16)&15)==1 && (packet[1]&~(1u<<19))==(h->pending_header&~(1u<<19))",
    }, '#include "PadA750HfiSource.h"\n')
    sources += [board_loader, platform / "ShengGmuCommandDb.c", sheng / "ShengGmuVotes.c",
                board_hfi, pm4 / "AdrenoPM4.c"]
    sources += [adreno / f"{name}.cpp" for name in ("NativeAdrenoSha256", "NativeAdrenoCpInit",
                                                     "NativeAdrenoRing", "NativeAdrenoPreempt", "NativeAdrenoPwrup")]
    sources += native_bo_sources(adreno, compile_source_view)
    if os.environ.get("UNIXNU_PAD_A750_CLIENT_VM") == "1":
        sources += native_vm_sources(adreno, compile_source_view)
    if os.environ.get("UNIXNU_PAD_A750_GRAPHICS") == "1":
        publish = compile_source_view(adreno / "NativeAdrenoPublish.cpp", {
            "#include <IOKit/IOLib.h>":
                '#include <IOKit/IOLib.h>\n'
                'extern "C" uint64_t opd2404_display_gpu_wait_ticket() __attribute__((weak_import));\n'
                'extern "C" void opd2404_display_gpu_completed(uint64_t, uint32_t, uint32_t) __attribute__((weak_import));',
            "    IOLockUnlock(g.lock);\n}\nvoid fenceCall(":
                """    uint32_t issued = 0, retired = 0;
    const uint64_t ticket = opd2404_display_gpu_wait_ticket ? opd2404_display_gpu_wait_ticket() : 0;
    const bool notify = ticket && opd2404_display_gpu_completed && g.submit->fenceProgress(&issued, &retired, nullptr);
    IOLockUnlock(g.lock);
    if (notify) opd2404_display_gpu_completed(ticket, issued, retired);
}
void fenceCall(""",
            "enum : UInt32 {NativeAdrenoExportMethod=0x7100,NativeAdrenoExportMaxPiece=3968};":
                "enum : UInt32 {NativeAdrenoExportMethod = 0x7100};",
            'extern "C" int boot_log_export_put(uint32_t generation,uint32_t total,uint32_t offset,'
            'const void *data,uint32_t size) __attribute__((weak_import));\n': "",
            """        struct Piece {uint32_t generation,total,offset,bytes;};
        char caller[20]={};proc_selfname(caller,sizeof caller);
        Piece piece{};
        if(input && input_size>=sizeof(piece))memcpy(&piece,input,sizeof(piece));
        const bool valid=!output_size && input && input_size>=sizeof(piece) && piece.bytes && piece.bytes<=NativeAdrenoExportMaxPiece &&
            input_size==sizeof(piece)+piece.bytes && isRenderServer(caller,sizeof caller);
        const int stored=valid && boot_log_export_put?boot_log_export_put(piece.generation,piece.total,piece.offset,
            static_cast<const uint8_t *>(input)+sizeof(piece),piece.bytes):-1;
        if(stored) {native_adreno_export_stats[1]=native_adreno_export_stats[1]+1;return kIOReturnBadArgument;}
        native_adreno_export_stats[0]=native_adreno_export_stats[0]+1;
        native_adreno_export_stats[2]=piece.generation;native_adreno_export_stats[3]=piece.total;
        return kIOReturnSuccess;""":
                """        // OPD2404 uses its own bounded Boot trace with no cache export area.
        native_adreno_export_stats[1] = native_adreno_export_stats[1] + 1;
        return kIOReturnBadArgument;""",
            "    bool tracked_=false;   /* the kernel drops the grant's reference at the pager's close (NativeAdrenoPoolViewClosed), not free() */\npublic:\n    static NativeAdrenoPoolView *make(NativeAdrenoPoolGrant *grant);":
                "    bool tracked_=false;   /* the kernel drops the grant's reference at the pager's close (NativeAdrenoPoolViewClosed), not free() */\n"
                "    bool coherent_=false;\npublic:\n"
                "    bool coherent() const {return coherent_;}\n"
                "    static NativeAdrenoPoolView *make(NativeAdrenoPoolGrant *grant,bool coherent=false);",
            "NativeAdrenoPoolView *NativeAdrenoPoolView::make(NativeAdrenoPoolGrant *grant)":
                "NativeAdrenoPoolView *NativeAdrenoPoolView::make(NativeAdrenoPoolGrant *grant,bool coherent)",
            "(static_cast<IOOptionBits>(kIOWriteCombineCache)<<kIOMemoryBufferCacheShift)":
                "(static_cast<IOOptionBits>(coherent?kIODefaultCache:kIOWriteCombineCache)<<kIOMemoryBufferCacheShift)",
            "        view->grant_=grant;":
                "        view->grant_=grant;\n        view->coherent_=coherent;",
            "*options=kIOMapAnywhere|(OSDynamicCast(NativeAdrenoPoolView,v->descriptor)?kIOMapWriteCombineCache:kIOMapInhibitCache);":
                "NativeAdrenoPoolView *pv=OSDynamicCast(NativeAdrenoPoolView,v->descriptor);\n"
                "        *options=kIOMapAnywhere|(pv?(pv->coherent()?0:kIOMapWriteCombineCache):kIOMapInhibitCache);",
            "NativeAdrenoPoolView *descriptor=v && !v->descriptor?NativeAdrenoPoolView::make(backing->poolGrant()):nullptr;":
                "const bool poolCoherent=!backing->writeCombined();\n"
                "        NativeAdrenoPoolView *descriptor=v && !v->descriptor?NativeAdrenoPoolView::make(backing->poolGrant(),poolCoherent):nullptr;",
            "*options=kIOMapAnywhere|kIOMapWriteCombineCache;":
                "*options=kIOMapAnywhere|(poolCoherent?0:kIOMapWriteCombineCache);",
        })
        # The board consumer and the scheduler use the same lock and Job ABI.
        # Older, non-manifest backends retain their conservative global query.
        alias_stats = {}
        if "surfaceFenceProgress(" in publish.read_text():
            # Keep the exact upstream page index and its synchronization.
            # The three translation units include the same board headers.
            compile_source_view(adreno / "NativeAdrenoGlobalImportIndex.h", {
                "    bool degraded() const { return degraded_; }":
                    '    bool degraded() const { return degraded_; }\n#include "PadDpuImportCheck.inc"',
                "    void release() {": "    void release() {\n        padDpuProofs.invalidate();",
                "        if (!memory || !memory->imported()) return;":
                    ("        if (!memory || !memory->imported()) return;\n        padDpuProofs.invalidate();", 2),
            }, '#include "PadDpuSurface.h"\nextern pad_dpu::ProofCache padDpuProofs;\n')
            compile_source_view(adreno / "NativeAdrenoSubmit.h", {
                "    bool hasPartialImportedAlias() const {return global_imports_.hasPartialAlias();}":
                    """    bool hasPartialImportedAlias() const {return global_imports_.hasPartialAlias();}
    pad_dpu::PageProof padCheckScanout(const PadDpuSurface &key, const uint64_t *ptes) const {
        return global_imports_.padCheckScanout(key, ptes);
    }"""
            })
            compile_source_view(adreno / "NativeAdrenoUserClient.h", {
                "    IOReturn submitInner(const NativeAdrenoAbiSubmit *":
                    "    uint64_t padBlockedSurface_ = 0;\n"
                    "    IOReturn submitInner(const NativeAdrenoAbiSubmit *",
                "    IOReturn cpuMap(const NativeAdrenoAbiBoCpuMap *":
                    "    uint64_t padBlockedSurface() const { return padBlockedSurface_; }\n"
                    "    IOReturn cpuMap(const NativeAdrenoAbiBoCpuMap *",
            })
            compile_source_view(publish, {
                "        IOLockUnlock(g.lock);\n        /* msm's hangcheck_handler":
                    """        if (!checked && !hung && g.submit) {
            uint32_t submitted=0,retired=0,rings[2]={};
            if (g.submit->softwareFenceStatus(&submitted,&retired,rings))
                opd2404_gpu_progress.publish(submitted,retired);
        }
        IOLockUnlock(g.lock);
        /* msm's hangcheck_handler""",
                "static IOReturn runCore(AGXDeviceUserClient *connection,":
                    '#include "PadDpuProducer.inc"\nstatic IOReturn runCore(AGXDeviceUserClient *connection,',
                "        status=connection->live_?connection->core_->dispatch(method,input,input_size,output,output_size,&g.clock):kIOReturnNotReady;":
                    "        status=padDispatchProducer(connection->live_,connection->core_,method,input,input_size,output,output_size,lockWait);",
            }, '#include "PadA750Progress.h"\nextern "C" { PadA750Progress opd2404_gpu_progress{}; }\n')
            alias_stats = {
                '#include "NativeAdrenoUserClient.h"':
                    '#include "NativeAdrenoUserClient.h"\n'
                    'extern "C" uint64_t opd2404_scanout_writer(const NativeAdrenoMemory &,uint64_t,uint64_t);',
                "    NativeAdrenoSubmitManifest &snap=submit_manifest_snapshot_;":
                    ("    padBlockedSurface_=0;\n    NativeAdrenoSubmitManifest &snap=submit_manifest_snapshot_;", 2),
                "    snap.entries[snap.count++]={e->mapped,offset_pages,pages,acc,cpu_tag};":
                    """    if ((acc&2u) && !padBlockedSurface_ && e->memory.imported())
        padBlockedSurface_=opd2404_scanout_writer(e->memory,off_bytes,len_bytes);
    snap.entries[snap.count++]={e->mapped,offset_pages,pages,acc,cpu_tag};""",
                "    if(request->wait_fence) {":
                    "    if (manifest && padBlockedSurface_) return kIOReturnBusy;\n    if(request->wait_fence) {",
                "    tally_result=status;":
                    """    if (status==kIOReturnBusy && padBlockedSurface_ &&
        (method==NativeAdrenoMethodSubmitManifest || method==NativeAdrenoMethodSubmitManifestFlex))
        tally.method=UINT32_MAX; // retried within this call before queue submission
    tally_result=status;""",
                "    if(entry->memory.imported())submit_->trackImportedSurfaceMap(&entry->memory);":
                    """    if (entry->memory.imported()) {
        const auto before=submit_->partialImportedAliasPages();
        submit_->trackImportedSurfaceMap(&entry->memory);
        if (submit_->partialImportedAliasPages()>before) {
            auto *counters=opd2404_manifest_diag;
            __atomic_fetch_add(counters+8,1u,__ATOMIC_RELAXED);
            if (!stats_slot_) __atomic_fetch_add(counters+9,1u,__ATOMIC_RELAXED);
            if (entry->memory.bytes()<=4096) __atomic_fetch_add(counters+10,1u,__ATOMIC_RELAXED);
            __atomic_store_n(counters+11,uint32_t(entry->memory.bytes()),__ATOMIC_RELAXED);
            __atomic_store_n(counters+12,uint32_t(permissions),__ATOMIC_RELAXED);
        }
    }"""
            }
            publish.write_text(publish.read_text() + "\n" + (device / "package/PadDpuFence.inc").read_text())
        user_client = compile_source_view(adreno / "NativeAdrenoUserClient.cpp", {
            **alias_stats,
            "const bool coherent=(entry->memory.imported() && native_adreno_io_coherent && !(permissions&2u)) || (!entry->memory.imported() && ownedCoherent());":
                "const bool wantPrivateNonCoh = !entry->memory.imported() && ownedCoherent() &&\n"
                "        entry->memory.system() && !entry->memory.writeCombined() &&\n"
                "        entry->memory.poolGrant() != nullptr &&\n"
                "        request->writeback == 0u && request->shareability == 2u;\n"
                "    if (wantPrivateNonCoh && !padCleanInvalidatePrivatePoolBo(&entry->memory))\n"
                "        return kIOReturnIOError;\n"
                "    bool coherent = padGpuSnoopsReadImport(&entry->memory, permissions) ||\n"
                "        padGpuSnoopsRwHostImport(&entry->memory, permissions, request->writeback, request->shareability) ||\n"
                "        (!wantPrivateNonCoh && ownedCoherent() && entry->memory.system() && !entry->memory.writeCombined());\n"
                "    // If an imported RW buffer explicitly asked for WB inner-shareable coherence\n"
                "    // and could not be qualified (e.g. uncached/pool pages), reject so userspace\n"
                "    // falls back to explicit non-coherent maintenance without silent mismatch.\n"
                "    if (!coherent && entry->memory.imported() && (permissions & 2u) &&\n"
                "        request->writeback == 1u && request->shareability == 3u)\n"
                "        return kIOReturnBadArgument;",
            "    const IOReturn status=vm_->map(&entry->memory,0,request->iova,permissions,\n"
            "        coherent?1u:request->writeback,coherent?3u:request->shareability,&handle);":
                """    IOReturn status=vm_->map(&entry->memory,0,request->iova,permissions,
        coherent?1u:request->writeback,coherent?3u:request->shareability,&handle);
    // An existing alias may require the caller's original cache class.
    if (status == kIOReturnBadArgument && !handle && !vm_->poisoned() && coherent &&
        entry->memory.imported() && !entry->memory.readOnly() &&
        (request->writeback != 1 || request->shareability != 3)) {
        coherent = false;
        status = vm_->map(&entry->memory, 0, request->iova, permissions,
                          request->writeback, request->shareability, &handle);
    }""",
            "entry->mapped=handle;entry->iova=request->iova;entry->mapped_state=true;":
                """entry->mapped=handle;entry->iova=request->iova;entry->mapped_state=true;
    if (coherent && entry->memory.imported()) {
        __atomic_fetch_add(&opd2404_snooped_imports[0], 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&opd2404_snooped_imports[1], entry->memory.bytes(), __ATOMIC_RELAXED);
        if (!entry->memory.readOnly())
            __atomic_fetch_add(&opd2404_snooped_imports[2], entry->memory.bytes(), __ATOMIC_RELAXED);
    }""",
            "    if(request->bytes)memcpy(entry->metadata,request->text,request->bytes);\n"
            "    entry->metadata_bytes=request->bytes;\n"
            "    return kIOReturnSuccess;":
                """    if (entry->imported &&
        ((request->bytes==28u && memcmp(request->text,"UBWC",4)==0) ||
         (request->bytes==20u && memcmp(request->text,"UBW4",4)==0) ||
         (request->bytes==4u && memcmp(request->text,"DPUQ",4)==0)) &&
        (!opd2404_dpu_ubwc_ready || !opd2404_dpu_ubwc_ready())) return kIOReturnUnsupported;
    if (entry->imported && entry->memory.spanCount() &&
        request->bytes == 4u && memcmp(request->text, "DPUQ", 4) == 0) {
        return opd2404_is_dpu_scanout_surface(entry->memory.spans()[0].physical)
            ? kIOReturnSuccess : kIOReturnNotFound;
    }
    if (entry->imported && entry->memory.spanCount() &&
        request->bytes == 28u && memcmp(request->text, "UBWC", 4) == 0) {
        uint64_t compHandle = 0;
        uint32_t meta[4] = {};
        memcpy(&compHandle, request->text + 4, sizeof(compHandle));
        memcpy(meta, request->text + 12, sizeof(meta));
        Entry *comp = find(compHandle);
        if (!comp || comp==entry || comp->unreleasable || !comp->imported || comp->memory.readOnly() ||
            !comp->memory.importedDescriptor() || comp->memory.bytes() < meta[3] ||
            !comp->memory.spanCount() ||
            comp->memory.spans()[0].physical==entry->memory.spans()[0].physical) {
            return kIOReturnBadArgument;
        }
        // Publish the pairing first. A failed registration must preserve
        // the companion's original format and the anchor's metadata.
        if (!opd2404_note_ubwc_companion(entry->memory.spans()[0].physical,
                                         comp->memory.importedDescriptor(),
                                         meta[3], meta[0], meta[1], meta[2]))
            return kIOReturnNoResources;
        if (comp->metadata_bytes == 20u && memcmp(comp->metadata, "UBW4", 4) == 0 &&
            comp->memory.spanCount()) {
            opd2404_clear_ubwc_surface(comp->memory.spans()[0].physical);
        }
        memcpy(comp->metadata, "UBWC", 4);
        comp->metadata_bytes = 4u;
        return kIOReturnSuccess;
    }
    if (entry->imported && ((entry->metadata_bytes==20u && !memcmp(entry->metadata,"UBW4",4)) ||
                            (entry->metadata_bytes==4u && !memcmp(entry->metadata,"UBWC",4)))) {
        return entry->metadata_bytes==request->bytes && !memcmp(entry->metadata,request->text,request->bytes)
            ? kIOReturnSuccess : kIOReturnBusy;
    }
    if (request->bytes == 20u && memcmp(request->text, "UBW4", 4) == 0) {
        uint32_t meta[4] = {};
        memcpy(meta, request->text + 4, sizeof(meta));
        if (!entry->imported || entry->memory.readOnly() || !entry->memory.spanCount() ||
            meta[3]>entry->memory.bytes()) return kIOReturnBadArgument;
        if (!opd2404_note_ubwc_surface(entry->memory.spans()[0].physical,
                                     meta[3],meta[0],meta[1],meta[2])) return kIOReturnNoResources;
    }
    if (request->bytes) memcpy(entry->metadata, request->text, request->bytes);
    entry->metadata_bytes = request->bytes;
    return kIOReturnSuccess;""",
            "    const size_t bytes=entry->memory.bytes();\n"
            "    const IOReturn release=freed_pages_?entry->memory.releaseSystemInto(freed_pages_):entry->memory.release();":
                """    if (entry->imported && entry->metadata_bytes == 20u &&
        memcmp(entry->metadata, "UBW4", 4) == 0 && entry->memory.spanCount()) {
        opd2404_clear_ubwc_surface(entry->memory.spans()[0].physical);
    } else if (entry->imported && entry->metadata_bytes == 4u &&
        memcmp(entry->metadata, "UBWC", 4) == 0 && entry->memory.importedDescriptor()) {
        opd2404_clear_ubwc_by_companion(entry->memory.importedDescriptor());
    }
    const size_t bytes=entry->memory.bytes();
    const IOReturn release=freed_pages_?entry->memory.releaseSystemInto(freed_pages_):entry->memory.release();""",
        }, '#include "PadA750NativePage.h"\n#include "NativeAdrenoMemory.h"\n'
           'extern "C" bool opd2404_dpu_ubwc_ready(void) __attribute__((weak_import));\n'
           'extern "C" uint32_t opd2404_manifest_diag[14];\n')
        manifest_stats = {}
        if "surfaceFenceProgress(" in publish.read_text():
            manifest_stats = {
                "    native_adreno_stall_capture_status=uint32_t(captured);":
                    """    native_adreno_stall_capture_status=uint32_t(captured);
    if (!captured && !pending && opd2404_cp_stall_cursor)
        opd2404_cp_stall_cursor(next,words,NativeAdrenoRingStallWords);""",
                "    out->fence=hung;":
                    """    out->fence=hung;
    // Save identifiers, timing and queue state before the recovery hook
    // retires the failed job. Read no extra MMIO on the restart path.
    {
        auto *r=opd2404_stall_job;
        const auto now=clock && clock->now_us ? clock->now_us(clock->cookie) : 0;
        r[0]=hung; r[1]=stranded; r[2]=guilty ? uint32_t(guilty->owner) : 0;
        r[3]=guilty ? guilty->is_ws : 0;
        r[4]=guilty && guilty->submit_us && now>guilty->submit_us ? now-guilty->submit_us : 0;
        r[5]=guilty ? guilty->ring : 0; r[6]=guilty ? guilty->queue : 0;
        r[7]=guilty ? guilty->ib_bytes : 0; r[8]=guilty ? guilty->count : 0;
        r[9]=guilty ? guilty->write_count : 0; r[10]=guilty ? guilty->replays : 0;
        r[11]=guilty ? guilty->context : 0;
    }""",
                "    recordSurfaceWrites(job->writes,job->write_count,job->writes_complete);":
                    """    auto *d = opd2404_manifest_diag;
    __atomic_fetch_add(d,1u,__ATOMIC_RELAXED);
    if (!pending_manifest_.has_manifest) __atomic_fetch_add(d+1,1u,__ATOMIC_RELAXED);
    else if (!pending_manifest_.complete) {
        __atomic_fetch_add(d+2,1u,__ATOMIC_RELAXED);
        __atomic_fetch_or(d+3,pending_manifest_.reasons,__ATOMIC_RELAXED);
    } else if (!job->writes_complete) __atomic_fetch_add(d+4,1u,__ATOMIC_RELAXED);
    else {
        __atomic_fetch_add(d+5,1u,__ATOMIC_RELAXED);
        if (job->write_count > __atomic_load_n(d+6,__ATOMIC_RELAXED))
            __atomic_store_n(d+6,job->write_count,__ATOMIC_RELAXED);
    }
    if (hasPartialImportedAlias()) __atomic_fetch_add(d+7,1u,__ATOMIC_RELAXED);
    __atomic_store_n(d+13,uint32_t(partialImportedAliasPages()),__ATOMIC_RELAXED);
    if (opd2404_dpu_note_write) {
        if (!job->writes_complete) opd2404_dpu_note_write(0);
        for (uint8_t i=0; i<job->write_count; ++i)
            opd2404_dpu_note_write(job->writes[i].first_pa);
    }
    recordSurfaceWrites(job->writes,job->write_count,job->writes_complete);"""
            }
        submit = compile_source_view(adreno / "NativeAdrenoSubmit.cpp", {
            **manifest_stats,
            "    const uint32_t number=(value=base)+1;":
                "    const uint32_t number=(value=base)+1;\n"
                "    const uint64_t padIssuedAt = opd2404_job_start_tick();",
            "    job->context=target->context();":
                "    opd2404_job_issued(value, padIssuedAt);\n    job->context=target->context();",
            "        noteJobTime(job,stamped,start,end);":
                "        opd2404_job_retired(job.fence, stamped, start, end, job.replays);\n"
                "        noteJobTime(job,stamped,start,end);",
        }, '#include <stdint.h>\nextern "C" { uint32_t opd2404_manifest_diag[14]; }\n'
           'extern "C" { uint64_t opd2404_stall_job[12]; }\n'
           'extern "C" void opd2404_cp_stall_cursor(uint32_t,uint32_t *,unsigned) __attribute__((weak_import));\n'
           'extern "C" void opd2404_dpu_note_write(uint64_t) __attribute__((weak_import));\n'
           'extern "C" uint64_t opd2404_job_start_tick();\n'
           'extern "C" void opd2404_job_issued(uint32_t, uint64_t);\n'
           'extern "C" void opd2404_job_retired(uint32_t, uint32_t, uint64_t, uint64_t, uint32_t);\n')
        sources += [publish, user_client, submit, adreno / "NativeAdrenoTimer.cpp"]
        subprocess.run([sys.executable, device / "scripts/build_pad_a750_accelerator.py", tree], check=True)
    sources += [firmware_kit / f"{name}.c" for name in ("AdrenoFirmware", "AdrenoHfiStartup", "AdrenoHfiVotes")]
    inputs = json.loads((out / "a750-gmu-inputs.json").read_text())
    assets = {"pad_a750_gmu_image": device / inputs["firmware"]["path"],
              "pad_a750_sqe_image": device / inputs["sqe_firmware"]["path"],
              "pad_a750_zap_image": device / inputs["signed_zap"]["asset"]["path"]}
objects = []
for source in sources:
    record = recipes[source.suffix]
    dest = out / f"{source.stem}.o"
    arguments = iter(record["arguments"])
    command = []
    for argument in arguments:
        if argument == record["file"]:
            command.append(str(source))
        elif argument == "-o":
            next(arguments)
            command.extend(("-o", str(dest)))
        elif argument in ("-MF", "-MJ", "-MT", "-MQ"):
            next(arguments)
        elif argument not in ("-MD", "-MP"):
            command.append(argument)
    for include in includes:
        command.extend(("-I", str(include)))
    compiled = subprocess.run(command, cwd=record["directory"], capture_output=True, text=True)
    log = dest.with_suffix(".log")
    log.write_text(compiled.stdout + compiled.stderr)
    if compiled.returncode:
        raise SystemExit(f"{source.name} failed to compile. See {log}\n{compiled.stderr[-3000:]}")
    check_object(dest.read_bytes(), source.name)
    objects.append(dest)
if assets:
    assembly, dest = out / "PadA750GmuFirmware.S", out / "PadA750GmuFirmware.o"
    lines = [".section __DATA,__data"]
    for name, path in assets.items():
        lines.extend([".p2align 14", f".globl _{name}", f"_{name}:",
                      f".incbin {json.dumps(str(path))}", f"L{name}_end:", ".p2align 3",
                      f".globl _{name}_size", f"_{name}_size:", f".quad L{name}_end - _{name}"])
    assembly.write_text("\n".join([*lines, ""]))
    subprocess.run(["xcrun", "clang", "-target", TRIPLE, "-c", assembly, "-o", dest], check=True)
    objects.append(dest)
archive = out / "libPadA750Dma.a"
archive.unlink(missing_ok=True)
subprocess.run(["xcrun", "ar", "rcs", archive, *objects], check=True)
