; SPDX-License-Identifier: BSD-2-Clause-Patent
; A deterministic compute imageblock. Each lane writes a different sample,
; waits for its group and lets the first lane copy a full and a partial slice.
target triple = "air64_v29-apple-macosx27.3.0"
%block = type { ptr addrspace(4) }
define void @pad_slices(%block %block_arg, ptr addrspace(1) %a, ptr addrspace(1) %b,
                        <2 x i16> %tid, <2 x i16> %gid, i16 %lane) {
  %p = call ptr addrspace(4) @air.imageblock_data(<2 x i16> %tid, i32 0, i16 0)
  %x = extractelement <2 x i16> %gid, i32 0
  %y = extractelement <2 x i16> %gid, i32 1
  %row = shl i16 %y, 5
  %n = add i16 %row, %x
  %value = uitofp i16 %n to half
  store half %value, ptr addrspace(4) %p, align 4
  %q = getelementptr i8, ptr addrspace(4) %p, i32 4
  %xy = uitofp <2 x i16> %gid to <2 x half>
  store <2 x half> %xy, ptr addrspace(4) %q, align 4
  call void @air.wg.barrier(i32 8, i32 5, i32 1)
  %lead = icmp eq i16 %lane, 0
  br i1 %lead, label %copy, label %end
copy:
  %src = call ptr addrspace(4) @air.imageblock_data(<2 x i16> zeroinitializer, i32 0, i16 0)
  call void @air.write_imageblock_slice_to_texture_2d.i16.f16(ptr addrspace(1) %a, ptr addrspace(4) %src, i1 false, <2 x i16> zeroinitializer, <2 x i16> undef, <2 x i16> %gid, i16 0, i1 false, i32 2)
  %uv = getelementptr i8, ptr addrspace(4) %src, i32 4
  %w = call i16 @air.get_imageblock_width()
  %h = call i16 @air.get_imageblock_height()
  %s0 = insertelement <2 x i16> undef, i16 %w, i32 0
  %s1 = insertelement <2 x i16> %s0, i16 %h, i32 1
  %extent = lshr <2 x i16> %s1, <i16 1, i16 1>
  %dst = lshr <2 x i16> %gid, <i16 1, i16 1>
  call void @air.write_imageblock_slice_to_texture_2d.i16.v2f16(ptr addrspace(1) %b, ptr addrspace(4) %uv, i1 true, <2 x i16> zeroinitializer, <2 x i16> %extent, <2 x i16> %dst, i16 0, i1 false, i32 2)
  br label %end
end:
  ret void
}
declare ptr addrspace(4) @air.imageblock_data(<2 x i16>,i32,i16)
declare i16 @air.get_imageblock_width()
declare i16 @air.get_imageblock_height()
declare void @air.wg.barrier(i32,i32,i32)
declare void @air.write_imageblock_slice_to_texture_2d.i16.f16(ptr addrspace(1),ptr addrspace(4),i1,<2 x i16>,<2 x i16>,<2 x i16>,i16,i1,i32)
declare void @air.write_imageblock_slice_to_texture_2d.i16.v2f16(ptr addrspace(1),ptr addrspace(4),i1,<2 x i16>,<2 x i16>,<2 x i16>,i16,i1,i32)
!air.kernel = !{!0}
!0 = !{ptr @pad_slices, !1, !2}
!1 = !{}
!2 = !{!3,!4,!5,!6,!7,!8}
!3 = !{i32 0, !"air.imageblock", !"explicit", !"air.imageblock_data_size", i32 8, !"air.struct_type_info", !9, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"imageblock<Sample, layout_explicit>", !"air.arg_name", !"samples"}
!4 = !{i32 1, !"air.texture", !"air.location_index", i32 0, i32 1, !"air.write", !"air.arg_type_name", !"texture2d<half, write>", !"air.arg_name", !"full"}
!5 = !{i32 2, !"air.texture", !"air.location_index", i32 1, i32 1, !"air.write", !"air.arg_type_name", !"texture2d<half, write>", !"air.arg_name", !"partial"}
!6 = !{i32 3, !"air.thread_position_in_threadgroup", !"air.arg_type_name", !"ushort2", !"air.arg_name", !"tid"}
!7 = !{i32 4, !"air.thread_position_in_grid", !"air.arg_type_name", !"ushort2", !"air.arg_name", !"gid"}
!8 = !{i32 5, !"air.thread_index_in_threadgroup", !"air.arg_type_name", !"ushort", !"air.arg_name", !"lane"}
!9 = !{i32 0, i32 2, i32 0, !"half", !"value", i32 4, i32 4, i32 0, !"half2", !"xy"}
