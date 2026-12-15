# OPD2404 (`caihong`) GPU 与性能验收标准

本文档定义 OnePlus Pad Pro（`OPD2404` / `caihong`，SM8650 + Adreno 750，macOS 27.3 原生 16 KiB 页）上的 **GPU 与性能验收测试标准**。

> **触发规则**：**仅在用户明确下达验收测试指令时才执行本验收流程**，日常修改、编译或部署不得自动触发全套验收测试。
>
> **验收标准**：当用户明确指令进行验收测试时，凡涉及 `drivers/PadNativeMetal/`（`air-to-nir`、`pm4-a740`、`metal-plan`、`backend-xnu-adreno`、`native-metal-v2-ffi`、`NativeAdrenoMetalV2.mm`）、`package/PadA750*`、`package/PadDpu*` 或影响 GPU/内存/缓存/调度的 XNU 补丁，须在真机 macOS 上完整通过以下全部 6 项验收测试并留存截图与日志核验；不得仅凭编译通过、离线检查或单项通过宣称通过验收。

---

## 一、通用硬性门槛（所有测试全程必须满足）

1. **零 GPU 故障与零重置**：全程测试结束后 `sysctl hw.opd2404_gpu_fault_reset` 必须严格为 **`0`**。
2. **零 WindowServer 渲染失败**：`/usr/bin/log show` 中 `WindowServer` 不得出现 `Detected command buffer completion failure`、`nm_v2_wait_fence failed` 或 `tail batch shadow BO or direct range previously faulted`。
3. **零未预期的 AIR 编译失败与进程崩溃**：目标测试程序无崩溃、无挂死、无校验失败（`failed validation`）。
4. **视觉截图必须肉眼核验**：桌面渲染、Mission Control 动画、Cyberpunk 2077 游戏内画面、3DMark 渲染画面（SNL 与 WLE）与压测后桌面均须 `screencapture -x` 抓图并人工/视觉检查，严禁仅看退出码。
5. **PAC 与零 Vulkan 审计**：`build_pad_native_metal_r3.py` 必须通过 `Zero Vulkan / Zero m2v / Zero blr / Zero xpaci` 与 PAC 审计。

---

## 二、六大实机验收测试项与通过标准

### 1. 桌面渲染、动画与高负载后稳定性检查

- **覆盖场景**：
  1. 开机后干净桌面（壁纸、毛玻璃小组件、Liquid Glass Dock、菜单栏）
  2. 打开 `Finder`、`Safari` 窗口（侧边栏半透明材质、地址栏毛玻璃胶囊）
  3. 触发 `Mission Control` 缩放动画（多窗口缩略图、顶部桌面空间栏、模糊背景）
  4. **高负载后复检**：在跑完 3DMark、Cyberpunk 2077、Geekbench Metal 与 `llama-bench -ngl 99 -fa 1` 之后，再次截取桌面检查是否存在残留退化（历史上 5s fence 超时曾在此阶段永久污染壁纸与 Dock）。
- **参考命令**：
  ```bash
  setopt null_glob 2>/dev/null || true
  screencapture -x /tmp/verify_desktop_clean.png
  open -a Finder && sleep 1.5 && screencapture -x /tmp/verify_desktop_finder.png
  open -a Safari && sleep 2.5 && screencapture -x /tmp/verify_desktop_safari.png
  open -a "Mission Control" && sleep 1.0 && screencapture -x /tmp/verify_desktop_mc.png
  sleep 0.5 && open -a "Mission Control"
  /usr/bin/log show --last 20m --style compact --predicate \
    '(process == "WindowServer" OR eventMessage CONTAINS "tail batch" OR eventMessage CONTAINS "nm_v2_wait_fence") AND (eventMessage CONTAINS "fault" OR eventMessage CONTAINS "nmv2-err" OR eventMessage CONTAINS "command buffer completion" OR eventMessage CONTAINS "wait_fence")'
  sysctl hw.opd2404_gpu_fault_reset
  ```
- **通过标准**：
  - 壁纸、毛玻璃、窗口与动画缩略图全部清晰无花屏（无全白壁纸、无黑底 Dock、无绿紫块/条纹错位）。
  - 压测前后 `WindowServer` 零命令缓冲区报错，`hw.opd2404_gpu_fault_reset == 0`。

---

### 2. Cyberpunk 2077 内置 Benchmark（重度 3D Metal 渲染）

- **参考命令**：
  ```bash
  "/Users/unixnu/Games/Cyberpunk2077/Cyberpunk2077.app/Contents/MacOS/Cyberpunk2077" -benchmark >/tmp/verify_cp2077.log 2>&1 &
  CP_PID=$!
  # 运行期间在约 t=120s（酒吧室内）、t=140s（室外巷道）抓取画面截图
  # 结束后读取最新结果文件：
  # "/Users/unixnu/Library/Application Support/CD Projekt Red/Cyberpunk 2077/benchmarkResults/<latest>/summary.json"
  ```
- **基线数据（`1024×724`，FSR2 Quality 3，Custom / Low）**：
  - `v97`（修复前）：Average `14.10 FPS`（Min `9.54` / Max `24.55`，`1,089` 帧 / `77.21s`）
  - **`v99`（当前验收基线）**：**Average `14.51 FPS`**（Min **`9.44`** / Max **`26.86`**，**`1,135` 帧** / `78.22s`）
- **通过标准**：
  - 完整跑完并正常退出，生成新的 `summary.json`，零崩溃，`hw.opd2404_gpu_fault_reset == 0`。
  - 游戏内截图核验通过：酒吧霓虹灯/体积烟雾/人物/栏杆与室外阳光/涂鸦/水洼倒影均渲染正常，无破面、无黑块/绿紫花屏。
  - 性能无明显回退（同画质设定下 Average FPS 对比 `v244`/`v357` 温控基线目标 **≥ 35.0 FPS**、Min FPS **≥ 24.0 FPS**），退出后桌面渲染完好无损。

---

### 3. 3DMark（Steel Nomad Light 1440p & Wild Life Extreme 4K）

- **参考命令**（位于 `~/Library/Application Support/Steam/steamapps/common/3DMark Demo/dlc/`，配合全屏输入配置 `snl_in.json` / `wle_in.json`）：
  ```bash
  BASE="$HOME/Library/Application Support/Steam/steamapps/common/3DMark Demo"
  # Steel Nomad Light (2560x1440, 60s)
  cd "$BASE/dlc/steel-nomad-test"
  "$BASE/dlc/steel-nomad-test/macos/bin/3DMarkSteelNomad" \
    --in /private/var/tmp/v315/snl_in.json --out /private/var/tmp/vXXX_snl.json
  # Wild Life Extreme (3840x2160, 60s)
  cd "$BASE/dlc/wild-life-test"
  "$BASE/dlc/wild-life-test/macos/bin/3DMarkWildLifeExtreme" \
    --in /private/var/tmp/v315/wle_in.json --out /private/var/tmp/vXXX_wle.json
  ```
- **基线数据（OPD2404 AC 供电、同频上限 `903 MHz`、同 `95.0°C` 温控，Android 16 Vulkan vs macOS `v359`）**：
  - **Steel Nomad Light (`2560×1440`, 60s)**：Android 16 Vulkan **`12.4537 FPS`**（`80.30 ms/f`, `903.0 MHz`） / macOS `v359` **`12.4631 FPS`**（含实时截屏，`80.24 ms/f`，**+0.08% 反超 Android**，`CB_ERR=0`, `UNSUP=0`, `uerr=0`, `fault=0`）
  - **Wild Life Extreme (`3840×2160`, 60s)**：Android 16 Vulkan 热机 AC **`28.41 FPS`**（冷机电池 `29.72 FPS`） / macOS `v359` 正确计算基线 **`26.6282 FPS`**（与禁用优化的地面真值 `NM_AIR_DISABLE_SSBO_OFFSET_SHIFT=1` **`26.5969 FPS`** 全部 20 个 3s 分桶逐段一致，误差 ≤ 0.03 FPS；注：`v319`–`v357` 的 `28.9–29.26 FPS` 系 `lower_ssbo_aligned_offset_shift` 对负字节偏移使用无符号右移误编了 2 个 WLE Compute shader 导致跳过部分场景计算所虚高，已在 `v359` 中彻底修复）
- **通过标准**：
  - 两项测试均正常跑完并输出完整 JSON 结果，零崩溃、零 `CB complete error`、零 `UnsupportedFeature`、`hw.opd2404_gpu_fault_reset == 0`、`ContextFaultCount == 0`、`RecoverHangs == 0`。
  - DPU 硬件 UBWC 4.0 扫描输出全程零解压错误（`hw.opd2404_dpu_ubwc_scanout == 2`，`uerr == 0`），运行中截取的 SNL 与 WLE 全屏实景截图清晰无黑块、无撕裂、无花屏。
  - 性能无明显回退（同频同温控下：SNL 目标 **≥ 12.0 FPS**，WLE 正确计算基线目标 **≥ 26.0 FPS**）。

---

### 4. Geekbench 6.7.1（Metal GPU + CPU）

- **参考命令**：
  ```bash
  "/Applications/Geekbench 6.app/Contents/Resources/geekbench_aarch64" --gpu metal
  "/Applications/Geekbench 6.app/Contents/Resources/geekbench_aarch64" --cpu
  ```
- **通过标准**：
  - **Metal GPU 8/8 全部通过**（Background Blur、Face Detection、Horizon Detection、Edge Detection、Gaussian Blur、Feature Matching、Stereo Matching、Particle Physics），**零 `failed validation`**，零崩溃，`hw.opd2404_gpu_fault_reset == 0`。
  - **CPU Single-Core 16/16 + Multi-Core 16/16 全部通过**，零崩溃。
  - System Information 正确识别：`Qualcomm Adreno 750 (NativeMetal V2)`、`L1I 64.0 KB / L1D 64.0 KB / L2 12.0 MB`。

---

### 5. `llama.cpp` Compute 验收（`Qwen2.5-1.5B-Instruct-Q4_K_M.gguf`）

- **参考命令**（二进制与模型缓存于主机 `/root/unixnuPad/.cache/bench/`）：
  ```bash
  # Metal GPU Compute（同时验证 fa=0 与长批次 fa=1）
  llama-bench -m qwen2.5-1.5b-q4_k_m.gguf -ngl 99 -p 512 -n 128 -r 2
  llama-bench -m qwen2.5-1.5b-q4_k_m.gguf -ngl 99 -fa 1 -p 512 -n 64 -r 1
  # CPU 吞吐与语义一致性
  llama-bench -m qwen2.5-1.5b-q4_k_m.gguf -ngl 0 -t 1,4,6,8 -p 0 -n 128 -r 2
  llama-cli -m qwen2.5-1.5b-q4_k_m.gguf -ngl 0 -t 4 -p "The capital of France is" -n 20 --temp 0 --no-display-prompt
  ```
- **基线数据（`v99`, `llama-b3500`）**：
  - Metal GPU (`-ngl 99`, `fa=0`)：`pp512` **`42.31 t/s`**，`tg128` **`6.80 t/s`**
  - Metal GPU (`-ngl 99`, `fa=1`)：`pp512` **`15.14 t/s`**，`tg64` **`0.77 t/s`**
  - CPU (`-ngl 0`, `tg128`)：1T **`9.63 t/s`**，4T **`24.85 t/s`**，6T **`26.54 t/s`**，8T **`10.96 t/s`**；`llama-cli` 输出 `"Paris. The capital of Italy is Rome..."`（`25.62 t/s`）
- **通过标准**：
  - Metal GPU 全部 kernel **零 AIR 编译错误**（重点回归 `kernel_soft_max_f16` 等 Buffer 指针 `Cmp` / slot-31 GPU VA 表路径）、**零 GPU fault**。
  - 跑完 `-fa 1` 长批次后 `WindowServer` 零超时与零桌面退化。
  - 性能不低于基线明显回退阈值。
  - *已知上游差异说明*：`ggml-metal.metal` 硬编码 `#define N_SIMDWIDTH 32`（假设 Apple GPU wave32），而 Adreno 750 硬件为 wave64（`threadExecutionWidth = 64`），因此通用 `ggml-metal` 的 Metal 文本生成语义受限于上游 shader 自身假设；验收重点为 AIR 编译完整通过、稳定执行、零 fault 与吞吐不回退。

---

### 6. 7-Zip 26.06 与平台运行态回归检查

- **参考命令**：
  ```bash
  7zz b -mmt1
  7zz b
  sysctl hw.l1icachesize hw.l1dcachesize hw.l2cachesize \
    vm.cs_library_validation hw.opd2404_gpu_fault_reset hw.opd2404_cpufreq_status
  ```
- **基线数据（`v99` / `v101` vs Android 16 / 修复前 `v97`）**：

| 指标 | Android 16 | 修复前 macOS (`v97`) | 当前验收基线 (`v99`/`v101`) |
| :--- | ---: | ---: | ---: |
| 7-Zip 1T 总分 (MIPS) | 5,003 | 5,714 | **6,128**（要求 ≥ 5,800，Dict 22→25 无 DDR 断崖） |
| 7-Zip 8T 总分 (MIPS) | 33,382 | 28,551 | **33,448**（要求 ≥ 32,000，利用率 ≥ 700%） |
| 8T CPU 利用率 (%) | 746% | 567% | **738%** |
| L1I / L1D / L2 缓存 | 64 KB / 64 KB / 12 MB | 256 B / 256 B / 768 B | **65536 / 65536 / 12582912** |
| DDR/LLCC 动态投票 | 正常 | 未实现 | **`en=1 ready=1 lvl=9/9 kbps=16500000 fail=0`** |
| `vm.cs_library_validation` | 不适用 | 编译锁死 `1` | **`0`**（SIP 保持 enabled，普通未签名多库 App 如 `FlClash` 可原生运行） |

---

## 三、版本编号规范与历史基线证据路径

- **统一版本编号规范**：所有后续构建目录（`out/power-caihong/vXXX`）、验收目录（`out/vXXX-verify/`）、日志与截图均**统一采用单调递增的 `vXXX` 纯数字版本号**，严禁重置编号或另开子系列（如 `full-adapt-v*`）。当前已验收版本为 **`v359`**（承接 `v227`..`v358` 延续累加），后续新构建必须从 **`v360`** 起顺延递增。
- **当前最新完整六项验收证据（`v359`，含 3DMark 正式纳入验收及 `lower_ssbo_aligned_offset_shift` 负偏移算术右移根因修复）**：`out/v359-verify/`（对应构建目录 `out/power-caihong/v359`，内核 `c29be54a...` + Metal bundle CDHash `22365fc0b7d37ddb27edebaac299762a78438889` / sha256 `d61c8d4e...`，`boot.fat` `1454c925...`，通过 `Zero Vulkan / Zero m2v / Zero blr / Zero xpaci` 审计）
  - **关键根因修复（`v358`–`v359`）**：
    1. **`air-to-nir` `lower_ssbo_aligned_offset_shift` 负字节偏移无符号右移误编译**（`drivers/PadNativeMetal/cpp/air-to-nir/src/ir3_pipeline.cpp`）：原实现在将对齐 SSBO 字节偏移提升为 `offset_shift = 1/2` 时，对子表达式负常量（如卷积/邻域 stencil `arr[i - 1]` 对应的 `-4 = 0xFFFF_FFFC`）、负 `imul` 步长及 `load_ubo` 偏移统一使用无符号右移 `>>` / `nir_ushr_imm`，导致 `-4 >> 2` 变成 `+0x3FFF_FFFF` 越界读零，既引发 Geekbench 6.7.1 Metal `Feature Matching`（`workload 503 failed validation`）校验失败，也在 `v319`–`v357` 中静默误编了 WLE 的 2 个 Compute shader。修复为：根节点单常量/单 UBO 保留无符号右移，所有子表达式常量/`imul` 改用标准定义的算术右移 `ashr_u32` 并限制在 `[-256 MiB, +256 MiB]` 合法有符号步长范围内、子表达式 UBO 改用 `nir_ishr_imm`、`ishl` 限制 `k <= 20`。
    2. **Shader 磁盘缓存版本号同步递增**（`drivers/PadNativeMetal/cpp/air-to-nir/src/air_to_nir_cabi.cpp`）：将实际生效的缓存前缀 `air-to-nir-v113` 递增至 `air-to-nir-v114`，确保默认开启磁盘缓存时自动淘汰旧版误编缓存项。
  - **全部六项实机验收结果（`out/v359-verify/`）**：
    1. **桌面与动效前后核验**：`v359_desktop_pre.png`、`v359_finder.png`、`v359_safari.png`、`v359_mc.png` 与全量压测后 `v359_desktop_post_all.png` 视觉逐张核验全部清晰无伪影；`WindowServer` 零 CB completion / `wait_fence` / `tail batch` 报错。
    2. **Cyberpunk 2077（`1024×724`, FSR2 Quality 3, Custom/Low）**：R1 净分 **Avg `36.87` / Min `25.84` / Max `55.89 FPS`**（`2,368` 帧 / `64.22s`）；R2 含截屏 **Avg `37.52` / Min `26.08` / Max `54.77 FPS`**（`2,409` 帧 / `64.20s`，新纪录）；`RC=0`, `CB_ERR=0`, `UNSUP=0`, `fault=0`；`cp2077/{v359_cp_bar.png,v359_cp_street.png,v359_desktop_post_cp.png}` 全部视觉核验清晰。
    3. **3DMark（SNL 1440p + WLE 4K）**：**SNL `12.4631 FPS`**（含截屏，+0.08% 反超 Android `12.4537 FPS`，GPU `30.2->66.7°C` 峰值 `84.5°C`）；**WLE `26.6282 FPS`**（与 `NM_AIR_DISABLE_SSBO_OFFSET_SHIFT=1` 地面真值 `26.5969 FPS` 全部 20 个 3s 分桶逐段吻合）；两者均 `RC=0`, `CB_ERR=0`, `UNSUP=0`, `fault=0`, `hw.opd2404_dpu_ubwc_scanout=2`, `LIVE_VIG0..3 uerr=0`；`v359_snl_shot.png`（`13.0 FPS`）与 `v359_wle_shot.png`（`31.2 FPS`）均视觉核验清晰。
    4. **Geekbench 6.7.1（默认磁盘缓存）**：**Metal GPU 8/8 全通**（含 `Feature Matching`，**0 `failed validation`**，`GB_METAL_RC=0`）+ **CPU Single-Core 16/16 & Multi-Core 16/16 全通**（`GB_CPU_RC=0`），`fault=0`。
    5. **`llama.cpp`（`Qwen2.5-1.5B-Instruct-Q4_K_M`）**：Metal `fa=0` `pp512 17.10` / `tg128 8.40 t/s`（`AIR_ERR=0`）；Metal `fa=1` `pp512 17.07` / `tg64 7.79 t/s`（`AIR_ERR=0`）；CPU `tg128` 1T `11.62` / 4T `30.40` / 6T `30.80` / 8T `16.13 t/s`；`llama-cli` 输出 `"Paris. The capital of Italy is Rome. The capital of Spain is Madrid. The capital of Portugal"`，`fault=0`。
    6. **7-Zip 26.06 & 平台运行态**：1T **`6,255 MIPS`**（`100%`）、8T **`38,395 MIPS`**（`744%`，较基线 +14.8%）；`hw.l1icachesize=65536` / `hw.l1dcachesize=65536` / `hw.l2cachesize=12582912`、`vm.cs_library_validation=0`、`DDR/LLCC en=1 ready=1 lvl=9/9 kbps=16500000 fail=0`、`hw.opd2404_gpu_fault_reset=0`、`ContextFaultCount=0`、`VmFailCount=0`、`RecoverHangs=0`。
- **历史验证证据（`v357`，Cyberpunk 2077 零错全通与两处根因修复）**：`out/v357-verify/cp2077/`（对应构建目录 `out/power-caihong/v357`，内核 `c29be54a...` + Metal bundle CDHash `b73ed255...`，`boot.fat` `aa9cd02c...`）
  - **关键根因修复（`v355`–`v357`）**：
    1. **`air-to-nir` `hoist_uniform_if_const_loads` CFG 支配树失效崩溃（`SIGBUS`）**：多组 `HoistGroup` 在单次迭代连续插入 `nir_push_if` 导致新 `nir_phi_instr` 支配索引为 0，在 `clone_pure_uniform` 中误走 `nir_instr_as_alu` 越界访问 `nir_op_infos`；改为每次迭代最多处理 1 组 CFG 变更并补充类型/边界保护（`drivers/PadNativeMetal/cpp/air-to-nir/src/ir3_pipeline.cpp`）。
    2. **多切片深度 `UBWC 4.0` 阴影图数组（`Depth16Unorm`/`Depth32Float` `2DArray`）Blit/LRZ 完整性修复**：为堆内与独立多切片深度 UBWC 数组补全 `_ubwcMipLayout` + `explicit_ubwc` 注册、开启显式 UBWC 切片直连单趟 A2D 拷贝、补齐深度附件与 pass fusion 的 `ds_explicit_ubwc` 支持，并将 `ds_lrz_key` 与 Blit LRZ 失效地址统一到解析后的 UBWC `pixel_va`（`NativeAdrenoMetalV2.mm`、`batch_builder.rs`、`emitter.cpp`），消除每次跑分 400+ 次 `Emit(UnsupportedFeature)` CB 失败及 `slice == 0` flag-plane 偏移偏差。
  - **Cyberpunk 2077 实机复测结果（`1024×724`, FSR2 Quality 3, Custom/Low）**：
    - **R1（冷机净分，`33.7°C` GPU 起跑）**：**Avg `37.08` / Min `25.41` / Max `56.42 FPS`**（`2,386` 帧 / `64.35s`，GPU 峰值 `86.1°C` 较 `v244` `91.9°C` 低 `5.8°C`，Min FPS 较 `v244` `24.37` 提升 `+1.04 FPS`）；
    - **R2（含游戏内与退桌面截屏）**：**Avg `36.86` / Min `25.48` / Max `54.29 FPS`**（`2,368` 帧 / `64.24s`），较 `v244` 含抓图 R2（`34.43 / 23.85`）提升 **+2.43 Avg / +1.63 Min FPS**；
    - **稳定性与视觉核验**：R1 & R2 全程 `RC=0`、`UnsupportedFeature=0`、`CB complete error=0`、`rc=-=0`、WindowServer 0 真实报错、`94,221` 个 GPU job 下 `hw.opd2404_gpu_fault_reset=0`、`ContextFaultCount=0`、`VmFailCount=0`、`RecoverHangs=0`、DPU `uerr=0`；室内酒吧（`r2_bar.png`）、室外阳光棕榈阴影街道（`r2_street.png`）与退出后桌面（`r2_desktop_post.png`）均清晰无伪影。
- **3DMark 同机 Android 16 Vulkan 全面对齐与反超验证证据（`v354`）**：`out/v354-verify/`（对应构建目录 `out/power-caihong/v354`，内核 `c29be54a...` + Metal bundle `7ad41e78...`，`boot.fat` `78ac0bdd...`）
  - **关键架构与根因修复**：
    1. **SM8650 DPU 10.0 全链路硬件 UBWC 4.0 直出扫描输出**（`package/PadA750NativePage.h`、`package/PadA750CacheRanges.inc`、`scripts/build_pad_a750_dma.py`、`scripts/build_pad_display.py`、`package/PadDpuScanout.inc`、`package/KernelSupport.c`、`drivers/PadNativeMetal/`）：实现写合并（WC）UBWC 4.0 伴生 `IOSurface` + DPU `LIVE_VIG0..3` 硬件 UBWC 4.0 解压扫描（`fmt=0x800237ff`, `pat=0x3010002`, `uctl=0x40000000`, `fcfg=0xc0087`, `uerr=0`），并默认开启 `hw.opd2404_dpu_ubwc_scanout=2`。
    2. **DPU 槽位确权 `"DPUQ"` + WindowServer Frame-2 热升级**：内核实时维护 8 槽原子 `padDpuScanoutSlotPa[]`，`WindowServer` 仅对实际进入 SM8650 DPU `directSlots[]` 的全屏 `'BGRA'` swapchain 热升级至 WC UBWC 4.0（桌面 `'&BGA'` 原位 UBWC 4.0），`screencapture` / `ScreenCaptureKit` / `CGDisplayCreateImage` 截屏目标保持 100% 线性可读无黑屏。
    3. **非 WindowServer `IOSurface` 空闲缓存扩容**（`16 -> 128 MiB`，`NativeAdrenoMetalV2.mm`）：消除 3DMark swapchain 逐帧 `BO_IMPORT`/`TLBIASID`/`dc cvac`，大幅降低每帧开销与内存总线带宽。
    4. **全套前期 Metal 编译器与 PM4/GMEM/DCVS 优化**（`air-to-nir` wave128 升级与 LICM/8-wave 占用重试、BinningVS 精简、CS-TPG 特化、HW-VSC 硬件分块、FastSync 精确屏障、Stock `903 MHz` / `95.0°C` 温控与 LLCC/GMU 带宽计量）。
  - **同机 Android 16 Vulkan vs macOS `v354` 实测对比**（均在 OPD2404 AC 供电、同频上限 `903 MHz`、同 `95.0°C` 温控下）：
    - **3DMark Steel Nomad Light (`2560×1440`, 60s)**：macOS `v354` **`12.5106 FPS`**（`79.93 ms/f`, `903.0 MHz`, `gx/f=72.18M`, `64.7->92.3°C` 末温 `88.8°C`, `17,858 MB/s`） vs Android **`12.4537 FPS`**（`80.30 ms/f`, `903.0 MHz`, `gx/f=72.51M`, `67.4->92.3°C`, `17,665 MB/s`），**+0.46% 反超**；
    - **3DMark Wild Life Extreme (`3840×2160`, 60s)**：macOS `v354` 冷机 **`28.9375 FPS`**（`34.56 ms/f`, `861.7 MHz`, `gx/f=29.78M`, `49.2->96.1°C` 末温 `95.4°C`, `22,851 MB/s`；热机 `82.6°C` 起跑 `27.9709 FPS @ 833.5 MHz`, `gx/f=29.80M`） vs Android 热机 AC **`28.41 FPS`**（`35.20 ms/f`, `836.7 MHz`, `gx/f=29.45M`, `75.2->95.8°C`, `21,276 MB/s`；冷机电池 `29.72 FPS @ 882.5 MHz`, `gx/f=29.70M`），**全面达到并反超热机 AC 水平**；
    - **稳定性与视觉核验**：连续 `7,710` 次硬件 UBWC 4.0 flip 全程 `uerr=0`、`hw.opd2404_gpu_fault_reset=0`、`ContextFaultCount=0`、`RecoverHangs=0`；桌面（`desktop.png`）、SNL（`snl_r2_shot.png`）与 WLE（`wle_r2_shot.png`）全屏实机截屏 100% 清晰无伪影。
- 历史完整五项验收证据（`v244`）：`out/v244-verify/`（对应构建目录 `out/power-caihong/v244`，内核 `2906a58e...` + Metal bundle `b4849f66...`）
  - 3DMark 与 Steam 渲染 5 项根因修复全部通过实机核验：
    1. Metal Reflection 非数组 `MTLArgument.arrayLength == 1`（`air_to_nir_cabi.cpp`、`NativeAdrenoMetalV2.mm`）修复 `3DMarkWildLifeExtreme` `ImguiConstants not found in binding_layout`；
    2. 预编译 Metal 1.x/2.0 `MTLB` 无 `MDSZ` 标签大小推导（`mtlb_parser.cpp`）+ LLVM 3.x `METADATA_OLD_NODE (code=8)` 解析（`bitcode_reader.cpp`）修复 Steam `libSDL3.dylib` `SDL_Solid_vertex`/`SDL_Copy_vertex` 编译失败；
    3. LLVM 15+ `CST_CODE_INLINEASM (code=30)` 空内联汇编编译器屏障 no-op（`air_module.hpp`、`bitcode_reader.cpp`、`air_to_nir.cpp`）修复 Steam Chromium/ANGLE Metal `main0` `indirect/unknown function call` 与界面大面积黑块；
    4. 原生 SM8650 `PadSensorHid`（`IOHIDEventService`，`PadHidEventServiceAbi.h`、`PadSensorHid.inc`、`PadBattery.cpp`、`PadTouchHid.cpp`）实时暴露 4 路 HID 传感器（`SOC MTR Temp Sensor`、`GPU MTR Temp Sensor`、`OPD2404 Battery Voltage`、`OPD2404 Battery Current`），根治 3DMark 宿主进程 `SensorsWithPage:usage:type:` 1 秒闪退；
    5. `NativeAdrenoMetalV2` 按 Drawable `token_id` 精确防碰撞的 Scheduled Present 限流（`< 3` 且无同 Drawable 冲突）根治 3DMark 无信号量 4K 重负载连发导致的提前回收 Drawable 全黑/64×64 块截断。
  - 3DMark 与 Steam 实机验证：`3DMarkWildLifeExtreme` 默认环境完整跑通 **Avg 16.96 FPS（~2833 分，3840×2160）**，两张 4K 实景截屏（`v244_wl_t25.png` `20.7 FPS`、`v244_wl_t45.png` `20.5 FPS`）像素完好无黑块无撕裂；Steam 客户端库界面（`v244_steam_lib.png`）全部游戏封面与渐变模糊正常渲染，Steam Helper + 3DMark **0 个 `nmv2-err`**；4 路 `PadSensorHid` 实测读数正常：`out/v244-verify/item1_sensors_v244.log`、`out/v244-verify/3dmark_steam_v244.log`、`out/v244-verify/v244_wl_t25.png`、`out/v244-verify/v244_wl_t45.png`、`out/v244-verify/v244_steam_lib.png`
  - Cyberpunk 2077（R1 净分 **Avg 37.37 / Min 24.37 / Max 63.84 FPS**，R2 含抓图 Avg 34.43 / Min 23.85 / Max 55.10 FPS，酒吧/街道游戏内截屏及退游戏桌面截屏均清晰无花屏）：`out/v244-verify/cp2077_v244.log`、`out/v244-verify/v244_cp_bar.png`、`out/v244-verify/v244_cp_street.png`、`out/v244-verify/v244_desktop_post_cp.png`
  - Geekbench 6.7.1 Metal 8/8 & CPU Single/Multi 16/16 零校验失败通过：`out/v244-verify/geekbench_v244.log`
  - `llama.cpp`（Metal `fa=0` pp512 15.19 / tg128 7.75 t/s，`fa=1` pp512 15.13 / tg64 6.86 t/s，CPU 6T 30.08 t/s，`llama-cli` 语义一致 `27.45 t/s`）+ 7-Zip（1T 6,228 / 8T 37,596 MIPS @ 765%）+ 系统运行态（`hw.opd2404_gpu_fault_reset == 0`、`ContextFaultCount == 0`）与 WindowServer 零 CB 失败日志核查：`out/v244-verify/item4_item5_v244.log`
  - 桌面渲染与压测后核验：`out/v244-verify/v244_desktop_pre.png`、`out/v244-verify/v244_settings.png`、`out/v244-verify/v244_finder.png`、`out/v244-verify/v244_safari.png`、`out/v244-verify/v244_mc.png`、`out/v244-verify/v244_desktop_post_cp.png`、`out/v244-verify/v244_desktop_post_compute.png`
- 历史验收证据（`v239`）：`out/v239-verify/`（对应构建目录 `out/power-caihong/v239`，内核 `965791e9...` + Metal bundle `95f5fa08...`）
  - 桌面交互 GPU/CPU/L3/DDR 温控与降频策略优化（`package/PadA750Dcvs.inc`、`package/PadCpuFreq.cpp`）：缩短桌面动画保频与空闲降频窗口（`uiAnimHoldAbs` 500→250 ms、空闲 400 ms 回落 `231 MHz` + IFPC）、桌面轻交互 GPU 起步降至 `500–578 MHz`、仅真实 GPU fence miss / `>8ms` job 才阶梯升频，收紧桌面 CPU P 核保底（`88%→72%` / `68%→55%`）与 L3/DDR 桌面投票（`100%/lvl 8 → 70%/lvl 5`）；空闲 3s 即回落最低频（`364/499/480/499 MHz`、L3 `614 MHz`、DDR `lvl 2/9`、SoC `37.1–38.4°C`），Mission Control 进/出 GPU 均频降至 `552 / 450 MHz`、普通窗口拖动回落 `578 MHz`，同时流畅度无回退（`Settings MODE=0` `117.3 / 115.1 fps`、`MODE=3` `94.0 / 100.4 fps`、`TwoGlass_880x560_Move` `116.3 fps`、`CoreAnim_24Layers_OnGlass` `119.4 fps`）：`out/v239-verify/desktop_anim_diag_v239_settled.log`
  - Cyberpunk 2077（冷态 R1 净分 **Avg 42.45 / Min 28.39 / Max 66.72 FPS**，热态 R2 含抓图 Avg 39.45 / Min 25.91 / Max 63.00 FPS，两张游戏内实机截图及退出后桌面截图均清晰无花屏）：`out/v239-verify/cp2077_v239.log`、`out/v239-verify/v239_cp2077_bar.png`、`out/v239-verify/v239_cp2077_street.png`、`out/v239-verify/v239_desktop_post_cp.png`
  - Geekbench 6.7.1 Metal 8/8 & CPU Single/Multi 16/16 零校验失败通过：`out/v239-verify/geekbench_v239.log`
  - `llama.cpp`（Metal `fa=0` pp512 15.19 / tg128 7.74 t/s，`fa=1` pp512 15.12 / tg64 6.87 t/s，CPU 6T 29.97 t/s，`llama-cli` 语义一致 `27.62 t/s`）+ 7-Zip（1T 6,245 / 8T 37,260 MIPS @ 755%）+ 系统运行态（`hw.opd2404_gpu_fault_reset == 0`、`RecoverHangs == 0`、`ContextFaultCount == 0`）与 WindowServer 零 CB 失败日志核查：`out/v239-verify/item4_item5_v239.log`
  - 桌面渲染与压测后核验：`out/v239-verify/v239_desktop_pre.png`、`out/v239-verify/v239_settings.png`、`out/v239-verify/v239_finder.png`、`out/v239-verify/v239_safari.png`、`out/v239-verify/v239_mc.png`、`out/v239-verify/v239_desktop_post_cp.png`、`out/v239-verify/v239_desktop_post_compute.png`
- 历史验收证据（`v238`）：`out/v238-verify/`（对应构建目录 `out/power-caihong/v238`，内核 `04859d06...` + Metal bundle `95f5fa08...`）
  - macOS 27.3 Liquid Glass 系统设置滚动优化 A/B（相比 `v233`：`MODE=0` Plain Detail `96.0 -> 115.8 fps` / Sidebar `116.3 -> 119.4 fps`、`MODE=1` +Toolbar Detail `73.2 -> 109.2 fps` / Sidebar `112.3 -> 118.3 fps`、`MODE=2` +1 Glass Detail `63.7 -> 97.5 fps` / Sidebar `101.3 -> 118.8 fps`、`MODE=3` +3 Glass Detail `64.2 -> 90.9 fps` / Sidebar `62.8 -> 96.9 fps`；`WindowServer` `waitUntilCompleted` 阻塞 `1.73 ms/f -> 0.0 us`）：`out/v238-verify/settings_bisect_v238.log`
  - 桌面动画回归核查（`CoreAnim_24Layers_OnGlass` `120.0 fps` 零掉帧、`TwoGlass_880x560_Move` `117.2 fps`、`Glass_880x560_Move` `117.3 fps`、`Glass_1200x760_Move` `112.6 fps`、`MissionControl_Enter` `94.5 fps`、`Finder_Unminimize_Genie` `97.8 fps`）：`out/v238-verify/move_isolate_v238.log`、`out/v238-verify/desktop_anim_diag_v238.log`
  - Cyberpunk 2077（冷态 R1 净分 **Avg 42.02 / Min 27.07 / Max 66.17 FPS**，热态 R2 含抓图 Avg 39.65 / Min 26.63 / Max 62.84 FPS，A/B 验证无调度回退，两张游戏内实机截图清晰无花屏）：`out/v238-verify/cp2077_v238_clean.log`、`out/v238-verify/v238_cp2077_bar.png`、`out/v238-verify/v238_cp2077_street.png`
  - Geekbench 6.7.1 Metal 8/8 & CPU Single/Multi 16/16 零校验失败通过：`out/v238-verify/geekbench_v238.log`
  - `llama.cpp`（Metal `fa=0` pp512 15.19 / tg128 7.74 t/s，`fa=1` pp512 15.18 / tg64 7.06 t/s，CPU 6T 29.80 t/s，`llama-cli` 语义一致）+ 7-Zip（1T 6,174 / 8T 37,022 MIPS @ 758%）+ 系统运行态（`hw.opd2404_gpu_fault_reset == 0`、`RecoverHangs == 0`、`ContextFaultCount == 0`）与 WindowServer 零 CB 失败日志核查：`out/v238-verify/item4_item5_v238.log`
  - 桌面渲染与压测后核验：`out/v238-verify/v238_desktop_pre.png`、`out/v238-verify/v238_settings.png`、`out/v238-verify/v238_finder.png`、`out/v238-verify/v238_safari.png`、`out/v238-verify/v238_mc.png`、`out/v238-verify/v238_desktop_post_cp.png`、`out/v238-verify/v238_desktop_post_compute.png`
- 历史验收证据（`v233`）：`out/v233-verify/`（对应构建目录 `out/power-caihong/v233`）
- 历史验收证据（`v229`）：`out/v229-verify/`（对应构建目录 `out/power-caihong/v229`）
- 历史验收证据（`v227`）：`out/v227-verify/`（对应构建目录 `out/power-caihong/v227`）
- 修复前基线（Android 16 & `v97`）：`out/bench-compare/`
- 历史完整验收基线（`v99`）：`out/v99-verify/`
