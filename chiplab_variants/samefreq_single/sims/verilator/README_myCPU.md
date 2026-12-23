# 把 `exp/myCPU` 跑进 chiplab verilator（dhrystone / coremark）

## 1. 快速开始

```bash
export CHIPLAB_HOME=/home/enginew/CA_lab_2026_Autumn/chiplab_testbench
cd $CHIPLAB_HOME/sims/verilator/run_prog

# dhrystone
./configure.sh --run dhrystone --disable-trace-comp --dump-vcd --disable-simu-trace
make

# coremark（重新 configure 即可）
./configure.sh --run coremark --disable-trace-comp --dump-vcd --disable-simu-trace
make
```

结果在 `log/<soft>_log/uart_output.txt.real`（真实 UART 输出）。

> `--disable-trace-comp`：不接 NEMU，只跑程序本身。
> `--disable-simu-trace`：不写逐条写回记录（默认会写几百 MB 的
> `log/<soft>_log/simu_trace.txt`）。正常跑分不需要它；只有做 5.1 的 IPC 换算时
> 才临时去掉这个选项重跑一次。
> `--dump-vcd`：避开当前 Makefile 的 `--trace` 只生成 VCD 的配置（FST 会链接失败）。
> 波形只在 `Makefile_run` 里 `DUMP_WAVEFORM=1` 时才写，默认 0，不会额外产生 `.fst/.vcd`。

> 改了 `configure.sh` 的选项后，如果 `output` 已经存在，`make` 不会重编测试台
> （Makefile 的依赖里没有 `config-software.mak`），要先 `rm -f output`，
> 或者直接 `make clean` 后重跑。

## 2. RTL 目录

`exp/myCPU` 是唯一真源，chiplab 侧用一份拷贝：`IP/myCPU/`（`MYCPU_SRC` 指向它）。

- `core_top.v`：适配层（新增）
  - 模块名 `mycpu_top` → `core_top`
  - AXI `arlen/awlen` 8 位 → 4 位（值本来就 ≤ 15）
  - 4 位 `rf_we` → 1 位 `wen`；slot0/slot1 各接一个 `DifftestInstrCommit`
  - SoC 要求但核没有的 `break_point/infor_flag/reg_num/ws_valid/rf_rdata` 接 0
- `mycpu_top.v`（拷贝版）：新增 `debug_wb_valid / debug_wb_valid_1`
  （`cur_valid_0/1[WB]`）。原来的 `debug_wb_rf_we` 只能看到写寄存器的指令，
  而结束 PC `0x1c000548` 是 `syscall`，不写寄存器，必须有“任意指令退休”的有效信号。
- `cache_ram_sim.v`：`cache_ram/tagvd64` 两个 Xilinx IP 的行为模型
  （从 `local_testbench/cache_ram_sim.v` 同步）。

改完 `exp/myCPU` 后重新同步：

```bash
cd $CHIPLAB_HOME/IP/myCPU && ./sync_from_exp.sh
```

> `IP/myCPU` 在 chiplab 仓库里是一个 git submodule，拷贝进去的文件不会进父仓库的
> 提交；要提交请改 `MYCPU_SRC` 指向普通目录，或在 submodule 里提交。

## 3. 对 chiplab 框架的修改

| 文件 | 改动 | 原因 |
| --- | --- | --- |
| `chip/soc_demo/sim/soc_top.v`、`sims/verilator/testbench/simu_top.v`、`testbench.cpp` | 单时钟域：`core_top.aclk = aclk`，`timer_clk = aclk`，`core_top` 不再有 `mclk`；`cpu_clk` 仅保留给 perf probe，测试台让它每个 aclk 沿都同步翻转（与 aclk 同频） | 新核的 AXI 桥已经和流水线同频，不再需要 2× 访存时钟；单时钟也消除了原来的 clk/clk2 跨域问题和同 delta 采样问题 |
| `chip/config-generator.mak` | `CPU_2CMT=y` | 核每拍最多提交 2 条，接上 `debug1_wb_*`；`AXI64/AXI128` 保持 `n`（核是 32 位 AXI） |
| `IP/AMBA/axi_mux_sim.v` | ① W 通道加一级 skid buffer；② 写响应按“已发出 AW 的目的 slave”路由，并加一级响应 buffer | ① 核允许 AW 和 W 同拍，原实现按地址 FIFO 组合转发会丢 W 拍；② 原实现按 `s_bvalid` 优先级选响应 slave，慢 master 会把迟到的响应错配给后一笔写，导致 UART 写死锁 |
| `IP/AMBA/axi2apb.v` | AXI32 下 APB 读地址按字对齐，`axi_s_rstrb` 固定 0 | LA32 核用字节地址 + `arsize=2`（字）读 UART 寄存器；原实现按 `araddr[3:0]` 重排 128 位数据，AXI32 截断后恒为 0，`uart_putchar` 读 LSR 永远读不到 THRE，打印卡死 |
| `sims/verilator/run_prog/Makefile_run` | `TIME_LIMIT=200000000`（200 ms 上限）；`BUS_DELAY` 保持 `y` | 时间上限防止跑飞；随机延时已确认兼容（见第 6 节） |
| `sims/verilator/testbench/difftest.cpp`、`sims/verilator/testbench/include/golden_trace.h` | 结束 banner（`====...` / `test end!!`）前输出一个 `\n` | 最后一行 UART 输出可能以裸 `\r` 结束；banner 若从列 0 开始会覆盖该行（见 §5.8） |
| `toolchains/` | `loongson-gnu-toolchain-...-v2.0` 软链到本机工具链；`picolibc/` | 软件编译需要 |

测试台 `simu_top.v` / `testbench.cpp` 现在让 `cpu_clk` 与 `aclk` 同频（perf probe 用）；结束 banner
的换行见上表，其余没动。

## 4. 时钟结构

```
testbench aclk（唯一时钟）
   |
   +--> 核流水线 / icache / dcache / AXI 桥
   +--> SoC AXI 矩阵 / delay / mux / APB / confreg / timer
   +--> cpu_clk（仅 perf probe 用，测试台让它与 aclk 同步翻转）
```

`cpu_clk` / `aclk` 由 `testbench.cpp` 从仿真开始就一直翻转（包括 `aresetn` 拉低期间）。
核的 `reset` 是 `always @(posedge aclk) reset <= ~aresetn`，复位窗口内必须有 aclk 沿。

## 5. 本机参考结果

当前配置：`Number_Of_Runs=1000`（dhrystone）、`ITERATIONS=20`（coremark）、
`BUS_DELAY=y`（seed 5570815）、`TIME_LIMIT=200000000`（200 ms）。

> **最新结果见 §5.9（新 ID/IS 流水 + 单时钟 RTL：dhrystone 259,743 /s、coremark 4.316091 CoreMark/MHz）。**
> §5.8 是旧流水在双时钟下的历史结果。
> §5.0–§5.7 是历史阶段记录，其中的“当前/本轮”指当时那一版；文中的
> 4/8/16-way 几何是历史实验配置。当前实际 cache 几何为：
> icache **2-way × 64 set × 64B（8KB）**，dcache **2-way × 256 set × 16B（8KB）**。

### 5.0 分支预测前后对比

| 测试 | 随机延时 | 无 BP | BP 修正后 | 时序修后 | 槽1分支后 | 当前 |
| --- | --- | --- | --- | --- | --- | --- |
| dhrystone 1000 runs | 无 | 176,894 /s | 218,173 /s | 203,929 /s | 217,690 /s | **217,693 /s** |
| dhrystone 1000 runs | 开 | 159,830 /s | 188,510 /s | 189,536 /s | 203,909 /s | **203,718 /s** |
| coremark 20 iters | 无 | 3.673 | 4.009 | 3.803 | 3.941 | **3.9408 CoreMark/MHz** |
| coremark 20 iters | 开 | 3.404 | 3.712 | 3.559 | 3.666 | **3.6625** |

> 「时序修后」那版把分支 redirect 寄存了一拍（`br_pend`，`mycpu_top.v`），
> 并把 ALU 拆成 `alu_slot0/alu_slot1`、dcache 前瞻地址缩成 12 位（`mmu.v`）。
> `br_pend` **只在误预测时置位**；预测正确的分支仍走 `if_pred_nextpc`，没有额外拍。
> 所以折损只来自误预测惩罚 +1 拍，而 coremark 的误预测率很高（10~10.4 ms 窗口
> 实测：18,425 个分支 / 100,001 周期，5,622 次误预测 = 30.5%，误预测占 5.6% 周期），
> 那一版相对「BP 修正后」是 dhrystone −6.5% / +0.5%、coremark −5.1% / −4.1%。
>
> 「槽1分支后」在那一版基础上让**槽 1 的分支也在 ID 里提前 resolve**
> （不再等它挪到槽 0），并顺带修了 `premem_req` 缺 `div` stall 的隐藏 bug：
> div 占住 MEM 时 mmu 状态机仍在 `idle`，原来会拿 div 的 `mem_va`（0）做一次伪
> dcache 访问/refill，把 index 0 的脏行（GOT / `UART_BASE`）挤掉且跳过写回，
> coremark 的 UART 输出（`///./////0`、`Iteratiions`）就是被它搞坏的。
> 相对「时序修后」：dhrystone **+6.7% / +7.6%**、coremark **+3.6% / +3.0%**；
> 相对「BP 修正后」只剩 dhrystone −0.2% / +8.2%、coremark −1.7% / −1.2%，
> `br_pend` 那一拍的代价基本被槽 1 的提前 resolve 吃回来了。
>
> 想进一步提速，优先提高 BP 准确率（jirl/返回目标只记最后一次是 30% 误预测的
> 大头，可考虑 return-address stack 或更长的 BTB/BHT），而不是去掉这一拍。

> 「当前」在「槽1分支后」基础上只保留 `mmu.v` 的 `mem_pending` 去掉 `mem_pre`；
> `bp.v` 的 v_pc IF 试验已回退，BP 仍是在 lookup 拍采样 valid。相对「槽1分支后」：
> 无延时 dhrystone +0.001%、coremark −0.004%；开延时 dhrystone −0.09%、
> coremark −0.10%。功能用例与 Vivado 仿真均通过，差异来自 refill 边界的
> 周期级调度（见 5.1）。

> **BTB flush 端口已取消**：valid 在 `reset` 时清 0；之后写端口用 `wr_is_br` 直接
> 置位/清零被写 index 的 valid——分支写 valid=1，非分支的预测错写 valid=0。页表切换 /
> TLB / CRMD / DMW 写 / icache cacop 都不再全局刷 BTB。`br` 的 valid 是**指令** valid，
> 所以“旧条目预测 taken、实际不是分支”会报 miss、重定向到 pc+4，并把该 index 的 valid
> 清零；自修改代码 / 切页表靠这个自愈。fetch redirect 仍由 `wb_crmd_tlb_cacop` 负责。

### 5.1 cache 改动前的详细数据（槽1分支 + div 修复 + mem_pending 简化）

| 程序 | 随机延时 | cpu_clk 周期 | 提交指令 | 全程序 IPC | 计时区间 | 结果 |
| --- | --- | --- | --- | --- | --- | --- |
| dhrystone 1000 runs | 无 | 8,536,793 | 2,673,855 | 0.313 | 459,362 cyc | **217,693 /s** |
| dhrystone 1000 runs | 开 | 8,578,961 | 2,458,476 | 0.287 | 490,874 cyc | **203,718 /s** |
| coremark 20 iters | 无 | 9,933,776 | 6,838,758 | 0.688 | — | **3.9408 CoreMark/MHz** |
| coremark 20 iters | 开 | 10,374,792 | 6,709,323 | 0.647 | — | **3.6625 CoreMark/MHz** |

> 全程序 IPC 不是核的真实性能：dhrystone 的 `uart_putchar` 轮询循环
> （`ld.bu LSR / andi 0x20 / beq`）占大部分周期（打印成本固定约 800 万周期，
> 不随 runs 变化；CPU 越快，轮询自旋次数越多，所以全程序指令数/IPC 还会变）。
> dhrystone 的分数只统计计时区间，不受轮询影响。coremark 的计时循环不打印。

> **§5.0/§5.1 是 cache 改动前的历史快照**，且这里的“全程序 IPC”= 整个程序提交指令 /
> 整个程序 `cpu_clk` 周期，**包含初始化、printf/UART 轮询**，不能和 §5.4/§5.6 的
> **计时区间 IPC** 直接比较。dhrystone 的 UART 轮询循环约占 800 万周期，会把全程序
> IPC 从计时区间的 0.892 拖到 0.287；coremark 也有初始化/打印开销（全程序 0.647，
> 计时区间 1.030）。比较 benchmark 性能请用 §5.2/§5.3 的分数和 IPC。

### 5.2 4-way / 64B cache 后的对比（同一环境）

`exp/myCPU` 的 icache、dcache 都改成 **4 way / 64 set / 64B line**（各 16KB），
dcache 改回单端口 64×512 line RAM（store 与下一拍 lookup 同拍时
`read_write_conflict` 丢 lookup、下一拍重发）。同一配置（`BUS_DELAY=y`，
seed 5570815，dhrystone 1000 runs / coremark 20 iters）实测：

| 测试 | 旧：2-way，dcache 16B SDP | 新：4-way，dcache 64B 单端口 | 变化 | IPC（旧 → 新） |
| --- | --- | --- | --- | --- |
| dhrystone 1000 runs | 1.159 DMIPS/MHz | **1.083 DMIPS/MHz** | −6.6% | 0.956 → 0.892 |
| coremark 20 iters | 3.66248 CoreMark/MHz | **3.68807 CoreMark/MHz** | +0.7% | 1.009 → 1.016 |

> dhrystone 原始 UART 分数是 203,718 / 190,205 Dhrystones/s；本表起统一用
> **DMIPS/MHz**：`(Dhrystones_per_second / 1757) / 100`（confreg 计时器
> 100 MHz 归一化，和 §5.4 的 IPC 换算一致）。下面的 way 实验也用同一口径。
> dhrystone 的 IPC（469.05 条/run，每 run 周期 = 100e6 / DPS）从旧版 **0.956**
> 降到 **0.892**（490.9 → 525.75 cycles/run），下降来自单端口 dcache 的冲突空拍。

> dhrystone 的下降来自单端口冲突：store 命中后面紧跟的访存 lookup 必须让一拍
> （每次交接正好一个空拍，见 `local_testbench/mmu_verify/gen_st_conflict.py`），
> dhrystone 的 store 密度很高；coremark 则从更大的 icache/dcache 命中率里拿回
> 一点。旧版 dcache 是伪双口 + 旁路，没有这个空拍。

### 5.3 way 扩展实验（4 / 8 / 16）

当时实验分支把 **icache 设为 8-way（32KB）、dcache 设为 4-way（16KB）**，
set-assoc 几何是 64 set / 64B line；4/8/16 的其余组合是在 `way-extend-test`
分支上用 `ICACHE_WAYS` / `DCACHE_WAYS` 实验旋钮测的。同一环境
（`BUS_DELAY=y`，seed 5570815）。**注：下表及 §5.2/§5.4 的 8/4 绝对分数是 a7
br_pend 策略之前测的；§5.5 的 8/4（双 br + a7 策略）是 192,528 / 3.764841，
way 之间的相对结论不变**。当前 RTL 的 cache 几何不是 8/4，而是 §5.8 的 2/2
（icache 2-way × 64 set × 64B、dcache 2-way × 256 set × 16B）：本表只用于比较
way 数的相对收益。

| icache / dcache way | dhrystone (DMIPS/MHz) | dhrystone IPC | coremark | coremark IPC |
| --- | --- | --- | --- | --- |
| 4 / 4（默认） | 1.083 | 0.892 | 3.688068 CoreMark/MHz | 1.016 |
| 8 / 4 | 1.083 | 0.892 | 3.742269 CoreMark/MHz | 1.030 |
| 4 / 8 | 1.091 | 0.899 | 3.688068 CoreMark/MHz | 1.016 |
| 8 / 8 | 1.091 | 0.899 | 3.742269 CoreMark/MHz | 1.030 |
| 16 / 16 | 1.091 | 0.899 | 3.742269 CoreMark/MHz | 1.030 |

> 原始 Dhrystones/s：4/4 和 8/4 是 190,205，4/8、8/8、16/16 是 191,740；
> 换算仍是 `(DPS/1757)/100`。IPC = 469.05 / (100e6 / DPS)：190,205 → 525.75
> cycles/run → 0.892；191,740 → 521.54 cycles/run → 0.899。

- **coremark 的 +1.47% 全部来自 icache 8-way**（代码 footprint 大）；
  **dhrystone 的 +0.81% 全部来自 dcache 8-way**（数据 footprint / 冲突缺失）。
- **16-way 和 8-way 完全一样**（生成模型里确认有 16 个 way）：这两个程序的
  工作集在 8-way（32KB）已经饱和，继续加 way 没有收益。
- 4-way（16KB）已经接近饱和：8-way 用 2 倍面积只换 ~1.5%，16-way 用 4 倍面积
  换 0；所以默认仍保留 4/4，需要时把两个 `localparam` 改 8 即可。
>
> 与上一版（槽1分支 + div 修复）相比，当前只保留 `mmu.v` 的 `mem_pending`
> 简化；`bp.v` 的 v_pc IF 试验已作为新提交回退，benchmark 分数与回退前一致。
> 上一版对应 8,538,194 / 2,673,937 / 0.313 / 459,368 cyc / 217,690；
> 8,580,684 / 2,462,518 / 0.287 / 490,416 cyc / 203,909；9,934,267 / 6,838,863 /
> 0.688 / 3.941；10,370,335 / 6,709,608 / 0.647 / 3.666。功能用例全部一致，
> 差异只来自 refill 边界的周期级调度。

### 5.4 用 dhrystone 分数换算真实 IPC

计时器（confreg，`timer_clk = cpu_clk`）1:1 数 CPU 周期，dhrystone 的
`get_ns()` 用固定的 `CONFREG_CLOCKS_PER_SEC = 100 MHz`（`dhry_1.c`）换算成秒，
所以：

```
每 run 周期   = 100e6 / Dhrystones_per_second
每 run 指令   = 计时区间提交指令数 / Number_Of_Runs
IPC(计时区间) = 每 run 指令 / 每 run 周期
              = 每 run 指令 × Dhrystones_per_second / 100e6
DMIPS/MHz     = (Dhrystones_per_second / 1757) / f_MHz   # f_MHz = 100（confreg 归一化）
```

> 这一步需要逐条 trace：把第 1 节命令里的 `--disable-simu-trace` 去掉，
> `rm -f output && make testbench && make` 重跑一次（trace 会有 100~500 MB，算完即删）。

“每 run 指令数”从 trace 里数：`main` 中 `Begin_Time = get_ns()` 的 `bl` 在
`0x1c000920`，`End_Time = get_ns()` 的 `bl` 在 `0x1c000a88`，统计这两条提交
之间的指令数（区间内没有打印）。BP 只改时序，不改 benchmark 的指令序列，
实测仍是 469,047 条 / 1000 runs = **469.05 条/run**。

| 配置 | Dhrystones/s | DMIPS/MHz | 每 run 周期 | IPC（计时区间） |
| --- | --- | --- | --- | --- |
| 无延时（BP 后旧版） | 217,693 | 1.239 | 459.4 | **1.021** |
| 开延时（BP 后旧版） | 203,718 | 1.159 | 490.9 | **0.956** |
| 4/4 cache，开延时 | 190,205 | 1.083 | 525.75 | **0.892** |
| icache 8/4，开延时 | 190,205 | 1.083 | 525.75 | **0.892** |
| 4/8、8/8 或 16/16，开延时 | 191,740 | 1.091 | 521.54 | **0.899** |

分支预测前对应是 0.830 / 0.750，BP 修正但未做时序修
是 1.023 / 0.884，BP 后期是 1.021 / 0.956；加入 64B 单端口 dcache 后，
当前 4/4、8/4 是 **0.892**，4/8、8/8、16/16 是 **0.899**（计时区间的指令数仍是
469.05 条/run，周期数按 `100e6/DPS` 换算）。校验：trace 量到的计时区间
与分数换算一致（计时区间提交指令数不随微架构变化）。

> 换 `Number_Of_Runs`/`ITERATIONS` 或改 RTL 后 `0x1c000920`/`0x1c000a88` 可能
> 变化（软件 ELF 变了就会变），用 `loongarch32r-linux-gnusf-objdump -d` 重新找
> `bl <get_ns>` 的两处地址即可。

### 5.5 双 br + a7 br_pend 策略 + 延迟一拍写 BP（历史，3.764）

> **历史快照**：本节是 dual-issue/a7 分支的 3.764 结果，不是本轮 gshare 的基线。
> 本轮按 main 的 **3.66（203,718 /s、3.662480）** 为基准，只在这版上叠加 gshare，见 §5.7。

`mycpu_top.v` 保留 **slot0 / slot1 两个 `br`**（`br u_br_0` / `u_br_1`，per-slot
`br_miss_id` / `br_target_id` / `br_pend`），BTB 写端口 **延迟一拍**；`bp` 取消
`flush` 端口，valid 在 `reset` 时清 0，之后由写端口的 `wr_is_br` 置位/清零
（分支=1，非分支的预测错=0）。当时是 **a7 的 redirect-pending 策略**：
`id_br_valid_0/1` **不含** `~br_pend`，`br_pend <= br_miss_id & ~br_pend & ~wb_flush`。
同一环境：

| 配置 | dhrystone | coremark |
| --- | --- | --- |
| **8/4 + 双 br + a7 br_pend + 延迟写/新 valid（历史，3.764）** | **192,528 /s**（1.096 DMIPS/MHz，IPC 0.903） | **3.764841 CoreMark/MHz**（IPC 1.037） |
| 8/4 + 双 br + main 的 `~br_pend`（3.74 保守对照） | 190,205 /s（1.083，IPC 0.892） | 3.742269（IPC 1.030） |
| 8/4 + 共享 br + a7 br_pend（之前） | 192,528 /s | 3.764841 |
| 8/4 旧 BP（双 br、直写、main 策略） | 190,205 /s | 3.742269 |

> 受控 A/B：在当前双 br top 上**只改这两处**（`id_br_valid_0/1` 去掉 `~br_pend`，
> `br_pend` 更新加 `~br_pend`），其他（双 br、延迟写、BP 写选择）全部不动，分数从
> **190,205 / 3.742269** 变成 **192,528 / 3.764841**。共享 br + 同样 a7 策略也是
> 192,528——所以这 1% 是 **a7 的 redirect-pending 策略**，不是共享 br。BP 写选择
> 也不是原因（写使能下“选中的 slot”和“slot0 优先”在有效写周期等价）。
> 当时按 **3.764 的 a7 策略**（192,528 / 3.764841），chiplab IP 已同步；3.74 的
> main 策略（190,205 / 3.742269）保留为保守对照。a7 版本此前曾因时序未压住回退到
> 3.74，现按要求恢复，上板时序需要再确认。
>
> **main 分支（双 br + 2-way ic/dc）也套用了延迟一拍写 BP**：取消 `flush`、
> 写端口加 `wr_is_br`、valid 仍由 reset 初始化、非分支预测错写 0，写端口
> **延迟一拍**。同一环境 baseline **203,718 /s、3.662480 CoreMark/MHz**，
> 加延迟后仍是 **203,718 /s、3.662480**——这两个 benchmark 不触发差异，
> 延迟主要是为了时序。

### 5.6 coremark 迭代次数怎么选

- coremark 的计时区就是 `ITERATIONS` 次循环（list / matrix / state 三个 kernel，
  数据集 CoreMark Size 666），分数按迭代归一化。
- 1 次迭代 ≈ **2.5e5 个 cpu_clk 周期**（当时 20 次的 `Total ticks`/20：无随机延时
  5,075,064/20 = 253,753，开随机延时 273,039）。20 次时 3.941 / 3.663 CoreMark/MHz，
  已基本收敛。
- 1000 次 ≈ 2.5 亿周期 ≈ 1 s 的 CPU 时间，Verilator 下 10 分钟以上，且 trace
  会有几十 GB；没有必要。
- 建议 `ITERATIONS=20`（本仓库配置），需要更稳可用 50。

**coremark 计时区间 IPC**：`IPC = 计时区间提交指令数 / Total ticks`。打开
`--simu-trace` 跑一次（trace 约 536 MB，算完删掉），在 trace 里找
`pc = 1c0009ec`（`bl start_time`）和 `pc = 1c000a0c`（`bl stop_time`）之间
共 **5,507,191 条提交**（整段 trace 6.71M 行，和 testbench 的总提交数一致）：

| 配置 | Total ticks | coremark IPC |
| --- | --- | --- |
| 旧 2-way/16B SDP | 5,460,780 | 1.009 |
| 4/4 或 4/8 | 5,422,893 | 1.016 |
| 8/4、8/8 或 16/16 | 5,344,352 | 1.030 |


### 5.7 12-bit GHR + gshare + `wr_is_br` valid（历史，main 3.66 基线）

> **历史记录。当前最终结果见 §5.8。**
>
> 本轮只把分支预测器改成 **12-bit GHR + gshare**（`bp.v` 以及 `mycpu_top.v` 里
> 索引/GHR 的接线），并把 BTB 的全局 `flush` 改成 `wr_is_br` 逐项置位/清除：
> 在 main 的 3.66 基线上，其他 RTL（2-way icache/dcache、`br_pend` 等）都不动。
> §5.5 的 3.764 是另一条 dual-issue
> 分支的结果，不是本次基准。环境同上面：`BUS_DELAY=y`、seed 5570815、
> dhrystone `Number_Of_Runs=1000`、coremark `ITERATIONS=20`、
> `--disable-trace-comp --disable-simu-trace`。

| 配置 | dhrystone | coremark |
| --- | --- | --- |
| **main 3.66 基线**（无 GHR） | **203,718 /s**（1.159 DMIPS/MHz，计时 IPC 0.956） | **3.662480 CoreMark/MHz**（计时 IPC 1.008） |
| **12-bit GHR + gshare + wr_is_br valid（本轮）** | **205,135 /s**（1.168 DMIPS/MHz，计时 IPC 0.962） | **3.702317 CoreMark/MHz**（计时 IPC 1.019） |
| 相对基线 | **+0.70%** | **+1.09%** |

> 原始值：本轮 coremark `Total ticks = 5,402,023`、`Iterations/Sec = 370.231671`；
> 基线 `Total ticks = 5,460,780`、`Iterations/Sec = 366.248045`。
> 与上一版（带 `bp.flush` 的 gshare）相比，coremark 从 `3.695908`（5,411,390 ticks）
> 变为 `3.702317`（5,402,023 ticks），dhrystone 不变；GHR 仍是非投机更新，
> 只是 BHT/GHR 更新不再看 `wb_flush`，BTB valid 由 `wr_is_br` 逐项维护。
> 本轮 dhrystone 输出 `Total ns = 4,874,850`（bpstat 窗口 487,484 cycles），基线
> `Total ns = 4,908,740`（bpstat 窗口 490,876 cycles）。换算口径沿用 §5.4：
> `DMIPS/MHz = (Dhrystones_per_second / 1757) / 100`，
> `CoreMark/MHz = ITERATIONS * 1e6 / Total ticks`。
> coremark 计时区 IPC 用 §5.6 的 5,507,191 条提交除以 `Total ticks`；dhrystone 用
> 469.05 条/run × DPS / 100e6。

#### 分支预测错误率（同一计时区间）

统计口径：临时在 `mycpu_top.v` 里加计数器，窗口从 `bl start_time` 到 `bl stop_time`：
coremark `0x1c0009ec ~ 0x1c000a0c`，dhrystone `0x1c000920 ~ 0x1c000a88`。
按 `id_br_resolve_*` 统计分支、按 `br_miss_id_*` 统计误预测；总错误率包含条件分支、
jirl 和无条件 b/bl，条件错误率只看方向预测（gshare 的目标）。

| 程序 | 配置 | 窗口 cycles | 分支总数 | 误预测 | 总错误率 | 条件分支 | 条件误预测 | 条件错误率 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| coremark | 3.66 基线 | 5,460,797 | 1,112,631 | 328,038 | 29.48% | 1,028,275 | 291,144 | 28.31% |
| coremark | **gshare** | 5,402,028 | 1,112,631 | **313,814** | **28.20%** | 1,028,275 | **277,273** | **26.96%** |
| dhrystone | 3.66 基线 | 490,876 | 87,003 | 25,190 | 28.95% | 66,002 | 16,066 | 24.34% |
| dhrystone | **gshare** | 487,484 | 87,003 | **23,282** | **26.76%** | 66,002 | **14,184** | **21.49%** |

> gshare 相对 3.66 基线：coremark 总误预测 −14,224（−4.34%）、条件误预测 −13,871（−4.76%）；
> dhrystone 总误预测 −1,908（−7.57%）、条件误预测 −1,882（−11.71%）。
> 总错误率分别从 29.48%→28.20%（−1.28 pp）和 28.95%→26.76%（−2.19 pp）；
> 条件错误率从 28.31%→26.96%（−1.35 pp）和 24.34%→21.49%（−2.85 pp）。
>
> gshare 的计时区间分解（分支数 / 误预测数 / 误预测率）：
> - coremark：条件 1,028,275 / 277,273 / 26.96%；jirl 4,763 / 4,757 / 99.87%；
>   b/bl 79,593 / 31,784 / 39.93%。
> - dhrystone：条件 66,002 / 14,184 / 21.49%；jirl 10,001 / 5,092 / 50.91%；
>   b/bl 11,000 / 4,006 / 36.42%。
>
> 条件分支总数和 jirl/b/bl 的总数在两次运行里完全一致；整体误预测下降几乎全部来自
> 条件分支方向。jirl/b/bl 的误预测主要是 BTB 目标与容量问题，不在 gshare 索引范围内。
> 统计完已把 `chiplab_testbench/IP/myCPU` 恢复成不带计数器的 gshare RTL，本文只保留记录。

### 5.8 当前最终结果（BP 保持 + icache refill 修复后）

> 本节是当前 RTL 的最终结果，覆盖 §5.0–§5.7 的历史记录。环境同上：
> `BUS_DELAY=y`（seed 5570815）、`TIME_LIMIT=200000000`、
> dhrystone `Number_Of_Runs=1000`、coremark `ITERATIONS=20`、
> `--disable-trace-comp --disable-simu-trace`。
> 当前 cache 几何：icache 2-way × 64 set × 64B（8KB），
> dcache 2-way × 256 set × 16B（8KB）。

本轮修复内容：

- `mmu.v`：分支重定向/中止 fetch 不再 kill 在途 icache refill，只有 icache cacop 才能
  放弃；refill 写回使用发起请求时锁存的 `if_refill_addr`，防止重定向后写到错误
  tag/index。
- `mycpu_top.v`：BP 预测在 IF stall 期间用 hold 保持；顺序 refill stream 的字不带
  旧预测（`pred=0` 并清 hold），stream 内 taken 分支在 ID 解析时正常 redirect/flush。
- 功能验证：`exp/func` 的 79 项自检全部通过（本地行为级 SoC 模型 79/79）；
  `exp/soc_verify` 的 testbench 在 END_PC 拍跳过 slot1 对已结束 trace 的比较；
  chiplab 结束 banner 前加换行，避免覆盖最后一行 UART 输出。
- 与修复前基线（HEAD~1，同一环境，实测）对比：dhrystone `210,369 → 259,335 /s`
  （+23.3%），coremark `3.701253 → 4.396180`（+18.8%）。

| 程序 | 结果 | 计时区间/计数 | aclk 周期 | cpu_clk 周期 | 提交指令 | 全程序 IPC |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| dhrystone 1000 runs | **259,335 Dhrystones/s**（1.476 DMIPS/MHz） | Total ns 3,856,020 | 16,873,204 | 8,436,602 | 2,705,501 | 0.320686 |
| coremark 20 iters | **4.396180 CoreMark/MHz**（439.618025 I/s） | Total ticks 4,549,404 | 18,765,716 | 9,382,858 | 6,862,149 | 0.731350 |

> 换算口径同 §5.4/§5.7：`DMIPS/MHz = (Dhrystones_per_second / 1757) / 100`，
> `CoreMark/MHz = ITERATIONS * 1e6 / Total ticks`。
> 计时区间 IPC（dhrystone 用 §5.4 的 469.05 条/run，coremark 用 §5.6 的
> 5,507,191 条提交/窗口）分别为 **1.216** 和 **1.211**。表中的“全程序 IPC”
> 包含初始化、printf/UART 轮询，尤其 dhrystone 的 UART 轮询会随 CPU 变快而增加，
> 不能直接与计时区间 IPC 比较；benchmark 性能以 Dhrystones/s 和 CoreMark/MHz 为准。

### 5.9 新流水（IF-ID-IS-MEM-WB）与单时钟域结果

模型同步到 `exp/myCPU` 的 ID/IS 拆分版本后，chiplab 的 core/内存/timer 改成同一
时钟域（`cpu_clk` 与 `aclk` 同频，`timer_clk = aclk`）。环境与 §5.8 相同：
`BUS_DELAY=y`（seed 5570815）、dhrystone `Number_Of_Runs=1000`、
coremark `ITERATIONS=20`、`--disable-trace-comp --disable-simu-trace`。

| 程序 | 新结果 | 旧结果（§5.8） | 变化 |
| --- | ---: | ---: | ---: |
| dhrystone 1000 runs | **259,743 Dhrystones/s**（约 1.478 DMIPS/MHz） | 259,335 Dhrystones/s（1.476 DMIPS/MHz） | +0.16% |
| coremark 20 iters | **4.316091 CoreMark/MHz**（431.609 I/s，ticks=4,633,823） | 4.396180 CoreMark/MHz（439.618 I/s，ticks=4,549,404） | -1.82% |

没有出现显著性能下降：dhrystone 持平略升，coremark 约 -1.8%（主要是新流水多一级
和 ID 队列整对填充带来的少量 bubble）。若后续要追回这 1.8%，优先看 ID 队列单字填充
和 slot1 受限译码/取消整对填充限制，而不是再加前递级。

## 6. 已知限制

1. **没有 NEMU difftest**：现在只靠 UART 输出 / benchmark 自检判断正确性。
   要开逐条比对，需要给核加 `instr`、CSR 全量、GPR、异常、load/store 的抽头，
   工作量不小；`core_top.v` 里两个 `DifftestInstrCommit` 已经把框架搭好。
2. 测试台现在同时打印 `total clock (aclk)` / `total clock (cpu_clk)`，
   `instruction per cycle` 用 `cpu_clk` 周期做分母（已修正，不再是打印值的 1/2）。
   注意 Verilator 是 0 延时功能仿真，`aclk`/`cpu_clk` 的绝对周期（现在两者同频，均为 2 ns）
   只决定 trace / time-limit 的 ns 标度，不影响周期数和 IPC。
3. `dhrystone` 的 `Number_Of_Runs`、`coremark` 的 `ITERATIONS` 在
   `software/examples/*/Makefile` 里改（本仓库：dhrystone 1000、coremark 20）。
   `make soft` 只会编译“obj 目录还不存在”的程序，改完宏要先
   `rm -rf sims/verilator/run_prog/obj/<soft>_obj` 才会重新编译。
4. **随机延时（`--simu-bus-delay`）的定位**：现在保持开启，两项都通过。
   - 现象（修复前）：开延时后核执行完 `0x1c000000`、`0x1c000004`，在
     `0x1c000004` 上取到非法指令（`excp_cause_0[WB]` 的 INE 位），跳到
     `EENTRY=0`（此时 start.S 还没设 EENTRY）。
   - 根因不是核：`cpu_clk` 曾经用 `always @(posedge aclk) cpu_clk_r <= ~cpu_clk_r`
     从 aclk 分频。Verilator 会在同一次 eval 里既更新 aclk 域寄存器、又触发
     cpu_clk 域寄存器，`clk` 域采样到 `clk2` 域“沿之后”的值；真实硬件和独立
     时钟仿真不会出现。
   - 桥的保护本身是对的：`inst_read_req_r` / `inst_read_rsp_done_r` /
     `write_req_fire_r` / `write_rsp_done_r` 把 clk2 侧事件粘住一个完整 clk2
     周期，`inst_pending = _r | _w` 保证半速 clk 侧看到完成，`inst_rdata` 在
     RSP 后回落到 `ibuf`。它们的前提是 clk 沿看到 clk2 沿**之前**的值，同 delta
     分频破坏了这个前提。
   - 修复：`cpu_clk` 改为测试台独立驱动的输入（见第 3 节），和板上 PLL 模型一致；
     随机延时下 dhrystone 159,830 /s、coremark 3.404 CoreMark/MHz 均通过。
   - 附：`exp/` 里的随机延时在
     `soc_verify/soc_axi/rtl/ram_wrap/axi_wrap_ram.v`（5 位 `ram_random_mask`），
     种子来自 `confreg.v` 的 LFSR。仓库默认 `RANDOM_SEED = {7'b1010101,16'h00FF}`
     会让复位时 `no_mask` 恒 1（仿真里延时实际被关掉）；上板时种子来自拨码开关
     `led_r_n`，且两路时钟由 PLL 独立输出。若改过 config，以实际配置为准。
