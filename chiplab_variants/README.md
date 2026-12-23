# chiplab clock/RTL variants

`chiplab_testbench` 当前是 `lane_swap` 变体（core 用
`cpu_clk=aclk/2`，core 的 AXI 桥用 `mclk=aclk`）。为便于以后测试其他实现，
这里保存了多份可直接切换的副本：

| 变体 | core RTL | 时钟 | 用途 |
| --- | --- | --- | --- |
| `main_2x` | main 分支（含 `id_alu_mul_decoder.v`、`mclk` 端口） | `cpu_clk=aclk/2`，core `mclk=aclk` | 当前 main 分支验证，2× 访存时钟 |
| `lane_swap` | main + ALU/MUL/branch 与 load/store 的 lane swap，含同 pair WAW、branch miss 的 swap-aware flush；MUL 用 4×DSP48E1 计算；ID→MEM single-pair skid；纯按序、无 id_inject/CQ | `cpu_clk=aclk/2`，core `mclk=aclk` | 当前特性：保留 lane swap、branch+mem swap 和 MUL 乘积换槽；branch/redirect 仍由 ID 的 br_pend 在下一拍完成，branch 若在 skid 中则由 skid 侧的 flush 信息执行，不会错误 flush 更老的 MEM；skid 满时用上一拍寄存的 stall[MEM] 背压 ID，skid 为空时 ID 正常发射；slot1 的 MUL 结果有独立保持寄存器和 valid 标志，进入 MEM 首拍后锁存，避免新指令进 skid 时覆盖仍在 MEM 的乘积；已移除整个受控乱序单元、WAW kill 与 8 项 commit queue；debug 直接从 WB 按程序序输出 |
| `samefreq_2clk` | main 分支（含 `mclk` 端口） | `cpu_clk=aclk`，core `mclk=aclk` | 两时钟域同频率；测试保留 `mclk` 接口的其他实现 |
| `samefreq_single` | high-freq 分支（含 `decode_full.v`，无 `mclk` 端口） | 全部共用 `aclk` | 之前 ID/IS 拆分 + AXI 同频的那版实现 |
| `refcore` | `ref-core/myCPU` 参考核 + 行为级 cache BRAM 模型 | 全部共用 `aclk` | 静态分析/性能对照实验（参考核不支持 `cacop`，chiplab 启动代码需要临时打补丁） |

切换方法：

```bash
./chiplab_variants/switch.sh main_2x
./chiplab_variants/switch.sh lane_swap
./chiplab_variants/switch.sh samefreq_2clk
./chiplab_variants/switch.sh samefreq_single
./chiplab_variants/switch.sh refcore
```

脚本会把对应变体的 `IP/myCPU`、`chip/soc_demo/sim/soc_top.v`、
`sims/verilator/testbench/simu_top.v`、`testbench.cpp` 覆盖回
`chiplab_testbench`，并清掉 `run_prog/output` / `obj_dir`，下次 `make` 会重新编译。
切换只会替换变体文件，不会改 `software/`、`toolchains/`、`sims/verilator/run_prog` 等目录。

注意：`samefreq_2clk` 的 core RTL 仍是 main 分支 RTL（带 `mclk` 端口），
只是测试台让 `cpu_clk` 与 `aclk` 同频；它不等于已经改去掉 `mclk` 的
`samefreq_single`。两种用途分开保留，避免以后误用。
