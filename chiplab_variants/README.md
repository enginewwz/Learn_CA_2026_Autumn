# chiplab clock/RTL variants

`chiplab_testbench` 当前恢复为 main 分支兼容的双时钟版本（core 用 `cpu_clk=aclk/2`，
core 的 AXI 桥用 `mclk=aclk`）。为便于以后测试其他实现，这里保存了三份可直接
切换的副本：

| 变体 | core RTL | 时钟 | 用途 |
| --- | --- | --- | --- |
| `main_2x` | main 分支（含 `id_alu_mul_decoder.v`、`mclk` 端口） | `cpu_clk=aclk/2`，core `mclk=aclk` | 当前 main 分支验证，2× 访存时钟 |
| `samefreq_2clk` | main 分支（含 `mclk` 端口） | `cpu_clk=aclk`，core `mclk=aclk` | 两时钟域同频率；测试保留 `mclk` 接口的其他实现 |
| `samefreq_single` | high-freq 分支（含 `decode_full.v`，无 `mclk` 端口） | 全部共用 `aclk` | 之前 ID/IS 拆分 + AXI 同频的那版实现 |

切换方法：

```bash
./chiplab_variants/switch.sh main_2x
./chiplab_variants/switch.sh samefreq_2clk
./chiplab_variants/switch.sh samefreq_single
```

脚本会把对应变体的 `IP/myCPU`、`chip/soc_demo/sim/soc_top.v`、
`sims/verilator/testbench/simu_top.v`、`testbench.cpp` 覆盖回
`chiplab_testbench`，并清掉 `run_prog/output` / `obj_dir`，下次 `make` 会重新编译。
切换只会替换变体文件，不会改 `software/`、`toolchains/`、`sims/verilator/run_prog` 等目录。

注意：`samefreq_2clk` 的 core RTL 仍是 main 分支 RTL（带 `mclk` 端口），
只是测试台让 `cpu_clk` 与 `aclk` 同频；它不等于已经改去掉 `mclk` 的
`samefreq_single`。两种用途分开保留，避免以后误用。
