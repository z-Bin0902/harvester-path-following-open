# J1 报告：冻结 MHE-MPC

所属“MHE 自适应控制系统／核心系统补齐”。按 [J1 协议](../../docs/MHE_MPC_FREEZE_J1_PROTOCOL.md) 执行，`conclusion_allowed=false`。

## 1. 结论

**MHE-MPC 已冻结，配置为 C1 的 MPG。** 冻结记录见 [docs/MHE_MPC_FREEZE.md](../../docs/MHE_MPC_FREEZE.md)。

| 步骤 | 结果 |
|---|---|
| 提取配置 | C1 的 140 份 MHE 声明去掉失配等级字段后完全一致；MPG 只多 `mpc_weight_schedule`（constant，g=2），全部相同；`run_context` 全部相同 |
| 回归 `mp5h_k4_s16` | 用当前 src、C1 声明原样，五组记录与 C1 最大差 0 |
| 回归 `mpg_k3_s01` | 同上，最大差 0 |
| 判据 1：回归 | 通过 |
| 判据 2：280 条安全 | 通过（280/280）；`mp5h_k3_s16` 按用户同意的处理，以 H1 `mp5h_ode15s_1ms` 代替 |
| 判据 3：MPG 相对 MP5H | 通过（K0–K4：−5.3%、−5.4%、−6.1%、−5.5%、−5.8%） |

代替后的对比（只报告）：

| 对比 | K0 | K1 | K2 | K3 | K4 |
|---|---|---|---|---|---|
| MPG 相对 FG | −0.5% | +0.7% | −14.6% | −20.2%（C1 为 −16.9%） | −23.2% |
| MP5H 相对 F | −1.6% | −0.7% | −19.0% | −24.6%（C1 为 −21.3%） | −29.4% |

## 2. 核验

- 受保护文件 3416 个，改动 0。本包没有改 src、Plant 或参数，运行期间 src 不变。
- 冻结时哈希：`src/` 加 `init_pfcs18_params.m` 共 229 个文件，聚合 SHA-256 `d9f5fdb6…892d81`，逐文件清单见 `src_hashes.json`。
- MATLAB 账本 274 / 600 s，没有重跑。

## 3. 披露

- K3 平均值中，`mp5h_k3_s16` 一条用 ode15s 1 ms 算，其余都是原设置（ode15s 0.01 s）。
- 冻结配置不包含 E1、F1 的修正开关，也不包含 D2、E2、H1 的诊断开关。这些开关默认关闭，回归已证明默认行为与 C1 一致。

## 4. 产物

- `extract/frozen_config.json`：冻结配置与各失配等级设置；
- `reg_mp5h_k4_s16/`、`reg_mpg_k3_s01/`：回归记录；
- `criteria.json`、`src_hashes.json`、`src_hashes_aggregate.json`；
- `protected_check.json`、`run_summary.json`、`matlab_ledger.json`。
