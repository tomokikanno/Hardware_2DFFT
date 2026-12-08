# VHK158 HBM2e Bank / Bandwidth Benchmark Implementation & Synthesis Report (Phase 0 & Phase 1)

- **Target Device / Board**: AMD Versal HBM VHK158 (`xilinx.com:vhk158:part0:1.2`, `xcvh1582-vsva3697-2MP-e-S`)
- **Toolchain**: AMD Vivado / xsim / XSDB **2025.2** (`/tools/Xilinx/2025.2/Vivado/bin/`)
- **Clock Architecture**:
  - Data-Plane (`pl_clk_400m`): **400.0 MHz** (`2.500 ns` period) driving all 6 `hbm_bench_tg` AXI4 256-bit masters and all 6 `NOC_NMU_HBM2E` ports (`HBM00_AXI..HBM05_AXI`)
  - Control-Plane (`pl0_ref_clk`): **100.0 MHz** (`10.000 ns` period) on `CIPS M_AXI_FPD` (`PS9/MAXIGP0ACLK`, whose `-2MP` silicon Fmax limit is `350.0 MHz`), crossed cleanly into `400.0 MHz` via dual-clock `smartconnect_ctrl`

---

## 1. Deliverable Files Summary

| File | Description |
| :--- | :--- |
| `rtl/bench/hbm_bench_tg.sv` | Synthesizable 400 MHz CSR-programmable 256-bit AXI4 HBM2e traffic generator, address-keyed PRBS generator/checker, 1-clk telemetry, and simulated 2D-FFT FIFO occupancy monitor |
| `rtl/bench/hbm_bench_top.sv` | 6-port (`NUM_PORTS = 6`) benchmark top with 64 KiB AXI4-Lite CSR decoder, SLR0↔SLR1 register slices, and global synchronized `start_all` / `gbl_elapsed_cycles` |
| `rtl/bench/hbm_bench_top_wrapper.v` | Pure Verilog-2001 wrapper with `X_INTERFACE_INFO` / `X_INTERFACE_PARAMETER` attributes for zero-warning Vivado BD `create_bd_cell -type module` instantiation |
| `tb/bench/tb_hbm_bench_tg.sv` | SystemVerilog `xsim` verification suite with a bank-aware HBM2e AXI4 responder decoding `ROW_BANK_COLUMN_BGO` (`Bit[14:12]={SID,BA1,BA0}`, `Bit[29:15]=RA`, `Bit[30]=PC`) |
| `platform/vhk158_ps/build_vhk158_bench.tcl` | Repeatable Vivado 2025.2 build script (`vhk158_hbm_bench_bd`, Single-PDI Multi-MC `MC0..MC5`, `-jobs 4` synthesis, `opt_design`, reports, and optional `--pdi` build) |
| `platform/vhk158_ps/run_hbm_bench_xsdb.tcl` | Turnkey XSDB hardware script executing Phase 0 12-PC smoke test + Phase 1 Experiments 1–4 across `MC0..MC5` with live CSV export |

---

## 2. `hbm_bench_top` / `hbm_bench_tg` CSR Register Map (`0xA400_0000`, 64 KiB)

### 2.1 Global Control & Status Block (`0x0000 .. 0x0FFF`)

| Offset | Name | Access | Description |
| :--- | :--- | :---: | :--- |
| `0x0000` | `GBL_ID_VER` | RO | Magic ID `0x4842_4D31` (`"HBM1"`) |
| `0x0004` | `GBL_PORT_INFO` | RO | `{16'd400, 8'd0, 8'd6}` (`0x0190_0006`: 400 MHz, 6 ports) |
| `0x0008` | `GBL_CTRL` | W1P | `bit[0]`: `start_all` (synchronized across `GBL_PORT_MASK`), `bit[1]`: `soft_rst_all` |
| `0x000C` | `GBL_PORT_MASK` | RW | Active port bitmask `[5:0]` for `start_all` & `all_done` (default `0x3F`) |
| `0x0010` | `GBL_STATUS` | RO | `[5:0]=port_done`, `[13:8]=port_busy`, `[16]=all_done`, `[17]=any_busy`, `[23:18]=port_err` |
| `0x0014` | `GBL_ELAPSED_LO` | RO | Global synchronized elapsed cycles `[31:0]` (`start_all` → `all_done`) |
| `0x0018` | `GBL_ELAPSED_HI` | RO | Global synchronized elapsed cycles `[63:32]` |
| `0x001C` | `GBL_SCRATCH` | RW | 32-bit scratchpad register (default `0x2026_1127`) |

### 2.2 Per-Port TG Aperture (`0x1000 * (p + 1)`, `p = 0..5`: `0x1000 .. 0x6FFF`)

| Offset | Name | Access | Description |
| :--- | :--- | :---: | :--- |
| `0x000` | `TG_CTRL` | W1P | `bit[0]`: single-port `start`, `bit[1]`: `soft_rst` |
| `0x004` | `TG_STATUS` | RO | `[0]=busy`, `[1]=done`, `[2]=wr_done`, `[3]=rd_done`, `[9:8]=resp_err`, `[21:16]=wr_inflight`, `[29:24]=rd_inflight` |
| `0x008` | `TG_CFG` | RW | `[7:0]=burst_len` (`0..127`, `127`=4KiB), `[9:8]=rw_mode` (`01`=RD, `10`=WR, `11`=RW), `[11:10]=addr_mode` (`0`=2D Stride, `1`=2D-FFT XOR Bank-Swizzled, `2`=LFSR Random 4KiB), `[12]=prbs_check_en`, `[13]=xor_rd_transpose` (`1`=col-FFT `(y,x)` read order), `[21:16]=max_outstanding` (`1..32`), `[28:24]=lane_ofs` (`0..31`) |
| `0x00C` | `TG_TOTAL_BURSTS`| RW | Total bursts to issue per enabled direction |
| `0x010` | `TG_WR_BASE_LO` | RW | `wr_base_addr[31:0]` (auto-clamped so bursts never cross AXI 4 KiB boundaries) |
| `0x014` | `TG_WR_BASE_HI` | RW | `wr_base_addr[63:32]` (default: `MC_p PC0` = `0x40_0000_0000 + p*0x8000_0000`) |
| `0x018` | `TG_RD_BASE_LO` | RW | `rd_base_addr[31:0]` |
| `0x01C` | `TG_RD_BASE_HI` | RW | `rd_base_addr[63:32]` (default: `MC_p PC1` = `0x40_4000_0000 + p*0x8000_0000`) |
| `0x020` | `TG_DIMS` | RW | `{ny[15:0], nx[15:0]}` for 2D stride (`addr_mode=0`; fixed `32x32` in `addr_mode=1`) |
| `0x024` | `TG_STRIDE_X` | RW | Inner X byte stride (`0x1000`=+4KiB seq, `0x8000`=+32KiB bank conflict, `0x20000`=+128KiB std tile) |
| `0x028` | `TG_STRIDE_Y` | RW | Outer Y byte stride |
| `0x02C` | `TG_PERIOD_CYCLES`| RW | Minimum clocks per burst (`0` = 100% back-to-back stress; `1024` = 1-lane 2D-FFT rate) |
| `0x030` | `TG_STAGGER_CYCLES`| RW | Startup phase offset in clocks after `start` / `start_all` |
| `0x034` | `TG_PRBS_SEED` | RW | Deterministic address-keyed 256-bit PRBS seed |
| `0x038` | `TG_RAND_MASK` | RW | Random 4 KiB window mask for `addr_mode=2` (default `0x0FFF_F000` = 256 MiB) |
| `0x080..084` | `TM_ELAPSED` | RO | 64-bit active elapsed clock cycles (`@ 400 MHz`) |
| `0x088..08C` | `TM_WR_BEATS` | RO | 64-bit `WVALID && WREADY` beat count (`× 32 B` = bytes written) |
| `0x090..094` | `TM_RD_BEATS` | RO | 64-bit `RVALID && RREADY` beat count (`× 32 B` = bytes read) |
| `0x098` | `TM_AW_STALL` | RO | 32-bit `AWVALID && !AWREADY` stall cycles |
| `0x09C` | `TM_W_STALL` | RO | 32-bit `WVALID && !WREADY` stall cycles |
| `0x0A0` | `TM_AR_STALL` | RO | 32-bit `ARVALID && !ARREADY` stall cycles |
| `0x0A4 / 0A8`| `TM_WR_LAT_MIN/MAX`| RO | Per-burst `AW` handshake → `B` handshake min / max latency (cycles) |
| `0x0AC..0B0` | `TM_WR_LAT_SUM` | RO | 64-bit sum of write burst latencies (`sum / total_bursts` = exact mean latency) |
| `0x0B4 / 0B8`| `TM_RD_LAT_MIN/MAX`| RO | Per-burst `AR` handshake → `RLAST` handshake min / max latency (cycles) |
| `0x0BC..0C0` | `TM_RD_LAT_SUM` | RO | 64-bit sum of read burst latencies |
| `0x0C4` | `TM_PRBS_ERR_CNT` | RO | 32-bit readback PRBS mismatch beat count (`0` = bit-exact pass) |
| `0x0C8` | `TM_SIM_WR_FIFO_MAX`| RO | Peak simulated 2D-FFT Write FIFO fill in 256b words (`+1` word / 8 clks, `-1` on `WVALID && WREADY`) |
| `0x0CC` | `TM_RESP_ERR_CNT` | RO | `{16'd0, rresp_err_cnt[7:0], bresp_err_cnt[7:0]}` |

---

## 3. Exact Vivado 2025.2 `axi_noc` HBM2e Properties & Single-PDI Multi-MC Setup

Inspection of Vivado 2025.2 IP definitions (`axi_noc_v1_1` and `noc_hbm_subcore_v1_0`) revealed three critical Tcl configuration rules on `xcvh1582`:

1. **Unlocking Independent Per-MC Settings**:
   `CONFIG.HBM_AUTO_POPULATE {no}` **must** be set on `axi_noc_0`; otherwise Vivado's XGUI callback overwrites `HBM_CHNL1_CONFIG .. HBM_CHNL5_CONFIG` with `HBM_CHNL0_CONFIG`.
2. **Connecting Each `HBM_NMU` (`HBM0i_AXI`) to Both `PC0` and `PC1` of `MC_i`**:
   Each channel `MC_i` exposes `HBM${i}_PORT0..PORT3` (`PORT0/PORT1` → `PC0`, `PORT2/PORT3` → `PC1`). Setting `CONFIG.CONNECTIONS` on `HBM0i_AXI` to `{HBM${i}_PORT0 {read_bw 5000 write_bw 5000 ...} HBM${i}_PORT2 {read_bw 5000 write_bw 5000 ...}}` maps both 1 GiB Pseudo-Channels into `m{i}_axi` while staying within the NoC compiler's `16,000 MB/s` per-NMU bandwidth budget (note: QoS `read_bw`/`write_bw` reserves NoC VCs without throttling hardware transfers when `NMU_*_USR_LIMIT` is disabled).
3. **Exact `USER_DEFINED_ADDRESS_MAP` Bit-Position Math on `MC5`**:
   Each Pseudo-Channel has 30 address bits (`Bit[29:0]`), where `Bit[4:0]` is fixed to `NC,NA[3:0]` (32B beat), `Bit[5]=BG0`, `Bit[10:6]=CA[5:1]`, `Bit[11]=BG1`. That leaves `Bit[29:12]` (18 bits = `15RA + 1SID + 2BA`).
   - To place `{SID, BA1, BA0}` at **exact `Bit[19:17]`** (matching `+128 KiB = 1 << 17` tile stride), `Bit[16:12]` requires **5** Row bits (`RA4..RA0`) and `Bit[29:20]` requires **10** Row bits (`RA14..RA5`), yielding the exact string **`10RA-1SID-2BA-5RA-1BG-5CA-1BG`** (note `12RA-1SID-2BA-3RA-...` would place `{SID,BA1,BA0}` at `Bit[17:15]`).
   - Architectural trade-off verified by bit inspection: moving `{SID,BA1,BA0}` to `Bit[19:17]` makes `+128 KiB` writes bank-interleaved, **but puts `RA4..RA0` at `Bit[16:12]`**, which turns `+4 KiB` (`Bit[12]`) column-FFT reads into 100% same-bank Row Conflicts! By contrast, **XOR Bank-Swizzling (`((x<<5)|(y^x^lane_ofs))<<12`)** under standard `ROW_BANK_COLUMN_BGO` achieves 8-bank-set rotation on **both** row-strip writes and column-strip reads simultaneously.

### Verified `MC0 .. MC5` Configuration Matrix (`reports/axi_noc_hbm_mc_configs.rpt`)

| Port / MC | NoC Address Range (`PC0` / `PC1`) | `PRE_DEFINED_ADDRESS_MAP` | `Bit[29:12]` Mapping | `REORDER_EN` | `REFRESH_MODE` |
| :--- | :--- | :--- | :--- | :---: | :--- |
| `m0_axi` → `MC0` | `0x40_0000_0000` / `0x40_4000_0000` | `ROW_BANK_COLUMN_BGO` | `RA[14:0], SID, BA1, BA0` | `FALSE` | `ALL_BANK_REFRESH` |
| `m1_axi` → `MC1` | `0x40_8000_0000` / `0x40_C000_0000` | `ROW_BANK_COLUMN_BGO` | `RA[14:0], SID, BA1, BA0` | **`TRUE`** (`COH=TRUE`) | `ALL_BANK_REFRESH` |
| `m2_axi` → `MC2` | `0x41_0000_0000` / `0x41_4000_0000` | `ROW_BANK_COLUMN_BGO` | `RA[14:0], SID, BA1, BA0` | `FALSE` | **`SINGLE_BANK_REFRESH`** |
| `m3_axi` → `MC3` | `0x41_8000_0000` / `0x41_C000_0000` | `ROW_BANK_COLUMN` *(non-BGO)* | `SID, RA[14:0], BG1, BG0` (`Bit[11:10]=BA1:0`) | `FALSE` | `ALL_BANK_REFRESH` |
| `m4_axi` → `MC4` | `0x42_0000_0000` / `0x42_4000_0000` | `ROW_BANK_COLUMN_BA2` | `SID, RA[14:0], BG1, BA1` (`Bit[11]=BA0`) | `FALSE` | `ALL_BANK_REFRESH` |
| `m5_axi` → `MC5` | `0x42_8000_0000` / `0x42_C000_0000` | `USER_DEFINED_ADDRESS_MAP` | `RA[14:5], SID, BA1, BA0, RA[4:0]` | `FALSE` | `ALL_BANK_REFRESH` |

---

## 4. `xsim` Simulation Verification Results (`tb/bench/tb_hbm_bench_tg.sv`)

Executed with Vivado Simulator 2025.2 (`xvlog`, `xelab`, `xsim -R`, runtime `3.3 s`, 0 warnings, 0 errors):

| Test Case | Configuration (`@ 400 MHz`) | Bank Mask | Cycles | Effective BW | W Stall | Avg / Max Burst Lat | `sim_wr_fifo_max` | PRBS Err |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Test 0a/0b** | CSR ID + Misaligned `0xFE0` 4KiB Clamp | — | — | — | — | — | — | **PASS** (0 boundary violations) |
| **Test 1a (Hit)** | Single-Beat Read (`+4 KiB` stride) | `0xFF` | — | — | — | **40 cyc** (`min`) | — | `0` |
| **Test 1a (Miss)**| Single-Beat Read (`+32 KiB` same-bank) | `0x01` | — | — | — | **60 cyc** (`+20 cyc`) | — | `0` |
| **Test 1b** | **4 MiB Full Frame (`32x32` tiles) XOR Write + Transposed Col-Order Readback** | `0xFF` | `131k` | `12.79 GB/s` | `0` | — | — | **`0` / 131,072 beats** |
| **Test 1c** | Single-Bit HBM Fault Injection Self-Check | — | — | — | — | — | — | **`1` (detected)** |
| **Test 2 (Std)** | **Standard 2D-FFT Write (`+128 KiB`, 64 tiles)** | **`0x01` (1/8)** | `9,494` | **`11.04 GB/s`** | `1,227` | `1119.6 / 1197 cyc` | **`9` words** | `0` |
| **Test 2 (XOR)** | **XOR Bank-Swizzled Write (`addr_mode=1`, 64 tiles)** | **`0xFF` (8/8)** | `8,234` | **`12.73 GB/s`** | **`7`** | `970.8 / 1057 cyc` | **`4` words** | `0` |
| **Test 3 (Same)** | Simultaneous R+W on Shared `PC0` (`32` tiles×2) | `0xFF` | `9,246` | **`11.34 GB/s`** | — | — | — | `0` |
| **Test 3 (Split)**| **Simultaneous R+W Split `PC0(W)` / `PC1(R)`** | `0xFF` | `4,138` | **`25.34 GB/s`** | — | — | — | `0` |
| **Test 4 (`start_all`)**| **6-Port Synchronized `MC0..MC5` Duplex R+W + PRBS** | `0xFF`×6 | `4,202` | **`149.73 GB/s`** | — | — | — | **`0` across all 6 ports** |

---

## 5. VHK158 Vivado 2025.2 Synthesis, Placement & 400 MHz Timing Results

### 5.1 Timing Summary (`xcvh1582-vsva3697-2MP-e-S`, `-jobs 4`)

All timing constraints are **100% MET** (`0` failing endpoints) across Post-Synthesis, Post-Opt, and Multi-SLR Post-Place + PhysOpt:

| Stage | `pl_clk_400m` (`400.0 MHz`, `2.500 ns`) WNS | TNS (`400 MHz`) | Failing Endpoints | `clk_pl_0` (`100 MHz`) WNS | `100→400 MHz` CDC WNS | WPWS / TPWS | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Post-Synthesis** (`synth_1`) | **`+0.124 ns`** | `0.000 ns` | `0 / 75,986` | `+6.940 ns` | `+2.224 ns` | `+0.250 / 0.000 ns` | **MET** |
| **Post-Opt** (`opt_design`) | **`+0.124 ns`** | `0.000 ns` | `0 / 74,397` | `+6.940 ns` | `+2.224 ns` | `+0.250 / 0.000 ns` | **MET** |
| **Post-Place + PhysOpt** | **`+0.029 ns`** | `0.000 ns` | `0 / 74,702` | `+6.303 ns` | `+0.662 ns` | `+0.250 / 0.000 ns` | **MET** |

> **Key Versal `-2MP` Multi-SLR Design Findings for Phase 3–5 (2D-FFT Core Integration)**:
> 1. **`PS9/MAXIGP0ACLK` Fmax Limit**: On `-2MP` silicon, CIPS `M_AXI_FPD` has `Min Period = 2.857 ns` (`350.0 MHz`). Clocking `M_AXI_FPD` at `100 MHz` (`pl0_ref_clk`) and using a 2-clock `SmartConnect` (`aclk=100 MHz`, `aclk1=400 MHz`) eliminates pulse-width violations while keeping the PL core on a single `400 MHz` clock.
> 2. **SLR0 ↔ SLR1 Partitioning**: On `xcvh1582`, CIPS resides in `SLR0` while all HBM2e controllers (`MC0..MC15`) and `NOC_NMU_HBM2E` ports reside at the top of `SLR1`. Inserting dedicated per-port CSR/reset pipeline registers (`dont_touch` / `shreg_extract = "no"` in `hbm_bench_top.sv`) lets Vivado place each 256-bit @ 400 MHz engine locally inside `SLR1` directly below its `NOC_NMU_HBM2E`.

### 5.2 Resource Utilization (`reports/post_synth_utilization.rpt` & `post_synth_hierarchical_util.rpt`)

| Resource | `hbm_bench_0` (6 Ports Total) | `smartconnect_ctrl` | Total Design Used | `xcvh1582` Available | Utilization % |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **CLB LUTs** | `22,793` (`~3,799`/port) | `825` | **`23,659`** | `1,753,984` | **`1.35%`** |
| — Logic LUTs | `21,785` | `822` | `22,646` | `1,753,984` | `1.29%` |
| — LUTRAMs (32-deep FIFOs) | `1,008` (`168`/port) | `0` | `1,008` | `876,992` | `0.11%` |
| **CLB Registers (FFs)** | `19,121` (`~3,187`/port) | `1,987` | **`21,194`** | `3,507,968` | **`0.60%`** |
| **Block RAM (`RAMB36E5`)** | `0` | `0` | **`0`** | `2,541` | **`0.00%`** |
| **UltraRAM (`URAM288`)** | `0` | `0` | **`0`** | `1,301` | **`0.00%`** |
| **DSP Slices (`DSP58`)** | `0` | `0` | **`0`** | `7,392` | **`0.00%`** |
| **HBM2e Controllers (`HBM_MC`)**| — | — | **`6`** (`MC0..MC5`, 12 PCs) | `16` | **`37.50%`** |
| **HBM NoC Ports (`NOC_NMU_HBM2E`)**| — | — | **`6`** (`HBM00..HBM05_AXI`) | `64` | **`9.38%`** |

---

## 6. Hardware PDI Generation & XSDB Benchmark Execution Procedure

1. **Generate Hardware PDI (when ready to flash VHK158)**:
   ```bash
   /tools/Xilinx/2025.2/Vivado/bin/vivado -mode batch \
     -source /mnt/work/shuto/VHK158/platform/vhk158_ps/build_vhk158_bench.tcl \
     -tclargs --pdi
   ```
   Outputs `/mnt/work/shuto/VHK158/platform/vhk158_ps/vhk158_hbm_bench.pdi` and `.xsa`.

2. **Execute Automated Experiments 1–4 & Export CSV over USB-JTAG**:
   Set VHK158 `SW1` to JTAG boot mode (`0000`, per UG1611), connect USB-C JTAG, power on, and run:
   ```bash
   /tools/Xilinx/2025.2/Vivado/bin/xsdb \
     /mnt/work/shuto/VHK158/platform/vhk158_ps/run_hbm_bench_xsdb.tcl
   ```
   Results are logged to `/mnt/work/shuto/VHK158/platform/vhk158_ps/hbm_bench_results.csv`.
