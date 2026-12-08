# Phase 1/2 Golden Fixed-Point 2D-FFT & HBM2e Tile-Transpose Model Report

- **Target Devices**: Versal HBM VHK158 (`xcvh1582-vsva3697-2MP-e-S`) & Alveo V80 (`xcv80-lsva4737-2MHP-e-S`)
- **Clock / Throughput Target**: `aclk = 400 MHz`, 1 sample/clk/lane (`1024 x 1024 = 1,048,576 clk/frame = 2.621 ms`, **381.47 fps/lane**)
- **Reference IP**: AMD LogiCORE FFT `xfft_v9_1` (PG109) Pipelined Streaming I/O (`C_ARCH=3`), 16-bit signed Re + 16-bit signed Im (`{im[15:0], re[15:0]}`) & Versal Integrated HBM2e Controller `noc_hbm_subcore_v1_0` (PG313)

---

## 1. Bit-Level Data Conventions & PG109 Exactness Verification

| Boundary / Interface | Width | Bit Layout (MSB → LSB) | Description |
| :--- | :---: | :--- | :--- |
| **Sample Word** | 32-bit | `{im[15:0], re[15:0]}` | Two's-complement signed `int16` Q1.15 (`[-32768, +32767]`), matching `xfft_v9_1` `s_axis_data_tdata` |
| **Stage 1 / Stage 4 URAM Word** | 64-bit | `{sample_odd[31:0], sample_even[31:0]}` | 2 adjacent horizontal (Stage 1) or vertical (Stage 4) samples packed into `4 x URAM288` (`16,384 x 64-bit`) |
| **Stage 2 / Stage 3 AXI4 Beat** | 256-bit | `{sample7[31:0], ..., sample0[31:0]}` | 8 vertical samples of column `c` (`r = 8j .. 8j+7`); `128 beats = 4 KiB` (`LEN=127, SIZE=5, INCR`) |
| **PG109 `SCALE_SCH[9:0]`** | 10-bit | `{S4[1:0], S3[1:0], S2[1:0], S1[1:0], S0[1:0]}` | Stage `0` shift is in LSBs `[1:0]`; e.g. `scale_sch=[2,2,2,1,1]` = `10'b01_01_10_10_10` (`0x16A`) |

- **Bit-Exactness Cross-Check**: `fft2d_fixed_model.py` (`twiddle_mode="pg109"`, `rounding="convergent"`) was verified directly against AMD's Vivado 2025.2 `libIp_xfft_v9_1_bitacc_cmodel.so` (`C_ARCH=3, C_INPUT_WIDTH=16, C_TWIDDLE_WIDTH=16, C_HAS_SCALING=1, C_HAS_BFP=0, C_HAS_ROUNDING=1`), achieving **0 LSB difference (100.0% bit-identical output)** across random complex test vectors. Both PG109 `Q1.15` (`round(cos/sin * 2^15)` clipped to `[-32768, 32767]`) and symmetric `round(cos/sin * (2^15 - 1))` twiddle quantizations are supported and benchmarked below.

---

## 2. 1024×1024 Fixed-Point 2D-FFT Accuracy Benchmarks (`fft2d_fixed_model.py`)

### 2.1 Fixed Scaling Schedule Sweep across 4 Canonical 1024×1024 Test Patterns
*(Convergent Rounding, PG109 16-bit Twiddles; `scale_sch = [S0, S1, S2, S3, S4]` from Stage 0 to Stage 4)*

| Scaling Schedule (`[S0..S4]`) | PG109 Hex | Test Pattern | Complex SQNR (dB) | Complex PSNR (dB) | Magnitude PSNR (dB) | Stage Overflows |
| :--- | :---: | :--- | ---: | ---: | ---: | ---: |
| **`[2, 2, 2, 2, 2]`** (`1/1024` / 1D) | `0x2AA` | (a) 2D Delta Impulse | 0.00 *(1/N² underflow)* | 0.00 | 0.00 | **0** |
| **`[2, 2, 2, 2, 2]`** (`1/1024` / 1D) | `0x2AA` | (b) 2D Complex Sinusoid | **44.69** | **103.93** | **105.01** | **0** |
| **`[2, 2, 2, 2, 2]`** (`1/1024` / 1D) | `0x2AA` | (c) Band-limited Random Field | 30.50 | **49.12** | **52.13** | **0** |
| **`[2, 2, 2, 2, 2]`** (`1/1024` / 1D) | `0x2AA` | (d) Synthetic RGBD Fresnel | 29.01 | **48.89** | **51.31** | **0** |
| **`[2, 2, 2, 2, 1]`** (`1/512` / 1D) | `0x1AA` | (c) Band-limited Random Field | 39.14 | **57.76** | **60.37** | **0** |
| **`[2, 2, 2, 2, 1]`** (`1/512` / 1D) | `0x1AA` | (d) Synthetic RGBD Fresnel | 38.04 | **57.92** | **60.86** | **0** |
| **`[2, 2, 2, 1, 1]`** (`1/256` / 1D) | `0x16A` | (c) Band-limited Random Field | **48.28** | **66.89** | **68.77** | **0** |
| **`[2, 2, 2, 1, 1]`** (`1/256` / 1D) | `0x16A` | (d) Synthetic RGBD Fresnel | **48.55** | **68.42** | **71.43** | **0** |
| **`[2, 2, 1, 1, 1]`** (`1/128` / 1D) | `0x15A` | (a) 2D Delta Impulse | 13.12 | 13.12 | 17.21 | **0** |
| **`[2, 2, 1, 1, 1]`** (`1/128` / 1D) | `0x15A` | (c) Band-limited Random Field | **58.23** | **76.85** | **78.32** | **0** |
| **`[2, 2, 1, 1, 1]`** (`1/128` / 1D) | `0x15A` | (d) Synthetic RGBD Fresnel | **59.37** | **79.25** | **82.26** | **0** |
| `[1, 2, 2, 2, 2]` *(S0=1 front-loaded)* | `0x2A9` | (d) Synthetic RGBD Fresnel | 13.54 | 33.41 | 36.30 | 2,189 *(S0 ovf!)* |
| `[1, 1, 2, 2, 2]` *(S0=1 front-loaded)* | `0x2A5` | (d) Synthetic RGBD Fresnel | 3.59 | 23.47 | 26.11 | 21,925 *(S0 ovf!)* |
| `[1, 1, 1, 1, 1]` (`1/32 = 1/√N`) | `0x155` | (a) 2D Delta Impulse | **35.84** | **35.84** | **38.81** | **0** |
| `[1, 1, 1, 1, 1]` (`1/32 = 1/√N`) | `0x155` | (d) Synthetic RGBD Fresnel | -1.33 | 18.54 | 21.13 | 93,481 *(ovf!)* |

**Key Hardware Scaling Findings (All Well Above Kwon et al.'s `25.97 dB` Baseline)**:
1. **Unconditional Overflow-Free Schedule (`[2, 2, 2, 2, 2]`, `0x2AA`)**: Guarantees **zero overflow** even for full-scale coherent CW plane waves (`103.93 dB` PSNR, `44.69 dB` SQNR) while already achieving **`48.89 dB` complex PSNR (`51.31 dB` magnitude PSNR)** on Synthetic RGBD Fresnel (**+22.9 dB above Kwon et al.'s `25.97 dB`**).
2. **Stage-Ordering Rule for Holographic / Fresnel Schedules (`[2, 2, 2, 1, 1] = 0x16A` and `[2, 2, 1, 1, 1] = 0x15A`)**:
   - Placing `1`-bit shifts in **Stage 0** (`[1, 1, 2, 2, 2]`) overflows immediately on full-scale inputs (`21,925` overflows, `3.59 dB` SQNR) because the first Radix-4 butterfly sums 4 full-scale Q1.15 samples before attenuation.
   - Placing `2`-bit shifts (`÷4`) in **Stages 0–2** and `1`-bit shifts (`÷2`) in **Stages 3–4** (`[2, 2, 2, 1, 1]`, PG109 `SCALE_SCH = 10'b01_01_10_10_10 = 0x16A`) creates `-6 dB`/stage early headroom, yielding **0 overflows**, **`48.55 dB` SQNR**, and **`68.42 dB` complex PSNR (`71.43 dB` magnitude PSNR)** on Synthetic RGBD Fresnel (and **`59.37 dB` SQNR / `79.25 dB` PSNR** with `[2, 2, 1, 1, 1]`).
   - Because `s_axis_config_tdata` is runtime-programmable via AXI-Lite CSR, RTL should expose `csr_row_scale_sch[9:0]` and `csr_col_scale_sch[9:0]` defaulting to `0x2AA` (general DSP) or `0x16A` (diffraction holography).

---

### 2.2 Convergent Rounding vs. Truncation & Twiddle Quantization Comparison
*(Evaluated on `1024x1024` `(d) Synthetic RGBD Fresnel`)*

| Schedule | Rounding Mode | Twiddle Mode | Complex SQNR (dB) | Complex PSNR (dB) | Magnitude PSNR (dB) |
| :--- | :--- | :--- | ---: | ---: | ---: |
| `[2, 2, 2, 2, 2]` | **Convergent (Round-to-Even)** | `pg109` (`2^15`) | **29.01** | **48.89** | **51.31** |
| `[2, 2, 2, 2, 2]` | **Convergent (Round-to-Even)** | `sym_q15` (`2^15 - 1`) | 28.46 | 48.34 | 50.78 |
| `[2, 2, 2, 2, 2]` | Truncation (Floor) | `pg109` (`2^15`) | 23.39 | 43.27 | 46.16 |
| `[2, 2, 2, 2, 2]` | Truncation (Floor) | `sym_q15` (`2^15 - 1`) | 22.76 | 42.64 | 45.58 |
| `[2, 2, 2, 1, 1]` | **Convergent (Round-to-Even)** | `pg109` (`2^15`) | **48.55** | **68.42** | **71.43** |
| `[2, 2, 2, 1, 1]` | **Convergent (Round-to-Even)** | `sym_q15` (`2^15 - 1`) | 46.96 | 66.84 | 69.84 |
| `[2, 2, 2, 1, 1]` | Truncation (Floor) | `pg109` (`2^15`) | 43.20 | 63.07 | 66.09 |
| `[2, 2, 2, 1, 1]` | Truncation (Floor) | `sym_q15` (`2^15 - 1`) | 41.67 | 61.55 | 64.54 |

- **Convergent Rounding Gain**: Eliminates DC bias accumulation across the 10 Radix-4 stages (5 Row + 5 Col), improving SQNR and PSNR by **+5.35 to +5.62 dB** (~1 full bit of effective precision) at negligible LUT cost in `xfft_v9_1`.

---

### 2.3 Single-Step Fresnel Diffraction, 8-Bit Phase Extraction & Round-Trip 2D-IFFT

| Scaling Configuration | Forward 2D-FFT SQNR | Forward 2D-FFT PSNR | 8-bit Hologram Phase PSNR | Phase Bins Within ±1 LSB | Round-Trip 2D-IFFT Amp PSNR |
| :--- | ---: | ---: | ---: | ---: | ---: |
| Conservative `[2,2,2,2,2]` (`shift=20`) | 29.01 dB | 48.89 dB | 37.59 dB | 54.57% | 38.25 dB |
| Balanced `[2,2,2,2,1]` (`shift=18`) | 38.04 dB | 57.92 dB | 47.28 dB | 86.30% | 46.21 dB |
| **Fresnel-Optimal `[2,2,2,1,1]` (`shift=16`)** | **48.55 dB** | **68.42 dB** | **55.16 dB** | **99.79%** | **56.32 dB** |
| **High-SNR `[2,2,1,1,1]` (`shift=14`)** | **59.37 dB** | **79.25 dB** | **60.79 dB** | **100.00%** | **64.65 dB** |
| Misordered `[1,1,2,2,2]` (`S0=1` overflow) | 3.59 dB | 23.47 dB | 14.86 dB | 4.25% | 11.57 dB |

---

### 2.4 Proof & Quantification: Why Per-Row Block Floating Point (`blk_exp`) Corrupts Column FFT

In 1D-FFT applications, PG109's Block Floating Point (`C_HAS_BFP=1`) dynamically chooses an independent exponent `blk_exp[r] ∈ [0..10]` for each row `r = 0..1023`, outputting:
$$\hat{X}_{\text{row}}[r, c] = 2^{-\text{blk\_exp}[r]} \sum_{n=0}^{N-1} x[r, n] W_N^{nc}$$
Because the HBM tile transpose stores packed 32-bit `{Im[15:0], Re[15:0]}` samples and Column FFT sums vertically across rows $r = 0 \dots 1023$:
$$\hat{X}_{\text{2D}}[k_r, c] = 2^{-S_{\text{col}}} \sum_{r=0}^{N-1} \underbrace{2^{-\text{blk\_exp}[r]}}_{\text{varies with } r!} X_{\text{row}}[r, c] \, W_N^{r k_r}$$
multiplying row $r$ by a row-dependent factor $2^{-\text{blk\_exp}[r]}$ in the spatial-$r$ domain is equivalent to **convolving every column spectrum with the DFT of $2^{-\text{blk\_exp}[r]}$**, destroying phase coherence and spatial reconstruction:

| 1024×1024 Optical Scene | Row `blk_exp[r]` Range | Uniform Fixed `[2,2,2,2,2]` SQNR | Uniform Fixed `[2,2,2,1,1]` SQNR | Unnormalized Row-BFP SQNR | BFP Degradation vs. `[2,2,2,1,1]` |
| :--- | :---: | ---: | ---: | ---: | ---: |
| **Windowed RGBD Object** *(spatially varying rows)* | `0 .. 7` | 26.13 dB | **45.48 dB** | **5.99 dB** | **-39.49 dB (Corrupted)** |
| **Full-Frame RGBD Fresnel** *(disc + bars + ring)* | `2 .. 7` | 29.01 dB | **48.55 dB** | **3.27 dB** | **-45.28 dB (Corrupted)** |
| **Band-Limited Optical Field w/ Aperture** | `0 .. 6` | 24.99 dB | **41.42 dB** | **3.36 dB** | **-38.06 dB (Corrupted)** |

---

## 3. 4-Stage Cycle-Accurate & Address-Accurate Transpose Verification (`tile_transpose_sim.py`)

### 3.1 Stage-by-Stage Hardware Memory Organization & Multi-Frame Verification

| Stage | On-Chip / Off-Chip Memory | Exact Hardware Addressing Verified | 4-Frame Verification Result (`4,194,304` samples) |
| :--- | :--- | :--- | :--- |
| **Stage 1: 32-Row Strip Buffer** | `4 x URAM288` (`16,384 x 64-bit` packed) | Even strip (`y%2==0`): `{r[4:0], x[4:0], w[3:0]}`<br>Odd strip (`y%2==1`): `{x[4:0], r[4:0], w[3:0]}`<br>Port B Read on `2k`, Port A Write on `2k+1` | **0 unread overwrite hazards** (`2,113,536` 64b reads / `2,097,152` 64b writes verified cycle-by-cycle) |
| **Stage 2: Intra-Tile Transpose Write FIFO** | `8 x BRAM18` (`512 x 32-bit`/bank, 4 tile slots) | Write (1/clk): bank `k = r[2:0]`, addr `{slot[1:0], r[4:3], c[4:0]}`<br>Read (256b/clk): all 8 banks at `{slot[1:0], j[1:0], c[4:0]}` | **0 slot overflows**, `128 beats/tile` exact intra-tile column-major output |
| **Stage 3: HBM2e 2-Plane Ping-Pong** | `8 MiB / lane` (`Plane A = 4 MiB`, `Plane B = 4 MiB`) | AXI4 `LEN=127, SIZE=5, INCR` (`4 KiB`), 1024-burst `BVALID` frame barrier before plane swap | **0 4KiB boundary crossings**, **0 RAW/WAR plane collisions** across Frames `0→1→2→3` |
| **Stage 4: Read FIFO + Column-Reorder Buffer** | `4 x BRAM36` + `4 x URAM288` (`16,384 x 64-bit`) | 256b beat → 4×64b vertical pairs; Even `x`: `{y[4:0], c[4:0], w_row[3:0]}`, Odd `x`: `{c[4:0], y[4:0], w_row[3:0]}` | **0 unread overwrite hazards**, **`output_frame[f] == input_frame[f].T` exact on 4/4 frames** |

---

### 3.2 Versal HBM2e Physical 32-Bank Conflict & Effective Bandwidth Analysis

Under Vivado 2025.2 default `ROW_BANK_COLUMN_BGO` (`15RA-1SID-2BA-1BG-5CA-1BG` for `xcvh1582` / `xcv80`):
- `Bit[29:15] = RA[14:0]`, `Bit[14:12] = {SID, BA1, BA0}` (**8 bank sets**), `Bit[11] = BG1`, `Bit[10:6] = CA[5:1]`, `Bit[5] = BG0`, `Bit[4:0] = 32B beat`.
- Every `4 KiB` burst (`Bit[11:0]`) sweeps `BG0 ∈ {0,1}` (`tCCD_S` every beat) and `BG1 ∈ {0,1}` (two `2 KiB` pages), activating **4 physical banks** within a single `bank_set = Bit[14:12]`.

| Address Layout Formula | RGB Lanes (`BASE`) | `lane_ofs` | Ping-Pong PC Placement | Active Wr Banks / Strip | Active Rd Banks / Group | Back-to-Back Wr Conflict % | Back-to-Back Rd Conflict % | Single `HBM_NMU` Eff. Wr BW | Aggregate PC R+W Eff. BW | Max Lanes / NMU (`1.6 GB/s`/ln) |
| :--- | :---: | :---: | :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: |
| **Baseline PDF**: `BASE+(x<<17)+(y<<12)` | 1 (`0`) | `[0]` | Same-PC Shared | **4.0 / 32** (12.5%) | 32.0 / 32 | **96.97%** | 0.00% | 9.50 GB/s | 18.24 GB/s | 5 |
| **Baseline PDF**: `BASE+(x<<17)+(y<<12)` | 1 (`0`) | `[0]` | **PC0 / PC1 Split** | **4.0 / 32** (12.5%) | 32.0 / 32 | **96.97%** | 0.00% | 9.92 GB/s | 41.78 GB/s | 6 |
| **XOR Swizzled**: `BASE+(((x<<5)\|(y^x))<<12)` | 1 (`0`) | `[0]` | Same-PC Shared | **32.0 / 32** (100%) | 32.0 / 32 | **0.68%** | 0.68% | 12.09 GB/s | 22.93 GB/s | 7 |
| **XOR Swizzled**: `BASE+(((x<<5)\|(y^x))<<12)` | 1 (`0`) | `[0]` | **PC0 / PC1 Split** | **32.0 / 32** (100%) | 32.0 / 32 | **0.68%** | 0.68% | **12.77 GB/s** | **50.99 GB/s** | **7 (99.8% peak)** |
| **Baseline PDF**: `BASE+(x<<17)+(y<<12)` | 3 (`0,8M,16M`) | `[0,0,0]` | Same-PC Shared | **4.0 / 32** (12.5%) | 32.0 / 32 | **98.99%** | **66.69%** | 9.46 GB/s | 15.91 GB/s | 5 |
| **Baseline PDF**: `BASE+(x<<17)+(y<<12)` | 3 (`0,8M,16M`) | `[0,0,0]` | **PC0 / PC1 Split** | **4.0 / 32** (12.5%) | 32.0 / 32 | **98.99%** | **66.69%** | 9.87 GB/s | 34.34 GB/s | 6 |
| **XOR (no `lane_ofs`)** | 3 (`0,8M,16M`) | `[0,0,0]` | **PC0 / PC1 Split** | 32.0 / 32 | 32.0 / 32 | **66.92%** | **66.92%** | 10.66 GB/s | 36.53 GB/s | 6 |
| **XOR + `lane_ofs`** | 3 (`0,8M,16M`) | **`[0,1,2]`** | Same-PC Shared | **32.0 / 32** (100%) | **32.0 / 32** | **0.00%** | **0.00%** | 12.12 GB/s | 23.01 GB/s | 7 |
| **XOR + `lane_ofs` (Recommended)** | 3 (`0,8M,16M`) | **`[0,1,2]`** | **PC0 / PC1 Split** | **32.0 / 32** (100%) | **32.0 / 32** | **0.00%** | **0.00%** | **12.80 GB/s** | **51.20 GB/s** | **8 (100% peak)** |

**Why `lane_ofs = [0, 1, 2]` Achieves Literally `0.00%` Conflict in 3-Lane RGB Round-Robin**:
- Because `8 MiB = 1 << 23` only modifies `RA[8]`, 3 RGB lanes without `lane_ofs` (`[0, 0, 0]`) hit the **exact same `bank_set` with 3 different rows** back-to-back (`66.69%–66.92%` conflict even on Read!).
- Setting `lane_ofs = lane_id` (`0, 1, 2`) makes the 3 RGB bursts for tile `(x, y)` visit `(y^x)^0`, `(y^x)^1`, `(y^x)^2` (all distinct!). When `x` increments to `x+1`, `(x ^ (x+1)) & 7` is always of the form $2^k - 1 \in \{1, 3, 7\}$ and **never equals `2`**, proving algebraically and empirically that `Lane2(x)` (`^2`) **never collides** with `Lane0(x+1)` (`^{1,3,7}`) across all `3,072` Write bursts and `3,072` Read bursts (**`0 / 3071 = 0.00%` conflicts**)!

---

## 4. Golden RTL Test Vectors & Checksums (`/mnt/work/shuto/VHK158/model/vectors/`)

Generated deterministically by `python3 /mnt/work/shuto/VHK158/model/gen_test_vectors.py` (full metadata in `vectors/manifest_checksums.json`):

| Vector File | Dimensions / Format | Elements | CRC32 | SHA-256 (prefix) |
| :--- | :--- | ---: | :---: | :--- |
| `fft1d_64_in.hex` | `64 x 32b` `{im,re}` | 64 | `0x40DB752C` | `b882a3d178e4e922...` |
| `fft1d_64_out.hex` | `64 x 32b` (`sch=[2,2,2]`) | 64 | `0x323CBECA` | `1fd8c13f9e468d8f...` |
| `frame64_in_rowmajor.hex` | `64x64 x 32b` row-major | 4,096 | `0xFF38E63A` | `592c1a89fdaa8861...` |
| `frame64_after_row_fft.hex` | `64x64 x 32b` after Row FFT | 4,096 | `0x37284A4C` | `a29e671b3b761bff...` |
| `frame64_stage1_uram64.hex` | `2048 x 64b` Stage 1 URAM out | 2,048 | `0xEAE57A63` | `6460708ccf7e9df7...` |
| `frame64_stage2_axi256_beats.hex` | `512 x 256b` AXI4 Write beats | 512 beats | `0x1F3414F2` | `5266e3069c1d4095...` |
| `frame64_hbm_wr_addrs_xor.hex` | `64 x 32b` HBM Wr byte addrs | 64 | `0xFA4E392C` | `07ae6b0ca74b3a16...` |
| `frame64_hbm_rd_addrs_xor.hex` | `64 x 32b` HBM Rd byte addrs | 64 | `0x0F964553` | `01079193322b9d9d...` |
| `frame64_transposed_colmajor.hex` | `64x64 x 32b` Stage 4 col-major | 4,096 | `0xD03CD4AC` | `784aa3441ad235bc...` |
| `frame64_out_colmajor.hex` | `64x64 x 32b` Col-FFT col-major | 4,096 | `0x43928060` | `ca357025143346bc...` |
| `frame64_out_rowmajor.hex` | `64x64 x 32b` 2D-FFT natural | 4,096 | `0xE83E0864` | `4a6f989ea7f6380f...` |
| `fft1d_1024_in.hex` | `1024 x 32b` Fresnel Row 512 | 1,024 | `0xF270DC4C` | `9f3f66d386c52979...` |
| `fft1d_1024_out_sch22222.hex` | `1024 x 32b` (`sch=[2,2,2,2,2]`) | 1,024 | `0xD7D8262D` | `0708f4b80522c462...` |
| `fft1d_1024_out_sch22211.hex` | `1024 x 32b` (`sch=[2,2,2,1,1]`) | 1,024 | `0xD67EA843` | `66a055ad5cf163cd...` |
| `tile32_00_in_rowmajor.hex` | `32x32 x 32b` Tile(0,0) in | 1,024 | `0x8B640E57` | `06bd5e8ed7bdd189...` |
| `tile32_00_axi256_beats.hex` | `128 x 256b` Tile(0,0) 4KiB burst | 128 beats | `0x186584BE` | `a7271d1d7f293939...` |
| `frame1024_hbm_wr_addrs_baseline.hex` | `1024 x 32b` Baseline Wr addrs | 1,024 | `0xC85E2C38` | `b79195e7c11e3d51...` |
| `frame1024_hbm_wr_addrs_xor.hex` | `1024 x 32b` XOR Wr addrs | 1,024 | `0xC8126E3E` | `c77d27592c9bbd72...` |
| `frame1024_hbm_rd_addrs_xor.hex` | `1024 x 32b` XOR Rd addrs | 1,024 | `0x18D7B3DE` | `e4ec6b0dccb7a558...` |
| `frame1024_in_rowmajor.hex` | `1024x1024 x 32b` Fresnel input | 1,048,576 | `0xB94126FE` | `b9f75e1e7a4fd35f...` |
| `frame1024_out_colmajor_sch22222.hex` | `1024x1024 x 32b` (`0x2AA` out) | 1,048,576 | `0x1303229B` | `3c24ccb533470c7e...` |
| `frame1024_out_colmajor_sch22211.hex` | `1024x1024 x 32b` (`0x16A` out) | 1,048,576 | `0x2AC4AEAC` | `c4bff328f5602609...` |

---

## 5. Reproduction Commands

```bash
python3 /mnt/work/shuto/VHK158/model/fft2d_fixed_model.py
python3 /mnt/work/shuto/VHK158/model/tile_transpose_sim.py
python3 /mnt/work/shuto/VHK158/model/gen_test_vectors.py
```
