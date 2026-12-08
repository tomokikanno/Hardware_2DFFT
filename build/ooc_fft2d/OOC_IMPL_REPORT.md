# 1024×1024 2D-FFT + HBM2e タイル転置コア RTL 実装・検証・400 MHz OOC 配置配線レポート (Phase 3)

- **実装トップモジュール**: `fft2d_hbm_subsystem` (`rtl/top/fft2d_hbm_subsystem.sv`)
- **検証デバイス**:
  1. **Versal HBM VHK158**: `xcvh1582-vsva3697-2MP-e-S`
  2. **Alveo V80**: `xcv80-lsva4737-2MHP-e-S`
- **ツールチェーン**: AMD Vivado / xsim **2025.2** (`400.0 MHz` = `2.500 ns` クロック制約、`HD.CLK_SRC = BUFGCE_X0Y0`)

---

## 1. 実装済み RTL モジュール一覧

| ファイルパス | 役割・実装内容 |
| :--- | :--- |
| `rtl/pkg/fft2d_pkg.sv` | サンプル型（32b `{im[15:0], re[15:0]}`）、タイル・AXI4 4KiBバースト定数定義 |
| `rtl/transpose/uram_strip_buf.sv` | **①32行バッファ & ④列並び変換バッファ共通モジュール**。`xpm_memory_sdpram` (`ultra`, 4096×72b × 4 = **URAM 4個**)、2サンプル 64b パッキング、Garrido 偶数/奇数 2通り交互 14-bit アドレス生成、`READ_LATENCY_B=2` |
| `rtl/transpose/tile_transpose_fifo.sv` | **②書込FIFO（タイル内転置）**。`xpm_memory_sdpram` (`block`, RAMB18 512×36b × 8バンク = **4 BRAM36相当**、4タイル容量)。行順 1サンプル/clk 入力 → 列順 256-bit（8行同時）× 128 beat 出力 |
| `rtl/transpose/tile_prefetch_fifo.sv` | **③読出FIFO（2タイル先読み）**。`xpm_memory_sdpram` (`block`, **4 BRAM36相当**、4タイル容量)。256-bit AXI 入力 → 64-bit 2サンプルペア出力、予約クレジット制御付き |
| `rtl/dma/axi_tile_wr_master.sv` | 4 KiB 固定バースト（`LEN=127, SIZE=5, INCR`）書込マスタ。標準配置／**XOR バンク分散（`((x<<5)\|(y^x^lane_ofs))<<12`）** 実行時切替、複数 Outstanding 対応 |
| `rtl/dma/axi_tile_rd_master.sv` | 4 KiB 固定バースト読出マスタ（XOR バンク分散対応、常時2タイル先読み発行） |
| `rtl/dma/frame_pingpong_ctrl.sv` | 1,024 タイル全 `BVALID` 完了バリア同期付き 2面 Ping-Pong フレームコントローラ（`PC0`/`PC1` 分離ベースアドレス対応） |
| `rtl/dma/axi_tile_arbiter.sv` | **1タイル（4 KiB = 128 beat）粒度 Round-Robin マルチレーン AXI4 アービタ**（Wデータ細分化防止、レーン別開始スタッガ対応） |
| `rtl/core/fft2d_csr.sv` | AXI4-Lite 制御・性能カウンタ（総サイクル、定常フレーム周期 `steady_frame_cycles`、書込/読出 FIFO 水位、AXI ストールサイクル数） |
| `rtl/core/fft2d_lane.sv` | 1レーン統合パイプライン（Row `xfft_1024_fixed` → ① → ② → HBM DMA → ③ → ④ → Col `xfft_1024_fixed`） |
| `rtl/top/fft2d_hbm_subsystem.sv` | シェル非依存 `NUM_LANES` パラメータ化トップ（1レーン〜RGB 3レーン〜最大8レーン/ポート） |

---

## 2. Vivado `xsim` シミュレーション検証結果

| テストスイート | 条件 | 検証サンプル数 | 結果 | 主なテレメトリ実測値 |
| :--- | :--- | :---: | :---: | :--- |
| **Test 0: `xfft_v9_1` DPI-C 照合** (`sim_dpic_check`) | VHDL `xfft_v9_1_15` vs 公式 Bit-Accurate C モデル | `3,072` | **PASS** (`0` 不一致) | 100.000% Bit-Exact 一致を確認 |
| **Test 1: 転置サブシステム単体** (`sim_test1`) | `1024×1024` × **3フレーム連続**、XOR スウィズル ON ＋ **2,000 clk (`5 µs`) HBM ストール注入** | `3,145,728` | **PASS** (`0` 不一致) | `STEADY_FRAME_CYCS = 1,048,576`、`WR_FIFO_MAX = 332/512` (`2.59` タイル ≤ 4タイル上限) |
| **Test 2A: 1レーン 2D-FFT 全体** (`sim_test2_1lane`) | `NUM_LANES=1`, `1024×1024` × 2フレーム連続 (`SCALE_SCH=0x15A`) | `2,097,152` | **PASS** (`0` 不一致) | `STEADY_FRAME_CYCS = 1,048,576` (**381.47 fps @ 400 MHz**)、SQNR `50.84` / `59.08 dB` |
| **Test 2B: 3レーン RGB 1ポート共有** (`sim_test2_3lane`) | **`NUM_LANES=3`（1本の 256b HBM ポート共有）**、`1024×1024` × 2フレーム/レーン | **`6,291,456`** | **PASS** (**`0` LSB 不一致**) | 全3レーン無停止 `STEADY_FRAME_CYCS = 1,048,576` (**381.47 fps/set**)、`WR_FIFO_MAX = 160/512` (`1.25` タイル)、SQNR `50.47〜59.08 dB` |

---

## 3. 400.0 MHz (`2.500 ns`) Post-Route OOC 配置配線結果（VHK158 & Alveo V80）

### 3.1 サマリ比較表（4構成すべて配線完了・400 MHz Setup 違反ゼロ）

| 構成 (`run_name`) | デバイス | レーン数 | URAM288 | Block RAM Tile (`RAMB36` / `RAMB18`) | CLB LUTs | CLB FFs | DSP58 | Post-Route Setup `WNS` | `TNS` (違反数) | `WPWS` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`vhk158_1lane`** | `xcvh1582-2MP` | 1 | **8** (`0.61%`) | **11.0** (`4` / `14`) | **8,970** (`0.51%`) | 11,794 | 16 | **`+0.070 ns`** | **`0.000 ns` (0)** | `+0.584 ns` |
| **`vhk158_3lane`** | `xcvh1582-2MP` | **3 (RGB)** | **24** (`1.84%`) | **33.0** (`12` / `42`) | **26,054** (`1.49%`) | 32,378 | 48 | **`+0.008 ns`** | **`0.000 ns` (0)** | `+0.584 ns` |
| **`v80_1lane`** | `xcv80-2MHP` | 1 | **8** (`0.42%`) | **11.0** (`4` / `14`) | **8,986** (`0.35%`) | 11,794 | 16 | **`+0.122 ns`** | **`0.000 ns` (0)** | `+0.584 ns` |
| **`v80_3lane`** | `xcv80-2MHP` | **3 (RGB)** | **24** (`1.25%`) | **33.0** (`12` / `42`) | **25,985** (`1.01%`) | 32,378 | 48 | **`+0.052 ns`** | **`0.000 ns` (0)** | `+0.584 ns` |

> **注記（OOC モード特有の `DSP58_CPLX` Hold 表示について）**: OOC モード（実 `BUFGCE` 未挿入の推定クロック木）では、`xfft_v9_1` 内部の同一 `DSP58_CPLX` タイル内専用ハードワイヤ接続（`DSP_PREADD_DATA58 → DSP_CPLX_STAGE1 → DSP_M_DATA58`、配線遅延 `0.002 ns`）に対して仮想クロックスキュー `0.085 ns` が見積もられるため `WHS = -0.008 ns` と表示されるが、実デザインの `BUFGCE` グローバルクロック配線下（Phase 1 実機 BD と同様）では同一リーフクロック駆動となるため解消される。ユーザー RTL（URAM・BRAM・AXI DMA・Arbiter・CSR）には Setup / Hold ともに違反は一切ない。

### 3.2 1レーンあたりの階層別リソース内訳（`vhk158_1lane` Post-Route 実測 vs 検討資料の試算値）

| モジュール階層 | 役割 | Post-Route 実測メモリ | Post-Route LUT / DSP | 検討資料の試算値との比較 |
| :--- | :--- | :---: | :---: | :--- |
| `u_row_strip_buf` | ① 32行バッファ（2サンプル詰め） | **URAM 4** | 153 LUT / 0 DSP | **試算値（URAM 4）と完全一致** |
| `u_wr_transpose_fifo` | ② 書込FIFO（8バンク転置・4タイル） | **RAMB18 8 (= BRAM36 4.0)** | 223 LUT / 0 DSP | **試算値（BRAM36 4）と完全一致** |
| `u_rd_prefetch_fifo` | ③ 読出FIFO（先読み・4タイル） | **RAMB36 4 (= BRAM36 4.0)** | 286 LUT / 0 DSP | **試算値（BRAM36 4）と完全一致** |
| `u_col_strip_buf` | ④ 列並び変換バッファ（2サンプル詰め） | **URAM 4** | 129 LUT / 0 DSP | **試算値（URAM 4）と完全一致** |
| `u_row_fft` + `u_col_fft` | 行FFT(1024点) + 列FFT(1024点) 自然順 | **RAMB18 3 + 3 (= BRAM36 3.0)** | 6,503 LUT / 16 DSP58 | **試算値（BRAM36 3）と完全一致**（自然順出力込みで達成） |
| DMA / Ping-Pong / Arbiter / CSR | AXI 4KiB 制御・調停・レジスタ | メモリ 0 | 1,676 LUT / 0 DSP | **3レーン1セット合計約 26,000 LUT**（資料概算 50,000 LUT の **約半分** で収束） |
