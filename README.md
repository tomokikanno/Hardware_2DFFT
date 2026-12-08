# Hardware_2DFFT

Versal HBM（**VHK158** 評価ボード / **Alveo V80**）向けの **1024×1024 2次元FFT ＋ HBM2e タイル転置回路**です。
ホログラムの回折計算に向けた検討資料「261108_FFT回路実装検討」の方式（32×32 タイル・4 KiB バーストで HBM2e を経由して転置する）を、
Python のビット精度モデル、SystemVerilog RTL、xsim 検証、Vivado 2025.2 の 400 MHz 配置配線まで通したものです。

> **状況（2026-11-27 時点）**: シミュレーションと配置配線まで完了。**実機ではまだ動かしていません。**

## 主な結果

| 項目 | 検討資料の試算 | 実装結果 |
| :--- | :--- | :--- |
| 動作周波数 | 400 MHz | VHK158 / V80 とも 400 MHz で配線収束（3レーン WNS +0.008 / +0.052 ns） |
| 1レーンのメモリ | URAM 8、BRAM36 10〜11 | URAM 8、BRAM36 11 |
| RGB 3レーンの LUT | 約 50,000 | 25,985（V80 の約 1%） |
| 処理速度 | 1,048,576 clk/frame（381 fps） | 同値で無停止動作を xsim で確認 |
| 数値精度（16+16 bit） | — | スケーリング `0x16A` で複素 PSNR 68.4 dB。AMD FFT C モデルと 0 LSB 一致 |
| HBM バンク分散 | — | 標準番地では書込が 32 バンク中 4 バンクに集中 → XOR 3 ゲートで全 32 バンクに分散 |

詳しくは [docs/261127_2D_FFT実装状況報告書.md](docs/261127_2D_FFT実装状況報告書.md) を参照してください。

## ディレクトリ構成

```
.
├── docs/                    実装状況報告書・実装計画（Phase 0〜7、参考文献）
├── model/                   Python ビット精度モデル・転置/HBM バンク解析・テストベクタ（MODEL_REPORT.md）
│   └── vectors/             RTL 検証用のゴールデンベクタ（$readmemh 形式）
├── rtl/                     合成可能な SystemVerilog
│   ├── pkg/                 共通パッケージ（fft2d_pkg）
│   ├── transpose/           URAM ストリップバッファ・タイル転置 FIFO・プリフェッチ FIFO
│   ├── dma/                 AXI タイル読み書きマスタ・アービタ・Ping-Pong 制御
│   ├── core/                CSR・FFT レーン
│   ├── top/                 最上位 fft2d_hbm_subsystem
│   └── bench/               HBM 帯域ベンチマーク用トラフィックジェネレータ
├── tb/                      xsim テストベンチ（core/: 2D-FFT・転置、bench/: HBM ベンチ）
├── scripts/                 FFT IP 生成・xsim 一括実行・OOC 配置配線
├── build/ooc_fft2d/         VHK158 / V80 × 1・3 レーンの配置配線レポートとシミュレーションログ（OOC_IMPL_REPORT.md）
└── platform/vhk158_ps/      VHK158 実機 HBM ベンチのビルド・計測スクリプトとレポート（BENCH_REPORT.md）
```

## ドキュメント（読む順）

1. [docs/261127_2D_FFT実装状況報告書.md](docs/261127_2D_FFT実装状況報告書.md) — 全体の結果、試算との比較、検討資料「今後の課題」への回答
2. [build/ooc_fft2d/OOC_IMPL_REPORT.md](build/ooc_fft2d/OOC_IMPL_REPORT.md) — 階層別リソース、xsim 結果、400 MHz タイミング
3. [model/MODEL_REPORT.md](model/MODEL_REPORT.md) — 固定小数点精度（PSNR/SQNR）と HBM2e 32 バンク解析
4. [platform/vhk158_ps/BENCH_REPORT.md](platform/vhk158_ps/BENCH_REPORT.md) — VHK158 Multi-MC HBM 帯域ベンチの仕様と結果
5. [docs/261127_2D_FFT実装計画.md](docs/261127_2D_FFT実装計画.md) — Phase 0〜7 のロードマップと参考文献

検討資料の PDF（`261108_FFT回路実装検討.pdf`）はリポジトリに含まれていません。置く場合は `docs/` に入れると報告書内のリンクがつながります。

## 実行方法

すべてリポジトリのルートで実行します。

### 必要なもの

- Python 3 + NumPy（モデル）
- AMD Vivado / xsim 2025.2、`xcvh1582` / `xcv80` のデバイスサポート（シミュレーション・合成）

Vivado のインストール先は既定で `/tools/Xilinx/2025.2` です。別の場所なら `XILINX_ROOT` で指定してください（`scripts/run_xsim_tests.sh`）。

### 1. Python モデル

```bash
python3 model/fft2d_fixed_model.py     # 固定小数点 2D-FFT の精度評価
python3 model/tile_transpose_sim.py    # 4段転置と HBM 32 バンクの解析
python3 model/gen_test_vectors.py      # model/vectors/ のゴールデンベクタを再生成
```

### 2. xsim 回帰テスト（転置 3 フレーム＋ストール耐性、1・3 レーンの 2D-FFT）

```bash
XILINX_ROOT=/tools/Xilinx/2025.2 bash scripts/run_xsim_tests.sh
```

### 3. 400 MHz OOC 合成・配置配線

```bash
# VHK158 (xcvh1582): 1レーン / 3レーン(RGB)
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcvh1582-vsva3697-2MP-e-S 1 vhk158_1lane 1
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcvh1582-vsva3697-2MP-e-S 3 vhk158_3lane 1

# Alveo V80 (xcv80): 1レーン / 3レーン(RGB)
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcv80-lsva4737-2MHP-e-S 1 v80_1lane 1
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcv80-lsva4737-2MHP-e-S 3 v80_3lane 1
```

結果は `build/ooc_fft2d/<run_name>/` に出力されます。

### 4. HBM 帯域ベンチマーク（VHK158）

```bash
# トラフィックジェネレータ単体の xsim
(cd tb/bench && xvlog -sv ../../rtl/bench/hbm_bench_tg.sv ../../rtl/bench/hbm_bench_top.sv tb_hbm_bench_tg.sv \
  && xelab tb_hbm_bench_tg -s sim_bench && xsim sim_bench -R)

# CIPS + AXI NoC + Multi-MC HBM2e デザインのビルド（実機用 PDI まで作る場合は -tclargs --pdi）
vivado -mode batch -nojournal -source platform/vhk158_ps/build_vhk158_bench.tcl

# 実機を JTAG 接続して自動計測（CSV 出力）
xsdb platform/vhk158_ps/run_hbm_bench_xsdb.tcl
```

## 次のステップ

1. VHK158 実機で HBM 帯域を計測（MC0〜MC5、標準番地 vs XOR 分散、PC0/PC1 分離）
2. VHK158 実機で RGB 3 レーンの 2D-FFT を連続動作させ、400 MHz・381 fps と Bit-Exact 出力を確認
3. 多セット並列化（4〜30 RGB セット）、CPM5 QDMA 統合、Alveo V80 への展開
