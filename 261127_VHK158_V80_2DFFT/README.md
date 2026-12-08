# Versal HBM (VHK158 / Alveo V80) 1024×1024 2D-FFT + HBM2e Tile-Transpose Package

本パッケージは、検討資料 `261108_FFT回路実装検討.pdf` に基づく **1024×1024 2次元FFT＋HBM2e タイル転置回路** の実装計画・Python Bit-True 数値／バンクモデル・SystemVerilog RTL・`xsim` テストベンチ・および **Vivado 2025.2 による VHK158 (`xcvh1582`) / Alveo V80 (`xcv80`) 400 MHz 配置配線レポート一式** をまとめたものです。

---

## ドキュメント案内（最初に読む順序）

1. **[261127_2D_FFT実装状況報告書.md](./261127_2D_FFT実装状況報告書.md)**  
   全体の実装結果サマリ、検討資料の試算値との対比、スライド27「今後の課題」4項目への技術回答（URAM 2サンプル詰め、BRAM 8バンク転置、HBM XOR バンク分散、16+16b スケーリング精度）。
2. **[build/ooc_fft2d/OOC_IMPL_REPORT.md](./build/ooc_fft2d/OOC_IMPL_REPORT.md)**  
   2D-FFT＋HBM転置コア（1レーン・RGB 3レーン）の RTL 階層別リソース内訳、`xsim` 検証結果、VHK158 / V80 双方での 400 MHz Post-Route タイミングレポート。
3. **[model/MODEL_REPORT.md](./model/MODEL_REPORT.md)**  
   PG109 完全一致固定小数点精度評価（PSNR/SQNR・Block Floating Point 破綻証明）および HBM2e 32バンク衝突・実効帯域解析。
4. **[platform/vhk158_ps/BENCH_REPORT.md](./platform/vhk158_ps/BENCH_REPORT.md)**  
   VHK158 実機向け Single-PDI Multi-MC（`MC0`〜`MC5`）HBM 帯域ベンチマーク回路仕様・レジスタマップ・400 MHz 合成／配置結果。
5. **[261127_2D_FFT実装計画.md](./261127_2D_FFT実装計画.md)**  
   Phase 0〜Phase 7 の全体ロードマップおよび学術論文・AMD 公式ドキュメント（PG313, PG109, AM007, UG1611 等）リファレンス一覧。

---

## 再現実行コマンド一覧（AMD Vivado 2025.2 + Python 3 / NumPy 環境）

### 1. Python Bit-True 固定小数点モデル & 4段転置／HBM 32バンクシミュレーション
```bash
python3 model/fft2d_fixed_model.py
python3 model/tile_transpose_sim.py
python3 model/gen_test_vectors.py
```

### 2. 2D-FFT＋HBM転置コア `xsim` シミュレーション（転置3フレーム連続＋ストール耐性、1レーン＆3レーン 2D-FFT）
```bash
export PATH=/tools/Xilinx/2025.2/Vivado/bin:$PATH
bash scripts/run_xsim_tests.sh
```

### 3. 2D-FFT＋HBM転置コア 400 MHz Out-of-Context 論理合成・配置配線（VHK158 / Alveo V80）
```bash
# VHK158 (xcvh1582): 1レーン / 3レーン(RGB)
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcvh1582-vsva3697-2MP-e-S 1 vhk158_1lane 1
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcvh1582-vsva3697-2MP-e-S 3 vhk158_3lane 1

# Alveo V80 (xcv80): 1レーン / 3レーン(RGB)
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcv80-lsva4737-2MHP-e-S 1 v80_1lane 1
vivado -mode batch -nojournal -source scripts/run_ooc_impl.tcl -tclargs xcv80-lsva4737-2MHP-e-S 3 v80_3lane 1
```

### 4. HBM2e ベンチマーク TG `xsim` 検証 & VHK158 Multi-MC (`MC0..MC5`) プロジェクト構築・実機実行
```bash
# ベンチマーク TG 単体 xsim 検証
cd tb/bench && xvlog -sv ../../rtl/bench/hbm_bench_tg.sv ../../rtl/bench/hbm_bench_top.sv tb_hbm_bench_tg.sv && xelab tb_hbm_bench_tg -s sim_bench && xsim sim_bench -R && cd ../..

# VHK158 CIPS + AXI NoC + Multi-MC HBM2e ビルド（実機用 PDI まで生成する場合は末尾に --pdi を付与）
vivado -mode batch -nojournal -source platform/vhk158_ps/build_vhk158_bench.tcl

# 実機 VHK158 JTAG 接続後の自動ベンチマークスイープ（CSV 出力）
xsdb platform/vhk158_ps/run_hbm_bench_xsdb.tcl
```
