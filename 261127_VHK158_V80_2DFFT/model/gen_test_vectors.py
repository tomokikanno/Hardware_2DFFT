#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Deterministic Golden Hex Test Vector Generator for Phase 3/4 RTL Cross-Checking
Target platforms: Versal HBM VHK158 (xcvh1582) / Alveo V80 (xcv80)

Couples fft2d_fixed_model.py and tile_transpose_sim.py end-to-end:
  Row 1D-FFT -> Stage 1..4 Cycle-Accurate HBM Tile Transpose -> Column 1D-FFT
and emits $readmemh-compatible deterministic hex vectors + SHA-256/CRC32 manifest in:
  /mnt/work/shuto/VHK158/model/vectors/

Generates:
  1. Compact 64x64 (TILE=8x8) full stage-by-stage golden vectors (fast RTL regression)
  2. Full 1024x1024 (TILE=32x32=4KiB) 1D, single-tile 128-beat AXI256, HBM address trace,
     and full-frame 1,048,576-sample input/output golden vectors + stage checksums.
"""

import os
import sys
import json
import time
import zlib
import hashlib
import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

import fft2d_fixed_model as f2d
import tile_transpose_sim as tts


# ---------------------------------------------------------------------------
# Fast $readmemh Hex Writers + Checksum Helpers
# ---------------------------------------------------------------------------

def array_checksums(arr):
    """Compute little-endian byte CRC32 and SHA-256 of a contiguous NumPy array."""
    raw = np.ascontiguousarray(arr).tobytes()
    crc = zlib.crc32(raw) & 0xFFFFFFFF
    sha = hashlib.sha256(raw).hexdigest()
    return {
        "crc32_hex": "0x{:08X}".format(crc),
        "sha256": sha,
        "num_elements": int(arr.size),
        "word_bits": int(arr.dtype.itemsize * 8),
    }


def write_hex_u32(filepath, arr_u32):
    """Write 1D uint32 array as 8-hex-digit uppercase lines ($readmemh compatible)."""
    flat = np.asarray(arr_u32, dtype=np.uint32).reshape(-1)
    chunk = 65536
    with open(filepath, "w") as fp:
        for i in range(0, flat.size, chunk):
            sub = flat[i : i + chunk]
            fp.write("\n".join("{:08X}".format(int(v)) for v in sub))
            fp.write("\n")
    return array_checksums(flat)


def write_hex_u64(filepath, arr_u64):
    """Write 1D uint64 array as 16-hex-digit uppercase lines ({sample1[31:0], sample0[31:0]})."""
    flat = np.asarray(arr_u64, dtype=np.uint64).reshape(-1)
    with open(filepath, "w") as fp:
        fp.write("\n".join("{:016X}".format(int(v)) for v in flat))
        fp.write("\n")
    return array_checksums(flat)


def write_hex_axi256(filepath, beats_u32):
    """
    Write (num_beats, 8) uint32 array as 64-hex-digit 256-bit AXI4 beats:
      {lane7[31:0], lane6[31:0], ..., lane1[31:0], lane0[31:0]} (MSB on left, lane0 in [31:0]).
    """
    b = np.asarray(beats_u32, dtype=np.uint32).reshape(-1, 8)
    lines = []
    for row in b:
        # MSB..LSB = row[7]..row[0]
        lines.append("".join("{:08X}".format(int(row[7 - k])) for k in range(8)))
    with open(filepath, "w") as fp:
        fp.write("\n".join(lines))
        fp.write("\n")
    info = array_checksums(b)
    info["num_beats_256b"] = int(b.shape[0])
    return info


# ---------------------------------------------------------------------------
# Deterministic Stimulus Builders
# ---------------------------------------------------------------------------

def build_deterministic_64x64():
    """
    Deterministic 64x64 complex stimulus combining:
      - Coherent 2D complex sinusoids
      - Off-origin delta peak
      - Band-limited pseudo-random optical speckle
    """
    n = 64
    rng = np.random.RandomState(64064)
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float64)
    tone1 = 0.45 * np.exp(1j * 2.0 * np.pi * (3.0 * yy / n + 5.0 * xx / n))
    tone2 = 0.25 * np.exp(1j * (2.0 * np.pi * (-7.0 * yy / n + 11.0 * xx / n) + 0.4))
    speck = (rng.randn(n, n) + 1j * rng.randn(n, n)) * 0.08
    z = np.clip(np.real(tone1 + tone2 + speck), -0.95, 0.95) + 1j * np.clip(
        np.imag(tone1 + tone2 + speck), -0.95, 0.95
    )
    z[3, 9] = 0.90 - 0.40j
    return f2d.float_to_q15(z, full_scale=32767.0)


def generate_all_vectors(out_dir=None):
    if out_dir is None:
        out_dir = os.path.join(THIS_DIR, "vectors")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    t0 = time.time()
    manifest = {
        "project": "Versal HBM VHK158 / Alveo V80 1024x1024 2D-FFT + HBM2e Tile Transpose",
        "sample_packing": "{im[15:0], re[15:0]} (uint32, Re in [15:0] signed Q1.15, Im in [31:16] signed Q1.15)",
        "uram64_packing": "{sample_odd[31:0], sample_even[31:0]} (uint64)",
        "axi256_packing": "{sample7[31:0], ..., sample0[31:0]} (256-bit beat, 8 samples/beat, 128 beats=4KiB/tile)",
        "fft_ip_reference": "AMD LogiCORE FFT xfft_v9_1 (PG109) Pipelined Streaming I/O, Convergent Rounding, Q1.15 Twiddles",
        "files": {},
        "stage_checksums_1024": {},
    }

    # =======================================================================
    # PART A: Compact 64x64 (TILE = 8, scale_sch = [2, 2, 2]) Vector Suite
    # =======================================================================
    re64_in, im64_in = build_deterministic_64x64()
    w64_in = f2d.pack_complex32(re64_in, im64_in)
    sch64 = [2, 2, 2]

    # 1. Single 64-pt 1D-FFT vector (Row 0)
    r64_1d_out, i64_1d_out, m64_1d = f2d.fft1d_fixed(re64_in[0], im64_in[0], scale_sch=sch64)
    assert m64_1d["overflow_count"] == 0
    manifest["files"]["fft1d_64_in.hex"] = write_hex_u32(
        os.path.join(out_dir, "fft1d_64_in.hex"), w64_in[0]
    )
    manifest["files"]["fft1d_64_out.hex"] = write_hex_u32(
        os.path.join(out_dir, "fft1d_64_out.hex"), f2d.pack_complex32(r64_1d_out, i64_1d_out)
    )

    # 2. Full 64x64 Row FFT -> 4-Stage Cycle-Accurate Transpose -> Col FFT
    row64_re, row64_im, row64_m = f2d.fft1d_fixed(re64_in, im64_in, scale_sch=sch64)
    assert row64_m["overflow_count"] == 0
    w64_after_row = f2d.pack_complex32(row64_re, row64_im)

    # Pass 4 frames (Frame 0 = w64_after_row, Frames 1..3 = rotated variants) through Stage 1..4 sim
    frames64_4 = np.stack([
        w64_after_row,
        np.roll(w64_after_row, 7, axis=0),
        np.roll(w64_after_row, 13, axis=1),
        w64_after_row[::-1, ::-1],
    ], axis=0)
    tr64_u32_4, sim64_stats = tts.simulate_transpose_pipeline(
        frames64_4, tile_size=8, hbm_layout="xor", lane_ofs=0, capture_intermediate=True
    )
    w64_transposed = tr64_u32_4[0]  # shape (64 cols, 64 rows)
    assert np.array_equal(w64_transposed, w64_after_row.T)

    tr64_re, tr64_im = f2d.unpack_complex32(w64_transposed)
    col64_re, col64_im, col64_m = f2d.fft1d_fixed(tr64_re, tr64_im, scale_sch=sch64)
    assert col64_m["overflow_count"] == 0
    w64_out_colmajor = f2d.pack_complex32(col64_re, col64_im)
    w64_out_rowmajor = np.ascontiguousarray(w64_out_colmajor.T)

    # Cross-check 0-LSB match against direct fft2d_fixed()
    ref64_re, ref64_im, _ = f2d.fft2d_fixed(re64_in, im64_in, sch64, sch64)
    assert np.array_equal(w64_out_rowmajor, f2d.pack_complex32(ref64_re, ref64_im)), "64x64 e2e mismatch!"

    s1_words64 = np.concatenate(sim64_stats["captured"]["frame0_s1_uram_words"], axis=0)
    s2_beats64 = np.concatenate(sim64_stats["captured"]["frame0_hbm_beats"], axis=0)

    manifest["files"]["frame64_in_rowmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_in_rowmajor.hex"), w64_in
    )
    manifest["files"]["frame64_after_row_fft.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_after_row_fft.hex"), w64_after_row
    )
    manifest["files"]["frame64_stage1_uram64.hex"] = write_hex_u64(
        os.path.join(out_dir, "frame64_stage1_uram64.hex"), s1_words64
    )
    manifest["files"]["frame64_stage2_axi256_beats.hex"] = write_hex_axi256(
        os.path.join(out_dir, "frame64_stage2_axi256_beats.hex"), s2_beats64
    )
    manifest["files"]["frame64_hbm_wr_addrs_xor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_hbm_wr_addrs_xor.hex"),
        np.array(sim64_stats["hbm_wr_addr_trace"], dtype=np.uint32),
    )
    manifest["files"]["frame64_hbm_rd_addrs_xor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_hbm_rd_addrs_xor.hex"),
        np.array(sim64_stats["hbm_rd_addr_trace"], dtype=np.uint32),
    )
    manifest["files"]["frame64_transposed_colmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_transposed_colmajor.hex"), w64_transposed
    )
    manifest["files"]["frame64_out_colmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_out_colmajor.hex"), w64_out_colmajor
    )
    manifest["files"]["frame64_out_rowmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame64_out_rowmajor.hex"), w64_out_rowmajor
    )

    # =======================================================================
    # PART B: Full-Frame 1024x1024 (TILE = 32 = 4KiB) Golden Vector & Checksum Set
    # =======================================================================
    pats1024 = f2d.generate_test_patterns(n=1024, seed=20261127)
    pat_fres = pats1024["d_rgbd_fresnel"]
    re1024_in = pat_fres["re_i16"]
    im1024_in = pat_fres["im_i16"]
    w1024_in = f2d.pack_complex32(re1024_in, im1024_in)

    sch_cons = [2, 2, 2, 2, 2]  # 1/1024 per 1D (PG109 SCALE_SCH = 10'b10_10_10_10_10 = 0x2AA)
    sch_opt = [2, 2, 2, 1, 1]   # 1/256  per 1D (PG109 SCALE_SCH = 10'b01_01_10_10_10 = 0x16A)

    # 1. Single 1024-pt 1D-FFT golden line vectors (Row 512 = center line of RGBD Fresnel)
    r1k_c, i1k_c, m1k_c = f2d.fft1d_fixed(re1024_in[512], im1024_in[512], scale_sch=sch_cons)
    r1k_o, i1k_o, m1k_o = f2d.fft1d_fixed(re1024_in[512], im1024_in[512], scale_sch=sch_opt)
    assert m1k_c["overflow_count"] == 0 and m1k_o["overflow_count"] == 0

    manifest["files"]["fft1d_1024_in.hex"] = write_hex_u32(
        os.path.join(out_dir, "fft1d_1024_in.hex"), w1024_in[512]
    )
    manifest["files"]["fft1d_1024_out_sch22222.hex"] = write_hex_u32(
        os.path.join(out_dir, "fft1d_1024_out_sch22222.hex"), f2d.pack_complex32(r1k_c, i1k_c)
    )
    manifest["files"]["fft1d_1024_out_sch22211.hex"] = write_hex_u32(
        os.path.join(out_dir, "fft1d_1024_out_sch22211.hex"), f2d.pack_complex32(r1k_o, i1k_o)
    )

    # 2. Full 1024x1024 Pipeline Execution Coupled with 4-Stage Cycle-Accurate HBM Transpose Sim
    row1k_re_o, row1k_im_o, rm_o = f2d.fft1d_fixed(re1024_in, im1024_in, scale_sch=sch_opt)
    assert rm_o["overflow_count"] == 0
    w1024_after_row_opt = f2d.pack_complex32(row1k_re_o, row1k_im_o)

    # Run 4-frame 1024x1024 transpose (Frame 0 = Synthetic RGBD Fresnel after Row FFT,
    # Frame 1 = Band-limited Random, Frame 2 = Sinusoid, Frame 3 = Delta Impulse)
    frames1024_4 = np.stack([
        w1024_after_row_opt,
        f2d.pack_complex32(pats1024["c_bandlimited_random"]["re_i16"], pats1024["c_bandlimited_random"]["im_i16"]),
        f2d.pack_complex32(pats1024["b_complex_sinusoid"]["re_i16"], pats1024["b_complex_sinusoid"]["im_i16"]),
        f2d.pack_complex32(pats1024["a_delta_impulse"]["re_i16"], pats1024["a_delta_impulse"]["im_i16"]),
    ], axis=0)

    tr1024_xor_4, sim1024_xor = tts.simulate_transpose_pipeline(
        frames1024_4, tile_size=32, hbm_layout="xor", lane_ofs=0, capture_intermediate=True
    )
    _, sim1024_base = tts.simulate_transpose_pipeline(
        frames1024_4[:2], tile_size=32, hbm_layout="baseline", lane_ofs=0, capture_intermediate=False
    )

    w1024_transposed_opt = tr1024_xor_4[0]
    assert np.array_equal(w1024_transposed_opt, w1024_after_row_opt.T)

    tr1k_re_o, tr1k_im_o = f2d.unpack_complex32(w1024_transposed_opt)
    col1k_re_o, col1k_im_o, cm_o = f2d.fft1d_fixed(tr1k_re_o, tr1k_im_o, scale_sch=sch_opt)
    assert cm_o["overflow_count"] == 0
    w1024_out_colmajor_opt = f2d.pack_complex32(col1k_re_o, col1k_im_o)

    # Also compute conservative [2,2,2,2,2] 1024x1024 output (col-major hardware output order)
    out1k_re_c, out1k_im_c, m2d_c = f2d.fft2d_fixed(
        re1024_in, im1024_in, sch_cons, sch_cons, return_transposed=True
    )
    assert m2d_c["total_overflows"] == 0
    w1024_out_colmajor_cons = f2d.pack_complex32(out1k_re_c, out1k_im_c)

    # Verify 0-LSB match between coupled (Row FFT + Stage1..4 Transpose Sim + Col FFT) and fft2d_fixed()
    ref1k_re_o, ref1k_im_o, _ = f2d.fft2d_fixed(
        re1024_in, im1024_in, sch_opt, sch_opt, return_transposed=True
    )
    assert np.array_equal(w1024_out_colmajor_opt, f2d.pack_complex32(ref1k_re_o, ref1k_im_o))

    # Write single 32x32 Tile (0,0) unit-test vectors (1024 samples -> 128 x 256-bit AXI beats = 4 KiB)
    tile00_rowmajor = w1024_after_row_opt[0:32, 0:32]
    tile00_beats = sim1024_xor["captured"]["frame0_hbm_beats"][0]  # (128, 8)
    manifest["files"]["tile32_00_in_rowmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "tile32_00_in_rowmajor.hex"), tile00_rowmajor
    )
    manifest["files"]["tile32_00_axi256_beats.hex"] = write_hex_axi256(
        os.path.join(out_dir, "tile32_00_axi256_beats.hex"), tile00_beats
    )

    # Write 1024-burst HBM address traces (Baseline vs XOR Swizzled)
    manifest["files"]["frame1024_hbm_wr_addrs_baseline.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_hbm_wr_addrs_baseline.hex"),
        np.array(sim1024_base["hbm_wr_addr_trace"], dtype=np.uint32),
    )
    manifest["files"]["frame1024_hbm_wr_addrs_xor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_hbm_wr_addrs_xor.hex"),
        np.array(sim1024_xor["hbm_wr_addr_trace"], dtype=np.uint32),
    )
    manifest["files"]["frame1024_hbm_rd_addrs_xor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_hbm_rd_addrs_xor.hex"),
        np.array(sim1024_xor["hbm_rd_addr_trace"], dtype=np.uint32),
    )

    # Write full 1024x1024 (1,048,576-line) golden frame input & column-major 2D-FFT output vectors
    manifest["files"]["frame1024_in_rowmajor.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_in_rowmajor.hex"), w1024_in
    )
    manifest["files"]["frame1024_out_colmajor_sch22222.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_out_colmajor_sch22222.hex"), w1024_out_colmajor_cons
    )
    manifest["files"]["frame1024_out_colmajor_sch22211.hex"] = write_hex_u32(
        os.path.join(out_dir, "frame1024_out_colmajor_sch22211.hex"), w1024_out_colmajor_opt
    )

    # Record stage-by-stage full 1024x1024 checksums in manifest
    s1_1024_words = np.concatenate(sim1024_xor["captured"]["frame0_s1_uram_words"], axis=0)
    s2_1024_beats = np.concatenate(sim1024_xor["captured"]["frame0_hbm_beats"], axis=0)
    manifest["stage_checksums_1024"] = {
        "0_input_rowmajor": array_checksums(w1024_in),
        "1_after_row_fft_sch22211": array_checksums(w1024_after_row_opt),
        "2_stage1_uram64_words": array_checksums(s1_1024_words),
        "3_stage2_hbm_axi256_beats": array_checksums(s2_1024_beats),
        "4_stage4_transposed_colmajor": array_checksums(w1024_transposed_opt),
        "5_final_col_fft_colmajor_sch22211": array_checksums(w1024_out_colmajor_opt),
        "5_final_col_fft_colmajor_sch22222": array_checksums(w1024_out_colmajor_cons),
    }

    manifest_path = os.path.join(out_dir, "manifest_checksums.json")
    with open(manifest_path, "w") as fp:
        json.dump(manifest, fp, indent=2, sort_keys=True)

    elapsed = time.time() - t0
    print("=" * 96)
    print("Generated {} Golden RTL Hex Test Vector Files in {}".format(len(manifest["files"]), out_dir))
    print("=" * 96)
    for fname, info in sorted(manifest["files"].items()):
        print("{:<42s} | {:>9,d} words ({:>3d}b) | CRC32={} | SHA256={}...".format(
            fname, info["num_elements"], info["word_bits"], info["crc32_hex"], info["sha256"][:16]
        ))
    print("-" * 96)
    print("[PASS] End-to-end RowFFT -> 4-Stage Transpose -> ColFFT 0-LSB verified in {:.2f}s!".format(elapsed))
    return manifest


if __name__ == "__main__":
    generate_all_vectors()
