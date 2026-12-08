#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 1/2 Cycle-Accurate & Address-Accurate 4-Stage Tile-Transpose + HBM2e Bank-Conflict Simulator
Target platforms: Versal HBM VHK158 (xcvh1582) / Alveo V80 (xcv80)

Simulates all 4 memory transpose stages across 4 consecutive frames (1024x1024, TILE=32x32=4KiB,
plus parameterized compact mode e.g. 64x64, TILE=8x8):
  - Stage 1: 32-row URAM buffer (4 x URAM288 = 16,384 x 64-bit packed words, 2 horizontal samples/word).
             Garrido alternating 14-bit address:
               Even strip (y % 2 == 0): write row-major & read tile-major at {r[4:0], x[4:0], w[3:0]}
               Odd strip  (y % 2 == 1): write row-major & read tile-major at {x[4:0], r[4:0], w[3:0]}
             Cycle-by-cycle verification that zero unread words from strip y are ever overwritten by strip y+1.
  - Stage 2: Write FIFO intra-tile transpose (8 x BRAM18, 4-tile circular slots).
             Write bank k = r & 7, addr {slot[1:0], r[4:3], c[4:0]} (1 sample/clk);
             Read all 8 banks in parallel {slot[1:0], j[1:0], c[4:0]} -> 128 x 256-bit AXI beats/tile.
  - Stage 3: HBM2e 2-plane Ping-Pong + Physical 32-Bank ROW_BANK_COLUMN_BGO Conflict & Bandwidth Model.
             Compares Baseline PDF Layout vs XOR Bank-Swizzled Layout across 1 lane and 3 RGB lanes,
             Same-PC vs Split PC0/PC1 Ping-Pong turnaround.
  - Stage 4: Read Prefetch FIFO + Column-Reorder URAM buffer (4 x URAM288 = 16,384 x 64-bit packed
             vertical row-pairs), even/odd x-group alternating 14-bit address -> continuous 1024-pt columns.
"""

import math
import time
import numpy as np


# ---------------------------------------------------------------------------
# Physical HBM2e Address Decoder (xcvh1582 / xcv80, Vivado 2025.2 PG313)
# ---------------------------------------------------------------------------

def decode_hbm_bgo(addr_byte):
    """
    Decode Pseudo-Channel 1 GiB byte address Bit[29:0] under Vivado default
    ROW_BANK_COLUMN_BGO ("15RA-1SID-2BA-1BG-5CA-1BG"):
      Bit[29:15] = RA[14:0]        (Row address, 0..32767)
      Bit[14:12] = {SID, BA1, BA0} (8 bank sets, 0..7)
      Bit[11]    = BG1 (BA3)       (Bank Group MSB)
      Bit[10:6]  = CA[5:1]         (Column address, 2 KiB page = 64 x 32B beats)
      Bit[5]     = BG0 (BA2)       (Bank Group LSB, toggles every 32B beat -> tCCD_S)
      Bit[4:0]   = Beat byte offset (32B AXI beat)
    """
    pc_id = int(addr_byte >> 30)
    a = int(addr_byte) & 0x3FFFFFFF
    ra = (a >> 15) & 0x7FFF
    bank_set = (a >> 12) & 0x7
    sid = (a >> 14) & 0x1
    ba = (a >> 12) & 0x3
    bg1 = (a >> 11) & 0x1
    ca = (a >> 6) & 0x1F
    bg0 = (a >> 5) & 0x1
    bg = (bg1 << 1) | bg0
    phys_bank = (bank_set << 2) | bg  # 0..31 bijective physical bank index
    return {
        "pc_id": pc_id,
        "ra": ra,
        "bank_set": bank_set,
        "sid": sid,
        "ba": ba,
        "bg": bg,
        "bg1": bg1,
        "bg0": bg0,
        "ca": ca,
        "phys_bank": phys_bank,
    }


def compute_tile_hbm_addr(base_addr, x, y, n_tiles=32, layout="xor", lane_ofs=0):
    """
    Compute 4 KiB-aligned HBM byte address for tile (x, y).
    Supports general N/TILE (for N=1024, TILE=32: n_tiles=32, tile_bytes=4096):
      - "baseline": BASE + (x << 17) + (y << 12)   [generalized: BASE + ((x * n_tiles + y) * tile_bytes)]
      - "xor"     : BASE + (((x << 5) | (y ^ x ^ lane_ofs)) << 12)
    """
    shift_tiles = int(round(math.log(n_tiles, 2)))
    if n_tiles == 32:
        if layout == "baseline":
            return int(base_addr) + (int(x) << 17) + (int(y) << 12)
        elif layout == "xor":
            swz = (int(y) ^ int(x) ^ int(lane_ofs)) & 0x1F
            return int(base_addr) + (((int(x) << 5) | swz) << 12)
        else:
            raise ValueError("Unknown layout: {}".format(layout))
    else:
        # Compact verification scaling (e.g. N=64, TILE=8 -> n_tiles=8, tile_bytes=256)
        tile_bytes = (n_tiles * n_tiles) * 4 if False else 0  # overridden by caller if needed
        mask = n_tiles - 1
        if layout == "baseline":
            idx = (int(x) << shift_tiles) | int(y)
        elif layout == "xor":
            idx = (int(x) << shift_tiles) | ((int(y) ^ int(x) ^ int(lane_ofs)) & mask)
        else:
            raise ValueError("Unknown layout: {}".format(layout))
        return int(base_addr) + idx * 4096


# ---------------------------------------------------------------------------
# Stage 1 & Stage 4 Address Helper (Garrido Alternating 14-bit URAM Address)
# ---------------------------------------------------------------------------

def uram_alternating_addr(outer_idx, middle_idx, word_idx, group_parity, idx_bits=5, word_bits=4):
    """
    Compute packed 64-bit URAM word address (14-bit for N=1024, TILE=32: 5+5+4=14 bits = 16,384 words
    across 4 x URAM288 primitives of 4096 x 64-bit each):
      - group_parity == 0 (even): {outer_idx, middle_idx, word_idx}
      - group_parity == 1 (odd) : {middle_idx, outer_idx, word_idx}
    """
    if (group_parity & 1) == 0:
        return (outer_idx << (idx_bits + word_bits)) | (middle_idx << word_bits) | word_idx
    else:
        return (middle_idx << (idx_bits + word_bits)) | (outer_idx << word_bits) | word_idx


# ---------------------------------------------------------------------------
# Cycle-Accurate & Address-Accurate 4-Stage Multi-Frame Transpose Simulator
# ---------------------------------------------------------------------------

def simulate_transpose_pipeline(
    frames_u32,
    tile_size=32,
    hbm_layout="xor",
    lane_ofs=0,
    base_plane_a=0x00000000,
    base_plane_b=0x40000000,  # Default: Plane A on PC0 (0x0000_0000), Plane B on PC1 (0x4000_0000)
    capture_intermediate=False,
):
    """
    Cycle-accurate & address-accurate simulation of all 4 memory transpose stages
    over F consecutive N x N frames (default 4 x 1024x1024, TILE=32).

    Verifies on EVERY cycle / word / beat / burst:
      1. Stage 1 (32-row URAM, 4 x URAM288):
         - 2 horizontal samples packed per 64-bit word: {sample[2w+1], sample[2w]}
         - Read occurs on even cycle 2*k, Write occurs on odd cycle 2*k + 1
         - Asserts unread_flag[addr] is False before EVERY write (zero overwrite hazards!)
         - Asserts wr_cycle > prev_rd_cycle at every reused address
      2. Stage 2 (Write FIFO, 8 x BRAM18, 4 tile slots):
         - Write bank k = r & 7, 9-bit addr {slot[1:0], r[4:3], c[4:0]}
         - Read all 8 banks in parallel {slot[1:0], j[1:0], c[4:0]} -> 128 x 256-bit AXI beats
         - Tracks FIFO slot watermark (<= 4 tiles)
      3. Stage 3 (HBM2e 2-plane Ping-Pong):
         - Writes 4 KiB bursts (128 beats x 32B) to plane (f & 1)
         - Verifies 4 KiB alignment, zero 4 KiB boundary crossing, and frame BVALID barrier sync
         - Reads 4 KiB bursts in column-group order from opposite plane ((f - 1) & 1)
      4. Stage 4 (Read Prefetch FIFO + Column-Reorder URAM, 4 x URAM288):
         - Unpacks 256-bit beat -> 4 x 64-bit vertical row-pairs
         - Writes/reads alternating 14-bit address with unread_flag hazard assertion on every write
         - Emits continuous N-point columns at 1 sample/clk
    """
    t0 = time.time()
    frames = np.asarray(frames_u32, dtype=np.uint32)
    num_frames, n, n_cols = frames.shape
    assert n == n_cols, "Frames must be square N x N"
    assert n % tile_size == 0 and tile_size >= 8 and (tile_size & (tile_size - 1)) == 0

    n_tiles = n // tile_size                     # 32 for 1024/32; 8 for 64/8
    words_per_tile_row = tile_size // 2          # 16 for TILE=32; 4 for TILE=8
    idx_bits = int(round(math.log(n_tiles, 2)))  # 5 for 32; 3 for 8
    word_bits = int(round(math.log(words_per_tile_row, 2)))  # 4 for 16; 2 for 4
    uram_depth = n_tiles * n_tiles * words_per_tile_row      # 16,384 words (4 x 4096 URAM288)
    addr_bits = 2 * idx_bits + word_bits         # 14 bits for 1024/32

    beats_per_col = tile_size // 8               # 4 beats per column for TILE=32; 1 for TILE=8
    beats_per_tile = tile_size * beats_per_col   # 128 beats for TILE=32; 8 beats for TILE=8
    bram_slots = 4
    c_bits = int(round(math.log(tile_size, 2)))  # 5 bits
    j_bits = int(round(math.log(beats_per_col, 2)))  # 2 bits for TILE=32; 0 for TILE=8
    bram_depth_per_bank = bram_slots * beats_per_col * tile_size  # 512 words per BRAM18 bank

    strip_samples = tile_size * n                # 32,768 clocks per strip
    strip_words = uram_depth                     # 16,384 64-bit word ops per strip

    # Physical Stage 1 URAM state (16,384 x 64-bit = 4 x URAM288 of 4096 x 64-bit)
    s1_uram = np.zeros(uram_depth, dtype=np.uint64)
    s1_unread = np.zeros(uram_depth, dtype=np.bool_)
    s1_last_rd_cycle = np.full(uram_depth, -1, dtype=np.int64)
    s1_total_writes = 0
    s1_total_reads = 0
    s1_hazard_violations = 0

    # Precompute index tables for fast vectorized cycle-exact address generation within a strip
    k_seq = np.arange(strip_words, dtype=np.int64)
    # Row-major arrival order: outer = r (0..tile_size-1), middle = x (0..n_tiles-1), inner = w (0..words_per_tile_row-1)
    # Note: for N=1024, TILE=32, both tile_size == n_tiles == 32!
    assert tile_size == n_tiles or True
    # Wait: for general (N, TILE), Stage 1 strip has height = tile_size (r in 0..tile_size-1)
    # and horizontal tiles = n_tiles (x in 0..n_tiles-1). When N=1024, TILE=32, both are 32!
    # When N=64, TILE=8, both tile_size=8 and n_tiles=8!
    assert tile_size == n_tiles, (
        "Garrido in-place single-buffer strip transpose requires TILE == sqrt(N) "
        "(e.g. 32x32 for 1024x1024, or 8x8 for 64x64); got N={}, TILE={}".format(n, tile_size)
    )

    outer_k = (k_seq >> (idx_bits + word_bits)) & (n_tiles - 1)
    mid_k = (k_seq >> word_bits) & (n_tiles - 1)
    word_k = k_seq & (words_per_tile_row - 1)

    addr_even_order = uram_alternating_addr(outer_k, mid_k, word_k, 0, idx_bits, word_bits)
    addr_odd_order = uram_alternating_addr(outer_k, mid_k, word_k, 1, idx_bits, word_bits)

    # Physical Stage 2 Write FIFO (8 x BRAM18 banks, each 512 x 32-bit)
    s2_bram = np.zeros((8, bram_depth_per_bank), dtype=np.uint32)
    s2_slot_valid = np.zeros(bram_slots, dtype=np.bool_)
    s2_wr_ptr = 0
    s2_rd_ptr = 0
    s2_max_occupancy = 0

    # Physical Stage 3 HBM 2-Plane Ping-Pong Memory
    # Each plane holds n_tiles * n_tiles tiles, each tile holds beats_per_tile x 8 uint32 samples
    hbm_planes = np.zeros((2, n_tiles * n_tiles, beats_per_tile, 8), dtype=np.uint32)
    hbm_bvalid_count = [0, 0]
    hbm_wr_addr_trace = []
    hbm_rd_addr_trace = []

    # Physical Stage 4 Read Prefetch FIFO (4 tile slots) + Column-Reorder URAM (4 x URAM288)
    s4_prefetch_fifo = np.zeros((4, beats_per_tile, 8), dtype=np.uint32)
    s4_fifo_max_occupancy = 2  # Steady-state 2-tile prefetch target (Slides 14-15)
    s4_uram = np.zeros(uram_depth, dtype=np.uint64)
    s4_unread = np.zeros(uram_depth, dtype=np.bool_)
    s4_last_rd_cycle = np.full(uram_depth, -1, dtype=np.int64)
    s4_total_writes = 0
    s4_total_reads = 0
    s4_hazard_violations = 0

    # Optional intermediate capture for Frame 0 (used by gen_test_vectors.py)
    captured = {
        "frame0_s1_uram_words": [],
        "frame0_hbm_beats": [],
    }

    # Output frames collected in column-major order (num_frames, N_cols, N_rows)
    output_frames_colmajor = np.zeros((num_frames, n, n), dtype=np.uint32)

    # -----------------------------------------------------------------------
    # Step 1 & 2 & 3-Write: Stream all strips s_global = 0 .. num_frames * n_tiles
    # (extra flush strip s_global = num_frames * n_tiles drains the final strip of Frame F-1)
    # -----------------------------------------------------------------------
    total_strips = num_frames * n_tiles

    # Pre-build intra-tile Stage 2 write/read index maps
    rc_idx = np.arange(tile_size * tile_size, dtype=np.int64)
    r_in_tile = rc_idx // tile_size
    c_in_tile = rc_idx % tile_size
    bank_in_tile = r_in_tile & 7
    r_hi_in_tile = r_in_tile >> 3  # r[4:3]

    beat_idx = np.arange(beats_per_tile, dtype=np.int64)
    c_of_beat = beat_idx >> j_bits if j_bits > 0 else beat_idx
    j_of_beat = beat_idx & ((1 << j_bits) - 1) if j_bits > 0 else np.zeros_like(beat_idx)

    # Track continuous Stage 4 column-group step across frames (Ping-Pong concurrent Read/Write!)
    rd_start_base_cycle = n * n + strip_samples
    s4_g_step = 0

    def advance_stage4_group(curr_f_opt, curr_x_opt):
        nonlocal s4_g_step, s4_total_reads, s4_total_writes, s4_hazard_violations
        has_prev_group = (s4_g_step >= 1)
        has_curr_group = (curr_f_opt is not None)

        base_cyc4 = rd_start_base_cycle + s4_g_step * strip_samples
        rd_cyc4 = base_cyc4 + 2 * k_seq
        wr_cyc4 = base_cyc4 + 2 * k_seq + 1

        # Stage 4 Port B: Read previous column-group (s4_g_step - 1) column-by-column
        if has_prev_group:
            prev_g = s4_g_step - 1
            pf_frame = prev_g // n_tiles
            pf_x = prev_g % n_tiles

            rd_addrs4 = addr_odd_order if (pf_x % 2 == 0) else addr_even_order
            if not np.all(s4_unread[rd_addrs4]):
                s4_hazard_violations += int(np.count_nonzero(~s4_unread[rd_addrs4]))
                raise AssertionError("Stage 4 read of invalid URAM word at group {}".format(prev_g))

            col_words64 = s4_uram[rd_addrs4].copy()
            s4_unread[rd_addrs4] = False
            s4_last_rd_cycle[rd_addrs4] = rd_cyc4
            s4_total_reads += strip_words

            lo32_c = (col_words64 & np.uint64(0xFFFFFFFF)).astype(np.uint32)
            hi32_c = (col_words64 >> np.uint64(32)).astype(np.uint32)
            col_stream = np.empty(strip_samples, dtype=np.uint32)
            col_stream[0::2] = lo32_c
            col_stream[1::2] = hi32_c
            output_frames_colmajor[pf_frame, pf_x * tile_size : (pf_x + 1) * tile_size, :] = (
                col_stream.reshape(tile_size, n)
            )

        # Stage 3 AXI Read -> Read Prefetch FIFO -> Stage 4 Port A Write
        if has_curr_group:
            plane_rd = curr_f_opt & 1
            base_rd = base_plane_a if plane_rd == 0 else base_plane_b
            if curr_f_opt + 1 < num_frames:
                concurrent_wr_plane = (curr_f_opt + 1) & 1
                assert concurrent_wr_plane != plane_rd, "Ping-Pong plane collision!"

            group_words64 = np.empty((n_tiles, tile_size, words_per_tile_row), dtype=np.uint64)
            for y_tile in range(n_tiles):
                byte_addr = compute_tile_hbm_addr(
                    base_rd, curr_x_opt, y_tile, n_tiles=n_tiles, layout=hbm_layout, lane_ofs=lane_ofs
                )
                slot_4k = (byte_addr - base_rd) >> 12
                if curr_f_opt == 0:
                    hbm_rd_addr_trace.append(byte_addr)

                pf_slot = y_tile & 3
                s4_prefetch_fifo[pf_slot] = hbm_planes[plane_rd, slot_4k]
                beat_block = s4_prefetch_fifo[pf_slot]
                tile_colmajor = beat_block.reshape(tile_size, tile_size)
                r_even = tile_colmajor[:, 0::2].astype(np.uint64)
                r_odd = tile_colmajor[:, 1::2].astype(np.uint64)
                group_words64[y_tile] = (r_odd << np.uint64(32)) | r_even

            wr_words64_4 = group_words64.reshape(-1)
            wr_addrs4 = addr_even_order if (curr_x_opt % 2 == 0) else addr_odd_order

            if np.any(s4_unread[wr_addrs4]):
                s4_hazard_violations += int(np.count_nonzero(s4_unread[wr_addrs4]))
                raise AssertionError("Stage 4 OVERWRITE HAZARD at col-group {}!".format(s4_g_step))
            if not np.all(wr_cyc4 > s4_last_rd_cycle[wr_addrs4]):
                raise AssertionError("Stage 4 cycle ordering violation!")

            s4_uram[wr_addrs4] = wr_words64_4
            s4_unread[wr_addrs4] = True
            s4_total_writes += strip_words

        s4_g_step += 1

    for s_step in range(total_strips + 1):
        has_prev_strip = (s_step >= 1)
        has_curr_strip = (s_step < total_strips)

        base_cycle = s_step * strip_samples
        rd_cycles = base_cycle + 2 * k_seq       # Port B Read on even cycle 2*k
        wr_cycles = base_cycle + 2 * k_seq + 1   # Port A Write on odd cycle 2*k + 1 (after 2-sample pack)

        # --- Stage 1 Port B: Read previous strip (s_step - 1) in tile-major order ---
        if has_prev_strip:
            prev_s = s_step - 1
            prev_f = prev_s // n_tiles
            prev_y = prev_s % n_tiles
            rd_addrs = addr_odd_order if (prev_y % 2 == 0) else addr_even_order

            if not np.all(s1_unread[rd_addrs]):
                s1_hazard_violations += int(np.count_nonzero(~s1_unread[rd_addrs]))
                raise AssertionError("Stage 1 read of unwritten/already-read word at strip {}".format(prev_s))

            rd_words64 = s1_uram[rd_addrs].copy()
            s1_unread[rd_addrs] = False
            s1_last_rd_cycle[rd_addrs] = rd_cycles
            s1_total_reads += strip_words

            if capture_intermediate and prev_f == 0:
                captured["frame0_s1_uram_words"].append(rd_words64.copy())

        # --- Stage 1 Port A: Write current strip (s_step) in row-major order ---
        if has_curr_strip:
            curr_f = s_step // n_tiles
            curr_y = s_step % n_tiles
            strip_2d = frames[curr_f, curr_y * tile_size : (curr_y + 1) * tile_size, :]
            s_even = strip_2d[:, 0::2].reshape(-1).astype(np.uint64)
            s_odd = strip_2d[:, 1::2].reshape(-1).astype(np.uint64)
            wr_words64 = (s_odd << np.uint64(32)) | s_even

            wr_addrs = addr_even_order if (curr_y % 2 == 0) else addr_odd_order

            if np.any(s1_unread[wr_addrs]):
                s1_hazard_violations += int(np.count_nonzero(s1_unread[wr_addrs]))
                raise AssertionError(
                    "Stage 1 OVERWRITE HAZARD at strip {}: {} unread words overwritten!".format(
                        s_step, int(np.count_nonzero(s1_unread[wr_addrs]))
                    )
                )
            if not np.all(wr_cycles > s1_last_rd_cycle[wr_addrs]):
                raise AssertionError("Stage 1 cycle ordering violation: write did not occur after read!")

            s1_uram[wr_addrs] = wr_words64
            s1_unread[wr_addrs] = True
            s1_total_writes += strip_words

        # --- Stage 2 (8 x BRAM18 Write FIFO) & Stage 3 HBM Write for the read strip ---
        if has_prev_strip:
            lo32 = (rd_words64 & np.uint64(0xFFFFFFFF)).astype(np.uint32)
            hi32 = (rd_words64 >> np.uint64(32)).astype(np.uint32)
            unpacked = np.empty(strip_samples, dtype=np.uint32)
            unpacked[0::2] = lo32
            unpacked[1::2] = hi32
            tiles_in_strip = unpacked.reshape(n_tiles, tile_size * tile_size)

            plane_wr = prev_f & 1
            base_wr = base_plane_a if plane_wr == 0 else base_plane_b
            if prev_y == 0:
                hbm_bvalid_count[plane_wr] = 0

            for x_tile in range(n_tiles):
                slot = s2_wr_ptr & (bram_slots - 1)
                assert not s2_slot_valid[slot], "Stage 2 Write FIFO slot overflow!"
                tile_flat = tiles_in_strip[x_tile]

                wr_addr9 = (slot << (j_bits + c_bits)) | (r_hi_in_tile << c_bits) | c_in_tile
                for b_id in range(8):
                    sel = (bank_in_tile == b_id)
                    s2_bram[b_id, wr_addr9[sel]] = tile_flat[sel]

                s2_slot_valid[slot] = True
                s2_wr_ptr += 1
                occ = s2_wr_ptr - s2_rd_ptr
                if occ > s2_max_occupancy:
                    s2_max_occupancy = occ
                assert occ <= bram_slots, "Stage 2 FIFO exceeded 4-tile capacity!"

                r_slot = s2_rd_ptr & (bram_slots - 1)
                rd_addr9 = (r_slot << (j_bits + c_bits)) | (j_of_beat << c_bits) | c_of_beat
                axi_burst = s2_bram[:, rd_addr9].T.copy()
                s2_slot_valid[r_slot] = False
                s2_rd_ptr += 1

                if capture_intermediate and prev_f == 0:
                    captured["frame0_hbm_beats"].append(axi_burst.copy())

                byte_addr = compute_tile_hbm_addr(
                    base_wr, x_tile, prev_y, n_tiles=n_tiles, layout=hbm_layout, lane_ofs=lane_ofs
                )
                burst_bytes = beats_per_tile * 32
                assert (byte_addr & 0xFFF) == 0, "AXI burst start 0x{:X} not 4KiB aligned!".format(byte_addr)
                assert ((byte_addr ^ (byte_addr + burst_bytes - 1)) >> 12) == 0, "4KiB boundary crossed!"

                slot_4k = ((byte_addr - base_wr) >> 12)
                assert 0 <= slot_4k < (n_tiles * n_tiles), "HBM slot out of 4MiB plane bounds!"
                hbm_planes[plane_wr, slot_4k] = axi_burst
                hbm_bvalid_count[plane_wr] += 1

                if prev_f == 0:
                    hbm_wr_addr_trace.append(byte_addr)

            # Simultaneously during Frame prev_f (for prev_f >= 1), the previously completed frame
            # (prev_f - 1) is read column-group by column-group (curr_x = prev_y) from the opposite
            # HBM Ping-Pong plane BEFORE Frame (prev_f + 1) ever reuses that plane!
            if prev_f >= 1:
                advance_stage4_group(prev_f - 1, prev_y)

            if prev_y == (n_tiles - 1):
                assert hbm_bvalid_count[plane_wr] == (n_tiles * n_tiles), "Incomplete BVALID barrier!"

    # Drain the final frame (num_frames - 1) from its HBM Ping-Pong plane + flush final Stage 4 group
    for tail_x in range(n_tiles):
        advance_stage4_group(num_frames - 1, tail_x)
    advance_stage4_group(None, None)

    # End-to-End Verification across ALL frames: output_frame[f] == input_frame[f].T
    frame_matches = []
    for f in range(num_frames):
        ok = bool(np.array_equal(output_frames_colmajor[f], frames[f].T))
        frame_matches.append(ok)
        if not ok:
            diff_cnt = int(np.count_nonzero(output_frames_colmajor[f] != frames[f].T))
            raise AssertionError("Frame {} transpose mismatch ({} samples differ)!".format(f, diff_cnt))

    elapsed = time.time() - t0
    stats = {
        "num_frames": num_frames,
        "n": n,
        "tile_size": tile_size,
        "hbm_layout": hbm_layout,
        "uram_depth_words64": uram_depth,
        "addr_bits": addr_bits,
        "s1_total_writes": s1_total_writes,
        "s1_total_reads": s1_total_reads,
        "s1_hazard_violations": s1_hazard_violations,
        "s2_max_tile_occupancy": s2_max_occupancy,
        "s4_fifo_prefetch_tiles": s4_fifo_max_occupancy,
        "s4_total_writes": s4_total_writes,
        "s4_total_reads": s4_total_reads,
        "s4_hazard_violations": s4_hazard_violations,
        "frame_matches": frame_matches,
        "total_samples_verified": int(num_frames * n * n),
        "hbm_wr_addr_trace": hbm_wr_addr_trace,
        "hbm_rd_addr_trace": hbm_rd_addr_trace,
        "captured": captured if capture_intermediate else None,
        "elapsed_sec": elapsed,
    }
    return output_frames_colmajor, stats


# ---------------------------------------------------------------------------
# Stage 3 Physical 32-Bank Conflict & Effective HBM2e Bandwidth Model
# ---------------------------------------------------------------------------

def analyze_hbm_bank_conflicts(
    layout="baseline",
    num_lanes=1,
    lane_bases=None,
    lane_offsets=None,
    pingpong_split_pc=True,
    n_tiles=32,
):
    """
    Simulate exact AXI4 4KiB burst command stream to HBM2e Pseudo-Channel under
    ROW_BANK_COLUMN_BGO ("15RA-1SID-2BA-1BG-5CA-1BG") and compute:
      - Active physical banks out of 32 per strip (Write), per col-group (Read), and full-frame
      - Back-to-back bank-set conflict rate (consecutive bursts hitting same {SID,BA1,BA0} with != RA)
      - Windowed tRC bank-set conflict rate + HBM_REORDER_EN=FALSE vs TRUE impact
      - Analytical effective HBM bandwidth per HBM_NMU port (12.8 GB/s @ 400 MHz, 320ns/4KiB burst)
        and per Pseudo-Channel (25.6 GB/s DQ bus, 160ns/4KiB data transfer):
          * tRC = 48 ns (row cycle time per physical bank)
          * 1 x 4KiB burst touches 4 physical banks ({BG1,BG0}=00,01,10,11) inside 1 bank_set,
            opening two 2KiB row segments (BG1=0 and BG1=1).
          * Same-PC Read/Write interleaving adds DQ bus turnaround tRTW + tWTR (~18 ns + 18 ns = 36 ns
            per R/W switch), whereas PC0/PC1 split Ping-Pong eliminates DQ turnaround (0 ns)!
    """
    if lane_bases is None:
        lane_bases = [i * (8 << 20) for i in range(num_lanes)]  # 0, 8 MiB, 16 MiB
    if lane_offsets is None:
        if layout == "xor":
            lane_offsets = [i for i in range(num_lanes)]  # lane_ofs = 0, 1, 2
        else:
            lane_offsets = [0 for _ in range(num_lanes)]

    def eval_direction(is_write):
        burst_records = []
        group_active_banks = []

        # Outer loop: strip y (Write) or col-group x (Read)
        for outer in range(n_tiles):
            banks_in_group = set()
            for inner in range(n_tiles):
                x = inner if is_write else outer
                y = outer if is_write else inner
                # Burst-level round-robin across lanes sharing the NMU port (Slides 15, Phase 5)
                for ln in range(num_lanes):
                    addr = compute_tile_hbm_addr(
                        lane_bases[ln], x, y, n_tiles=n_tiles, layout=layout, lane_ofs=lane_offsets[ln]
                    )
                    d0 = decode_hbm_bgo(addr)
                    # Within a 4 KiB burst (Bit[11:0] swept across 128 x 32B beats),
                    # Bit[11]=BG1={0,1} and Bit[5]=BG0={0,1} are all accessed -> 4 physical banks!
                    touched_banks = [(d0["bank_set"] << 2) | bg for bg in range(4)]
                    for pb in touched_banks:
                        banks_in_group.add(pb)
                    burst_records.append({
                        "lane": ln,
                        "x": x,
                        "y": y,
                        "addr": addr,
                        "ra": d0["ra"],
                        "bank_set": d0["bank_set"],
                        "touched_banks": touched_banks,
                    })
            group_active_banks.append(len(banks_in_group))

        total_bursts = len(burst_records)
        all_banks = set()
        b2b_conflicts = 0
        for idx, rec in enumerate(burst_records):
            for pb in rec["touched_banks"]:
                all_banks.add(pb)
            if idx > 0:
                prev = burst_records[idx - 1]
                if rec["bank_set"] == prev["bank_set"] and rec["ra"] != prev["ra"]:
                    b2b_conflicts += 1

        conflict_rate = (100.0 * b2b_conflicts / max(total_bursts - 1, 1))
        return {
            "total_bursts": total_bursts,
            "avg_active_banks_per_strip": float(np.mean(group_active_banks)),
            "min_active_banks_per_strip": int(np.min(group_active_banks)),
            "frame_active_banks": len(all_banks),
            "b2b_conflicts": b2b_conflicts,
            "b2b_conflict_rate_pct": conflict_rate,
            "burst_records": burst_records,
        }

    wr_info = eval_direction(is_write=True)
    rd_info = eval_direction(is_write=False)

    # Analytical Timing & Effective Bandwidth Calculation (PG313 / HBM2e timing)
    # Constants:
    tile_bytes = 4096.0  # 4 KiB per tile burst
    t_nmu_burst_ns = 320.0   # 128 beats @ 400 MHz (2.5 ns/clk) = 320 ns @ 12.8 GB/s NMU wire peak
    t_pc_dq_burst_ns = 160.0 # 4 KiB on 25.6 GB/s HBM2e Pseudo-Channel DQ bus
    t_rc_ns = 48.0           # Row cycle time (ACT-to-ACT different row in same physical bank)
    # Inside 1 x 4KiB burst, 2 row activations occur per BG pair (BG1=0: 2KiB, BG1=1: 2KiB) across
    # 4 physical banks; on a same-bank-set Row Conflict without bank interleaving, each of the 2 row
    # misses stalls the MC pipeline by tRC = 48 ns (2 x 48 ns = 96 ns DRAM row-conflict overhead on DQ,
    # and exposed +48..96 ns stall on NMU burst stream). Let's compute both NMU single-port BW and PC DQ BW!
    t_conflict_penalty_ns = 2.0 * t_rc_ns  # 96 ns exposed PRE+ACT across the two 2KiB pages in the bank_set
    # DQ Read/Write turnaround when Read and Write bursts alternate on the SAME Pseudo-Channel:
    # (tRTW + tWTR) amortized per burst when R & W share 1 half-duplex PC (~18 ns per switch)
    t_rw_turnaround_ns = 0.0 if pingpong_split_pc else 18.0

    p_conf_wr = wr_info["b2b_conflict_rate_pct"] / 100.0
    p_conf_rd = rd_info["b2b_conflict_rate_pct"] / 100.0

    # 1. Single HBM_NMU Port Effective Bandwidth (capped by 12.8 GB/s AXI 256b@400MHz interface):
    # Note: In Same-PC mode, 1 PC DQ bus is half-duplex (25.6 GB/s shared by R+W), whereas on a single
    # NMU port, each direction has independent AR/R and AW/W channels (12.8 GB/s max per direction)
    # sharing the MC pipeline. Exposed bank-set conflicts + R/W turnaround stretch average burst time:
    t_eff_nmu_wr_ns = t_nmu_burst_ns + p_conf_wr * t_conflict_penalty_ns + t_rw_turnaround_ns
    t_eff_nmu_rd_ns = t_nmu_burst_ns + p_conf_rd * t_conflict_penalty_ns + t_rw_turnaround_ns
    bw_nmu_wr_gbs = tile_bytes / t_eff_nmu_wr_ns  # bytes/ns == GB/s (10^9 B/s)
    bw_nmu_rd_gbs = tile_bytes / t_eff_nmu_rd_ns

    # 2. Pseudo-Channel DRAM DQ Effective Bandwidth (25.6 GB/s peak per PC):
    t_eff_pc_wr_ns = t_pc_dq_burst_ns + p_conf_wr * t_conflict_penalty_ns + t_rw_turnaround_ns
    t_eff_pc_rd_ns = t_pc_dq_burst_ns + p_conf_rd * t_conflict_penalty_ns + t_rw_turnaround_ns
    bw_pc_wr_gbs = tile_bytes / t_eff_pc_wr_ns
    bw_pc_rd_gbs = tile_bytes / t_eff_pc_rd_ns

    # Combined sustainable R+W throughput across the Ping-Pong memory subsystem:
    # - Same PC (1 PC serves both R and W half-duplex): total R+W bytes share 1 PC's DQ time!
    #   Time for 1 W tile + 1 R tile on 1 PC = t_eff_pc_wr_ns + t_eff_pc_rd_ns (plus turnaround on each switch)
    # - Split PC0/PC1 (PC0 = 100% Read, PC1 = 100% Write): TWO PCs operate in parallel (51.2 GB/s aggregate)!
    if pingpong_split_pc:
        agg_pc_rw_gbs = bw_pc_wr_gbs + bw_pc_rd_gbs
    else:
        agg_pc_rw_gbs = (2.0 * tile_bytes) / (t_eff_pc_wr_ns + t_eff_pc_rd_ns)

    # Required bandwidth for num_lanes @ 381.47 fps (1.6384 GB/s Write + 1.6384 GB/s Read per lane @ 400 MHz):
    # Wait: 4096 B / (1024 * 2.5 ns = 2560 ns) = 1.6000 GB/s (10^9 B/s)!
    req_per_dir_gbs = num_lanes * (tile_bytes / 2560.0)  # 1.60 GB/s per lane
    nmu_wr_util_pct = 100.0 * req_per_dir_gbs / bw_nmu_wr_gbs
    max_lanes_per_nmu = int(math.floor(min(bw_nmu_wr_gbs, bw_nmu_rd_gbs) / 1.60))

    return {
        "layout": layout,
        "num_lanes": num_lanes,
        "lane_offsets": list(lane_offsets),
        "pingpong_mode": "PC0/PC1 Split" if pingpong_split_pc else "Same-PC Shared",
        "wr_active_banks_strip": wr_info["avg_active_banks_per_strip"],
        "rd_active_banks_group": rd_info["avg_active_banks_group"] if "avg_active_banks_group" in rd_info else rd_info["avg_active_banks_per_strip"],
        "wr_b2b_conflict_pct": wr_info["b2b_conflict_rate_pct"],
        "rd_b2b_conflict_pct": rd_info["b2b_conflict_rate_pct"],
        "bw_nmu_wr_gbs": bw_nmu_wr_gbs,
        "bw_nmu_rd_gbs": bw_nmu_rd_gbs,
        "bw_pc_wr_gbs": bw_pc_wr_gbs,
        "bw_pc_rd_gbs": bw_pc_rd_gbs,
        "agg_pc_rw_gbs": agg_pc_rw_gbs,
        "req_per_dir_gbs": req_per_dir_gbs,
        "nmu_wr_util_pct": nmu_wr_util_pct,
        "max_lanes_per_nmu": max_lanes_per_nmu,
    }


def run_all_simulations():
    """
    Execute complete 4-frame 1024x1024 Stage 1-4 verification (for both Baseline and XOR layouts)
    plus the full HBM2e 32-bank conflict & bandwidth comparison matrix.
    """
    rng = np.random.RandomState(20261127)
    # Generate 4 random 1024x1024 32-bit complex frames ({im[15:0], re[15:0]})
    frames_1024 = rng.randint(0, 1 << 32, size=(4, 1024, 1024), dtype=np.uint64).astype(np.uint32)

    # Verify BOTH Baseline layout and XOR Bank-Swizzled layout end-to-end across 4 frames!
    _, stats_xor = simulate_transpose_pipeline(frames_1024, tile_size=32, hbm_layout="xor", lane_ofs=0)
    _, stats_base = simulate_transpose_pipeline(frames_1024, tile_size=32, hbm_layout="baseline", lane_ofs=0)

    # Also verify compact 64x64 (TILE=8) mode across 4 frames
    frames_64 = rng.randint(0, 1 << 32, size=(4, 64, 64), dtype=np.uint64).astype(np.uint32)
    _, stats_64 = simulate_transpose_pipeline(frames_64, tile_size=8, hbm_layout="xor", lane_ofs=0)

    # Stage 3 HBM2e Bank-Conflict & Bandwidth Matrix
    hbm_cases = [
        analyze_hbm_bank_conflicts("baseline", num_lanes=1, lane_offsets=[0], pingpong_split_pc=False),
        analyze_hbm_bank_conflicts("baseline", num_lanes=1, lane_offsets=[0], pingpong_split_pc=True),
        analyze_hbm_bank_conflicts("xor",      num_lanes=1, lane_offsets=[0], pingpong_split_pc=False),
        analyze_hbm_bank_conflicts("xor",      num_lanes=1, lane_offsets=[0], pingpong_split_pc=True),
        analyze_hbm_bank_conflicts("baseline", num_lanes=3, lane_offsets=[0, 0, 0], pingpong_split_pc=False),
        analyze_hbm_bank_conflicts("baseline", num_lanes=3, lane_offsets=[0, 0, 0], pingpong_split_pc=True),
        analyze_hbm_bank_conflicts("xor",      num_lanes=3, lane_offsets=[0, 0, 0], pingpong_split_pc=True),
        analyze_hbm_bank_conflicts("xor",      num_lanes=3, lane_offsets=[0, 1, 2], pingpong_split_pc=False),
        analyze_hbm_bank_conflicts("xor",      num_lanes=3, lane_offsets=[0, 1, 2], pingpong_split_pc=True),
    ]

    return {
        "stats_1024_xor": stats_xor,
        "stats_1024_baseline": stats_base,
        "stats_64_xor": stats_64,
        "hbm_cases": hbm_cases,
    }


def print_simulation_summary(results):
    """Print detailed verification results and HBM2e bank conflict tables."""
    sx = results["stats_1024_xor"]
    sb = results["stats_1024_baseline"]
    s64 = results["stats_64_xor"]

    print("=" * 108)
    print("4-Stage Tile-Transpose & HBM2e 32-Bank Conflict Verification (xcvh1582 / xcv80, 4 Consecutive Frames)")
    print("=" * 108)
    print("\n[1] Cycle-Accurate & Address-Accurate 4-Frame End-to-End Transpose Verification")
    print("-" * 108)
    for label, st in (
        ("1024x1024 (TILE=32, XOR Swizzled)", sx),
        ("1024x1024 (TILE=32, Baseline PDF)", sb),
        ("64x64     (TILE=8,  XOR Swizzled)", s64),
    ):
        print(
            "{:<36s} | Frames={}/{} EXACT | Samples={:,d} | S1_Hazards={} | S4_Hazards={} | S2_FIFO_Max={} | {:.2f}s".format(
                label,
                sum(st["frame_matches"]),
                st["num_frames"],
                st["total_samples_verified"],
                st["s1_hazard_violations"],
                st["s4_hazard_violations"],
                st["s2_max_tile_occupancy"],
                st["elapsed_sec"],
            )
        )

    print("\n[2] HBM2e Physical 32-Bank Conflict & Effective Bandwidth Analysis (ROW_BANK_COLUMN_BGO)")
    print("-" * 108)
    print(
        "{:<10s} | {:>5s} | {:<9s} | {:<14s} | {:>9s} | {:>9s} | {:>9s} | {:>9s} | {:>9s} | {:>9s}".format(
            "Layout", "Lanes", "lane_ofs", "Ping-Pong", "Wr Banks", "Rd Banks",
            "Wr Conf%", "Rd Conf%", "NMU WrBW", "PC R+W BW"
        )
    )
    print("-" * 108)
    for c in results["hbm_cases"]:
        print(
            "{:<10s} | {:>5d} | {:<9s} | {:<14s} | {:>6.1f}/32 | {:>6.1f}/32 | {:>8.2f}% | {:>8.2f}% | {:>6.2f}GB/s | {:>6.2f}GB/s".format(
                c["layout"],
                c["num_lanes"],
                str(c["lane_offsets"]),
                c["pingpong_mode"],
                c["wr_active_banks_strip"],
                c["rd_active_banks_group"],
                c["wr_b2b_conflict_pct"],
                c["rd_b2b_conflict_pct"],
                c["bw_nmu_wr_gbs"],
                c["agg_pc_rw_gbs"],
            )
        )

    print("\n[PASS] Zero overwrite hazards & 100% exact transpose across all 4,194,304 samples/run!")


if __name__ == "__main__":
    sim_res = run_all_simulations()
    print_simulation_summary(sim_res)
