#!/usr/bin/env python3
"""
Generate 1024x1024 multi-frame / multi-lane fixed-point test stimuli and verify
Vivado xsim fft2d_hbm_subsystem outputs against numpy.fft.fft2:
  - Frame 0: Multi-tone 2D complex sinusoids (distinct peak (kr, kc) per lane)
  - Frame 1: 2D Fresnel complex chirp + dominant 2D complex tone/impulse
  - Checks: SQNR > 45 dB, exact 2D peak bin location, and steady-state 1,048,576-clk interval!
"""
import argparse
import json
import os
import sys
import numpy as np

N = 1024
# TEST_SCALE_SCH = 10'b01_01_01_10_10 => shifts (2+2+1+1+1) = 7 bits = /128 per 1D pass => /16384 2D
SCALE_2D = 128.0 * 128.0


def pack_cplx16_hex(re_i16, im_i16):
    re_u32 = re_i16.astype(np.uint16).astype(np.uint32)
    im_u32 = im_i16.astype(np.uint16).astype(np.uint32)
    packed = (im_u32 << 16) | re_u32
    return packed


def generate_vectors(out_dir, num_lanes, num_frames):
    os.makedirs(out_dir, exist_ok=True)
    r = np.arange(N, dtype=np.float64)[:, None]
    c = np.arange(N, dtype=np.float64)[None, :]

    lane_peaks_f0 = [(17, 43), (89, 137), (331, 727), (509, 19)]
    lane_sec_f0   = [(211, 509), (613, 29), (5, 991), (123, 887)]
    lane_peaks_f1 = [(257, 129), (521, 389), (769, 911), (64, 640)]
    lane_chirp_c  = [(512.0, 512.0), (480.0, 544.0), (544.0, 480.0), (500.0, 500.0)]

    meta = {"N": N, "num_lanes": num_lanes, "num_frames": num_frames, "frames": {}}

    for l in range(num_lanes):
        for f in range(num_frames):
            if f % 2 == 0:
                kr, kc = lane_peaks_f0[l % len(lane_peaks_f0)]
                sr, sc = lane_sec_f0[l % len(lane_sec_f0)]
                ph1 = 2.0 * np.pi * (kr * r + kc * c) / N
                ph2 = 2.0 * np.pi * (sr * r + sc * c) / N
                sig = 180.0 * np.exp(1j * ph1) + 45.0 * np.exp(1j * ph2)
                desc = "2D_multi_sinusoid"
            else:
                kr, kc = lane_peaks_f1[l % len(lane_peaks_f1)]
                r0, c0 = lane_chirp_c[l % len(lane_chirp_c)]
                chirp_ph = np.pi * (((r - r0) ** 2) + ((c - c0) ** 2)) / N
                tone_ph  = 2.0 * np.pi * (kr * r + kc * c) / N
                # 2D Fresnel chirp + spectral impulse tone + spatial delta impulse at (0,0)
                sig = 8192.0 * np.exp(1j * chirp_ph) + 160.0 * np.exp(1j * tone_ph)
                sig[0, 0] += 4096.0
                desc = "2D_fresnel_chirp_plus_impulse_tone"

            re_i16 = np.clip(np.round(sig.real), -32767, 32767).astype(np.int16)
            im_i16 = np.clip(np.round(sig.imag), -32767, 32767).astype(np.int16)

            np.save(os.path.join(out_dir, "in_lane{}_frame{}_re.npy".format(l, f)), re_i16)
            np.save(os.path.join(out_dir, "in_lane{}_frame{}_im.npy".format(l, f)), im_i16)

            packed = pack_cplx16_hex(re_i16.ravel(), im_i16.ravel())
            hex_path = os.path.join(out_dir, "in_lane{}_frame{}.hex".format(l, f))
            with open(hex_path, "w") as fp:
                fp.write("\n".join("{:08x}".format(int(v)) for v in packed) + "\n")

            meta["frames"]["{}_{}".format(l, f)] = {
                "desc": desc,
                "expected_peak_kr": int(kr),
                "expected_peak_kc": int(kc),
            }
            print("[GEN] Lane {} Frame {} ({}): expected peak=({}, {}) -> {}".format(
                l, f, desc, kr, kc, hex_path))

    with open(os.path.join(out_dir, "meta.json"), "w") as fp:
        json.dump(meta, fp, indent=2)


def check_vectors(vec_dir, num_lanes, num_frames, min_sqnr_db=45.0):
    with open(os.path.join(vec_dir, "meta.json"), "r") as fp:
        meta = json.load(fp)

    telem = {}
    telem_path = os.path.join(vec_dir, "telemetry.txt")
    if os.path.exists(telem_path):
        with open(telem_path, "r") as fp:
            for line in fp:
                if "=" in line:
                    k, v = line.strip().split("=", 1)
                    telem[k] = int(v)

    all_pass = True
    results = []

    for l in range(num_lanes):
        for f in range(num_frames):
            re_in = np.load(os.path.join(vec_dir, "in_lane{}_frame{}_re.npy".format(l, f))).astype(np.float64)
            im_in = np.load(os.path.join(vec_dir, "in_lane{}_frame{}_im.npy".format(l, f))).astype(np.float64)
            x_in  = re_in + 1j * im_in

            # Reference floating-point numpy.fft.fft2 scaled by 1/(128*128)
            x_ref = np.fft.fft2(x_in) / SCALE_2D

            out_hex = os.path.join(vec_dir, "out_lane{}_frame{}.hex".format(l, f))
            with open(out_hex, "r") as fp:
                raw_u32 = np.array([int(line.strip(), 16) for line in fp if line.strip()], dtype=np.uint32)

            if raw_u32.size != N * N:
                raise RuntimeError("Expected {} samples in {}, got {}".format(N * N, out_hex, raw_u32.size))

            out_re = (raw_u32 & 0xFFFF).astype(np.uint16).astype(np.int16).astype(np.float64)
            out_im = ((raw_u32 >> 16) & 0xFFFF).astype(np.uint16).astype(np.int16).astype(np.float64)
            # Column FFT outputs column-major: outer=kc (0..N-1), inner=kr (0..N-1) -> transpose back to [kr, kc]
            x_hw = (out_re + 1j * out_im).reshape(N, N).T

            err = x_hw - x_ref
            sig_pwr = np.sum(np.abs(x_ref) ** 2)
            err_pwr = np.sum(np.abs(err) ** 2)
            sqnr_db = 10.0 * np.log10(sig_pwr / max(err_pwr, 1e-30))
            max_abs_err = float(np.max(np.abs(err)))

            hw_peak  = np.unravel_index(int(np.argmax(np.abs(x_hw))), (N, N))
            ref_peak = np.unravel_index(int(np.argmax(np.abs(x_ref))), (N, N))
            info     = meta["frames"]["{}_{}".format(l, f)]
            exp_peak = (info["expected_peak_kr"], info["expected_peak_kc"])

            ok = (sqnr_db > min_sqnr_db) and (hw_peak == ref_peak) and (hw_peak == exp_peak)
            if not ok:
                all_pass = False

            res = {
                "lane": l,
                "frame": f,
                "desc": info["desc"],
                "sqnr_db": round(sqnr_db, 2),
                "max_abs_err_lsb": round(max_abs_err, 3),
                "hw_peak": [int(hw_peak[0]), int(hw_peak[1])],
                "ref_peak": [int(ref_peak[0]), int(ref_peak[1])],
                "pass": ok,
            }
            results.append(res)
            print("[CHECK] Lane {} Frame {} ({}): SQNR = {:.2f} dB, max_err = {:.2f} LSB, peak = {} (ref {}) -> {}".format(
                l, f, info["desc"], sqnr_db, max_abs_err, hw_peak, ref_peak, "PASS" if ok else "FAIL"))

    steady_cyc = telem.get("steady_frame_cycles", -1)
    fps_400mhz = 400e6 / steady_cyc if steady_cyc > 0 else 0.0
    print("[CHECK] Steady-State Frame Interval = {} clks ({:.2f} fps @ 400 MHz)".format(steady_cyc, fps_400mhz))
    if steady_cyc != N * N:
        print("[CHECK][FAIL] Expected steady_frame_cycles == {}, got {}".format(N * N, steady_cyc))
        all_pass = False

    with open(os.path.join(vec_dir, "check_report.json"), "w") as fp:
        json.dump({"telemetry": telem, "fps_at_400mhz": round(fps_400mhz, 2), "results": results, "all_pass": all_pass}, fp, indent=2)

    if not all_pass:
        sys.exit(1)
    print("[CHECK] ALL VERIFICATION CHECKS PASSED!")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["gen", "check"])
    ap.add_argument("--dir", required=True)
    ap.add_argument("--num-lanes", type=int, default=3)
    ap.add_argument("--num-frames", type=int, default=2)
    ap.add_argument("--min-sqnr", type=float, default=45.0)
    args = ap.parse_args()

    if args.mode == "gen":
        generate_vectors(args.dir, args.num_lanes, args.num_frames)
    else:
        check_vectors(args.dir, args.num_lanes, args.num_frames, args.min_sqnr)


if __name__ == "__main__":
    main()
