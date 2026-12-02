#!/usr/bin/env python3
"""Scan and visualize the 3-DOF Delta robot workspace using the C kinematics library."""

import argparse
import ctypes
import math
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_CORE = REPO_ROOT / "src" / "kinematics_core.c"
SRC_MATH = REPO_ROOT / "src" / "kinematics_math.h"
INC_HEADER = REPO_ROOT / "include" / "kinematics_delta_3dof.h"
LIB_PATH = REPO_ROOT / "build" / "libkinematics_delta_3dof.so"
LIB_PATH_DOUBLE = REPO_ROOT / "build" / "libkinematics_delta_3dof_double.so"

KINEMATICS_ERROR_NONE = 0


def ensure_library(rebuild: bool = False, use_double: bool = False) -> tuple[ctypes.CDLL, type]:
    """Compile the C library into a shared object if needed and bind FK/IK functions."""
    lib_path = LIB_PATH_DOUBLE if use_double else LIB_PATH
    sources = [SRC_CORE, SRC_MATH, INC_HEADER]
    needs_build = rebuild or not lib_path.exists()
    if not needs_build:
        lib_mtime = lib_path.stat().st_mtime
        needs_build = any(src.stat().st_mtime > lib_mtime for src in sources)

    if needs_build:
        lib_path.parent.mkdir(parents=True, exist_ok=True)
        cmd = [
            "gcc",
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-shared",
            "-fPIC",
        ]
        if use_double:
            cmd.append("-DKINEMATICS_USE_DOUBLE")
        cmd.extend(
            [
                f"-I{REPO_ROOT / 'include'}",
                str(SRC_CORE),
                "-lm",
                "-o",
                str(lib_path),
            ]
        )
        subprocess.run(cmd, check=True)

    lib = ctypes.CDLL(str(lib_path))

    ctype = ctypes.c_double if use_double else ctypes.c_float
    float_ptr = ctypes.POINTER(ctype)
    argtypes = [float_ptr] * 10

    lib.kinematics_delta_3dof_inverse_kinematics.argtypes = argtypes
    lib.kinematics_delta_3dof_inverse_kinematics.restype = ctypes.c_int

    lib.kinematics_delta_3dof_forward_kinematics.argtypes = argtypes
    lib.kinematics_delta_3dof_forward_kinematics.restype = ctypes.c_int

    return lib, ctype


def scan_workspace(
    lib: ctypes.CDLL,
    ctype: type,
    A: float,
    B: float,
    RF: float,
    RE: float,
    step: float,
    r_max: float,
    z_min: float,
    z_max: float,
    tol: float,
    theta_min: float,
    theta_max: float,
):
    """Scan a 3D grid with IK -> angle limit check -> FK round-trip verification."""
    ik_fn = lib.kinematics_delta_3dof_inverse_kinematics
    fk_fn = lib.kinematics_delta_3dof_forward_kinematics

    c_A = ctype(A)
    c_B = ctype(B)
    c_RF = ctype(RF)
    c_RE = ctype(RE)
    p_A = ctypes.byref(c_A)
    p_B = ctypes.byref(c_B)
    p_RF = ctypes.byref(c_RF)
    p_RE = ctypes.byref(c_RE)

    t1 = ctype()
    t2 = ctype()
    t3 = ctype()
    xf = ctype()
    yf = ctype()
    zf = ctype()

    p_t1, p_t2, p_t3 = ctypes.byref(t1), ctypes.byref(t2), ctypes.byref(t3)
    p_xf, p_yf, p_zf = ctypes.byref(xf), ctypes.byref(yf), ctypes.byref(zf)

    xs = np.arange(-r_max, r_max + 0.5 * step, step, dtype=np.float64)
    ys = np.arange(-r_max, r_max + 0.5 * step, step, dtype=np.float64)
    zs = np.arange(z_min, z_max + 0.5 * step, step, dtype=np.float64)
    r_max_sq = r_max * r_max

    total_scanned = 0
    ik_valid = 0
    angle_valid = 0
    valid_errors = []
    accepted_points = []
    accepted_errors = []
    theta_obs_min = None
    theta_obs_max = None

    for x in xs:
        x_sq = float(x * x)
        cx = ctype(float(x))
        p_cx = ctypes.byref(cx)
        for y in ys:
            if x_sq + float(y * y) > r_max_sq:
                continue
            cy = ctype(float(y))
            p_cy = ctypes.byref(cy)
            for z in zs:
                total_scanned += 1
                cz = ctype(float(z))
                p_cz = ctypes.byref(cz)

                if ik_fn(p_A, p_B, p_RF, p_RE, p_cx, p_cy, p_cz, p_t1, p_t2, p_t3) != KINEMATICS_ERROR_NONE:
                    continue
                ik_valid += 1

                if not (
                    theta_min <= t1.value <= theta_max
                    and theta_min <= t2.value <= theta_max
                    and theta_min <= t3.value <= theta_max
                ):
                    continue
                angle_valid += 1

                if fk_fn(p_A, p_B, p_RF, p_RE, p_t1, p_t2, p_t3, p_xf, p_yf, p_zf) != KINEMATICS_ERROR_NONE:
                    continue

                err = math.sqrt(
                    (xf.value - float(x)) ** 2
                    + (yf.value - float(y)) ** 2
                    + (zf.value - float(z)) ** 2
                )
                valid_errors.append(err)

                if err < tol:
                    accepted_points.append((float(x), float(y), float(z)))
                    accepted_errors.append(err)
                    tmin = min(t1.value, t2.value, t3.value)
                    tmax = max(t1.value, t2.value, t3.value)
                    theta_obs_min = tmin if theta_obs_min is None else min(theta_obs_min, tmin)
                    theta_obs_max = tmax if theta_obs_max is None else max(theta_obs_max, tmax)

    theta_range = (theta_obs_min, theta_obs_max) if theta_obs_min is not None else None

    return {
        "total_scanned": total_scanned,
        "ik_valid": ik_valid,
        "angle_valid": angle_valid,
        "theta_range": theta_range,
        "valid_errors": np.asarray(valid_errors, dtype=np.float64),
        "accepted_points": np.asarray(accepted_points, dtype=np.float64).reshape(-1, 3),
        "accepted_errors": np.asarray(accepted_errors, dtype=np.float64),
    }


def print_summary(args: argparse.Namespace, r_max: float, z_min: float, z_max: float, res: dict) -> None:
    """Print Vietnamese summary statistics for the scan."""
    valid_errs = res["valid_errors"]
    pts = res["accepted_points"]

    print("=== KẾT QUẢ SCAN KHÔNG GIAN LÀM VIỆC DELTA 3-DOF ===")
    print(f"Tham số robot : A={args.A} mm, B={args.B} mm, RF={args.RF} mm, RE={args.RE} mm")
    print(f"Kiểu số thực  : {'double' if args.double else 'float'}")
    print(f"Miền scan     : R <= {r_max:.2f} mm, Z in [{z_min:.2f}, {z_max:.2f}] mm, step={args.step} mm")
    print(f"Giới hạn góc  : [{args.theta_min:.1f}, {args.theta_max:.1f}] deg")
    print(f"Ngưỡng sai số : < {args.tol:.2e} mm")
    print(f"Tổng điểm scan (trong trụ R_max): {res['total_scanned']}")
    print(f"Số điểm IK hợp lệ               : {res['ik_valid']}")
    print(f"Số điểm đạt giới hạn góc        : {res['angle_valid']}")
    print(f"Số điểm IK -> FK hợp lệ         : {len(valid_errs)}")
    print(f"Số điểm đạt ngưỡng (< {args.tol:.2e}) : {len(pts)}")

    if len(pts) > 0:
        print("Giới hạn vùng đạt ngưỡng:")
        print(f"  X: [{pts[:, 0].min():.2f}, {pts[:, 0].max():.2f}] mm")
        print(f"  Y: [{pts[:, 1].min():.2f}, {pts[:, 1].max():.2f}] mm")
        print(f"  Z: [{pts[:, 2].min():.2f}, {pts[:, 2].max():.2f}] mm")
        if res["theta_range"] is not None:
            print(f"  Theta: [{res['theta_range'][0]:.2f}, {res['theta_range'][1]:.2f}] deg")
    else:
        print("Giới hạn vùng đạt ngưỡng: (Không có điểm nào đạt ngưỡng)")

    if len(valid_errs) > 0:
        print("Phân bố sai số IK -> FK (mm):")
        print(
            f"  min={valid_errs.min():.3e}, median={np.median(valid_errs):.3e}, "
            f"p95={np.percentile(valid_errs, 95):.3e}, max={valid_errs.max():.3e}"
        )
        print("Số điểm đạt tại các ngưỡng tham khảo:")
        for thr in (1e-8, 1e-5, 1e-4, 1e-3, 1e-2):
            cnt = int(np.sum(valid_errs < thr))
            pct = 100.0 * cnt / len(valid_errs)
            print(f"  < {thr:.0e} mm : {cnt} / {len(valid_errs)} ({pct:.2f}%)")


def set_equal_3d_aspect(ax, pts: np.ndarray) -> None:
    """Set equal scaling across X, Y, Z axes for 3D scatter plots."""
    mins = pts.min(axis=0)
    maxs = pts.max(axis=0)
    centers = 0.5 * (mins + maxs)
    half_range = 0.5 * max((maxs - mins).max(), 1.0)
    ax.set_xlim(centers[0] - half_range, centers[0] + half_range)
    ax.set_ylim(centers[1] - half_range, centers[1] + half_range)
    ax.set_zlim(centers[2] - half_range, centers[2] + half_range)


def plot_workspace(args: argparse.Namespace, res: dict) -> None:
    """Plot 3D workspace, XY/XZ projections, and log10(error) histogram."""
    pts = res["accepted_points"]
    valid_errs = res["valid_errors"]

    fig = plt.figure(figsize=(14, 10))
    fig.suptitle(
        f"Delta 3-DOF Workspace (A={args.A}, B={args.B}, RF={args.RF}, RE={args.RE} mm | "
        f"theta=[{args.theta_min:g},{args.theta_max:g}]°, step={args.step} mm, "
        f"tol<{args.tol:.1e} mm, accepted={len(pts)}/{len(valid_errs)}) | "
        f"{'double' if args.double else 'float'}",
        fontsize=12,
        fontweight="bold",
    )

    ax3d = fig.add_subplot(2, 2, 1, projection="3d")
    ax_xy = fig.add_subplot(2, 2, 2)
    ax_xz = fig.add_subplot(2, 2, 3)
    ax_hist = fig.add_subplot(2, 2, 4)

    if len(pts) > 0:
        sc = ax3d.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], cmap="viridis", s=6, alpha=0.7)
        fig.colorbar(sc, ax=ax3d, shrink=0.7, label="Z (mm)")
        set_equal_3d_aspect(ax3d, pts)

        ax_xy.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], cmap="viridis", s=6, alpha=0.6)
        ax_xz.scatter(pts[:, 0], pts[:, 2], c=pts[:, 1], cmap="coolwarm", s=6, alpha=0.6)
    else:
        precision_note = "double ~ 1e-9 mm" if args.double else "float32 ULP ~ 1e-5 mm"
        msg = f"0 diem dat nguong < {args.tol:.1e} mm\n({precision_note})\nThu --tol 1e-3 de xem vung lam viec"
        for ax in (ax3d, ax_xy, ax_xz):
            ax.text(0.5, 0.5, msg, ha="center", va="center", transform=ax.transAxes, fontsize=10, color="crimson")

    ax3d.set_title("3D Workspace (colored by Z)")
    ax3d.set_xlabel("X (mm)")
    ax3d.set_ylabel("Y (mm)")
    ax3d.set_zlabel("Z (mm)")

    ax_xy.set_title("XY Projection (Top-down)")
    ax_xy.set_xlabel("X (mm)")
    ax_xy.set_ylabel("Y (mm)")
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.grid(True, linestyle="--", alpha=0.4)

    ax_xz.set_title("XZ Projection (Side view)")
    ax_xz.set_xlabel("X (mm)")
    ax_xz.set_ylabel("Z (mm)")
    ax_xz.set_aspect("equal", adjustable="box")
    ax_xz.grid(True, linestyle="--", alpha=0.4)

    ax_hist.set_title("IK -> FK Error Distribution (all valid points)")
    ax_hist.set_xlabel("log10(error [mm])")
    ax_hist.set_ylabel("Point count")
    if len(valid_errs) > 0:
        clipped = np.maximum(valid_errs, 1e-16)
        log_errs = np.log10(clipped)
        ax_hist.hist(log_errs, bins=50, color="steelblue", edgecolor="white", alpha=0.85)
        ax_hist.axvline(math.log10(max(args.tol, 1e-16)), color="crimson", linestyle="--", linewidth=1.8, label=f"tol = {args.tol:.1e}")
        ax_hist.legend()
    ax_hist.grid(True, linestyle="--", alpha=0.4)

    plt.tight_layout()

    if args.save:
        save_path = Path(args.save)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, dpi=150)
        print(f"Đã lưu đồ thị tại: {save_path}")

    if not args.no_show:
        plt.show()
    else:
        plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Scan and plot 3-DOF Delta robot workspace via IK -> FK.")
    parser.add_argument("--A", "--a", dest="A", type=float, default=60.0, help="Base radius A (mm), default: 60.0")
    parser.add_argument("--B", "--b", dest="B", type=float, default=60.0, help="End-effector radius B (mm), default: 60.0")
    parser.add_argument("--RF", "--rf", dest="RF", type=float, default=120.0, help="Upper arm length RF (mm), default: 120.0")
    parser.add_argument("--RE", "--re", dest="RE", type=float, default=275.0, help="Lower arm length RE (mm), default: 275.0")
    parser.add_argument("--tol", type=float, default=1e-8, help="Max IK->FK Euclidean error (mm), default: 1e-8")
    parser.add_argument("--step", type=float, default=10.0, help="Grid step size (mm), default: 10.0")
    parser.add_argument("--theta-min", type=float, default=-90.0, help="Min joint angle limit in degrees (negative), default: -90.0")
    parser.add_argument("--theta-max", type=float, default=90.0, help="Max joint angle limit in degrees (positive), default: 90.0")
    parser.add_argument("--r-max", type=float, default=None, help="Max radial scan bound (mm)")
    parser.add_argument("--z-min", type=float, default=None, help="Min Z scan bound (mm)")
    parser.add_argument("--z-max", type=float, default=None, help="Max Z scan bound (mm)")
    parser.add_argument("--save", type=str, default=None, help="Save plot image to path (e.g. workspace.png)")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive matplotlib window")
    parser.add_argument("--rebuild", action="store_true", help="Force recompiling the shared C library")
    parser.add_argument("--double", action="store_true", help="Build and use the double-precision library (-DKINEMATICS_USE_DOUBLE)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.A < 0 or args.B < 0 or args.RF <= 0 or args.RE <= 0:
        raise SystemExit("Lỗi: A, B phải >= 0 và RF, RE phải > 0.")
    if args.theta_min >= args.theta_max:
        raise SystemExit(
            f"Lỗi: --theta-min ({args.theta_min}) phải nhỏ hơn --theta-max ({args.theta_max})."
        )

    r_max = args.r_max if args.r_max is not None else abs(args.A - args.B) + args.RF + args.RE
    z_min = args.z_min if args.z_min is not None else -(args.RF + args.RE)
    z_max = args.z_max if args.z_max is not None else 50.0

    lib, ctype = ensure_library(rebuild=args.rebuild, use_double=args.double)
    res = scan_workspace(
        lib,
        ctype,
        args.A,
        args.B,
        args.RF,
        args.RE,
        args.step,
        r_max,
        z_min,
        z_max,
        args.tol,
        args.theta_min,
        args.theta_max,
    )
    print_summary(args, r_max, z_min, z_max, res)
    plot_workspace(args, res)


if __name__ == "__main__":
    main()
