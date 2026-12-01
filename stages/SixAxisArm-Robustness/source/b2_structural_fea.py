"""Milestone B2: 3D Q8 Voxel FEA on SolidWorks STLs + Full-Arm Elastic Stiffness & Natural Frequency."""

from __future__ import annotations

import json
import math
import struct
import time
from pathlib import Path

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.linalg import spsolve


ROOT = Path(__file__).resolve().parents[1]
STAGES = ROOT.parent
OUTPUT = ROOT / "output"
OUTPUT.mkdir(parents=True, exist_ok=True)


def load_stl_mm(path: Path) -> tuple[np.ndarray, float, np.ndarray, np.ndarray]:
    """Load binary/ASCII STL (stored in meters) and convert vertices to millimeters."""
    raw = path.read_bytes()
    tri_count = struct.unpack("<I", raw[80:84])[0]
    if len(raw) == 84 + tri_count * 50:
        dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        tris = np.frombuffer(raw[84 : 84 + tri_count * 50], dtype=dt)["v"].astype(np.float64)
    else:
        verts = []
        for line in raw.decode("utf-8", errors="ignore").splitlines():
            parts = line.strip().split()
            if len(parts) == 4 and parts[0] == "vertex":
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
        tris = np.asarray(verts, dtype=np.float64).reshape(-1, 3, 3)
    tris_mm = tris * 1000.0
    v0, v1, v2 = tris_mm[:, 0], tris_mm[:, 1], tris_mm[:, 2]
    vol_mm3 = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)
    bmin = tris_mm.reshape(-1, 3).min(axis=0)
    bmax = tris_mm.reshape(-1, 3).max(axis=0)
    return tris_mm, vol_mm3, bmin, bmax


def voxelize_stl_zray(
    tris_mm: np.ndarray,
    stl_vol_mm3: float,
    bmin: np.ndarray,
    bmax: np.ndarray,
    pitch: tuple[float, float, float],
) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float], dict]:
    """Rasterize watertight STL into a 6-connected solid 3D boolean grid via exact XY->Z ray casting."""
    hx, hy, hz = pitch
    margin = 0.02
    xs = np.arange(bmin[0] + 0.5 * hx - margin, bmax[0] + margin, hx)
    ys = np.arange(bmin[1] + 0.5 * hy - margin, bmax[1] + margin, hy)
    zs = np.arange(bmin[2] + 0.5 * hz - margin, bmax[2] + margin, hz)
    nx, ny, nz = len(xs), len(ys), len(zs)

    # Tiny irrational offset prevents rays from landing on shared triangle vertices/edges
    gx, gy = np.meshgrid(xs + 1.2345e-5, ys + 2.3456e-5, indexing="ij")
    pts_x = gx.ravel()
    pts_y = gy.ravel()
    n_rays = len(pts_x)

    x0, y0, z0 = tris_mm[:, 0, 0], tris_mm[:, 0, 1], tris_mm[:, 0, 2]
    x1, y1, z1 = tris_mm[:, 1, 0], tris_mm[:, 1, 1], tris_mm[:, 1, 2]
    x2, y2, z2 = tris_mm[:, 2, 0], tris_mm[:, 2, 1], tris_mm[:, 2, 2]

    tri_xmin = np.minimum(np.minimum(x0, x1), x2)
    tri_xmax = np.maximum(np.maximum(x0, x1), x2)
    tri_ymin = np.minimum(np.minimum(y0, y1), y2)
    tri_ymax = np.maximum(np.maximum(y0, y1), y2)

    parity = np.zeros((n_rays, nz), dtype=np.uint8)
    for k in range(len(tris_mm)):
        cand = np.flatnonzero(
            (pts_x >= tri_xmin[k])
            & (pts_x <= tri_xmax[k])
            & (pts_y >= tri_ymin[k])
            & (pts_y <= tri_ymax[k])
        )
        if cand.size == 0:
            continue
        px = pts_x[cand]
        py = pts_y[cand]
        dx1, dy1 = x1[k] - x0[k], y1[k] - y0[k]
        dx2, dy2 = x2[k] - x0[k], y2[k] - y0[k]
        det = dx1 * dy2 - dx2 * dy1
        if abs(det) < 1e-12:
            continue
        rx, ry = px - x0[k], py - y0[k]
        u = (rx * dy2 - dx2 * ry) / det
        v = (dx1 * ry - rx * dy1) / det
        hit = (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0)
        if not np.any(hit):
            continue
        z_hit = z0[k] + u[hit] * (z1[k] - z0[k]) + v[hit] * (z2[k] - z0[k])
        hit_rays = cand[hit]
        # Every crossing below z_center flips parity
        flip = zs[None, :] < z_hit[:, None]
        parity[hit_rays] ^= flip.astype(np.uint8)

    occ = parity.reshape(nx, ny, nz).astype(bool)
    labeled, n_comp = ndimage.label(occ)
    if n_comp > 1:
        counts = np.bincount(labeled.ravel())[1:]
        keep_id = int(np.argmax(counts)) + 1
        occ = labeled == keep_id

    voxel_vol = float(occ.sum() * hx * hy * hz)
    rel_err = abs(voxel_vol - abs(stl_vol_mm3)) / max(abs(stl_vol_mm3), 1e-9)
    meta = {
        "GridShape": [nx, ny, nz],
        "PitchMm": [hx, hy, hz],
        "ActiveVoxels": int(occ.sum()),
        "StlVolumeMm3": round(abs(stl_vol_mm3), 2),
        "VoxelVolumeMm3": round(voxel_vol, 2),
        "VolumeErrorPct": round(rel_err * 100.0, 2),
        "ConnectedComponentsRaw": int(n_comp),
    }
    if rel_err > 0.15 or occ.sum() < 50:
        raise RuntimeError(f"Voxelization mismatch: {meta}")
    return occ, (xs, ys, zs), pitch, meta


def q8_im_matrices(
    hx: float, hy: float, hz: float, young_mpa: float, nu: float
) -> tuple[np.ndarray, np.ndarray]:
    """Compute 24x24 stiffness matrix Ke (H8-I9 Wilson incompatible modes) and 8x6x24 Gauss DB matrices."""
    c_iso = young_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu))
    d_mat = c_iso * np.array(
        [
            [1 - nu, nu, nu, 0, 0, 0],
            [nu, 1 - nu, nu, 0, 0, 0],
            [nu, nu, 1 - nu, 0, 0, 0],
            [0, 0, 0, 0.5 - nu, 0, 0],
            [0, 0, 0, 0, 0.5 - nu, 0],
            [0, 0, 0, 0, 0, 0.5 - nu],
        ],
        dtype=np.float64,
    )

    # Local node order: (0,0,0), (1,0,0), (0,1,0), (1,1,0), (0,0,1), (1,0,1), (0,1,1), (1,1,1) -> [-1,+1]^3
    signs = np.array(
        [
            [-1, -1, -1],
            [+1, -1, -1],
            [-1, +1, -1],
            [+1, +1, -1],
            [-1, -1, +1],
            [+1, -1, +1],
            [-1, +1, +1],
            [+1, +1, +1],
        ],
        dtype=np.float64,
    )

    def eval_bu(xi: float, eta: float, zeta: float) -> np.ndarray:
        d_xi = 0.125 * signs[:, 0] * (1.0 + signs[:, 1] * eta) * (1.0 + signs[:, 2] * zeta) * (2.0 / hx)
        d_eta = 0.125 * signs[:, 1] * (1.0 + signs[:, 0] * xi) * (1.0 + signs[:, 2] * zeta) * (2.0 / hy)
        d_zeta = 0.125 * signs[:, 2] * (1.0 + signs[:, 0] * xi) * (1.0 + signs[:, 1] * eta) * (2.0 / hz)
        b_mat = np.zeros((6, 24), dtype=np.float64)
        for a in range(8):
            col = 3 * a
            b_mat[0, col + 0] = d_xi[a]
            b_mat[1, col + 1] = d_eta[a]
            b_mat[2, col + 2] = d_zeta[a]
            b_mat[3, col + 0] = d_eta[a]
            b_mat[3, col + 1] = d_xi[a]
            b_mat[4, col + 1] = d_zeta[a]
            b_mat[4, col + 2] = d_eta[a]
            b_mat[5, col + 0] = d_zeta[a]
            b_mat[5, col + 2] = d_xi[a]
        return b_mat

    def eval_ba(xi: float, eta: float, zeta: float) -> np.ndarray:
        # Three quadratic bubble modes (1-xi^2, 1-eta^2, 1-zeta^2) -> 9 internal incompatible DOFs
        d1 = -2.0 * xi * (2.0 / hx)
        d2 = -2.0 * eta * (2.0 / hy)
        d3 = -2.0 * zeta * (2.0 / hz)
        ba = np.zeros((6, 9), dtype=np.float64)
        ba[0, 0] = d1
        ba[3, 1] = d1
        ba[5, 2] = d1
        ba[3, 3] = d2
        ba[1, 4] = d2
        ba[4, 5] = d2
        ba[5, 6] = d3
        ba[4, 7] = d3
        ba[2, 8] = d3
        return ba

    kuu = np.zeros((24, 24), dtype=np.float64)
    kua = np.zeros((24, 9), dtype=np.float64)
    kaa = np.zeros((9, 9), dtype=np.float64)
    gp = (-1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0))
    det_j = 0.125 * hx * hy * hz
    gp_pts: list[tuple[float, float, float]] = []
    for xi in gp:
        for eta in gp:
            for zeta in gp:
                gp_pts.append((xi, eta, zeta))
                bu = eval_bu(xi, eta, zeta)
                ba = eval_ba(xi, eta, zeta)
                kuu += (bu.T @ d_mat @ bu) * det_j
                kua += (bu.T @ d_mat @ ba) * det_j
                kaa += (ba.T @ d_mat @ ba) * det_j
    cond_mat = -np.linalg.solve(kaa, kua.T)
    ke = kuu + kua @ cond_mat
    ke = 0.5 * (ke + ke.T)
    db_gp = np.stack([d_mat @ (eval_bu(*pt) + eval_ba(*pt) @ cond_mat) for pt in gp_pts], axis=0)
    return ke, db_gp


class VoxelFeaMesh:
    """Reusable sparse 3D H8-I9 incompatible-modes FEA mesh built on a voxelized STL solid."""

    def __init__(
        self,
        name: str,
        occ: np.ndarray,
        axes: tuple[np.ndarray, np.ndarray, np.ndarray],
        pitch: tuple[float, float, float],
        young_mpa: float,
        nu: float,
    ) -> None:
        self.name = name
        self.occ = occ
        self.xs, self.ys, self.zs = axes
        self.hx, self.hy, self.hz = pitch
        self.nx, self.ny, self.nz = occ.shape
        self.young_mpa = young_mpa
        self.nu = nu

        ix, iy, iz = np.nonzero(occ)
        self.elem_ijk = np.column_stack([ix, iy, iz])
        self.n_elem = len(ix)
        self.elem_centers = np.column_stack([self.xs[ix], self.ys[iy], self.zs[iz]])

        # Corner node grid has shape (nx+1, ny+1, nz+1)
        offsets = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1]])
        n_y1, n_z1 = self.ny + 1, self.nz + 1
        elem_node_ijk = self.elem_ijk[:, None, :] + offsets[None, :, :]
        raw_node_ids = (
            elem_node_ijk[:, :, 0] * (n_y1 * n_z1)
            + elem_node_ijk[:, :, 1] * n_z1
            + elem_node_ijk[:, :, 2]
        )
        uniq_raw, inv = np.unique(raw_node_ids.ravel(), return_inverse=True)
        self.n_nodes = len(uniq_raw)
        self.elem_nodes = inv.reshape(self.n_elem, 8)

        # Active node coordinates in mm
        nx_i = uniq_raw // (n_y1 * n_z1)
        rem = uniq_raw % (n_y1 * n_z1)
        ny_i = rem // n_z1
        nz_i = rem % n_z1
        x_nodes = (self.xs[0] - 0.5 * self.hx) + nx_i * self.hx
        y_nodes = (self.ys[0] - 0.5 * self.hy) + ny_i * self.hy
        z_nodes = (self.zs[0] - 0.5 * self.hz) + nz_i * self.hz
        self.node_coords = np.column_stack([x_nodes, y_nodes, z_nodes])

        self.elem_dofs = np.empty((self.n_elem, 24), dtype=np.int32)
        self.elem_dofs[:, 0::3] = 3 * self.elem_nodes
        self.elem_dofs[:, 1::3] = 3 * self.elem_nodes + 1
        self.elem_dofs[:, 2::3] = 3 * self.elem_nodes + 2

        self.ke, self.db_gp = q8_im_matrices(self.hx, self.hy, self.hz, young_mpa, nu)

        # Vectorized COO sparse matrix assembly
        ii = np.broadcast_to(self.elem_dofs[:, :, None], (self.n_elem, 24, 24)).ravel()
        jj = np.broadcast_to(self.elem_dofs[:, None, :], (self.n_elem, 24, 24)).ravel()
        vv = np.broadcast_to(self.ke[None, :, :], (self.n_elem, 24, 24)).ravel()
        n_dof = 3 * self.n_nodes
        self.K = sparse.coo_matrix((vv, (ii, jj)), shape=(n_dof, n_dof)).tocsc()

    def solve(self, fixed_node_mask: np.ndarray, force_vec: np.ndarray) -> dict:
        """Solve Ku = f under clamped fixed_node_mask and nodal force_vec [N]; return Gauss-point max stress/displacement metrics."""
        if not np.any(fixed_node_mask):
            raise ValueError(f"{self.name}: fixed_node_mask is empty!")
        fixed_dofs = np.repeat(fixed_node_mask, 3)
        free_dofs = np.flatnonzero(~fixed_dofs)
        K_ff = self.K[free_dofs, :][:, free_dofs]
        u = np.zeros(3 * self.n_nodes, dtype=np.float64)
        u[free_dofs] = spsolve(K_ff, force_vec[free_dofs])

        u_nodes = u.reshape(self.n_nodes, 3)
        disp_mag = np.linalg.norm(u_nodes, axis=1)
        u_elem = u[self.elem_dofs]  # (n_elem, 24)
        # Element 2x2x2 Gauss-point Cauchy stress in MPa: (n_elem, 8, 6)
        sig_gp = np.einsum("gij,ej->egi", self.db_gp, u_elem)
        vm_gp = np.sqrt(
            0.5
            * (
                (sig_gp[:, :, 0] - sig_gp[:, :, 1]) ** 2
                + (sig_gp[:, :, 1] - sig_gp[:, :, 2]) ** 2
                + (sig_gp[:, :, 2] - sig_gp[:, :, 0]) ** 2
                + 6.0 * (sig_gp[:, :, 3] ** 2 + sig_gp[:, :, 4] ** 2 + sig_gp[:, :, 5] ** 2)
            )
        )
        vm = vm_gp.max(axis=1)
        # Identify interior elements that do not touch Dirichlet boundary nodes
        touches_fixed = np.any(fixed_node_mask[self.elem_nodes], axis=1)
        interior_mask = ~touches_fixed
        vm_int = vm[interior_mask] if np.any(interior_mask) else vm
        int_indices = np.flatnonzero(interior_mask) if np.any(interior_mask) else np.arange(self.n_elem)
        peak_int_el = int(int_indices[np.argmax(vm_int)])
        peak_all_el = int(np.argmax(vm))

        return {
            "u_nodes": u_nodes,
            "disp_mag": disp_mag,
            "vm_elem": vm,
            "interior_mask": interior_mask,
            "MaxDisplacementMm": float(disp_mag.max()),
            "PeakVonMisesMPa_All": float(vm.max()),
            "PeakVonMisesMPa_Interior": float(vm_int.max()),
            "P99VonMisesMPa": float(np.percentile(vm_int, 99.0)),
            "P95VonMisesMPa": float(np.percentile(vm_int, 95.0)),
            "PeakInteriorCoordsMm": [round(float(v), 2) for v in self.elem_centers[peak_int_el]],
            "PeakAllCoordsMm": [round(float(v), 2) for v in self.elem_centers[peak_all_el]],
            "FreeDofs": int(len(free_dofs)),
        }


def distribute_force(f_vec: np.ndarray, mask: np.ndarray, force_xyz_n: tuple[float, float, float]) -> int:
    """Distribute a total force [N] uniformly across selected nodes; assert non-empty mask."""
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        raise RuntimeError("Empty force node mask!")
    for axis, val in enumerate(force_xyz_n):
        if val != 0.0:
            f_vec[3 * idx + axis] += val / idx.size
    return int(idx.size)


def distribute_moment_couple(
    f_vec: np.ndarray,
    mask: np.ndarray,
    coords: np.ndarray,
    moment_nm: float,
    arm_axis: int,
    force_axis: int,
    ref_coord_mm: float | None = None,
) -> int:
    """Apply moment M [N·m] over nodes by linear-in-(coord[arm_axis] - ref) force along force_axis.

    Positive sign convention: F_i = alpha * r_i such that sum(r_mm * 1e-3 * F_i) = moment_nm.
    """
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        raise RuntimeError("Empty moment node mask!")
    c = coords[idx, arm_axis]
    ref = float(np.mean(c)) if ref_coord_mm is None else float(ref_coord_mm)
    r_m = (c - ref) * 1e-3
    r_m = r_m - np.mean(r_m)  # zero net force residual
    denom = float(np.sum(r_m**2))
    if denom < 1e-12:
        raise RuntimeError("Degenerate moment arm distribution!")
    f_i = (moment_nm / denom) * r_m
    f_vec[3 * idx + force_axis] += f_i
    return int(idx.size)


def make_2d_stress_map(
    mesh: VoxelFeaMesh, vm_elem: np.ndarray, interior_mask: np.ndarray, plane: str
) -> dict:
    """Max-project interior von Mises stress onto XY or XZ plane for real-geometry plotting."""
    vals = np.where(interior_mask, vm_elem, np.nan)
    grid = np.full((mesh.nx, mesh.ny, mesh.nz), np.nan, dtype=np.float64)
    ix, iy, iz = mesh.elem_ijk[:, 0], mesh.elem_ijk[:, 1], mesh.elem_ijk[:, 2]
    grid[ix, iy, iz] = vals
    if plane == "XY":
        valid = np.any(~np.isnan(grid), axis=2)
        safe = np.where(np.isnan(grid), -np.inf, grid)
        proj = np.where(valid, np.max(safe, axis=2), np.nan).T  # shape (ny, nx)
        return {"x": mesh.xs, "y": mesh.ys, "field": proj, "xlabel": "X (mm)", "ylabel": "Y (mm)"}
    if plane == "XZ":
        valid = np.any(~np.isnan(grid), axis=1)
        safe = np.where(np.isnan(grid), -np.inf, grid)
        proj = np.where(valid, np.max(safe, axis=1), np.nan).T  # shape (nz, nx)
        return {"x": mesh.xs, "y": mesh.zs, "field": proj, "xlabel": "X (mm)", "ylabel": "Z (mm)"}
    raise ValueError(plane)


def verify_cantilever_benchmark() -> dict:
    """Verify H8-I9 element accuracy against Timoshenko beam theory on a 50x10x4 mm Al 6061-T6 cantilever."""
    young_mpa, nu = 68900.0, 0.33
    length_mm, width_mm, thick_mm = 50.0, 10.0, 4.0
    load_n = 10.0
    nx, ny, nz = 35, 7, 3
    hx, hy, hz = length_mm / nx, width_mm / ny, thick_mm / nz
    occ = np.ones((nx, ny, nz), dtype=bool)
    xs = (np.arange(nx) + 0.5) * hx
    ys = (np.arange(ny) + 0.5) * hy
    zs = (np.arange(nz) + 0.5) * hz
    mesh = VoxelFeaMesh("CantileverBenchmark", occ, (xs, ys, zs), (hx, hy, hz), young_mpa, nu)
    c = mesh.node_coords
    fixed = c[:, 0] <= 1e-6
    f = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
    distribute_force(f, c[:, 0] >= length_mm - 1e-6, (0.0, 0.0, -load_n))
    res = mesh.solve(fixed, f)
    w_fem = float(-np.mean(res["u_nodes"][c[:, 0] >= length_mm - 1e-6, 2]))

    i_sec = width_mm * thick_mm**3 / 12.0
    g_mod = young_mpa / (2.0 * (1.0 + nu))
    w_timo = (load_n * length_mm**3) / (3.0 * young_mpa * i_sec) + (load_n * length_mm) / ((5.0 / 6.0) * g_mod * width_mm * thick_mm)
    sig_exact_hx = (load_n * (length_mm - hx)) / (width_mm * thick_mm**2 / 6.0)
    disp_err_pct = 100.0 * (w_fem - w_timo) / w_timo
    stress_err_pct = 100.0 * (res["PeakVonMisesMPa_Interior"] - sig_exact_hx) / sig_exact_hx
    assert abs(disp_err_pct) < 2.5, f"H8-I9 deflection error {disp_err_pct:.2f}% >= 2.5%"
    assert abs(stress_err_pct) < 15.0, f"H8-I9 Gauss stress error {stress_err_pct:.2f}% >= 15%"
    return {
        "ElementFormulation": "H8-I9 (Wilson incompatible bending modes + 2x2x2 Gauss stress)",
        "BeamDimensionsMm": [length_mm, width_mm, thick_mm],
        "GridShape": [nx, ny, nz],
        "TipDeflectionFemMm": round(w_fem, 5),
        "TipDeflectionTimoshenkoMm": round(w_timo, 5),
        "DeflectionErrorPct": round(disp_err_pct, 2),
        "GaussPeakStressInteriorMPa": round(res["PeakVonMisesMPa_Interior"], 2),
        "EulerBernoulliAtHxMPa": round(sig_exact_hx, 2),
        "StressErrorPct": round(stress_err_pct, 2),
    }


def run_tool_carrier_fea() -> tuple[dict, dict]:
    """3D FEA of PA12-CF15 ToolCarrier_J6Yoke under static & 3.5g emergency-brake shock."""
    stl_path = STAGES / "SixAxisArm-J1J6Grip-Drives" / "source" / "geometry" / "ToolCarrier_J6Yoke.stl"
    tris, vol, bmin, bmax = load_stl_mm(stl_path)
    occ, axes, pitch, vmeta = voxelize_stl_zray(tris, vol, bmin, bmax, (1.28, 1.15, 1.25))
    mesh = VoxelFeaMesh("ToolCarrier_J6Yoke", occ, axes, pitch, young_mpa=9000.0, nu=0.35)
    c = mesh.node_coords

    # Clamped rear hub flange (J6 output shaft flange face, R <= 10.5 mm)
    fixed = (c[:, 0] <= 4.3) & (np.hypot(c[:, 1], c[:, 2]) <= 10.5)
    # Exact symmetric RailCheeks (exclude NEMA 11 motor bracket at Y <= -67 mm)
    pos_wing = (c[:, 0] >= 16.0) & (c[:, 0] <= 22.5) & (c[:, 1] >= 46.0) & (c[:, 1] <= 53.5)
    neg_wing = (c[:, 0] >= 16.0) & (c[:, 0] <= 22.5) & (c[:, 1] <= -46.0) & (c[:, 1] >= -53.5)
    both_wings = pos_wing | neg_wing
    assert abs(float(np.mean(c[both_wings, 1]))) < 1.0, "Wing masks are asymmetric!"
    nema11_flange = (c[:, 1] <= -67.2) & (np.hypot(c[:, 0] - 41.0, c[:, 2]) >= 6.8)

    def build_load(g_factor: float) -> np.ndarray:
        f = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
        # Opposed Tr8x2 L/R screw equilibrates 14 N/jaw internally in tension; residual 25% rail spread = +/-3.5 N
        distribute_force(f, pos_wing, (0.0, 3.5, 0.0))
        distribute_force(f, neg_wing, (0.0, -3.5, 0.0))
        # Jaws (0.09068 kg) + 200 g payload = 0.29068 kg cantilevered 35 mm ahead of wings (50%/50% symmetric)
        f_distal_z = -0.29068 * 9.80665 * g_factor
        m_distal_y = abs(f_distal_z) * 0.035
        distribute_force(f, pos_wing, (0.0, 0.0, 0.5 * f_distal_z))
        distribute_force(f, neg_wing, (0.0, 0.0, 0.5 * f_distal_z))
        # -Z drop produces tension (+X) on +Z top fibers and compression (-X) on -Z bottom fibers
        distribute_moment_couple(f, pos_wing, c, 0.5 * m_distal_y, arm_axis=2, force_axis=0, ref_coord_mm=0.0)
        distribute_moment_couple(f, neg_wing, c, 0.5 * m_distal_y, arm_axis=2, force_axis=0, ref_coord_mm=0.0)
        # NEMA 11 motor + rear encoder (0.125 kg at Y = -90 mm, 21 mm behind flange Y = -69 mm)
        f_mot_z = -0.125 * 9.80665 * g_factor
        m_mot_x = abs(f_mot_z) * 0.021
        distribute_force(f, nema11_flange, (0.0, 0.0, f_mot_z))
        # Overhung -Z at dY=-21mm produces +Mx: pull top (+Z) fibers toward -Y and bottom (-Z) fibers toward +Y
        distribute_moment_couple(f, nema11_flange, c, -m_mot_x, arm_axis=2, force_axis=1, ref_coord_mm=0.0)
        return f

    res_static = mesh.solve(fixed, build_load(1.0))
    res_shock = mesh.solve(fixed, build_load(3.5))

    # Pure distal-only unit load (1 kg = 9.80665 N at 35 mm overhang, 50/50 symmetric) for clean elastic compliance
    f_distal_unit = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
    distribute_force(f_distal_unit, pos_wing, (0.0, 0.0, -0.5 * 9.80665))
    distribute_force(f_distal_unit, neg_wing, (0.0, 0.0, -0.5 * 9.80665))
    distribute_moment_couple(f_distal_unit, pos_wing, c, 0.5 * 9.80665 * 0.035, arm_axis=2, force_axis=0, ref_coord_mm=0.0)
    distribute_moment_couple(f_distal_unit, neg_wing, c, 0.5 * 9.80665 * 0.035, arm_axis=2, force_axis=0, ref_coord_mm=0.0)
    res_unit = mesh.solve(fixed, f_distal_unit)

    def wing_tip_sag(u_nodes: np.ndarray) -> tuple[float, float]:
        center_sag = 0.5 * (float(-np.mean(u_nodes[pos_wing, 2])) + float(-np.mean(u_nodes[neg_wing, 2])))
        slope_y = 0.5 * (
            float(np.polyfit(c[pos_wing, 2], u_nodes[pos_wing, 0], 1)[0])
            + float(np.polyfit(c[neg_wing, 2], u_nodes[neg_wing, 0], 1)[0])
        )
        return center_sag, center_sag + abs(slope_y) * 35.0

    tip_sag_static_mm, wing_tip_deflection_mm = wing_tip_sag(res_static["u_nodes"])
    _, c_tc_mm_per_kg = wing_tip_sag(res_unit["u_nodes"])

    m_clamp_nmm = (0.29068 * 9.80665 * (55.0 - 2.05) + 0.125 * 9.80665 * 41.0)
    sigma_analyt_static = m_clamp_nmm / (24.0 * 4.0**2 / 6.0)

    sig_xy = 75.0
    sig_z = 55.0
    report = {
        "Material": "PA12-CF15",
        "ElasticModulusGPa": 9.0,
        "PoissonRatio": 0.35,
        "YieldStrengthXY_MPa": sig_xy,
        "InterlayerStrengthZ_MPa": sig_z,
        "ClampLoadModel": "Self-equilibrated opposed Tr8x2 screw tension (14 N/jaw); +/-3.5 N residual guide-rail lateral spread; symmetric RailCheek masks",
        "VoxelMeta": vmeta,
        "Static_1g_200g_28NClamp": {
            "MaxDisplacementMm": round(res_static["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_static["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_static["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_static["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_static["PeakInteriorCoordsMm"],
            "AnalyticalPlateRootEstMPa": round(sigma_analyt_static, 2),
            "SafetyFactor_XY_75MPa": round(sig_xy / res_static["PeakVonMisesMPa_Interior"], 2),
            "SafetyFactor_Z_55MPa": round(sig_z / res_static["PeakVonMisesMPa_Interior"], 2),
            "WingCenterSagMm": round(tip_sag_static_mm, 4),
            "FingerTipProjectedSagMm": round(wing_tip_deflection_mm, 4),
            "DistalComplianceMmPerKg": round(c_tc_mm_per_kg, 4),
        },
        "Cnc6061T6_UpgradeSensitivity": {
            "Material": "CNC 6061-T6 (E=68.9 GPa, Sy=276 MPa)",
            "MassPenaltyG": round((2700.0 - 1350.0) * vmeta["StlVolumeMm3"] * 1e-6, 1),
            "MaxWingClampDispShockMm": round(res_shock["MaxDisplacementMm"] * (9.0 / 68.9), 4),
            "ShockSafetyFactor_276MPa": round(276.0 / res_shock["PeakVonMisesMPa_Interior"], 2),
            "DistalComplianceMmPerKg": round(c_tc_mm_per_kg * (9.0 / 68.9), 4),
        },
        "Shock_3p5g_200g_28NClamp": {
            "MaxDisplacementMm": round(res_shock["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_shock["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_shock["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_shock["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_shock["PeakInteriorCoordsMm"],
            "SafetyFactor_XY_75MPa": round(sig_xy / res_shock["PeakVonMisesMPa_Interior"], 2),
            "SafetyFactor_Z_55MPa": round(sig_z / res_shock["PeakVonMisesMPa_Interior"], 2),
        },
    }
    field_map = make_2d_stress_map(mesh, res_shock["vm_elem"], res_shock["interior_mask"], "XY")
    field_map["peak_xy"] = res_shock["PeakInteriorCoordsMm"][:2]
    field_map["peak_vm"] = res_shock["PeakVonMisesMPa_Interior"]
    return report, field_map


def run_wrist_pitch_fea() -> tuple[dict, dict]:
    """3D FEA of CNC 6061-T6 WristPitch_J6Housing under static & 3.5g brake shock + J6 stall torque."""
    stl_path = STAGES / "SixAxisArm-J1J6Grip-Drives" / "source" / "geometry" / "WristPitch_J6Housing.stl"
    tris, vol, bmin, bmax = load_stl_mm(stl_path)
    occ, axes, pitch, vmeta = voxelize_stl_zray(tris, vol, bmin, bmax, (1.00, 0.85, 0.60))
    mesh = VoxelFeaMesh("WristPitch_J6Housing", occ, axes, pitch, young_mpa=68900.0, nu=0.33)
    c = mesh.node_coords
    ec = mesh.elem_centers
    spine_z_layers = np.unique(np.round(ec[(ec[:, 0] >= 35.5) & (ec[:, 0] <= 41.0) & (ec[:, 2] <= -11.5), 2], 2))
    assert len(spine_z_layers) >= 3, f"Expected >= 3 Z layers in 1.80 mm spine, got {len(spine_z_layers)}"

    # J5 pivot cheek fixed around J5 clevis (-14 <= x <= 6.0, y <= 6.8)
    fixed = (c[:, 0] <= 6.0) & (c[:, 1] <= 6.8)
    r_j6 = np.hypot(c[:, 1] - 10.0, c[:, 2])
    front_bore = (c[:, 0] >= 40.8) & (r_j6 >= 3.8) & (r_j6 <= 7.8)
    rear_bore = (c[:, 0] >= 20.5) & (c[:, 0] <= 28.5) & (r_j6 >= 3.8) & (r_j6 <= 7.8)
    inter_bore = (c[:, 0] >= 20.5) & (c[:, 0] <= 43.3) & (np.hypot(c[:, 1] - 10.0, c[:, 2] - 15.8) <= 4.6)
    motor_plate = (c[:, 0] >= 31.8) & (c[:, 0] <= 36.0) & (c[:, 2] >= 20.5)

    # Distal mass = ToolCarrier 0.27699 + JawLeft 0.04534 + JawRight 0.04534 + 0.200 payload = 0.56767 kg
    m_distal = 0.56767
    l_cg_m = 0.0465
    dx_bear_m = 0.0179  # 42.4 - 24.5 mm

    def build_load(g_factor: float, stall_mesh_n: float) -> np.ndarray:
        f = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
        f_total_z = -m_distal * 9.80665 * g_factor
        m_y = abs(f_total_z) * l_cg_m
        f_front = f_total_z - (m_y / dx_bear_m)
        f_rear = +(m_y / dx_bear_m)
        distribute_force(f, front_bore, (0.0, 0.0, f_front))
        distribute_force(f, rear_bore, (0.0, 0.0, f_rear))
        # J6 8HS15 + encoder (0.095 kg) cantilevered 24 mm behind (-X) motor bulkhead
        f_mot = -0.095 * 9.80665 * g_factor
        distribute_force(f, motor_plate, (0.0, 0.0, f_mot))
        distribute_moment_couple(f, motor_plate, c, -abs(f_mot) * 0.024, arm_axis=2, force_axis=0, ref_coord_mm=31.0)
        if stall_mesh_n != 0.0:
            # Gear mesh tangential force at J6 stall (0.275 N·m output / 11 mm pitch radius = 25.0 N)
            distribute_force(f, front_bore | rear_bore, (0.0, -stall_mesh_n, 0.0))
            distribute_force(f, inter_bore, (0.0, +stall_mesh_n, 0.0))
        return f

    res_static = mesh.solve(fixed, build_load(1.0, 0.0))
    res_shock = mesh.solve(fixed, build_load(3.5, 25.0))

    # Pure distal unit load (1 kg at 46.5 mm overhang) for clean elastic compliance
    f_distal_unit = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
    f_u_z = -9.80665
    m_u_y = abs(f_u_z) * l_cg_m
    distribute_force(f_distal_unit, front_bore, (0.0, 0.0, f_u_z - m_u_y / dx_bear_m))
    distribute_force(f_distal_unit, rear_bore, (0.0, 0.0, +(m_u_y / dx_bear_m)))
    res_unit = mesh.solve(fixed, f_distal_unit)

    def wp_tip_sag(u_nodes: np.ndarray) -> float:
        z_front = float(np.mean(u_nodes[front_bore, 2]))
        z_rear = float(np.mean(u_nodes[rear_bore, 2]))
        slope_bear = (z_front - z_rear) / 17.9
        return max(0.0, -(z_front + slope_bear * 60.6))

    tip_sag_static_mm = wp_tip_sag(res_static["u_nodes"])
    c_wp_mm_per_kg = wp_tip_sag(res_unit["u_nodes"])

    # Analytical outer-fiber bending stress at critical 18.0 x 1.80 mm bottom spine root (X = 35.4 mm)
    sigma_y_6061 = 276.0
    f_front_1g = abs(-m_distal * 9.80665 - (m_distal * 9.80665 * l_cg_m) / dx_bear_m)
    m_spine_nmm = f_front_1g * (42.4 - 35.4) + (m_distal * 9.80665) * 7.0
    w_spine = 18.0 * (1.80**2) / 6.0  # 9.72 mm^3
    sigma_analyt_spine = m_spine_nmm / w_spine

    report = {
        "Material": "CNC 6061-T6",
        "ElasticModulusGPa": 68.9,
        "PoissonRatio": 0.33,
        "YieldStrengthMPa": sigma_y_6061,
        "VoxelMeta": vmeta,
        "BottomSpineZLayers": int(len(spine_z_layers)),
        "Static_1g_200g": {
            "MaxDisplacementMm": round(res_static["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_static["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_static["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_static["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_static["PeakInteriorCoordsMm"],
            "AnalyticalSpineRootEstMPa": round(sigma_analyt_spine, 2),
            "SafetyFactor_276MPa": round(sigma_y_6061 / res_static["PeakVonMisesMPa_Interior"], 2),
            "ProjectedToolTipSagMm": round(tip_sag_static_mm, 4),
            "DistalComplianceMmPerKg": round(c_wp_mm_per_kg, 4),
        },
        "Shock_3p5g_200g_Stall25N": {
            "MaxDisplacementMm": round(res_shock["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_shock["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_shock["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_shock["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_shock["PeakInteriorCoordsMm"],
            "SafetyFactor_276MPa": round(sigma_y_6061 / res_shock["PeakVonMisesMPa_Interior"], 2),
        },
    }
    field_map = make_2d_stress_map(mesh, res_shock["vm_elem"], res_shock["interior_mask"], "XZ")
    field_map["peak_xy"] = [res_shock["PeakInteriorCoordsMm"][0], res_shock["PeakInteriorCoordsMm"][2]]
    field_map["peak_vm"] = res_shock["PeakVonMisesMPa_Interior"]
    return report, field_map


def run_gt3_motor_plate_fea() -> tuple[dict, dict, dict]:
    """3D FEA of 6061-T6 GT3_MotorPlate + analytical 4xM4 Grade 12.9 standoff verification."""
    stl_path = STAGES / "SixAxisArm-J2-GT3" / "source" / "geometry" / "GT3_MotorPlate.stl"
    tris, vol, bmin, bmax = load_stl_mm(stl_path)
    # 4 exact Z layers across 4.0 mm plate [-70.0, -66.0]
    occ, axes, pitch, vmeta = voxelize_stl_zray(tris, vol, bmin, bmax, (1.45, 1.45, 1.00))
    mesh = VoxelFeaMesh("GT3_MotorPlate", occ, axes, pitch, young_mpa=68900.0, nu=0.33)
    c = mesh.node_coords

    c_gt3 = 50.167727
    stay_pts = [(-29.0, c_gt3 - 20.5), (29.0, c_gt3 - 20.5), (-29.0, c_gt3 + 20.5), (29.0, c_gt3 + 20.5)]
    fixed = np.zeros(mesh.n_nodes, dtype=bool)
    for sx, sy in stay_pts:
        fixed |= np.hypot(c[:, 0] - sx, c[:, 1] - sy) <= 4.0

    r_center = np.hypot(c[:, 0], c[:, 1] - c_gt3)
    carrier_ring = (r_center >= 11.5) & (r_center <= 23.5)

    r_16t_m = 16.0 * 3.0 / math.tau / 1000.0  # 0.0076394 m
    belt_z_offset_m = 0.0125  # |-55.5 - (-68.0)| = 12.5 mm from CAD
    motor_mass_kg = 1.140     # 0.76 kg motor + 0.38 kg MGL17-G5
    motor_cg_offset_m = 0.097 # CAD Z=-165 mm relative to plate Z=-68 mm

    def build_load(pulley_torque_nm: float, g_factor: float) -> tuple[np.ndarray, dict]:
        f = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
        f_tang = pulley_torque_nm / r_16t_m
        f_belt = f_tang + 45.0  # belt preload 45 N
        f_mot = motor_mass_kg * 9.80665 * g_factor
        m_x_total = f_belt * belt_z_offset_m + f_mot * motor_cg_offset_m
        f_shear_y = -(f_belt + f_mot)

        distribute_force(f, carrier_ring, (0.0, f_shear_y, 0.0))
        # Out-of-plane bending moment M_x applied via F_z linearly proportional to (Y - c_gt3)
        distribute_moment_couple(f, carrier_ring, c, m_x_total, arm_axis=1, force_axis=2, ref_coord_mm=c_gt3)
        # In-plane reaction torque M_z via tangential forces (F_x, F_y) = M_z / sum(r^2) * (-y, +x)
        idx = np.flatnonzero(carrier_ring)
        dx_m = c[idx, 0] * 1e-3
        dy_m = (c[idx, 1] - c_gt3) * 1e-3
        r2_sum = float(np.sum(dx_m**2 + dy_m**2))
        f[3 * idx + 0] += -(pulley_torque_nm / r2_sum) * dy_m
        f[3 * idx + 1] += +(pulley_torque_nm / r2_sum) * dx_m

        loads = {
            "PulleyTorqueNm": round(pulley_torque_nm, 3),
            "BeltRadialPullN": round(f_belt, 1),
            "MotorGravityShearN": round(f_mot, 1),
            "TotalRadialShearN": round(abs(f_shear_y), 1),
            "OutOfPlaneMomentMxNm": round(m_x_total, 3),
        }
        return f, loads

    f_nom, loads_nom = build_load(1.061, 1.0)    # PeakAxisImpliedPulleyTorqueNm = 1.0612 N·m (j2_drive_validation.json)
    f_shock, loads_shock = build_load(1.830, 2.0) # Uncoordinated BrakeScenario MaxPulleyTorqueNm = 1.8303 N·m

    res_nom = mesh.solve(fixed, f_nom)
    res_shock = mesh.solve(fixed, f_shock)

    f_unit = np.zeros(3 * mesh.n_nodes, dtype=np.float64)
    distribute_force(f_unit, carrier_ring, (0.0, -100.0, 0.0))
    res_unit = mesh.solve(fixed, f_unit)
    k_plate_y_n_per_mm = 100.0 / float(-np.mean(res_unit["u_nodes"][carrier_ring, 1]))

    # Closed-form check of 4x M4 Grade 12.9 Standoffs (A_t = 8.78 mm^2, d_minor = 3.24 mm, spacing 58x41 mm, L=19 mm)
    a_t = 8.78  # mm^2
    sig_y_bolt = 1100.0  # MPa (ISO 898-1 Class 12.9)
    w_bolt = math.pi * (3.24**3) / 32.0

    def standoff_check(loads: dict) -> dict:
        # Worst-case axial tension on upper pair from overturning M_x over 41 mm vertical span
        f_ax_per_bolt = (loads["OutOfPlaneMomentMxNm"] * 1000.0) / (2.0 * 41.0)
        v_shear_per_bolt = loads["TotalRadialShearN"] / 4.0
        sig_t = f_ax_per_bolt / a_t
        tau_v = v_shear_per_bolt / a_t
        # Conservative 25% cantilever frame-sway bending moment on M4 shank
        m_sway_nmm = 0.25 * (v_shear_per_bolt * 19.0 / 2.0)
        sig_bend = m_sway_nmm / w_bolt
        sig_vm_bolt = math.sqrt((sig_t + sig_bend) ** 2 + 3.0 * tau_v**2)
        req_preload_n = 1.5 * (v_shear_per_bolt / 0.15) + f_ax_per_bolt
        return {
            "AxialTensionPerBoltN": round(f_ax_per_bolt, 1),
            "ShearPerBoltN": round(v_shear_per_bolt, 1),
            "SwayBendingStressMPa": round(sig_bend, 2),
            "BoltVonMisesMPa": round(sig_vm_bolt, 2),
            "BoltSafetyFactor_Grade12p9": round(sig_y_bolt / sig_vm_bolt, 2),
            "RequiredPreloadPerBoltN": round(req_preload_n, 1),
        }

    # Sensitivity check if shock SF < 1.8: thicker 6.0 mm CNC plate scales bending stiffness as (6/4)^3, stress as (4/6)^2
    sig_y_6061 = 276.0
    sf_nom = sig_y_6061 / res_nom["PeakVonMisesMPa_Interior"]
    sf_shock = sig_y_6061 / res_shock["PeakVonMisesMPa_Interior"]
    report = {
        "Material": "CNC 6061-T6 (4.0 mm plate)",
        "ElasticModulusGPa": 68.9,
        "PoissonRatio": 0.33,
        "YieldStrengthMPa": sig_y_6061,
        "VoxelMeta": vmeta,
        "InPlaneRadialStiffnessNPerMm": round(k_plate_y_n_per_mm, 1),
        "ControlledStop_NominalPeak": {
            "Loads": loads_nom,
            "MaxDisplacementMm": round(res_nom["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_nom["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_nom["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_nom["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_nom["PeakInteriorCoordsMm"],
            "SafetyFactor_276MPa": round(sf_nom, 2),
            "Standoffs_4xM4_Grade12p9": standoff_check(loads_nom),
        },
        "EmergencyBrake_UncoordinatedShock": {
            "Loads": loads_shock,
            "MaxDisplacementMm": round(res_shock["MaxDisplacementMm"], 4),
            "PeakVonMisesMPa_Interior": round(res_shock["PeakVonMisesMPa_Interior"], 2),
            "PeakVonMisesMPa_All": round(res_shock["PeakVonMisesMPa_All"], 2),
            "P99VonMisesMPa": round(res_shock["P99VonMisesMPa"], 2),
            "PeakInteriorCoordsMm": res_shock["PeakInteriorCoordsMm"],
            "SafetyFactor_276MPa": round(sf_shock, 2),
            "Standoffs_4xM4_Grade12p9": standoff_check(loads_shock),
        },
        "PlateThickness6mmSensitivity": {
            "ThicknessMm": 6.0,
            "StressScaleFactor": round((4.0 / 6.0) ** 2, 4),
            "EstShockVonMisesMPa": round(res_shock["PeakVonMisesMPa_Interior"] * (4.0 / 6.0) ** 2, 2),
            "EstShockSafetyFactor_276MPa": round(sf_shock * (6.0 / 4.0) ** 2, 2),
        },
    }
    standoff_summary = {
        "BoltSpec": "4x M4 ISO 898-1 Class 12.9 + OD 8 mm DriveStandoff sleeves (L=19 mm, 58x41 mm pattern)",
        "YieldStrengthMPa": sig_y_bolt,
        "TensileStressAreaMm2": a_t,
        "NominalPeak": report["ControlledStop_NominalPeak"]["Standoffs_4xM4_Grade12p9"],
        "BrakeShock": report["EmergencyBrake_UncoordinatedShock"]["Standoffs_4xM4_Grade12p9"],
    }
    field_map = make_2d_stress_map(mesh, res_shock["vm_elem"], res_shock["interior_mask"], "XY")
    field_map["peak_xy"] = res_shock["PeakInteriorCoordsMm"][:2]
    field_map["peak_vm"] = res_shock["PeakVonMisesMPa_Interior"]
    return report, standoff_summary, field_map


def run_leadscrew_analytical() -> dict:
    """Analytical verification of Ti-6Al-4V Gripper_Tr8x2_LeadScrew."""
    d_minor = 5.50  # mm
    l_free = 89.6   # mm
    l_span = 98.0   # mm between cheek bearings
    e_mpa = 113800.0
    sig_y = 880.0

    area = 0.25 * math.pi * d_minor**2
    i_sec = math.pi * d_minor**4 / 64.0
    j_sec = math.pi * d_minor**4 / 32.0
    w_bend = i_sec / (0.5 * d_minor)
    w_tors = j_sec / (0.5 * d_minor)

    f_ax = 28.0        # N max motor clamp / > 26.00 N self-lock
    t_stall_nmm = 56.0 # 0.056 N·m max motor torque
    sig_ax = f_ax / area
    tau_tor = t_stall_nmm / w_tors
    vm_static = math.sqrt(sig_ax**2 + 3.0 * tau_tor**2)

    # Shock: 50% of (200 g payload + 90.7 g jaws) under 3.5g inertial load carried as center bending
    f_lat_shock = 0.5 * (0.2907 * 9.80665 * 3.5)
    m_bend_shock = f_lat_shock * l_span / 4.0
    sig_bend_shock = m_bend_shock / w_bend
    vm_shock = math.sqrt((sig_ax + sig_bend_shock) ** 2 + 3.0 * tau_tor**2)

    # Euler critical buckling load (pinned-pinned conservative, K = 1.0)
    p_cr_n = (math.pi**2 * e_mpa * i_sec) / (l_free**2)
    return {
        "Material": "Ti-6Al-4V",
        "ElasticModulusGPa": 113.8,
        "YieldStrengthMPa": sig_y,
        "MinorDiameterMm": d_minor,
        "ThreadLengthMm": l_free,
        "AxialLoadMaxN": f_ax,
        "StallTorqueNm": 0.056,
        "StaticVonMisesMPa": round(vm_static, 2),
        "StaticSafetyFactor": round(sig_y / vm_static, 1),
        "ShockLateralForceN": round(f_lat_shock, 2),
        "ShockVonMisesMPa": round(vm_shock, 2),
        "ShockSafetyFactor": round(sig_y / vm_shock, 1),
        "EulerCriticalBucklingN": round(p_cr_n, 1),
        "BucklingSafetyFactor": round(p_cr_n / f_ax, 1),
    }


def compute_tip_compliance_and_f1(
    tc_report: dict, wp_report: dict, mp_report: dict
) -> dict:
    """Cumulative static elastic tip deflection budget at 355 mm table-pick reach + mass-weighted Rayleigh f1."""
    mass_table = json.loads(
        (STAGES / "SixAxisArm-J2-DriveSim" / "detail" / "rigid-group-mass.json").read_text(encoding="utf-8")
    )
    m_map = {row["Name"]: row for row in mass_table}
    m = {name: float(row["MassKg"]) for name, row in m_map.items()}
    m_jaws = m["JawLeft"] + m["JawRight"]

    # Exact top-down kinematics from arm-layout.json at r_tip = 0.355 m, z = 0.031 m (with tool0 = [0.059, 0, 0])
    l1 = 0.170
    l2_eff = 0.188  # Forearm 0.155 + WristRoll->WristPitch 0.033
    tool_ext = 0.044 + 0.059  # 0.103 m
    z_shoulder = 0.125
    r_tip = 0.355
    xw = r_tip
    zw = 0.031 + tool_ext - z_shoulder
    d2 = xw * xw + zw * zw
    sin_q3 = (l1 * l1 + l2_eff * l2_eff - d2) / (2.0 * l1 * l2_eff)
    cos_q3 = math.sqrt(max(0.0, 1.0 - sin_q3 * sin_q3))
    q3 = math.atan2(sin_q3, cos_q3)
    a_coef = l1 - l2_eff * sin_q3
    b_coef = l2_eff * cos_q3
    q2 = math.atan2(a_coef * xw - b_coef * zw, a_coef * zw + b_coef * xw)
    q5 = (math.pi / 2.0) - q2 - q3

    def rot_y(ang: float) -> np.ndarray:
        c, s = math.cos(ang), math.sin(ang)
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)

    p_ua = np.array([0.0, 0.025, 0.125])
    r_ua = rot_y(q2)
    p_fa = p_ua + r_ua @ np.array([0.0, 0.024, 0.170])
    r_fa = r_ua @ rot_y(q3)
    p_wr = p_fa + r_fa @ np.array([0.155, 0.012, 0.0])
    r_wr = r_fa
    p_wp = p_wr + r_wr @ np.array([0.033, 0.021, 0.0])
    r_wp = r_wr @ rot_y(q5)
    p_tc = p_wp + r_wp @ np.array([0.044, 0.010, 0.0])
    r_tc = r_wp

    def com_x(p_link: np.ndarray, r_link: np.ndarray, name: str) -> float:
        cw = p_link + r_link @ np.asarray(m_map[name]["CenterM"], dtype=float)
        return float(cw[0] - p_ua[0])

    x_jaws = float(((p_tc + r_tc @ np.array([0.035, 0.0, 0.0]))[0]) - p_ua[0])
    x_cg = {
        "UpperArm": com_x(p_ua, r_ua, "UpperArm"),
        "Forearm": com_x(p_fa, r_fa, "Forearm"),
        "WristRoll": com_x(p_wr, r_wr, "WristRoll"),
        "WristPitch": com_x(p_wp, r_wp, "WristPitch"),
        "ToolCarrier": com_x(p_tc, r_tc, "ToolCarrier"),
        "Jaws": x_jaws,
        "Payload": r_tip,
    }

    # 1. Gates GT3 9 mm belt torsional compliance (single-strand active free span 44.63 mm under high pull > 2*preload)
    ea_belt_n = 22000.0
    l_free_span_m = 0.04463
    r_64_m = 64.0 * 0.003 / math.tau  # 0.030558 m
    k_theta_belt = 1.0 * (ea_belt_n / l_free_span_m) * (r_64_m**2)  # N·m/rad

    # 2. GT3_MotorPlate in-plane radial Y compliance projected to J2 angular twist
    k_plate_y_n_per_m = mp_report["InPlaneRadialStiffnessNPerMm"] * 1000.0
    k_theta_plate = k_plate_y_n_per_m * (r_64_m**2)

    # 3. Structural CNC 6061-T6 UpperArm (39x18 mm pocketed box, factor 0.65) + Forearm (34x18 mm, factor 0.65)
    e_al = 68.9e9
    i_upper = 0.65 * (0.018 * (0.039**3) / 12.0)
    i_fore = 0.65 * (0.018 * (0.034**3) / 12.0)

    # 4 & 5. WristPitch + ToolCarrier pure distal compliance from differential 1 kg FEA solves
    c_wp_mm_per_kg = wp_report["Static_1g_200g"]["DistalComplianceMmPerKg"]
    c_tc_mm_per_kg = tc_report["Static_1g_200g_28NClamp"]["DistalComplianceMmPerKg"]

    def eval_payload(payload_kg: float) -> dict:
        m_total_arm = (
            m["UpperArm"] + m["Forearm"] + m["WristRoll"] + m["WristPitch"] + m["ToolCarrier"] + m_jaws + payload_kg
        )
        # Exact J2 static gravity torque at top-down 355 mm reach
        tau_j2 = 9.80665 * (
            m["UpperArm"] * x_cg["UpperArm"]
            + m["Forearm"] * x_cg["Forearm"]
            + m["WristRoll"] * x_cg["WristRoll"]
            + m["WristPitch"] * x_cg["WristPitch"]
            + m["ToolCarrier"] * x_cg["ToolCarrier"]
            + m_jaws * x_cg["Jaws"]
            + payload_kg * x_cg["Payload"]
        )
        delta_belt_mm = (tau_j2 / k_theta_belt) * r_tip * 1000.0
        delta_plate_mm = (tau_j2 / k_theta_plate) * r_tip * 1000.0

        # UpperArm + Forearm cantilevered bending including distal elbow/wrist moments M_elbow, M_wrist
        l1_proj = max(0.02, float(p_fa[0] - p_ua[0]))
        l2_proj = max(0.02, float(p_wp[0] - p_fa[0]))
        m_distal_upper = m["Forearm"] + m["WristRoll"] + m["WristPitch"] + m["ToolCarrier"] + m_jaws + payload_kg
        m_elbow_nm = 9.80665 * (
            m["Forearm"] * max(0.0, x_cg["Forearm"] - l1_proj)
            + m["WristRoll"] * max(0.0, x_cg["WristRoll"] - l1_proj)
            + m["WristPitch"] * max(0.0, x_cg["WristPitch"] - l1_proj)
            + m["ToolCarrier"] * max(0.0, x_cg["ToolCarrier"] - l1_proj)
            + m_jaws * max(0.0, x_cg["Jaws"] - l1_proj)
            + payload_kg * max(0.0, x_cg["Payload"] - l1_proj)
        )
        delta_upper_m = (
            (m_distal_upper * 9.80665 * l1_proj**3) / (3.0 * e_al * i_upper)
            + (m["UpperArm"] * 9.80665 * l1_proj**3) / (8.0 * e_al * i_upper)
            + (m_elbow_nm * l1_proj**2) / (2.0 * e_al * i_upper)
        )
        slope_upper = (
            (m_distal_upper * 9.80665 * l1_proj**2) / (2.0 * e_al * i_upper)
            + (m_elbow_nm * l1_proj) / (e_al * i_upper)
        )

        m_distal_fore = m["WristRoll"] + m["WristPitch"] + m["ToolCarrier"] + m_jaws + payload_kg
        m_wrist_nm = 9.80665 * (
            m["WristPitch"] * max(0.0, x_cg["WristPitch"] - (l1_proj + l2_proj))
            + m["ToolCarrier"] * max(0.0, x_cg["ToolCarrier"] - (l1_proj + l2_proj))
            + m_jaws * max(0.0, x_cg["Jaws"] - (l1_proj + l2_proj))
            + payload_kg * max(0.0, x_cg["Payload"] - (l1_proj + l2_proj))
        )
        delta_fore_m = (
            (m_distal_fore * 9.80665 * l2_proj**3) / (3.0 * e_al * i_fore)
            + (m["Forearm"] * 9.80665 * l2_proj**3) / (8.0 * e_al * i_fore)
            + (m_wrist_nm * l2_proj**2) / (2.0 * e_al * i_fore)
            + slope_upper * max(0.0, r_tip - l1_proj)
        )
        delta_beams_mm = (delta_upper_m + delta_fore_m) * 1000.0
        delta_wp_mm = c_wp_mm_per_kg * (m["ToolCarrier"] + m_jaws + payload_kg)
        delta_tc_mm = c_tc_mm_per_kg * (m_jaws + payload_kg)

        total_sag_mm = delta_belt_mm + delta_plate_mm + delta_beams_mm + delta_wp_mm + delta_tc_mm
        # Mass-weighted Rayleigh quotient across all distal bodies using exact compliance shape y_i
        theta_j2_rad = (tau_j2 / k_theta_belt) + (tau_j2 / k_theta_plate)
        body_items = [
            (m["UpperArm"], theta_j2_rad * x_cg["UpperArm"] + delta_upper_m * 0.45),
            (m["Forearm"], theta_j2_rad * x_cg["Forearm"] + delta_upper_m + 0.5 * (delta_fore_m)),
            (m["WristRoll"], theta_j2_rad * x_cg["WristRoll"] + delta_beams_mm * 1e-3),
            (m["WristPitch"], theta_j2_rad * x_cg["WristPitch"] + (delta_beams_mm + 0.5 * delta_wp_mm) * 1e-3),
            (m["ToolCarrier"], theta_j2_rad * x_cg["ToolCarrier"] + (delta_beams_mm + delta_wp_mm + 0.5 * delta_tc_mm) * 1e-3),
            (m_jaws + payload_kg, total_sag_mm * 1e-3),
        ]
        num_r = sum(mi * max(yi, 1e-9) for mi, yi in body_items)
        den_r = sum(mi * max(yi, 1e-9) ** 2 for mi, yi in body_items)
        f1_hz = (1.0 / (2.0 * math.pi)) * math.sqrt(9.80665 * num_r / max(den_r, 1e-12))

        return {
            "PayloadGrams": int(round(payload_kg * 1000)),
            "J2StaticTorqueNm": round(tau_j2, 3),
            "TotalArmPlusPayloadMassKg": round(m_total_arm, 3),
            "BreakdownMm": {
                "J2_GT3_Belt": round(delta_belt_mm, 4),
                "GT3_MotorPlate": round(delta_plate_mm, 4),
                "UpperArm_Forearm_6061": round(delta_beams_mm, 4),
                "WristPitch_J6Housing": round(delta_wp_mm, 4),
                "ToolCarrier_PA12CF15": round(delta_tc_mm, 4),
            },
            "TotalStaticSagMm": round(total_sag_mm, 4),
            "FirstNaturalFrequencyHz": round(f1_hz, 2),
        }

    p0 = eval_payload(0.0)
    p120 = eval_payload(0.120)
    p200 = eval_payload(0.200)
    p120["IncrementalPayloadSagMm"] = round(p120["TotalStaticSagMm"] - p0["TotalStaticSagMm"], 4)
    p200["IncrementalPayloadSagMm"] = round(p200["TotalStaticSagMm"] - p0["TotalStaticSagMm"], 4)
    p0["IncrementalPayloadSagMm"] = 0.0

    return {
        "Assumptions": {
            "ReachEvaluatedMm": 355.0,
            "GT3Belt9mmEA_N": ea_belt_n,
            "GT3BeltActiveFreeSpanMm": 44.63,
            "PocketedBeamStiffnessFactor": 0.65,
            "RepeatabilityTargetMm": 0.25,
            "FrequencyMethod": "Mass-weighted Rayleigh quotient (omits planetary gearbox torsional compliance & backlash)",
        },
        "GT3BeltTorsionalStiffnessNmPerRad": round(k_theta_belt, 1),
        "MotorPlateTorsionalStiffnessNmPerRad": round(k_theta_plate, 1),
        "Payload_0g": p0,
        "Payload_120g": p120,
        "Payload_200g": p200,
    }


def main() -> None:
    t0 = time.perf_counter()
    print("[B2] Running H8-I9 cantilever verification benchmark...")
    bench_rep = verify_cantilever_benchmark()
    print(f"     -> disp err = {bench_rep['DeflectionErrorPct']:+.2f}%, stress err = {bench_rep['StressErrorPct']:+.2f}%")

    print("[B2] Running 3D H8-I9 voxel FEA on ToolCarrier_J6Yoke (PA12-CF15)...")
    tc_rep, tc_map = run_tool_carrier_fea()
    print(f"     -> done in {time.perf_counter()-t0:.1f}s | Shock peak interior = {tc_rep['Shock_3p5g_200g_28NClamp']['PeakVonMisesMPa_Interior']} MPa | MaxDisp = {tc_rep['Shock_3p5g_200g_28NClamp']['MaxDisplacementMm']} mm")

    t1 = time.perf_counter()
    print("[B2] Running 3D H8-I9 voxel FEA on WristPitch_J6Housing (6061-T6)...")
    wp_rep, wp_map = run_wrist_pitch_fea()
    print(f"     -> done in {time.perf_counter()-t1:.1f}s | Shock peak interior = {wp_rep['Shock_3p5g_200g_Stall25N']['PeakVonMisesMPa_Interior']} MPa")

    t2 = time.perf_counter()
    print("[B2] Running 3D H8-I9 voxel FEA on GT3_MotorPlate (6061-T6)...")
    mp_rep, stand_rep, mp_map = run_gt3_motor_plate_fea()
    print(f"     -> done in {time.perf_counter()-t2:.1f}s | Shock peak interior = {mp_rep['EmergencyBrake_UncoordinatedShock']['PeakVonMisesMPa_Interior']} MPa")

    lead_rep = run_leadscrew_analytical()
    comp_rep = compute_tip_compliance_and_f1(tc_rep, wp_rep, mp_rep)

    # Evaluate pass/fail status honestly against B2 criteria (Static >= 2.5, Shock >= 1.8)
    checks = {
        "ToolCarrier_XY_Static_ge_2p5": tc_rep["Static_1g_200g_28NClamp"]["SafetyFactor_XY_75MPa"] >= 2.5,
        "ToolCarrier_XY_Shock_ge_1p8": tc_rep["Shock_3p5g_200g_28NClamp"]["SafetyFactor_XY_75MPa"] >= 1.8,
        "ToolCarrier_Z_Static_ge_2p5": tc_rep["Static_1g_200g_28NClamp"]["SafetyFactor_Z_55MPa"] >= 2.5,
        "ToolCarrier_Z_Shock_ge_1p8": tc_rep["Shock_3p5g_200g_28NClamp"]["SafetyFactor_Z_55MPa"] >= 1.8,
        "ToolCarrier_MaxDisp_le_0p50mm": tc_rep["Shock_3p5g_200g_28NClamp"]["MaxDisplacementMm"] <= 0.50,
        "WristPitch_Static_ge_2p5": wp_rep["Static_1g_200g"]["SafetyFactor_276MPa"] >= 2.5,
        "WristPitch_Shock_ge_1p8": wp_rep["Shock_3p5g_200g_Stall25N"]["SafetyFactor_276MPa"] >= 1.8,
        "GT3MotorPlate_Nominal_ge_2p5": mp_rep["ControlledStop_NominalPeak"]["SafetyFactor_276MPa"] >= 2.5,
        "GT3MotorPlate_BrakeShock_ge_1p8": mp_rep["EmergencyBrake_UncoordinatedShock"]["SafetyFactor_276MPa"] >= 1.8,
        "GT3Standoffs_BrakeShock_ge_1p8": stand_rep["BrakeShock"]["BoltSafetyFactor_Grade12p9"] >= 1.8,
        "LeadScrew_Shock_ge_1p8": lead_rep["ShockSafetyFactor"] >= 1.8,
        "PayloadSag120g_Within_0p25mm": comp_rep["Payload_120g"]["IncrementalPayloadSagMm"] <= 0.25,
        "PayloadSag200g_Within_0p25mm": comp_rep["Payload_200g"]["IncrementalPayloadSagMm"] <= 0.25,
    }

    summary = {
        "Criteria": {
            "StaticSafetyFactorMin": 2.5,
            "BrakeShockSafetyFactorMin": 1.8,
            "IncrementalPayloadSagTargetMm": 0.25,
        },
        "ElementVerificationBenchmark": bench_rep,
        "ToolCarrier_J6Yoke": tc_rep,
        "WristPitch_J6Housing": wp_rep,
        "GT3_MotorPlate": mp_rep,
        "GT3_Standoffs_4xM4": stand_rep,
        "Gripper_Tr8x2_LeadScrew": lead_rep,
        "FullArmComplianceAndFrequency": comp_rep,
        "AcceptanceChecks": checks,
        "AllChecksPassed": all(checks.values()),
        "TotalSolveSeconds": round(time.perf_counter() - t0, 2),
    }

    out_json = OUTPUT / "b2_structural_fea.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    np.savez_compressed(
        OUTPUT / "b2_fea_fields.npz",
        tc_x=tc_map["x"], tc_y=tc_map["y"], tc_field=tc_map["field"],
        tc_peak_xy=np.array(tc_map["peak_xy"]), tc_peak_vm=np.array(tc_map["peak_vm"]),
        wp_x=wp_map["x"], wp_y=wp_map["y"], wp_field=wp_map["field"],
        wp_peak_xy=np.array(wp_map["peak_xy"]), wp_peak_vm=np.array(wp_map["peak_vm"]),
        mp_x=mp_map["x"], mp_y=mp_map["y"], mp_field=mp_map["field"],
        mp_peak_xy=np.array(mp_map["peak_xy"]), mp_peak_vm=np.array(mp_map["peak_vm"]),
    )
    print(f"[B2] Wrote {out_json} (Total {summary['TotalSolveSeconds']} s). Checks: {checks}")


if __name__ == "__main__":
    main()
