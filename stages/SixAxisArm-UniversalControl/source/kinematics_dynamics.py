"""Standalone URDF parser, FK, geometric Jacobian, and RNE Inverse Dynamics engine for SixAxisArm."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def rot_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation matrix for a unit axis vector and angle [rad]."""
    kx, ky, kz = float(axis[0]), float(axis[1]), float(axis[2])
    c = math.cos(angle)
    s = math.sin(angle)
    v = 1.0 - c
    return np.array(
        [
            [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
            [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
            [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
        ],
        dtype=np.float64,
    )


def parallel_axis_shift(inertia_com: np.ndarray, mass: float, delta: np.ndarray) -> np.ndarray:
    """Shift CoM inertia tensor by displacement vector delta to a new reference point."""
    d2 = float(np.dot(delta, delta))
    return inertia_com + mass * (d2 * np.eye(3) - np.outer(delta, delta))


@dataclass
class LinkProps:
    name: str
    mass: float
    com: np.ndarray
    inertia_com: np.ndarray


@dataclass
class JointProps:
    name: str
    jtype: str
    parent: str
    child: str
    origin_xyz: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float
    effort: float
    velocity: float


class SixAxisURDFModel:
    """Self-contained kinematics & Recursive Newton-Euler dynamics parsed directly from SixAxisArm.urdf."""

    JOINT_NAMES = [
        "J1_BaseYaw",
        "J2_Shoulder",
        "J3_Elbow",
        "J4_ForearmRoll",
        "J5_WristPitch",
        "J6_ToolRoll",
    ]

    def __init__(self, urdf_path: str | Path) -> None:
        self.urdf_path = Path(urdf_path)
        root = ET.parse(self.urdf_path).getroot()

        self.links: dict[str, LinkProps] = {}
        for link_el in root.findall("link"):
            name = link_el.attrib["name"]
            iner = link_el.find("inertial")
            if iner is None:
                self.links[name] = LinkProps(name, 0.0, np.zeros(3), np.zeros((3, 3)))
                continue
            orig = iner.find("origin")
            com = np.fromstring(orig.attrib["xyz"], sep=" ", dtype=np.float64) if orig is not None else np.zeros(3)
            mass = float(iner.find("mass").attrib["value"])
            it = iner.find("inertia").attrib
            ixx, iyy, izz = float(it["ixx"]), float(it["iyy"]), float(it["izz"])
            ixy, ixz, iyz = float(it.get("ixy", 0.0)), float(it.get("ixz", 0.0)), float(it.get("iyz", 0.0))
            ic = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64)
            self.links[name] = LinkProps(name, mass, com, ic)

        self.joints_by_name: dict[str, JointProps] = {}
        for j_el in root.findall("joint"):
            name = j_el.attrib["name"]
            jtype = j_el.attrib["type"]
            parent = j_el.find("parent").attrib["link"]
            child = j_el.find("child").attrib["link"]
            orig_el = j_el.find("origin")
            xyz = np.fromstring(orig_el.attrib["xyz"], sep=" ", dtype=np.float64) if orig_el is not None else np.zeros(3)
            ax_el = j_el.find("axis")
            ax = np.fromstring(ax_el.attrib["xyz"], sep=" ", dtype=np.float64) if ax_el is not None else np.array([0.0, 0.0, 1.0])
            ax = ax / max(np.linalg.norm(ax), 1e-12)
            lim_el = j_el.find("limit")
            if lim_el is not None:
                lower = float(lim_el.attrib.get("lower", 0.0))
                upper = float(lim_el.attrib.get("upper", 0.0))
                effort = float(lim_el.attrib.get("effort", 0.0))
                velocity = float(lim_el.attrib.get("velocity", 0.0))
            else:
                lower = upper = effort = velocity = 0.0
            self.joints_by_name[name] = JointProps(name, jtype, parent, child, xyz, ax, lower, upper, effort, velocity)

        self.arm_joints = [self.joints_by_name[jn] for jn in self.JOINT_NAMES]
        self.q_min = np.array([j.lower for j in self.arm_joints], dtype=np.float64)
        self.q_max = np.array([j.upper for j in self.arm_joints], dtype=np.float64)
        self.effort_limits = np.array([j.effort for j in self.arm_joints], dtype=np.float64)
        self.vel_limits = np.array([j.velocity for j in self.arm_joints], dtype=np.float64)

        self.jaw_left = self.joints_by_name["JawLeftJoint"]
        self.jaw_right = self.joints_by_name["JawRightJoint"]
        self.tool0_joint = self.joints_by_name["Tool0Weld"]

        # Cache composite ToolCarrier inertia (ToolCarrier + JawLeft + JawRight at q_jaw = 0)
        self._tool_lumped = self._build_lumped_tool(payload_kg=0.0)

    def _build_lumped_tool(self, payload_kg: float = 0.0) -> tuple[float, np.ndarray, np.ndarray]:
        """Combine ToolCarrier + JawLeft + JawRight (+ optional point payload at tool0)."""
        tc = self.links["ToolCarrier"]
        jl = self.links["JawLeft"]
        jr = self.links["JawRight"]

        items = [
            (tc.mass, tc.com, tc.inertia_com),
            (jl.mass, self.jaw_left.origin_xyz + jl.com, jl.inertia_com),
            (jr.mass, self.jaw_right.origin_xyz + jr.com, jr.inertia_com),
        ]
        if payload_kg > 0.0:
            items.append((float(payload_kg), self.tool0_joint.origin_xyz.copy(), np.zeros((3, 3), dtype=np.float64)))

        m_tot = sum(m for m, _, _ in items)
        com_tot = sum(m * c for m, c, _ in items) / m_tot
        ic_tot = np.zeros((3, 3), dtype=np.float64)
        for m, c, ic in items:
            ic_tot += parallel_axis_shift(ic, m, c - com_tot)
        return m_tot, com_tot, ic_tot

    def forward_kinematics(self, q6: np.ndarray, q_jaw: float = 0.0) -> dict[str, np.ndarray]:
        """Compute 4x4 World-to-link transforms for all links and tool0."""
        q6 = np.asarray(q6, dtype=np.float64).reshape(6)
        t_world = np.eye(4, dtype=np.float64)
        transforms: dict[str, np.ndarray] = {"World": t_world.copy(), "Base": t_world.copy()}

        t_curr = t_world
        for i, jprop in enumerate(self.arm_joints):
            t_local = np.eye(4, dtype=np.float64)
            t_local[:3, :3] = rot_axis(jprop.axis, float(q6[i]))
            t_local[:3, 3] = jprop.origin_xyz
            t_curr = t_curr @ t_local
            transforms[jprop.child] = t_curr

        for jprop in (self.jaw_left, self.jaw_right):
            t_j = np.eye(4, dtype=np.float64)
            t_j[:3, 3] = jprop.origin_xyz + jprop.axis * float(q_jaw)
            transforms[jprop.child] = t_curr @ t_j

        t_tool = np.eye(4, dtype=np.float64)
        t_tool[:3, 3] = self.tool0_joint.origin_xyz
        transforms["tool0"] = t_curr @ t_tool
        return transforms

    def geometric_jacobian(self, q6: np.ndarray, target: str = "tool0") -> np.ndarray:
        """Compute 6x6 World-frame geometric Jacobian [J_w; J_v] matching MATLAB geometricJacobian."""
        transforms = self.forward_kinematics(q6)
        p_end = transforms[target][:3, 3]
        jac = np.zeros((6, 6), dtype=np.float64)
        for i, jprop in enumerate(self.arm_joints):
            t_i = transforms[jprop.child]
            p_i = t_i[:3, 3]
            z_i = t_i[:3, :3] @ jprop.axis
            jac[:3, i] = z_i
            jac[3:, i] = np.cross(z_i, p_end - p_i)
        return jac

    def inverse_dynamics(
        self,
        q6: np.ndarray,
        dq6: np.ndarray,
        ddq6: np.ndarray,
        payload_kg: float = 0.0,
        g_vec: tuple[float, float, float] = (0.0, 0.0, -9.81),
    ) -> np.ndarray:
        """Exact Recursive Newton-Euler inverse dynamics matching Robotics Toolbox inverseDynamics."""
        q6 = np.asarray(q6, dtype=np.float64).reshape(6)
        dq6 = np.asarray(dq6, dtype=np.float64).reshape(6)
        ddq6 = np.asarray(ddq6, dtype=np.float64).reshape(6)

        # Build body list (indices 0..5 correspond to J1..J6 child links)
        bodies: list[tuple[float, np.ndarray, np.ndarray]] = []
        for i, jprop in enumerate(self.arm_joints):
            if i < 5:
                lp = self.links[jprop.child]
                bodies.append((lp.mass, lp.com, lp.inertia_com))
            else:
                bodies.append(
                    self._tool_lumped if payload_kg == 0.0 else self._build_lumped_tool(payload_kg=payload_kg)
                )

        # Rotation matrices R_rel[i] maps frame i -> frame i-1 (so R_rel[i].T maps frame i-1 -> frame i)
        r_rel = [rot_axis(self.arm_joints[i].axis, float(q6[i])) for i in range(6)]
        p_rel = [self.arm_joints[i].origin_xyz for i in range(6)]
        axes = [self.arm_joints[i].axis for i in range(6)]

        # Forward recursion from Base frame (0) where dummy gravity acceleration = -g_vec
        omega = [np.zeros(3)] * 6
        alpha = [np.zeros(3)] * 6
        f_iner = [np.zeros(3)] * 6
        n_iner = [np.zeros(3)] * 6

        w_prev = np.zeros(3, dtype=np.float64)
        wd_prev = np.zeros(3, dtype=np.float64)
        a_prev = -np.asarray(g_vec, dtype=np.float64)

        for i in range(6):
            rt = r_rel[i].T
            z = axes[i]
            w_rot = rt @ w_prev
            w_i = w_rot + dq6[i] * z
            wd_i = rt @ wd_prev + np.cross(w_rot, dq6[i] * z) + ddq6[i] * z
            a_i = rt @ (a_prev + np.cross(wd_prev, p_rel[i]) + np.cross(w_prev, np.cross(w_prev, p_rel[i])))

            m_i, c_i, ic_i = bodies[i]
            ac_i = a_i + np.cross(wd_i, c_i) + np.cross(w_i, np.cross(w_i, c_i))

            omega[i] = w_i
            alpha[i] = wd_i
            f_iner[i] = m_i * ac_i
            n_iner[i] = ic_i @ wd_i + np.cross(w_i, ic_i @ w_i)

            w_prev, wd_prev, a_prev = w_i, wd_i, a_i

        # Backward recursion from ToolCarrier back to J1
        tau = np.zeros(6, dtype=np.float64)
        f_next = np.zeros(3, dtype=np.float64)
        n_next = np.zeros(3, dtype=np.float64)

        for i in range(5, -1, -1):
            _, c_i, _ = bodies[i]
            if i < 5:
                f_from_child = r_rel[i + 1] @ f_next
                n_from_child = r_rel[i + 1] @ n_next + np.cross(p_rel[i + 1], f_from_child)
            else:
                f_from_child = np.zeros(3, dtype=np.float64)
                n_from_child = np.zeros(3, dtype=np.float64)

            f_i = f_iner[i] + f_from_child
            n_i = n_iner[i] + np.cross(c_i, f_iner[i]) + n_from_child
            tau[i] = float(np.dot(n_i, axes[i]))
            f_next, n_next = f_i, n_i

        return tau

    def gravity_torque(self, q6: np.ndarray, payload_kg: float = 0.0) -> np.ndarray:
        """Exact analytical gravity compensation torque [N·m]."""
        zeros = np.zeros(6, dtype=np.float64)
        return self.inverse_dynamics(q6, zeros, zeros, payload_kg=payload_kg)
