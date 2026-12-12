#!/usr/bin/env python3
"""SynapSense wrist enclosure - parametric CSG model.

Generates three printable parts (STL) for the XIAO nRF52840 Sense + a flat LiPo
cell, with lugs for standard 22 mm quick-release / spring-bar watch straps:

  case_body.stl   - tub with battery pocket, board shelf, USB-C opening, 22 mm lugs
  board_tray.stl  - plate that sits on the shelf above the battery and locates the XIAO
  lid.stl         - press-fit lid with light window over the RGB/charge LEDs and reset button

    pip install manifold3d trimesh numpy matplotlib
    python enclosure/make_enclosure.py

Print: PLA or PETG, 0.2 mm layers, 3 walls, no supports (body upside-down is not
needed; print body and tray as modelled, lid flat side down). Use a light colour
(white/natural) for the lid if you want the LEDs to glow through.
"""
import os

import numpy as np
import trimesh
from manifold3d import Manifold

OUT = os.path.dirname(os.path.abspath(__file__))
SEG = 64

# ---------------------------------------------------------------- parameters (mm)
# Seeed XIAO nRF52840 Sense
XIAO_W, XIAO_L = 17.8, 21.0        # x (across), y (USB-C at +y edge)
XIAO_PCB = 1.0
XIAO_PARTS = 3.4                    # tallest part above the PCB (USB-C receptacle)
USB_PROTRUDE = 1.2                  # USB-C shell beyond the PCB edge
# Battery: 402030 LiPo (4.0 x 20 x 30 mm, ~200-250 mAh) incl. protection PCB
BAT_L, BAT_W, BAT_T = 31.0, 20.5, 4.5
CLR = 0.3                           # fit clearance

WALL = 2.0
FLOOR = 1.6
TRAY_T = 1.0
LID_T = 1.4
LID_LIP = 1.6                       # lip height that enters the body
CORNER_R = 4.0
STRAP_W = 22.0                      # lug inner spacing (standard 22 mm strap)
LUG_T = 2.5
LUG_LEN = 7.5
LUG_H = 4.0
BAR_D = 1.1                         # spring-bar tip hole

# Derived
LOW_X, LOW_Y = BAT_L + 2 * CLR, BAT_W + 2 * CLR           # battery pocket (x = length)
UP_X, UP_Y = LOW_X + 1.6, max(LOW_Y + 1.6, XIAO_L + USB_PROTRUDE + 2 * CLR)  # upper cavity
LOW_H = BAT_T + 0.3
UP_H = TRAY_T + XIAO_PCB + XIAO_PARTS + 0.6
OUT_X, OUT_Y = UP_X + 2 * WALL, STRAP_W + 2 * LUG_T        # outer footprint
assert OUT_Y >= UP_Y + 2 * WALL - 1e-6, "case narrower than the cavity: increase STRAP_W/LUG_T"
BODY_H = FLOOR + LOW_H + UP_H


def box(x, y, z, cx=0.0, cy=0.0, z0=0.0):
    return Manifold.cube([x, y, z]).translate([cx - x / 2, cy - y / 2, z0])


def rbox(x, y, z, r, cx=0.0, cy=0.0, z0=0.0):
    """Rounded-corner rectangular prism (vertical edges rounded)."""
    r = min(r, x / 2 - 0.01, y / 2 - 0.01)
    cyl = [Manifold.cylinder(z, r, r, SEG).translate([cx + sx * (x / 2 - r), cy + sy * (y / 2 - r), z0])
           for sx in (-1, 1) for sy in (-1, 1)]
    return Manifold.batch_hull(cyl)


def cyl_y(d, length, cx, cy, cz):
    """Cylinder along the y axis."""
    return Manifold.cylinder(length, d / 2, d / 2, SEG).rotate([90, 0, 0]).translate([cx, cy + length / 2, cz])


def cyl_x(d, length, cx, cy, cz):
    return Manifold.cylinder(length, d / 2, d / 2, SEG).rotate([0, 90, 0]).translate([cx - length / 2, cy, cz])


# ---------------------------------------------------------------- body
def make_body():
    body = rbox(OUT_X, OUT_Y, BODY_H, CORNER_R)
    # cavities: battery pocket below, wider board cavity above -> the step is the tray shelf
    body -= rbox(LOW_X, LOW_Y, LOW_H + 0.01, 1.0, z0=FLOOR)
    body -= rbox(UP_X, UP_Y, UP_H + 0.02, 1.2, z0=FLOOR + LOW_H)

    # USB-C opening in the +y wall, centred on the receptacle
    usb_z = FLOOR + LOW_H + TRAY_T + XIAO_PCB + 1.6
    usb = rbox(12.5, WALL * 4, 7.0, 3.0, cy=OUT_Y / 2, z0=usb_z - 3.5)
    body -= usb

    # Lugs for 22 mm spring bars on both short ends (x = +/-)
    lug_z0 = BODY_H - LUG_H - 1.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            cy = sy * (STRAP_W / 2 + LUG_T / 2)
            cx = sx * (OUT_X / 2 + LUG_LEN / 2 - CORNER_R / 2)
            lug = box(LUG_LEN + CORNER_R, LUG_T, LUG_H, cx=cx, cy=cy, z0=lug_z0)
            tip = cyl_y(LUG_H, LUG_T, sx * (OUT_X / 2 + LUG_LEN - CORNER_R / 2), cy, lug_z0 + LUG_H / 2)
            body += lug + tip
        # spring-bar hole through both prongs
        bar_x = sx * (OUT_X / 2 + LUG_LEN - CORNER_R / 2 - 0.3)
        body -= cyl_y(BAR_D, OUT_Y + 2, bar_x, 0, lug_z0 + LUG_H / 2)
    # wire channel between battery pocket and board area (battery leads)
    body -= box(6.0, 3.0, LOW_H + 1.0, cx=-LOW_X / 2 + 5, cy=-LOW_Y / 2 + 0.5, z0=FLOOR + 0.5)
    return body


# ---------------------------------------------------------------- tray
def make_tray():
    tx, ty = UP_X - 2 * CLR, UP_Y - 2 * CLR
    tray = rbox(tx, ty, TRAY_T, 1.0)
    # pocket rim that locates the XIAO with its USB-C edge against the +y wall
    bx, by = XIAO_W + 2 * CLR, XIAO_L + 2 * CLR
    cy = ty / 2 - USB_PROTRUDE - by / 2
    rim = rbox(bx + 2.4, by + 2.4, 0.9, 1.0, cy=cy, z0=TRAY_T) - rbox(bx, by, 1.0, 0.5, cy=cy, z0=TRAY_T - 0.05)
    rim -= box(bx - 4, 4, 2, cy=ty / 2, z0=TRAY_T - 0.1)       # open at the USB end
    tray += rim
    # slot for the battery leads to the BAT+/BAT- pads on the XIAO underside
    tray -= box(5.0, 3.0, TRAY_T + 0.2, cx=-tx / 2 + 5, cy=-ty / 2 + 2.0, z0=-0.1)
    return tray


# ---------------------------------------------------------------- lid
def make_lid():
    lid = rbox(OUT_X, OUT_Y, LID_T, CORNER_R)
    lip_x, lip_y = UP_X - 2 * 0.15, UP_Y - 2 * 0.15
    lip = rbox(lip_x, lip_y, LID_LIP, 1.2, z0=-LID_LIP) - rbox(lip_x - 2.4, lip_y - 2.4, LID_LIP + 0.1, 0.6,
                                                              z0=-LID_LIP - 0.05)
    lid += lip
    # Light window over the LEDs / reset button, near the USB-C end of the XIAO
    win_y = UP_Y / 2 - USB_PROTRUDE - 3.5
    lid -= rbox(13.0, 3.6, LID_T * 3, 1.5, cy=win_y, z0=-LID_T)
    return lid


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts),
                           process=True)


def _zbuffer(tm, elev, azim, size=420, color=(0.6, 0.65, 0.75)):
    """Tiny orthographic z-buffer renderer (no OpenGL needed)."""
    e, a = np.radians(elev), np.radians(azim)
    # camera basis: view direction d, right r, up u
    d = -np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    r = np.cross(d, [0, 0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, d)
    v = tm.vertices - tm.bounds.mean(axis=0)
    with np.errstate(all="ignore"):
        P = np.stack([v @ r, v @ u, v @ d], axis=1)
    scale = (size * 0.9) / max(np.ptp(P[:, 0]), np.ptp(P[:, 1]))
    xy = P[:, :2] * scale + size / 2
    img = np.ones((size, size, 3))
    zb = np.full((size, size), np.inf)
    light = np.array([0.3, -0.4, 0.85]); light /= np.linalg.norm(light)
    for f in tm.faces:
        p0, p1, p2 = xy[f]
        z = P[f, 2]
        nrm = np.cross(tm.vertices[f[1]] - tm.vertices[f[0]], tm.vertices[f[2]] - tm.vertices[f[0]])
        ln = np.linalg.norm(nrm)
        if ln == 0:
            continue
        nrm /= ln
        if nrm @ d > 0:          # back face
            continue
        shade = 0.35 + 0.65 * abs(nrm @ light)
        x0, x1 = int(max(0, np.floor(min(p0[0], p1[0], p2[0])))), int(min(size - 1, np.ceil(max(p0[0], p1[0], p2[0]))))
        y0, y1 = int(max(0, np.floor(min(p0[1], p1[1], p2[1])))), int(min(size - 1, np.ceil(max(p0[1], p1[1], p2[1]))))
        if x1 < x0 or y1 < y0:
            continue
        X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        den = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
        if abs(den) < 1e-12:
            continue
        w0 = ((p1[1] - p2[1]) * (X - p2[0]) + (p2[0] - p1[0]) * (Y - p2[1])) / den
        w1 = ((p2[1] - p0[1]) * (X - p2[0]) + (p0[0] - p2[0]) * (Y - p2[1])) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        zz = w0 * z[0] + w1 * z[1] + w2 * z[2]
        sub = zb[y0:y1 + 1, x0:x1 + 1]
        upd = inside & (zz < sub)
        sub[upd] = zz[upd]
        img[y0:y1 + 1, x0:x1 + 1][upd] = np.array(color) * shade
    return img[::-1]


def render(meshes, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    views = [(30, -60), (60, -100)]
    fig, axs = plt.subplots(len(views), len(meshes), figsize=(4 * len(meshes), 4 * len(views)))
    for i, (title, tm, color) in enumerate(meshes):
        for k, (el, az) in enumerate(views):
            axs[k, i].imshow(_zbuffer(tm, el, az, color=color))
            axs[k, i].set_axis_off()
            if k == 0:
                axs[k, i].set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def render_section(body, tray, lid, path):
    """Cross-section through the assembly (plane y = 0) with battery and XIAO outlines."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, ax = plt.subplots(figsize=(9, 3.6))
    z_tray = FLOOR + LOW_H
    for tm, dz, col in ((body, 0, "#8090b0"), (tray, z_tray, "#b0b0a0"), (lid, BODY_H, "#c8c8c8")):
        sec = tm.section(plane_origin=[0, 0, 0], plane_normal=[0, 1, 0])
        if sec is None:
            continue
        for ent in sec.discrete:
            ax.fill(ent[:, 0], ent[:, 2] + dz, color=col, lw=0)
    ax.add_patch(Rectangle((-BAT_L / 2, FLOOR + 0.15), BAT_L, BAT_T, fc="#e8b04a", ec="k", lw=0.6))
    ax.text(0, FLOOR + 0.15 + BAT_T / 2, "LiPo 402030", ha="center", va="center", fontsize=8)
    pcb_z = z_tray + TRAY_T
    ax.add_patch(Rectangle((-XIAO_W / 2, pcb_z), XIAO_W, XIAO_PCB, fc="#2f7d4f", ec="k", lw=0.6))
    ax.add_patch(Rectangle((-4.5, pcb_z + XIAO_PCB), 9, XIAO_PARTS, fc="#bbbbbb", ec="k", lw=0.6))
    ax.text(0, pcb_z + XIAO_PCB + XIAO_PARTS / 2, "XIAO + USB-C", ha="center", va="center", fontsize=7)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)  - strap direction"); ax.set_ylabel("z (mm)")
    ax.set_title("Section y = 0: battery below, XIAO on the tray, lid on top (22 mm lugs at both ends)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    parts = {"case_body": make_body(), "board_tray": make_tray(), "lid": make_lid()}
    meshes = {}
    for name, m in parts.items():
        tm = to_trimesh(m)
        assert tm.is_watertight, f"{name} is not watertight"
        tm.export(os.path.join(OUT, f"{name}.stl"))
        meshes[name] = tm
        ext = tm.bounds[1] - tm.bounds[0]
        print(f"{name:11s} {ext[0]:5.1f} x {ext[1]:5.1f} x {ext[2]:4.1f} mm  volume {tm.volume / 1000:5.2f} cm^3")
    print(f"outer case {OUT_X:.1f} x {OUT_Y:.1f} mm (+ lugs), height {BODY_H + LID_T:.1f} mm with lid; "
          f"strap width {STRAP_W:.0f} mm")
    render([("case body", meshes["case_body"], (0.55, 0.62, 0.80)),
            ("board tray", meshes["board_tray"], (0.80, 0.80, 0.70)),
            ("lid", meshes["lid"], (0.88, 0.88, 0.88))], os.path.join(OUT, "enclosure_preview.png"))
    render_section(meshes["case_body"], meshes["board_tray"], meshes["lid"], os.path.join(OUT, "enclosure_section.png"))


if __name__ == "__main__":
    main()
