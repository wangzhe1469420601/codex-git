"""Generate two A3 CAD fixed-TCP sheets from existing JSON and retained STL.

Run with the existing CAD Python environment. No model rebuilding, hardware,
source mutation, or package installation is performed. Only delivery/ and work/
beside this script are written. Geometry is nominal; saved CAD pose is not HOME.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys

import vtk
from reportlab.lib.colors import HexColor, white
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas


ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parents[2]
SOURCE = ROOT.parent
WORK = ROOT / "work"
OUT = ROOT / "delivery"
MESH = Path("D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211/work")
CONFIG = PROJECT / "outputs/angle_control_20261211/config/tcp_cad_fixed.json"
GEOMETRY = SOURCE / "geometry/geometry.json"
AXES = SOURCE / "field/cad-arm-axis-constraints.json"
PDF = OUT / "CAD固定TCP坐标与尺寸图_A3.pdf"
W, H = landscape(A3)
FONT = "FixedTCPChinese"
INK, BLUE, RED, GREEN, GOLD, PALE = map(
    HexColor, ("#203444", "#087e99", "#c84343", "#298457", "#b57712", "#edf3f5")
)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def translation(matrix):
    return [matrix[i][3] for i in range(3)]


def subtract(a, b):
    return [x - y for x, y in zip(a, b)]


def vector(value, digits=3):
    return "[" + ", ".join(f"{x:.{digits}f}" for x in value) + "]"


def text(c, x, y, value, size=10, color=INK):
    c.setFillColor(color)
    c.setFont(FONT, size)
    c.drawString(x, y, value)


def line(c, a, b, color=INK, width=0.8, dashed=False):
    c.saveState()
    c.setStrokeColor(color)
    c.setLineWidth(width)
    if dashed:
        c.setDash(4, 3)
    c.line(*a, *b)
    c.restoreState()


def arrow(c, a, b, color=INK):
    line(c, a, b, color, 1.2)
    angle = math.atan2(b[1] - a[1], b[0] - a[0])
    p = c.beginPath()
    p.moveTo(*b)
    for sign in (-1, 1):
        p.lineTo(b[0] - 5 * math.cos(angle + sign * 0.4),
                 b[1] - 5 * math.sin(angle + sign * 0.4))
    p.close()
    c.setFillColor(color)
    c.drawPath(p, fill=1, stroke=0)


def tag(c, x, y, value, size=10, color=INK):
    width = pdfmetrics.stringWidth(value, FONT, size)
    c.setFillColor(white)
    c.rect(x - 3, y - 3, width + 6, size + 6, fill=1, stroke=0)
    text(c, x, y, value, size, color)


def dot(c, point, label="", dx=7, dy=8, color=GOLD):
    c.setFillColor(color)
    c.circle(*point, 3, fill=1, stroke=0)
    if label:
        tag(c, point[0] + dx, point[1] + dy, label, 10, color)


def horizontal_dimension(c, a, b, y, label, color=INK):
    for point in (a, b):
        line(c, point, (point[0], y - 5), color, 0.55)
    arrow(c, (a[0], y), (b[0], y), color)
    arrow(c, (b[0], y), (a[0], y), color)
    width = pdfmetrics.stringWidth(label, FONT, 10)
    tag(c, (a[0] + b[0]) / 2 - width / 2, y + 7, label, 10, color)


def vertical_dimension(c, a, b, x, label, color=INK):
    for point in (a, b):
        line(c, point, (x + 5, point[1]), color, 0.55)
    arrow(c, (x, a[1]), (x, b[1]), color)
    arrow(c, (x, b[1]), (x, a[1]), color)
    c.saveState()
    c.translate(x - 8, (a[1] + b[1]) / 2)
    c.rotate(90)
    width = pdfmetrics.stringWidth(label, FONT, 10)
    tag(c, -width / 2, 0, label, 10, color)
    c.restoreState()


def header(c, page, title, subtitle):
    c.setFillColor(BLUE)
    c.rect(30, H - 70, 5, 40, fill=1, stroke=0)
    text(c, 48, H - 47, title, 23)
    text(c, 48, H - 68, subtitle, 10)
    text(c, W - 165, H - 47, f"FIXED TCP / {page:02}", 12)
    line(c, (30, H - 83), (W - 30, H - 83), PALE)


def footer(c, page):
    line(c, (30, 66), (W - 30, 66), PALE)
    text(c, 35, 46, "RoArm-M2-S + Gripper-A | 单位 mm | CAD名义尺寸；视图适配页面，不按纸面量尺寸", 9)
    text(c, 35, 28, "Rev CAD-FIXED-1 | 2026-12-12 | CAD保存姿态不是HOME，也不表示当前实机姿态", 9)
    text(c, W - 108, 36, f"A3  {page}/2", 11)


def render_view(name, direction, points, box_size, full=False):
    """Use retained meshes with VTK parallel projection, as in the old helper.

    Detail cameras fit the gripper/horns instead of the long forearm. The wrist
    remains rendered as context; the detail view is explicitly a local crop.
    Pixel and PDF box aspect ratios match, so dimensions are not distorted.
    """
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    colors = {"arm": (.35, .39, .43), "wrist": (.35, .39, .43),
              "horns": (.90, .62, .25), "gripper": (.10, .48, .59),
              "fasteners": (.18, .18, .18)}
    bounds = [math.inf, -math.inf, math.inf, -math.inf, math.inf, -math.inf]
    for key in ("arm" if full else "wrist", "horns", "gripper", "fasteners"):
        path = MESH / f"{key}.stl"
        if not path.is_file():
            raise FileNotFoundError(path)
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(path))
        reader.Update()
        mesh = reader.GetOutput()
        if mesh.GetNumberOfPoints() == 0:
            raise ValueError(f"Empty mesh: {path}")
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(mesh)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*colors[key])
        actor.GetProperty().SetAmbient(.4)
        actor.GetProperty().SetDiffuse(.6)
        ren.AddActor(actor)
        if full or key != "wrist":
            current = mesh.GetBounds()
            for i in range(3):
                bounds[2*i] = min(bounds[2*i], current[2*i])
                bounds[2*i+1] = max(bounds[2*i+1], current[2*i+1])
    center = [(bounds[2*i] + bounds[2*i+1]) / 2 for i in range(3)]
    camera = ren.GetActiveCamera()
    camera.SetFocalPoint(*center)
    camera.SetPosition(*[a+b for a, b in zip(center, direction)])
    camera.SetViewUp(*((0, 1, 0) if direction == (0, 0, 1000) else (0, 0, 1)))
    camera.ParallelProjectionOn()
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    size = tuple(round(v * 3) for v in box_size)
    window.SetSize(*size)
    window.AddRenderer(ren)
    ren.ResetCamera(bounds)
    # Fit the projected bounds themselves, leaving room for dimension leaders.
    window.Render()
    projected = []
    for x in bounds[:2]:
        for y in bounds[2:4]:
            for z in bounds[4:6]:
                ren.SetWorldPoint(x, y, z, 1)
                ren.WorldToDisplay()
                projected.append(ren.GetDisplayPoint())
    fraction = max((max(p[i] for p in projected) - min(p[i] for p in projected)) / size[i]
                   for i in range(2))
    camera.Zoom(.76 / fraction)
    ren.ResetCameraClippingRange()
    window.Render()
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(WORK / f"{name}.png"))
    writer.SetInputConnection(capture.GetOutputPort())
    writer.Write()
    projection = {}
    for key, point in points.items():
        ren.SetWorldPoint(*point, 1)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        projection[key] = (x / size[0], y / size[1])
    window.Finalize()
    return projection


def picture(c, name, projection, box):
    x, y, width, height = box
    c.drawImage(str(WORK / f"{name}.png"), x, y, width, height)
    return {key: (x+a*width, y+b*height) for key, (a, b) in projection.items()}


def triad(c, pp, origin, prefix):
    dot(c, pp[origin])
    for axis, color in zip("XYZ", (RED, GREEN, BLUE)):
        point = pp[f"{prefix}{axis}"]
        arrow(c, pp[origin], point, color)
        tag(c, point[0] + 5, point[1] + 4, f"+{axis}", 10, color)


def prepare():
    config, geometry, axes = map(read_json, (CONFIG, GEOMETRY, AXES))
    # New profile controls the definition; geometry.fixed_tcp is historical.
    if config["definition_id"] != "body_fixed_front_projection_v1":
        raise ValueError("Unsupported fixed TCP definition")
    if config["gripper_opening_affects_tcp"] or config["is_original_home_tip_midpoint"]:
        raise ValueError("The drawing requires the aperture-independent CAD definition")
    sources = {"config": CONFIG, "geometry": GEOMETRY, "arm_axes": AXES}
    hashes = {key: hashlib.sha256(path.read_bytes()).hexdigest() for key, path in sources.items()}
    for key in ("geometry", "arm_axes"):
        if hashes[key] != config["source_files"][key]["sha256"]:
            raise ValueError(f"Source changed since TCP derivation: {key}")
    points = {key: value["C_mm"] for key, value in geometry["points"].items()}
    points.update(B=config["base_origin_C_mm"], TCP=config["tcp_C_mm"],
                  G=translation(geometry["transforms"]["T_C_G"]),
                  Wc=geometry["wrist"]["origin_C_mm"],
                  F=config["construction"]["fixed_pivot_midpoint_C_mm"])
    for key, label in (("elbow", "E"), ("wrist", "Wp")):
        points[label] = axes["axes"][key]["intersection_with_declared_motion_plane_C_mm"]
    for origin, prefix, length in (("B", "B", 60), ("TCP", "T", 24)):
        for i, axis in enumerate("XYZ"):
            point = list(points[origin])
            point[i] += length
            points[prefix+axis] = point
    tcp_b = translation(config["T_B_TCP_cad_pose"])
    residual = max(abs(x-y) for x, y in zip(subtract(points["TCP"], points["B"]), tcp_b))
    lateral = subtract(points["Wc"], points["Wp"])[1]
    if residual > 1e-6 or abs(lateral - axes["Wc_mid_horns_minus_motion_plane_wrist_mm"][1]) > 1e-6:
        raise ValueError("Inconsistent base/TCP/wrist frame data")
    return config, geometry, axes, points, hashes


def sheet_one(c, config, axes, points, views):
    header(c, 1, "带基座整机 · 固定 TCP 与基座坐标", "CAD保存姿态的名义几何；B原点在肩轴高度的底座回转轴上，不在底板面。")
    pp = picture(c, "overall_side", views["overall_side"], (35, 260, 690, 475))
    text(c, 45, 737, "A  整机侧视 XZ（从 -Y 侧观察；含基座）", 12, BLUE)
    for a, b in (("B", "E"), ("E", "Wp"), ("Wp", "TCP")):
        line(c, pp[a], pp[b], GOLD, 1, True)
    dot(c, pp["B"], "B / 肩轴高度", 8, -19)
    dot(c, pp["E"], "E 肘轴", -36, 14)
    dot(c, pp["Wp"], "Wp 平面腕点", -42, 20)
    dot(c, pp["TCP"], "固定 TCP", 9, -18, RED)
    for key, color in (("BX", RED), ("BZ", BLUE)):
        arrow(c, pp["B"], pp[key], color)
        tag(c, pp[key][0] + 5, pp[key][1] + 4, "+" + key[-1] + "_B", 10, color)
    horizontal_dimension(c, pp["B"], pp["TCP"], 268,
                         f"TCP_B.X = {translation(config['T_B_TCP_cad_pose'])[0]:.3f}")
    vertical_dimension(c, pp["B"], pp["TCP"], 680,
                       f"TCP_B.Z = {translation(config['T_B_TCP_cad_pose'])[2]:.3f}")
    dims = axes["nominal_planar_geometry_mm"]
    horizontal_dimension(c, pp["E"], pp["Wp"], max(pp["E"][1], pp["Wp"][1]) + 47,
                         f"肘轴至腕轴 X = {dims['fore_a']:.3f}")
    vertical_dimension(c, pp["B"], pp["E"], pp["B"][0] - 52,
                       f"肩至肘 Z = {dims['upper_a']:.3f}")
    tag(c, 52, 286, f"肩至肘 X 偏距 = {dims['upper_b']:.3f}", 10)
    ip = picture(c, "overall_iso", views["overall_iso"], (750, 470, 400, 260))
    text(c, 760, 737, "B  装配轴测与基座右手坐标", 12, BLUE)
    triad(c, ip, "B", "B")
    dot(c, ip["TCP"], "TCP", 8, 0, RED)
    text(c, 760, 450, "坐标约定与适用范围", 14, BLUE)
    notes = [
        "B：底座回转轴与肩轴高度基准的交点。",
        "+X 前、+Y 左、+Z 上，X × Y = Z。",
        "C：原装配CAD全局坐标；本图B轴平行C轴。",
        "Wp：腕轴与声明运动平面 Y_B=0 的交点。",
        "Wc：两舵盘承载面中点；与Wp不是同一原点。",
        "G：双耳内面中心孔轴的中点，作为本体基准。",
        "固定TCP随夹爪本体G运动，不随夹指开度改变。",
        "本图CAD姿态不是原HOME或当前实机姿态。",
        "名义几何已定义；实物尺寸、编码器映射待验收。",
    ]
    for i, value in enumerate(notes):
        text(c, 760, 425 - i*21, value, 10)
    c.setFillColor(PALE)
    c.roundRect(35, 88, W - 70, 152, 5, fill=1, stroke=0)
    text(c, 50, 218, "基准坐标 / mm", 13, BLUE)
    text(c, 50, 194, "B原点在C中 = " + vector(points["B"], 6), 11)
    text(c, 50, 170, "TCP在B中 = " + vector(translation(config["T_B_TCP_cad_pose"]), 6), 11, RED)
    text(c, 50, 146, "TCP在C中 = " + vector(points["TCP"], 6), 10)
    text(c, 50, 116, "B的C.Z=53.458970 是CAD坐标，不能当作离底板高度。", 10)
    text(c, 640, 218, "Y向偏移链（保留符号，不置零）", 13, BLUE)
    wc_y = subtract(points["Wc"], points["Wp"])[1]
    g_y = subtract(points["G"], points["Wc"])[1]
    tcp_y = subtract(points["TCP"], points["G"])[1]
    text(c, 640, 193, f"Wp → Wc：{wc_y:+.3f}；Wc → G：{g_y:+.3f}；G → TCP：{tcp_y:.3f}", 11)
    text(c, 640, 166, f"TCP_B.Y = {wc_y:.3f} + {g_y:.3f} = {wc_y+g_y+tcp_y:.3f} mm", 12, RED)
    text(c, 640, 141, "侧视图压缩了Y方向；上式是实际有符号坐标偏移。", 10)
    text(c, 640, 116, "长小数用于坐标复核，不表示加工公差或实机精度。", 10)
    footer(c, 1)
    c.showPage()


def sheet_two(c, config, geometry, points, views):
    forward = config["construction"]["finger_rigid_forward_offset_mm"]
    header(c, 2, "末端局部 · 固定 TCP 构造与本体尺寸", f"F为本体前固定铰轴中点（中央1.5 mm指片中面）；从F沿 +G.X 延伸{forward:.3f} mm定义固定TCP。")
    sp = picture(c, "detail_side", views["detail_side"], (35, 520, 705, 200))
    text(c, 45, 737, "C  末端侧视 XZ（局部裁切）", 12, BLUE)
    for key, label, dx, dy in (("G", "G / Wc：XZ投影重合", -84, 34),
                               ("F", "F", -8, 18), ("TCP", "固定TCP", 10, 10)):
        dot(c, sp[key], label, dx, dy, RED if key == "TCP" else GOLD)
    line(c, sp["F"], sp["TCP"], RED, 2)
    gf = subtract(points["F"], points["G"])
    fixed = translation(config["T_G_TCP_fixed"])
    horizontal_dimension(c, sp["G"], sp["F"], 541, f"G → F：{gf[0]:.3f}")
    horizontal_dimension(c, sp["F"], sp["TCP"], 541,
                         f"F → TCP：{config['construction']['finger_rigid_forward_offset_mm']:.3f}", RED)
    horizontal_dimension(c, sp["G"], sp["TCP"], 508, f"G → TCP：X = {fixed[0]:.3f}")
    tag(c, 47, 482, f"G → TCP：Z = {fixed[2]:.3f}；Y = {fixed[1]:.3f}（固定于本体G）", 10)
    tp = picture(c, "detail_top", views["detail_top"], (35, 165, 705, 285))
    text(c, 45, 460, "D  末端俯视 XY（局部裁切；保存开度）", 12, BLUE)
    for side in ("left", "right"):
        for end in ("front", "rear"):
            a, b = tp[f"{side}_{end}_fixed"], tp[f"{side}_{end}_moving"]
            line(c, a, b, GOLD, 1.3)
            dot(c, a)
            dot(c, b)
    left, right = tp["left_front_fixed"], tp["right_front_fixed"]
    line(c, left, right, GOLD, 1, True)
    dot(c, tp["F"])
    label_point = (tp["F"][0] - 155, tp["F"][1] - 45)
    line(c, (label_point[0] + 115, label_point[1] + 3), tp["F"], GOLD)
    tag(c, *label_point, "F 固定铰轴中点", 10, GOLD)
    line(c, tp["F"], tp["TCP"], RED, 1.8)
    dot(c, tp["TCP"], "固定TCP", 10, -4, RED)
    left_tip, right_tip = tp["left_tip_front_face_centroid"], tp["right_tip_front_face_centroid"]
    line(c, left_tip, right_tip, RED, .7, True)
    dot(c, left_tip, "L指尖", 8, 7, BLUE)
    dot(c, right_tip, "R指尖", 8, -14, BLUE)
    # The rigid finger front-pivot-to-front-end X span supplies the 42.6 offset.
    moving = tp["left_front_moving"]
    horizontal_dimension(c, moving, left_tip, 425, f"刚性手指前铰轴至最前端 X = {forward:.3f}", BLUE)
    span = abs(subtract(points["left_front_fixed"], points["right_front_fixed"])[1])
    vertical_dimension(c, left, right, left[0] - 35, f"{span:.3f}")
    text(c, 50, 151, "金色点线：固定/活动铰轴；红点：固定TCP；蓝点：实际指尖参考点。", 10)
    text(c, 50, 128, "保存CAD姿态下，左右指尖中点与固定TCP重合；开合后实际指尖中点会移动。", 10)
    text(c, 50, 105, "该重合仅用于本次构造核对；新定义不采用原HOME中心，也不以实时指尖中点更新。", 10)
    ip = picture(c, "detail_iso", views["detail_iso"], (765, 500, 385, 230))
    text(c, 770, 737, "E  工具右手坐标（原点TCP）", 12, BLUE)
    triad(c, ip, "TCP", "T")
    dot(c, ip["G"], "G", -15, 12)
    text(c, 775, 490, "+X 前 / +Y 左 / +Z 上；X × Y = Z", 10)
    text(c, 775, 468, "工具轴平行G；随本体转动，不跟随单个手指。", 10)
    text(c, 775, 437, "固定偏移 / mm", 13, BLUE)
    text(c, 775, 414, "p_G(TCP) = " + vector(fixed, 6), 10)
    text(c, 775, 391, "p_Wc(TCP) = " + vector(translation(config["T_Wc_TCP_fixed"]), 6), 10)
    text(c, 775, 367, "R_G_TCP = I；p_B = T_B_G · p_G（齐次列向量）", 10)
    text(c, 775, 337, "夹爪本体与安装名义尺寸", 13, BLUE)
    mounting = geometry["mounting"]
    link_length = geometry["mechanism"]["L_mm"]
    fixed_span = subtract(points["left_front_fixed"], points["left_rear_fixed"])
    rows = [
        ("双耳内距 / 耳板厚度", f"{mounting['ear_inner_spacing_mm']:.3f} / {mounting['ear_plate_thickness_mm']:.3f}"),
        ("中心孔直径 / 外围孔直径", f"{mounting['ear_centre_hole_diameter_mm']:.3f} / {mounting['small_hole_diameter_mm']:.3f}"),
        ("孔分布圆直径 / 连杆孔距", f"{mounting['bolt_circle_diameter_mm']:.3f} / {link_length:.3f}"),
        ("左右前固定铰轴间距", f"{span:.3f}"),
        ("单侧后→前固定支点 ΔX / |ΔY|", f"{fixed_span[0]:.3f} / {abs(fixed_span[1]):.3f}"),
        ("Wc → G 侧偏 / 被动侧间隙", f"{subtract(points['G'], points['Wc'])[1]:+.3f} / {mounting['nominal_passive_gap_mm']:.3f}"),
    ]
    for i, (label, value) in enumerate(rows):
        y = 313 - 27*i
        if i % 2 == 0:
            c.setFillColor(PALE)
            c.rect(768, y - 7, 380, 25, fill=1, stroke=0)
        text(c, 775, y, label, 9)
        text(c, 1020, y, value, 10)
    text(c, 775, 132, "0.770为CAD名义间隙，不指定垫片厚度。", 9)
    text(c, 775, 112, "来源：tcp_cad_fixed.json、geometry.json、", 9)
    text(c, 775, 94, "cad-arm-axis-constraints.json；复用原STL，不重建模型。", 9)
    footer(c, 2)
    c.showPage()


def render_pdf():
    """Prefer an already installed PyMuPDF; otherwise use existing Poppler."""
    if importlib.util.find_spec("fitz"):
        import fitz
        with fitz.open(PDF) as document:
            if len(document) != 2:
                raise ValueError("Expected exactly two pages")
            for i, page in enumerate(document, 1):
                page.get_pixmap(matrix=fitz.Matrix(2, 2), alpha=False).save(OUT / f"CAD固定TCP_A3-{i}.png")
        return "PyMuPDF", [OUT / f"CAD固定TCP_A3-{i}.png" for i in (1, 2)]
    executable = shutil.which("pdftoppm")
    if not executable:
        raise RuntimeError("PDF saved, but neither PyMuPDF nor pdftoppm is installed; no dependencies were installed")
    subprocess.run([executable, "-r", "144", "-png", str(PDF), str(OUT / "CAD固定TCP_A3")], check=True)
    paths = [OUT / f"CAD固定TCP_A3-{i}.png" for i in (1, 2)]
    if not all(path.is_file() and path.stat().st_size for path in paths):
        raise RuntimeError("Page rendering did not produce both PNGs")
    return "Poppler", paths


def main():
    WORK.mkdir(exist_ok=True)
    OUT.mkdir(exist_ok=True)
    pdfmetrics.registerFont(TTFont(FONT, "C:/Windows/Fonts/simhei.ttf"))
    config, geometry, axes, points, hashes = prepare()
    specs = {
        "overall_side": ((0, -1000, 0), (690, 475), True),
        "overall_iso": ((190, -250, 170), (400, 260), True),
        "detail_side": ((0, -1000, 0), (705, 200), False),
        "detail_top": ((0, 0, 1000), (705, 285), False),
        "detail_iso": ((190, -250, 170), (385, 230), False),
    }
    views = {name: render_view(name, direction, points, size, full)
             for name, (direction, size, full) in specs.items()}
    c = canvas.Canvas(str(PDF), pagesize=(W, H))
    c.setTitle("RoArm-M2-S Gripper-A CAD固定TCP坐标与尺寸图")
    c.setSubject("Body-fixed TCP; CAD saved pose only; shoulder-height base datum")
    sheet_one(c, config, axes, points, views)
    sheet_two(c, config, geometry, points, views)
    c.save()
    renderer, pages = render_pdf()
    (WORK / "view-projections.json").write_text(json.dumps(views, indent=2), encoding="utf-8")
    manifest = {
        "schema": "cad-fixed-tcp-drawings/1", "pdf": str(PDF),
        "pages": [str(path) for path in pages], "page_size_points": [W, H],
        "page_count": 2, "renderer": renderer, "source_sha256": hashes,
        "definition_id": config["definition_id"],
        "tcp_B_mm": translation(config["T_B_TCP_cad_pose"]),
        "Wc_minus_planar_wrist_mm": subtract(points["Wc"], points["Wp"]),
        "hardware_access": False, "remodelled": False,
        "visual_review": "Inspect both rendered pages after generation; not automatically asserted",
    }
    (WORK / "drawing-manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"pdf": str(PDF), "pages": [str(path) for path in pages], "renderer": renderer}, ensure_ascii=False))


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
