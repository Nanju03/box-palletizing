"""Render the inspection RGB view from the URDF optical frame and local 35 mm sticker artwork."""

import argparse
import math
import subprocess
import tempfile
from pathlib import Path
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from build_cell import (
    INDEX_ANGLE,
    INSPECTION_SURFACE_Z,
    ROOT,
    SIDE_VIEW_YAW,
    SLOT_RADIUS,
    STL,
    TURNTABLE_XY,
)

WIDTH, HEIGHT = 1280, 720
# D435 nominal RGB FoV, D400 family datasheet 337029-017, p. 65, table 3-49.
FX = WIDTH / (2 * math.tan(math.radians(69 / 2)))
FY = HEIGHT / (2 * math.tan(math.radians(42 / 2)))
OPTICAL = "d435_side_label_color_optical_frame"
CENTER = np.array([TURNTABLE_XY[0], TURNTABLE_XY[1] + SLOT_RADIUS, INSPECTION_SURFACE_Z])


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def origin(element):
    node = element.find("origin")
    if node is None:
        return np.eye(4)
    return transform(*[np.fromstring(node.get(key, "0 0 0"), sep=" ") for key in ("xyz", "rpy")])


def frame_tree(model):
    ready = np.radians([-45, -45, 0, -135, 0, 90, 45])
    positions = {f"panda_joint{i}": q for i, q in enumerate(ready, 1)}
    positions.update(
        panda_finger_joint1=0.04, nero_g2_finger_1_joint=0.034, turntable_index_joint=INDEX_ANGLE
    )
    parents = {j.find("child").get("link"): j for j in model.findall("joint")}
    matrices = {"world": np.eye(4)}

    def visit(name):
        if name in matrices:
            return matrices[name]
        j = parents[name]
        m = origin(j)
        axis = j.find("axis")
        if axis is not None:
            mimic = j.find("mimic")
            q = (
                positions.get(j.get("name"), 0)
                if mimic is None
                else positions.get(mimic.get("joint"), 0) * float(mimic.get("multiplier", 1))
                + float(mimic.get("offset", 0))
            )
            direction = np.fromstring(axis.get("xyz"), sep=" ")
            delta = np.eye(4)
            if j.get("type") == "prismatic":
                delta[:3, 3] = q * direction
            else:
                delta[:3, :3] = Rotation.from_rotvec(q * direction).as_matrix()
            m = m @ delta
        matrices[name] = visit(j.find("parent").get("link")) @ m
        return matrices[name]

    for child in parents:
        visit(child)
    base = np.linalg.inv(matrices["tabletop"])
    return {k: base @ v for k, v in matrices.items()}


def vtk_matrix(matrix):
    out = vtk.vtkMatrix4x4()
    out.DeepCopy(np.asarray(matrix).reshape(16).tolist())
    return out


def actor_for(source, matrix, color):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(source.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.SetUserMatrix(vtk_matrix(matrix))
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetAmbient(0.30)
    actor.GetProperty().SetDiffuse(0.70)
    return actor


def mesh_actor(path, mat, color, scale):
    stl = vtk.vtkSTLReader()
    stl.SetFileName(str(path))
    return actor_for(stl, mat @ np.diag([*scale, 1]), color)


def visual_actor(link, visual, frame):
    geom = visual.find("geometry")[0]
    color = visual.find("material/color")
    rgb = (0.64, 0.67, 0.70) if color is None else tuple(map(float, color.get("rgba").split()[:3]))
    if geom.tag == "mesh" and not geom.get("filename").lower().endswith(".stl"):
        # The Panda visual DAE uses the matching collision STL for this distant background.
        visual = link.find("collision")
        if visual is None:
            return None
        geom = visual.find("geometry")[0]
    mat = frame @ origin(visual)
    if geom.tag == "mesh":
        path = Path(unquote(urlparse(geom.get("filename")).path))
        return mesh_actor(path, mat, rgb, np.fromstring(geom.get("scale", "1 1 1"), sep=" "))
    if geom.tag == "box":
        src = vtk.vtkCubeSource()
        a, b, c = map(float, geom.get("size").split())
        src.SetXLength(a)
        src.SetYLength(b)
        src.SetZLength(c)
    elif geom.tag == "cylinder":
        src = vtk.vtkCylinderSource()
        src.SetResolution(96)
        src.SetRadius(float(geom.get("radius")))
        src.SetHeight(float(geom.get("length")))
        mat = mat @ transform(rpy=(math.pi / 2, 0, 0))
    else:
        return None
    return actor_for(src, mat, rgb)


def sticker_texture(pdf, page):
    with tempfile.TemporaryDirectory() as scratch:
        prefix = Path(scratch) / "label"
        subprocess.run(
            [
                "pdftoppm",
                "-f",
                str(page),
                "-l",
                str(page),
                "-r",
                "254",
                "-x",
                "100",
                "-y",
                "880",
                "-W",
                "350",
                "-H",
                "350",
                "-png",
                "-singlefile",
                str(pdf),
                str(prefix),
            ],
            check=True,
        )
        rgb = np.asarray(Image.open(prefix.with_suffix(".png")).convert("RGB"))
    img = vtk.vtkImageData()
    img.SetDimensions(rgb.shape[1], rgb.shape[0], 1)
    img.GetPointData().SetScalars(numpy_to_vtk(np.ascontiguousarray(rgb[::-1].reshape(-1, 3)), deep=True))
    texture = vtk.vtkTexture()
    texture.SetInputData(img)
    texture.InterpolateOn()
    texture.RepeatOff()
    return texture


def label_actor(kind, texture, height, width):
    # Horizontal sticker length is arc length on C1. The small outward offset prevents z-fighting.
    points, uv, cells = vtk.vtkPoints(), vtk.vtkFloatArray(), vtk.vtkCellArray()
    uv.SetNumberOfComponents(2)
    samples = []
    for i in range(33):
        u = i / 32
        lateral = (u - 0.5) * 0.035
        if kind == "C1":
            rad = width / 2 + 0.00015
            a = lateral / (width / 2)
            x, y = -rad * math.cos(a), -rad * math.sin(a)
        else:
            x, y = -width / 2 - 0.00015, -lateral
        for j in (0, 1):
            z = height / 2 + (j - 0.5) * 0.035
            points.InsertNextPoint(x, y, z)
            uv.InsertNextTuple2(u, j)
            samples.append([x, y, z, 1.0])
        if i:
            cells.InsertNextCell(4)
            for idx in (2 * i - 2, 2 * i, 2 * i + 1, 2 * i - 1):
                cells.InsertCellPoint(idx)
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    poly.GetPointData().SetTCoords(uv)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(poly)
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.SetTexture(texture)
    actor.GetProperty().SetAmbient(1.0)
    actor.GetProperty().SetDiffuse(0.0)
    return actor, np.array(samples)


def render_pair(kind, page):
    model = ET.parse(ROOT / "palletizing_cell.urdf")
    frames = frame_tree(model)
    view = frames[OPTICAL]
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.20, 0.25, 0.29)
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetMultiSamples(0)
    window.SetSize(WIDTH, HEIGHT)
    window.AddRenderer(renderer)
    plates = []
    for link in model.findall("link"):
        name = link.get("name")
        if name.startswith("sample_") or name == "d435_side_label":
            continue
        for visual in link.findall("visual"):
            actor = visual_actor(link, visual, frames[name])
            if actor is not None:
                renderer.AddActor(actor)
                if name.startswith("inspection_backdrop"):
                    plates.append(actor)
    mat = transform(CENTER, (0, 0, SIDE_VIEW_YAW))
    color = (0.76, 0.56, 0.36) if kind == "B3" else (0.33, 0.65, 0.61)
    renderer.AddActor(mesh_actor(STL / "objects" / (kind + ".stl"), mat, color, (0.001, 0.001, 0.001)))
    stl = vtk.vtkSTLReader()
    stl.SetFileName(str(STL / "objects" / (kind + ".stl")))
    stl.Update()
    bounds = stl.GetOutput().GetBounds()
    actor, points = label_actor(
        kind,
        sticker_texture(ROOT.parent / "label_stickers.pdf", page),
        (bounds[5] - bounds[4]) * 0.001,
        (bounds[1] - bounds[0]) * 0.001,
    )
    actor.SetUserMatrix(vtk_matrix(mat))
    renderer.AddActor(actor)
    eye = view[:3, 3]
    cam = renderer.GetActiveCamera()
    cam.SetPosition(*eye)
    cam.SetFocalPoint(*(eye + view[:3, 2]))
    cam.SetViewUp(*-view[:3, 1])
    near, far = 0.009, 3.0
    proj = np.zeros((4, 4))
    proj[0, 0], proj[1, 1] = 2 * FX / WIDTH, 2 * FY / HEIGHT
    proj[2, 2], proj[2, 3], proj[3, 2] = -(far + near) / (far - near), -2 * far * near / (far - near), -1
    cam.SetViewAngle(42.0)
    cam.SetClippingRange(near, far)
    cam.SetExplicitProjectionTransformMatrix(vtk_matrix(proj))
    cam.UseExplicitProjectionTransformMatrixOn()
    images = []
    for show in (False, True):
        for part in plates:
            part.SetVisibility(show)
        window.Render()
        buffer = vtk.vtkUnsignedCharArray()
        window.GetPixelData(0, 0, WIDTH - 1, HEIGHT - 1, 0, buffer, 0)
        rgb = vtk_to_numpy(buffer).reshape(HEIGHT, WIDTH, 3)
        images.append(Image.fromarray(rgb[::-1].copy()))
    window.Finalize()
    lens = (np.linalg.inv(view) @ mat @ points.T).T
    pixels = lens[:, :2] / lens[:, 2:3] * [FX, FY] + [WIDTH / 2, HEIGHT / 2]
    print(kind, "sticker width/height px", np.round(np.ptp(pixels, axis=0), 1))
    return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "side_camera_view.png")
    args = parser.parse_args()
    rows = [render_pair("B3", 2), render_pair("C1", 3)]
    canvas = Image.new("RGB", (1320, 901), "#f8fafb")
    draw = ImageDraw.Draw(canvas)
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"

    def caption(x, y, text, size, color="#1d3543"):
        draw.text((x, y), text, font=ImageFont.truetype(font, size), fill=color)

    caption(20, 6, "측면 D435에서 본 검사 받침", 27)
    caption(20, 45, "배경판 없음", 19)
    caption(670, 45, "배경판 설치", 19)
    for row, (left, right) in enumerate(rows):
        y = 79 + row * 392
        for col, im in enumerate((left, right)):
            canvas.paste(im.resize((640, 360), Image.Resampling.LANCZOS), (20 + 650 * col, y))
        caption(20, y + 361, ("B3 박스  ·  H2 중량 스티커", "C1 원통  ·  F2 취급주의 스티커")[row], 16)
    caption(
        20,
        871,
        "모델 RGB 영상  ·  각 원본 1280×720  ·  같은 렌즈 위치와 물체 자세  ·  실제 스티커 도안 35×35 mm",
        15,
    )
    canvas.save(args.output)


if __name__ == "__main__":
    main()
