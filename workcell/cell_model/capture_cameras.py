"""Capture the four simulated D435 viewpoints from Gazebo Classic / ROS 2 Image topics."""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import warnings
from pathlib import Path
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parent
CAMERAS = {
    "supply": "d435_supply",
    "overview": "d435_carousel_overview",
    "side": "d435_side_label",
    "pallet": "d435_pallet",
}
DOCKER_IMAGE = "cobot-gazebo-audit-ready:20261106"


def element(parent, tag, value=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if value is not None:
        child.text = str(value)
    return child


def put_pose(node, mat):
    from scipy.spatial.transform import Rotation

    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        angles = Rotation.from_matrix(mat[:3, :3]).as_euler("xyz")
    element(node, "pose", " ".join(f"{v:.12g}" for v in [*mat[:3, 3], *angles]))


def sticker(folder):
    # Row two of the actual heavy-label sheet; texture coordinates run left to right as seen by the lens.
    from build_cell import ROOT as model

    subprocess.run(
        [
            "pdftoppm",
            "-f",
            "2",
            "-l",
            "2",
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
            str(model.parent / "label_stickers.pdf"),
            str(folder / "heavy"),
        ],
        check=True,
    )
    dae = """<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="img"><init_from>heavy.png</init_from></image></library_images>
<library_effects><effect id="fx"><profile_COMMON><newparam sid="surface"><surface type="2D"><init_from>img</init_from></surface></newparam>
<newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>
<technique sid="common"><lambert><ambient><color>1 1 1 1</color></ambient><diffuse><texture texture="sampler" texcoord="UV"/></diffuse></lambert></technique>
</profile_COMMON></effect></library_effects><library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
<library_geometries><geometry id="quad"><mesh>
<source id="pos"><float_array id="pa" count="12">0 .0175 -.0175 0 -.0175 -.0175 0 -.0175 .0175 0 .0175 .0175</float_array>
<technique_common><accessor source="#pa" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="uv"><float_array id="ua" count="8">0 0 1 0 1 1 0 1</float_array>
<technique_common><accessor source="#ua" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
<source id="norm"><float_array id="na" count="3">-1 0 0</float_array><technique_common><accessor source="#na" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
<triangles count="2" material="face"><input semantic="VERTEX" source="#verts" offset="0"/><input semantic="NORMAL" source="#norm" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3</p></triangles>
</mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="scene"><node><instance_geometry url="#quad"><bind_material><technique_common>
<instance_material symbol="face" target="#mat"><bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/></instance_material>
</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>"""
    (folder / "label.dae").write_text(dae)


def build_world(folder, layout):
    from build_cell import SIDE_VIEW_YAW, STL, load_cell
    from side_camera_preview import CENTER, frame_tree, origin, transform

    model = load_cell(buffer_layout=layout)
    frames = frame_tree(model)
    world = ET.Element("sdf", version="1.6")
    world_node = element(world, "world", name="parcel_inspection")
    scene = element(world_node, "scene")
    element(scene, "ambient", ".62 .62 .62 1")
    element(scene, "background", ".25 .31 .36 1")
    element(scene, "shadows", "false")
    sun = element(world_node, "light", name="work_light", type="directional")
    element(sun, "direction", ".20 -.25 -1")
    element(sun, "diffuse", ".78 .78 .78 1")
    element(sun, "cast_shadows", "false")
    fill_light = element(world_node, "light", name="inspection_diffuser", type="directional")
    element(fill_light, "direction", ".927 .375 -.10")
    element(fill_light, "diffuse", ".55 .55 .55 1")
    element(fill_light, "specular", "0 0 0 1")
    element(fill_light, "cast_shadows", "false")
    physics = element(world_node, "physics", name="ode", type="ode")
    element(physics, "max_step_size", ".01")
    element(physics, "real_time_update_rate", "100")
    cell = element(world_node, "model", name="inspection_cell")
    element(cell, "static", "true")
    link = element(cell, "link", name="cell")
    assets = {}

    def add_mesh(geometry, path, scale):
        node = element(geometry, "mesh")
        if path not in assets:
            name = f"asset_{len(assets):02}{path.suffix.lower()}"
            # Use an ASCII path for Ogre independent of the source file's local name.
            shutil.copyfile(path, folder / name)
            assets[path] = name
        uri = element(node, "uri", "file:///capture/" + assets[path])
        element(node, "scale", scale)
        return uri

    def visual(name, pose, color=None):
        v = element(link, "visual", name=name)
        put_pose(v, pose)
        element(v, "cast_shadows", "false")
        if color is not None:
            material = element(v, "material")
            rgb = " ".join(map(str, color[:3])) + " 1"
            element(material, "ambient", rgb)
            element(material, "diffuse", rgb)
            element(material, "specular", "0 0 0 1")
        return element(v, "geometry")

    for item in model.findall("link"):
        name = item.get("name")
        if name in ("sample_C1_on_carousel", "sample_side_label"):
            continue
        for i, v in enumerate(item.findall("visual")):
            g = v.find("geometry")[0]
            col = v.find("material/color")
            color = [0.67, 0.70, 0.72] if col is None else list(map(float, col.get("rgba").split()))
            if g.tag == "mesh" and g.get("filename").lower().endswith(".dae"):
                # Use the matching URDF collision visual for distant Panda links and D435 housings.
                v = item.find("collision")
                if v is None:
                    continue
                g = v.find("geometry")[0]
            geometry = visual(f"{name}_{i}", frames[name] @ origin(v), color)
            if g.tag == "mesh":
                add_mesh(
                    geometry, Path(unquote(urlparse(g.get("filename")).path)), g.get("scale", "1 1 1")
                )
            elif g.tag == "box":
                element(element(geometry, "box"), "size", g.get("size"))
            elif g.tag == "cylinder":
                cyl = element(geometry, "cylinder")
                element(cyl, "radius", g.get("radius"))
                element(cyl, "length", g.get("length"))
            else:
                raise ValueError(g.tag)
    samples = [
        ("B3", "scan", transform(CENTER, (0, 0, SIDE_VIEW_YAW)), (0.76, 0.55, 0.34)),
        ("H1", "buffer", frames["buffer_slot_5"], (0.33, 0.64, 0.67)),
        (
            "C1",
            "pallet",
            frames["pallet_stacking_surface"] @ transform((-0.040, 0.025, 0)),
            (0.25, 0.64, 0.56),
        ),
    ]
    for kind, place, pose, color in samples:
        add_mesh(
            visual("parcel_" + place, pose, color), STL / "objects" / (kind + ".stl"), ".001 .001 .001"
        )
    sticker(folder)
    label = visual("heavy_label", samples[0][2] @ transform((-0.0362, 0, 0.0275)))
    element(element(label, "mesh"), "uri", "file:///capture/label.dae")
    optical_from_gazebo = np.linalg.inv(transform(rpy=(-math.pi / 2, 0, -math.pi / 2)))
    metadata = {}
    for name, base in CAMERAS.items():
        metadata[name] = {}
        for mode in ("rgb", "depth"):
            frame = base + ("_color_optical_frame" if mode == "rgb" else "_optical_frame")
            sensor = element(
                link, "sensor", name=name + "_" + mode, type="camera" if mode == "rgb" else "depth"
            )
            put_pose(sensor, frames[frame] @ optical_from_gazebo)
            element(sensor, "always_on", "true")
            element(sensor, "update_rate", "2")
            element(sensor, "visualize", "false")
            cam = element(sensor, "camera", name="lens")
            hfov = 69.0 if mode == "rgb" else 87.0
            element(cam, "horizontal_fov", math.radians(hfov))
            im = element(cam, "image")
            element(im, "width", "1280" if mode == "rgb" else "640")
            element(im, "height", "720" if mode == "rgb" else "360")
            element(im, "format", "R8G8B8")
            clip = element(cam, "clip")
            element(clip, "near", ".06" if mode == "rgb" else ".10")
            element(clip, "far", "4")
            plugin = element(
                sensor, "plugin", name=name + "_" + mode + "_ros", filename="libgazebo_ros_camera.so"
            )
            ros = element(plugin, "ros")
            element(ros, "namespace", "/parcel_capture")
            prefix = f"/parcel_capture/{name}_{mode}"
            topic_name = prefix + ("/depth/image_raw" if mode == "depth" else "/image_raw")
            qos = element(ros, "qos")
            topic = element(qos, "topic", name=topic_name)
            element(element(topic, "publisher"), "reliability", "reliable")
            element(plugin, "camera_name", name + "_" + mode)
            element(plugin, "frame_name", frame)
            element(plugin, "min_depth", ".10")
            element(plugin, "max_depth", "4")
            metadata[name][mode] = {
                "optical_frame": frame,
                "tabletop_from_optical": frames[frame].tolist(),
                "horizontal_fov_deg": hfov,
            }
    (folder / "world.sdf").write_bytes(ET.tostring(world, encoding="utf-8", xml_declaration=True))
    (folder / "scene.json").write_text(json.dumps({"buffer_layout": layout, "optics": metadata}))
    return metadata


def receive(folder):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node("parcel_capture_reader")
    # A complete capture needs all eight large messages from a single tick.
    image_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE)
    frames, infos, topics = {}, {}, {}

    def stamp(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def get_image(key, msg):
        code = msg.encoding.lower()
        if key.endswith("_depth"):
            if code != "32fc1":
                raise ValueError(f"depth encoding {msg.encoding}")
            dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
            a = (
                np.frombuffer(msg.data, dtype)
                .reshape(msg.height, msg.step // 4)[:, : msg.width]
                .astype(np.float32)
            )
        else:
            if code not in ("rgb8", "bgr8"):
                raise ValueError(f"RGB encoding {msg.encoding}")
            a = (
                np.frombuffer(msg.data, np.uint8)
                .reshape(msg.height, msg.step)[:, : msg.width * 3]
                .reshape(msg.height, msg.width, 3)
            )
            if code == "bgr8":
                a = a[:, :, ::-1]
        key_frames = frames.setdefault(key, {})
        key_frames[stamp(msg)] = np.ascontiguousarray(a).copy()
        while len(key_frames) > 4:
            del key_frames[next(iter(key_frames))]

    def info(key, msg):
        infos[key] = {
            "frame_id": msg.header.frame_id,
            "width": msg.width,
            "height": msg.height,
            "K": list(msg.k),
            "D": list(msg.d),
            "projection": list(msg.p),
            "distortion_model": msg.distortion_model,
        }

    for name in CAMERAS:
        for mode in ("rgb", "depth"):
            key = name + "_" + mode
            prefix = "/parcel_capture/" + key
            prefix += "/depth" if mode == "depth" else ""
            topics[key] = prefix + "/image_raw"
            node.create_subscription(
                Image, topics[key], lambda m, k=key: get_image(k, m), image_qos
            )
            node.create_subscription(
                CameraInfo, prefix + "/camera_info", lambda m, k=key: info(k, m), qos_profile_sensor_data
            )
    start = time.monotonic()
    synchronized = set()
    try:
        while time.monotonic() - start < 75:
            rclpy.spin_once(node, timeout_sec=0.15)
            if len(frames) == 8 and len(infos) == 8:
                synchronized = set.intersection(*(set(group) for group in frames.values()))
                if synchronized:
                    break
        if not synchronized:
            relevant = [
                t for t, _ in node.get_topic_names_and_types() if t.startswith("/parcel_capture/")
            ]
            raise RuntimeError(
                f"No synchronized set: received {list(frames)}, calibration {list(infos)}, advertised {relevant}"
            )
        t = max(synchronized)
        data = {k: group[t] for k, group in frames.items()}
        for key, a in data.items():
            if key.endswith("_rgb") and (a.std() < 3 or np.ptp(a) < 20):
                raise ValueError(f"blank image {key}")
            if key.endswith("_depth") and np.isfinite(a).sum() < 500:
                raise ValueError(f"empty depth {key}")
        meta = {
            "sim_time_sec": t[0],
            "sim_time_nanosec": t[1],
            "topics": topics,
            "camera_info": infos,
            "views": json.loads((folder / "scene.json").read_text()),
            "simulator": "Gazebo Classic 11.10.2",
            "units": {"depth": "metres, original 32FC1", "rgb": "RGB uint8"},
            "scene": "parked arms, B3 at inspection, fixed test parcels",
        }
        np.savez_compressed(folder / "gazebo_camera_data.npz", **data, metadata=json.dumps(meta))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def overview(archive, out):
    import cv2
    from PIL import Image as PILImage, ImageDraw, ImageFont

    ko = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    f = lambda size: ImageFont.truetype(ko, size)
    names = {
        "supply": "공급대 상부",
        "overview": "검사대 상부",
        "side": "측면 라벨",
        "pallet": "팔레트·버퍼 상부",
    }
    canvas = PILImage.new("RGB", (1370, 1034), "#f7f9f9")
    draw = ImageDraw.Draw(canvas)
    draw.text((24, 9), "Gazebo 카메라 캡처", font=f(29), fill="#193641")
    with np.load(archive, allow_pickle=False) as data:
        draw.text(
            (25, 55),
            "동일 시각의 ROS 2 영상  ·  RGB 1280×720  /  깊이 640×360  ·  가상 검사 물체 B3",
            font=f(18),
            fill="#435f6b",
        )
        for i, name in enumerate(CAMERAS):
            x = 24 + (i % 2) * 670
            y = 105 + (i // 2) * 441
            rgb = PILImage.fromarray(data[name + "_rgb"])
            if name == "side":
                rgb.save(out / "gazebo_side_rgb.png")
            depth = data[name + "_depth"]
            valid = np.isfinite(depth) & (depth > 0)
            a = np.clip((np.where(valid, depth, 0.2) - 0.2) / 0.95, 0, 1)
            color = cv2.applyColorMap(np.round(255 * (1 - a)).astype(np.uint8), cv2.COLORMAP_TURBO)[
                :, :, ::-1
            ].copy()
            color[~valid] = [38, 42, 47]
            draw.text((x, y), names[name], font=f(23), fill="#193641")
            canvas.paste(rgb.resize((640, 360), PILImage.Resampling.LANCZOS), (x, y + 39))
            # Small depth view leaves the full field of the real RGB frame visible in the archive.
            thumb = PILImage.fromarray(color).resize((192, 108))
            canvas.paste(thumb, (x + 448, y + 291))
            draw.text(
                (x, y + 400),
                "RGB 영상  ·  오른쪽 아래는 같은 카메라의 깊이 영상",
                font=f(14),
                fill="#46616b",
            )
        draw.text(
            (24, 994),
            "깊이 색상  ·  빨강 0.20 m → 파랑 1.15 m 이상  /  짙은 회색은 거리값 없음  ·  합성 조명, 정지 자세",
            font=f(16),
            fill="#3f5762",
        )
    canvas.save(out / "gazebo_camera_view.png")


def capture(out, layout):
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="parcel_gazebo_", dir=out) as tmp:
        folder = Path(tmp)
        build_world(folder, layout)
        inside = """set -e
source /opt/ros/humble/setup.bash
export GAZEBO_MODEL_DATABASE_URI="" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=53 LIBGL_ALWAYS_SOFTWARE=1
export ROS_LOG_DIR=/tmp/capture_ros_logs
gzserver --lockstep --verbose -s libgazebo_ros_init.so /capture/world.sdf >/capture/server.log 2>&1 &
server=$!
trap 'kill "$server" 2>/dev/null || true' EXIT
python3 -B /capture_program.py --receive /capture
"""
        command = [
            "docker",
            "run",
            "--rm",
            "--init",
            "--pull=never",
            "--network=none",
            "--shm-size=512m",
            "--user",
            f"{os.getuid()}:{os.getgid()}",
            "--entrypoint",
            "/usr/bin/xvfb-run",
            "-v",
            f"{folder}:/capture",
            "-v",
            f"{Path(__file__).resolve()}:/capture_program.py:ro",
            DOCKER_IMAGE,
            "-a",
            "-s",
            "-screen 0 1280x800x24 +extension GLX",
            "/bin/bash",
            "-c",
            inside,
        ]
        result = subprocess.run(command)
        if result.returncode:
            log = folder / "server.log"
            if log.is_file():
                print(log.read_text(errors="replace")[-5500:], file=sys.stderr)
            raise RuntimeError("Gazebo sensor capture failed")
        overview(folder / "gazebo_camera_data.npz", folder)
        directory = os.open(out, os.O_RDONLY | os.O_DIRECTORY)
        try:
            import fcntl

            fcntl.flock(directory, fcntl.LOCK_EX)
            for name in ("gazebo_camera_view.png", "gazebo_side_rgb.png", "gazebo_camera_data.npz"):
                (folder / name).replace(out / name)
                print(out / name)
        finally:
            os.close(directory)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--receive", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--output", type=Path, default=ROOT)
    parser.add_argument("--buffer-layout", default="compact10")
    args = parser.parse_args()
    if args.receive:
        receive(args.receive)
    else:
        from build_cell import BUFFER_LAYOUTS

        if args.buffer_layout not in BUFFER_LAYOUTS:
            parser.error("--buffer-layout must be one of: " + ", ".join(BUFFER_LAYOUTS))
        capture(args.output, args.buffer_layout)
