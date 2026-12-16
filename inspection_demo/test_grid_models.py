"""Render the team's STL solids into D435 depth samples. No ROS or motion."""
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import yaml

from grid_grasp import side_preview
from grid_models import SAMPLES, match_surface, poses
from grid_policy import Batch
from supply_grid import CENTRES, Layout, carry_display, height_mismatch, review

ROOT = Path(__file__).resolve().parent
MESH = ROOT.parents[1]/"택배 적제"/"stl"/"objects"


def read_mesh(code):
    data = (MESH/(code+".stl")).read_bytes()
    triangles = np.frombuffer(data, dtype=[("normal", "<f4", 3), ("v", "<f4", (3, 3)),
                                          ("attr", "<u2")], offset=84)
    return np.unique(triangles["v"].reshape(-1, 3), axis=0).astype(float)


def placed_vertices(spec, measured=True):
    # Orient the actual mesh independently of the recognizer's boundary model.
    points = read_mesh(spec.code)
    size = np.ptp(points, axis=0)
    if spec.code.startswith("B"):
        order = np.argsort(size)
        logical = np.argsort([spec.width, spec.length, spec.height])
        points = points[:, order[np.argsort(logical)]]
    elif spec.pose.startswith("lying"):
        points = points[:, [1, 2, 0]]
    points -= (points.min(0)+points.max(0))/2
    if measured:
        target = [spec.width, spec.length, spec.height]
        if spec.pose == "upright_hexagonal_prism":
            target[0] = SAMPLES[spec.code][1][0]
        points *= target/np.ptp(points, axis=0)
    points[:, 2] -= points[:, 2].min()
    return points


def render(spec, layout, k, centre, yaw, measured=True):
    points = placed_vertices(spec, measured)
    c, s = np.cos(yaw), np.sin(yaw)
    points = points @ np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]])
    points += [*centre, layout.z]
    planes = np.unique(ConvexHull(points).equations.round(8), axis=0)
    uvz = (points-layout.cam) @ layout.rot @ k.T
    projected = uvz[:, :2]/uvz[:, 2:]
    left, top = np.floor(projected.min(0)).astype(int)
    right, bottom = np.ceil(projected.max(0)).astype(int)
    y, x = np.mgrid[top:bottom+1, left:right+1].reshape(2, -1)
    rays = np.column_stack((x, y, np.ones(len(x)))) @ np.linalg.inv(k).T @ layout.rot.T
    normals, offsets = planes[:, :3], planes[:, 3]
    denom = np.einsum("ij,kj->ik", rays, normals)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -(normals @ layout.cam+offsets)/denom
    entry = np.where(denom < 0, t, -np.inf).max(axis=1)
    exit_ = np.where(denom > 0, t, np.inf).min(axis=1)
    good = (entry > 0) & (entry <= exit_)
    depth = np.zeros((480, 640), float)
    depth[y[good], x[good]] = layout.cam[2] + rays[good, 2]*entry[good]-layout.z
    return (depth > 0).astype(np.uint8), depth


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = yaml.safe_load((ROOT/"field_setup.yaml").read_text())
        cls.layout = Layout(cls.cfg)
        cls.k = np.load(ROOT/"supply_reference.npz")["k"]
        cls.mat = np.full((480, 640, 3), (130, 150, 20), np.uint8)

    def test_models_and_views(self):
        catalogue = list(poses())
        self.assertEqual(len(catalogue), 30)
        self.assertEqual({p.code for p in catalogue}, {p.stem for p in MESH.glob("*.stl")})
        for spec in catalogue:
            for centre, angle in zip(CENTRES, [0., 27., 53., 89.]):
                with self.subTest(code=spec.code, pose=spec.pose, height=spec.height, angle=angle):
                    mask, depth = render(spec, self.layout, self.k, centre, np.deg2rad(angle))
                    found = match_surface(mask, depth, self.layout, self.k)
                    self.assertIsNotNone(found)
                    self.assertEqual((found["model"], found["pose"], found["nominal_height_mm"]),
                                     (spec.code, spec.pose, spec.height))
                    self.assertLess(np.linalg.norm(centre-found["xy_mm"]), 3.)

    def test_missed_yolo_four_zone_preview(self):
        for spec in poses():
            for i, degrees in enumerate([7., 35., 64., 105.]):
                with self.subTest(code=spec.code, pose=spec.pose, height=spec.height, angle=degrees):
                    mask, depth = render(spec, self.layout, self.k, CENTRES[i], np.deg2rad(degrees))
                    image = self.mat.copy()
                    image[mask > 0] = 220
                    result = review(self.layout, Batch(SAMPLES), image, self.k,
                                    dict(objects=[], stamp_ns=1, depth_stamp_ns=1), depth)
                    row = result["zones"][i]
                    self.assertEqual(row["status"], "pending")
                    self.assertEqual(row["hits"], 1)
                    obj = row["items"][0]
                    self.assertIsNone(obj["yolo"])
                    self.assertEqual((obj["model"], obj["pose"]), (spec.code, spec.pose))
                    self.assertFalse(result["plan_order"])

    def test_cad_and_noisy_depth(self):
        rng = np.random.default_rng(20261215)
        for noisy in (False, True):
            for spec in poses():
                for anchor in CENTRES:
                    centre = anchor+rng.uniform(-7, 7, 2)
                    mask, depth = render(spec, self.layout, self.k, centre,
                                         rng.uniform(0, np.pi), measured=noisy)
                    if noisy:
                        depth[mask > 0] += rng.normal(0, 1.5, np.count_nonzero(mask))
                        depth[(mask > 0) & (rng.random(depth.shape) < .08)] = np.nan
                    fit = match_surface(mask, depth, self.layout, self.k)
                    self.assertIsNotNone(fit, (noisy, spec))
                    self.assertEqual((fit["model"], fit["pose"], fit["nominal_height_mm"]),
                                     (spec.code, spec.pose, spec.height))

    def test_invalid_surface(self):
        mask, z = render(next(poses()), self.layout, self.k, CENTRES[0], 0.)
        for absent in (np.zeros_like(z), np.full_like(z, np.nan)):
            self.assertIsNone(match_surface(mask, absent, self.layout, self.k))

    def test_side_pairs_lie_on_rotated_mesh(self):
        for spec in poses():
            for xy, degrees in zip(CENTRES, (0., 35., 74., 169.)):
                with self.subTest(spec=spec, degrees=degrees):
                    # The synthetic surface fit has no independent measured Z.
                    yaw = np.deg2rad(degrees)
                    axis = np.array([np.cos(yaw), np.sin(yaw)])
                    item = spec.profile(axis, xy, np.zeros((4, 2)), 1)
                    mask, height = render(spec, self.layout, self.k, xy, yaw)
                    g = side_preview(item, self.cfg, self.layout, self.k, height, 1-mask)
                    self.assertTrue(g["preview_only"])
                    self.assertNotIn("tip_midpoint_mm", g)
                    self.assertGreater(g["visible"]["upper_px"], 0)
                    self.assertLess(g["visible"]["unverified_px"], .02*mask.sum()+1)
                    points = placed_vertices(spec) @ Rotation.from_euler("z", yaw).as_matrix().T
                    points += [*xy, self.layout.z]
                    planes = ConvexHull(points).equations
                    pair = np.array(g["side_pair_mm"])
                    np.testing.assert_allclose(pair.mean(0), [*xy, self.layout.z+spec.height/2], atol=.01)
                    # Both points lie on the mesh boundary, on opposite sides.
                    distance = pair @ planes[:, :3].T+planes[:, 3]
                    np.testing.assert_allclose(distance.max(axis=1), 0., atol=.1)
                    np.testing.assert_allclose(pair[1]-pair[0], np.r_[axis*g["span_mm"], 0.], atol=.02)

    def test_depth_preview_tcp_and_ambiguous_height(self):
        item = dict(model="B1", pose="upright_cuboid", xy_mm=[152.5, -307.6],
                    axis_base=[-.8, -.6], dims_mm=[39.6, 46.5, 68.9], method="mat_reference")
        g = side_preview(item, self.cfg, self.layout, self.k)
        self.assertEqual(g["tip_midpoint_mm"], [152.5, -307.6, 1.5])
        self.assertEqual(g["hover_mm"], [152.5, -307.6, 156.5])
        rot = Rotation.from_quat(g["tool_quaternion_xyzw"]).as_matrix()
        np.testing.assert_allclose(rot[:, 0], [.8, .6, 0.], atol=1e-6)
        np.testing.assert_allclose(rot[:, 2], [0., 0., -1.])
        g = side_preview(dict(item, model="H1", pose="lying_hexagonal_prism",
                              dims_mm=[51.1, 71.7]), self.cfg, self.layout, self.k)
        self.assertEqual(g["span_mm"], 58.89)
        self.assertEqual(g["center_mm"][2], 12.)
        self.assertEqual(g["groove_z_mm"], 16.5)
        self.assertEqual(g["tip_midpoint_mm"][2], -3.5)
        for change in (dict(axis_base=[0., 0.]), dict(xy_mm=[0., np.nan]),
                       dict(model="B3", pose="lying_cuboid", dims_mm=[56., 71., 56.]),
                       dict(model="B3", pose="lying_cuboid", method="white_profile",
                            dims_mm=[54.9, 73.8], height_choices_mm=[55, 57])):
            g = side_preview(dict(item, **change), self.cfg, self.layout, self.k)
            self.assertNotIn("side_pair_mm", g)
            self.assertNotIn("tip_midpoint_mm", g)

    def test_height_mismatch_does_not_confirm_or_dispatch(self):
        # The box footprint fits two possible heights. A unique diameter
        # alone also cannot turn a rejected depth into a confirmed ID.
        for pose, dims, expected in [
                ("upright_cuboid", [42.2, 45.8, 60.1], "70/80"),
                ("upright_cylinder", [63.7, 64.5], "60")]:
            item = dict(model=None, pose=pose, dims_mm=dims,
                        reason="dimensions outside model tolerance")
            batch = Batch(SAMPLES)
            for t in range(6):
                row = dict(zone=1, status="occupied", region=[0, 0, 20, 20], items=[item])
                self.assertIn(expected, height_mismatch(item))
                self.assertFalse(batch.assign([row], t*800_000_000))
                self.assertFalse(batch.locked)
                self.assertIsNone(item["model"])
            self.assertEqual(row["status"], "unrecognized")
            self.assertFalse(height_mismatch(dict(item, reason="conflicting shape families")))
            self.assertFalse(height_mismatch(dict(item, dims_mm=[])))
        self.assertFalse(height_mismatch(dict(item, dims_mm=[63.7, 64.])))

    def test_measured_height_does_not_shift_nominal_tip_z(self):
        for code, pose, plan, heights, nominal, z in [
                ("B1", "upright_cuboid", [40., 44.], [66., 70., 73.6], 70., 1.5),
                ("C2", "upright_cylinder", [63.], [56., 57.9, 64.], 60., -3.5)]:
            for h in heights:
                item = dict(model=code, pose=pose, dims_mm=plan+[h], method="local_depth",
                            xy_mm=[0., -315.], axis_base=[1., 0.])
                g = side_preview(item, self.cfg, self.layout, self.k)
                self.assertTrue(g["preview_only"])
                self.assertEqual(g["model_height_mm"], nominal)
                self.assertEqual(g["tip_midpoint_mm"][2], z)

    def test_frozen_display_preserves_pose_without_new_depth(self):
        batch = Batch(SAMPLES)
        rows = []
        for i, center in enumerate(CENTRES, 1):
            name = f"OBJ_{i+4:03d}"
            item = dict(object_id=name, model="B1", pose="upright_cuboid",
                        xy_mm=center.tolist(), axis_base=[0., 1.],
                        dims_mm=[40., 44., 70.], method="mat_reference")
            rows.append(dict(zone=i, track_id=i, object_id=name, confirmed_ns=100+i,
                             locked=True, items=[item], confirmed_model="B1",
                             confirmed_pose="upright_cuboid", status="matched"))
        record = dict(zones=rows, depth_stamp_ns=None, stamp_ns=110)
        out = carry_display(record, self.layout, batch, self.k)
        self.assertIsNone(out["depth_stamp_ns"])
        self.assertFalse(out["plan_order"])
        for row, old in zip(out["zones"], rows):
            self.assertIsNone(row["grasp_preview"]["visible"])
            self.assertEqual({k: row[k] for k in old}, old)
        # Previously sampled pixels survive a UI refresh, but cannot be
        # reused with a different projection or geometry.
        saved = out["zones"][0]["grasp_preview"]
        saved["visible"] = {"upper_px": 130, "side_px": 6}
        same = carry_display(out, self.layout, Batch(SAMPLES), self.k)
        self.assertEqual(same["zones"], out["zones"])
        saved["span_mm"] += 1
        changed = carry_display(out, self.layout, Batch(SAMPLES), self.k)
        self.assertIsNone(changed["zones"][0]["grasp_preview"]["visible"])
        self.assertEqual(batch.next_id, 9)
        batch.reset(2)
        self.assertEqual(set(batch.locked), {1, 3, 4})
        self.assertIn("OBJ_006", batch.used)
        with self.assertRaises(ValueError):
            carry_display(dict(record, depth_stamp_ns=110), self.layout, Batch(SAMPLES), self.k)


def emit_scenes():
    """Render on the host. Send only scene arrays into the inference container."""
    ModelTests.setUpClass()
    specs = list(poses())
    heights, keys = [], []
    for start in range(len(specs)):
        z = np.zeros((480, 640), np.float32)
        group = []
        for i, (angle, centre) in enumerate(zip((0., 27., 53., 89.), CENTRES)):
            key = (start+i*7) % len(specs)
            group.append(key)
            mask, depth = render(specs[key], ModelTests.layout, ModelTests.k, centre, np.deg2rad(angle))
            z[mask > 0] = depth[mask > 0]
        keys.append(group)
        heights.append(z)
    np.savez_compressed(sys.stdout.buffer, z=heights, indices=keys)


def check_pipeline():
    """One real network inference per synthetic scene. Replay static samples
    through the temporal filter with distinct timestamps. No ROS node."""
    from io import BytesIO
    from types import SimpleNamespace
    import shape_center as sc
    from grid_depth import GridDepth

    ModelTests.setUpClass()
    cfg = yaml.safe_load((ROOT/"field_setup.yaml").read_text())
    layout, k = ModelTests.layout, ModelTests.k
    y, x = np.indices((480, 640))
    rays = np.stack([x, y, np.ones_like(x)], -1) @ np.linalg.inv(k).T
    factor = -(rays @ layout.rot.T)[:, :, 2]
    floor = (layout.cam[2]-layout.z)/factor
    options = SimpleNamespace(headless=True, object_only=True, roi=None)
    model = sc.ShapeModel()
    archive = np.load(BytesIO(sys.stdin.buffer.read()), allow_pickle=False)
    specs, failures, total = list(poses()), [], 0
    counts, offsets, errors = {}, [], []
    for frame, (z, keys) in enumerate(zip(archive["z"], archive["indices"])):
        for reverse in (False, True):
            image = np.full((480, 640, 3), (90, 103, 30), np.uint8)
            shade = np.where((x < 372) ^ reverse, 45, 222)+z*.21
            image[z > 0] = shade[z > 0, None].astype(np.uint8)
            depth = ((floor-z/factor)/1000).astype(np.float32)
            detections = model.detect(image)
            predictor = SimpleNamespace(detect=lambda _: detections)
            reader = SimpleNamespace(geometry=object(), depth=depth, watch_depth=lambda *_: None,
                                     images=lambda _: (image, depth, k, ""))
            batch = Batch(SAMPLES)
            h = GridDepth(cfg, layout, reader, SAMPLES)
            h.profile, h.ref, h.factor = reader.geometry, floor, factor
            for n in range(1, 12):
                stamp = SimpleNamespace(sec=0, nanosec=n*66_000_000)
                msg = SimpleNamespace(header=SimpleNamespace(frame_id="d435_color_optical_frame", stamp=stamp))
                report, _ = sc.process(reader, predictor, (msg, msg, None, None), options, h)
                if n >= 9:
                    out = review(layout, batch, image, k, report, z)
            for row, key in zip(out["zones"], keys):
                spec = specs[key]
                total += 1
                actual = row.get("confirmed_model"), row.get("confirmed_pose")
                if actual != (spec.code, spec.pose):
                    failures.append((frame, reverse, row["zone"], spec.code, spec.pose, actual))
                    continue
                g = row["grasp_preview"]
                tag = g["status"]
                counts[tag] = counts.get(tag, 0)+1
                assert g["preview_only"] and ("tip_midpoint_mm" in g) == (tag == "depth")
                if tag == "ambiguous":
                    assert spec.height in g["heights_mm"] and "side_pair_mm" not in g
                    continue
                assert g["model_height_mm"] == spec.height, (spec, g)
                i = row["zone"]-1
                offsets.append(np.linalg.norm(np.array(g["center_mm"][:2])-CENTRES[i]))
                if spec.pose != "upright_cylinder":
                    period = 60 if spec.pose == "upright_hexagonal_prism" else 180
                    if spec.code[0] == "B" and spec.width == spec.length:
                        period = 90
                    diff = g["closing_deg"]-(0., 27., 53., 89.)[i]
                    errors.append(abs((diff+period/2) % period - period/2))
    print(f"Model and posture correct {total-len(failures)}/{total}")
    if failures or total != 240:
        raise AssertionError(failures[:10])
    print("Synthetic previews", counts, "max XY mm", round(max(offsets), 2),
          "max axis error deg", round(max(errors), 2))
    # Synthetic renderer regression only. No robot decisions are made here.
    assert max(offsets) < 3. and max(errors) < 5.


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if sys.argv[1:] == ["--render"]:
        emit_scenes()
    elif sys.argv[1:] == ["--pipeline"]:
        check_pipeline()
    else:
        unittest.main()
