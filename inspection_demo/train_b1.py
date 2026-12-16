"""Train a one-class B1 demo detector on synthetic camera images and export ONNX."""

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO
from onnx import load
from onnx.utils import extract_model

SIZE = (320, 240)
# Millimetres, counter-clockwise footprint.
FOOT = np.array([[-35, -22.5], [35, -22.5], [35, 22.5], [-35, 22.5]])
CORNERS = np.vstack([np.column_stack([FOOT, np.full(4, z)]) for z in (0, -40)])


def sample(rng, present):
    w, h = SIZE
    base = rng.uniform(55, 215, 3)
    patch = rng.normal(0, 5, (16, 20)).astype('float32')
    bg = cv2.resize(patch, SIZE, interpolation=cv2.INTER_CUBIC)
    image = np.uint8(np.clip(base + bg[:, :, None] + rng.normal(0, 2, (h, w, 1)), 0, 255))
    for _ in range(rng.integers(0, 5)):
        x, y = rng.integers([0, 0], [w, h])
        color = (base * rng.uniform(.55, 1.35)).clip(0, 255).astype(int).tolist()
        if rng.random() < .5:
            cv2.line(image, (x, 0), (x + int(rng.integers(-65, 66)), h), color,
                     int(rng.integers(1, 7)), cv2.LINE_AA)
        else:
            cv2.circle(image, (x, y), int(rng.integers(5, 32)), color, -1, cv2.LINE_AA)
    if not present:
        return image, ''
    yaw, tilt = rng.uniform(-math.pi, math.pi), rng.uniform(-.22, .22)
    c, s = math.cos(yaw), math.sin(yaw)
    spin = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    c, s = math.cos(tilt), math.sin(tilt)
    rot = np.array([[1, 0, 0], [0, c, -s], [0, s, c]]) @ spin
    xyz = CORNERS @ rot.T
    z, focal = rng.uniform(330, 840), rng.uniform(240, 370)
    center = rng.uniform([48, 42], [w - 48, h - 42])
    xyz[:, 2] += z
    xyz[:, :2] += (center - [w / 2, h / 2]) * z / focal
    pts = np.rint(xyz[:, :2] * focal / xyz[:, 2:] + [w / 2, h / 2]).astype('int32')
    hue = rng.choice([[84, 143, 196], [114, 160, 191], [170, 170, 170],
                      [72, 115, 149], [165, 160, 145], [84, 150, 200]])
    color = np.clip(hue * rng.uniform(.65, 1.23) + rng.normal(0, 9, 3), 12, 245)
    shadow = cv2.convexHull(pts) + rng.integers(2, 6, (1, 1, 2), dtype=np.int32)
    layer = image.copy()
    cv2.fillConvexPoly(layer, shadow, (30, 30, 30), cv2.LINE_AA)
    image = cv2.addWeighted(image, .70, layer, .30, 0)
    faces = [[i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4] for i in range(4)]
    for face in sorted(faces, key=lambda f: -xyz[f, 2].mean()) + [[4, 5, 6, 7]]:
        shade = 1.0 if face == [4, 5, 6, 7] else rng.uniform(.62, .90)
        cv2.fillConvexPoly(image, pts[face], (color * shade).astype(int).tolist(), cv2.LINE_AA)
    if rng.random() < .4:
        line = (pts[[4, 5]] + pts[[7, 6]]) // 2
        cv2.line(image, tuple(line[0]), tuple(line[1]), (color * .87).astype(int).tolist(), 1)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    box = np.r_[(lo + hi) / 2 / [w, h], (hi - lo) / [w, h]]
    return image, '0 ' + ' '.join(f'{n:.6f}' for n in box) + '\n'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('work', type=Path, help='scratch location for synthetic images and training')
    parser.add_argument('--base', type=Path, required=True, help='local YOLO11n pretrained weights')
    parser.add_argument('--epochs', type=int, default=18)
    parser.add_argument('--device', default='0')
    args = parser.parse_args()
    work = args.work.resolve()
    for split, n, seed in [('train', 480, 1959), ('val', 96, 3011), ('test', 96, 7849)]:
        rng = np.random.default_rng(seed)
        images, labels = (work / group / split for group in ('images', 'labels'))
        images.mkdir(parents=True, exist_ok=True)
        labels.mkdir(parents=True, exist_ok=True)
        for i in range(n):
            image, label = sample(rng, i % 5 != 0)
            if not cv2.imwrite(str(images / f'{i:04}.jpg'), image):
                raise OSError(f'Cannot write image {i}')
            (labels / f'{i:04}.txt').write_text(label)
    config = work / 'b1.yaml'
    config.write_text(f'path: {work}\ntrain: images/train\nval: images/val\ntest: images/test\nnames: [B1]\n')
    model = YOLO(str(args.base))
    model.train(data=str(config), epochs=args.epochs, imgsz=320, batch=24,
                workers=2, device=args.device, amp=False, project=str(work / 'run'),
                name='b1', exist_ok=True, plots=False, seed=1959, mosaic=.15,
                close_mosaic=3, scale=.18, translate=.07, hsv_s=.35, hsv_v=.3)
    model = YOLO(str(Path(model.trainer.best)))
    metrics = model.val(data=str(config), split='test', imgsz=320, device=args.device,
                        plots=False, project=str(work / 'run'), name='test')
    print('Synthetic held-out B1:', metrics.results_dict)
    result = model.export(format='onnx', imgsz=320, opset=12, dynamic=False,
                          simplify=False, device='cpu')
    # Humble OpenCV 4.5.4 supports the learned head, but not ONNX's
    # dynamic shape arithmetic for anchor decoding. Keep its two outputs.
    graph = load(result).graph
    logits = next(n for n in graph.node if n.op_type == 'Sigmoid' and
                  n.output[0] == graph.node[-1].input[1])
    dfl = next(n for n in graph.node if n.name.endswith('/dfl/Reshape_1'))
    output = work / 'b1_head.onnx'
    extract_model(str(result), str(output), ['images'], [dfl.output[0], logits.output[0]])
    print('Humble ONNX:', output)


if __name__ == '__main__':
    main()
