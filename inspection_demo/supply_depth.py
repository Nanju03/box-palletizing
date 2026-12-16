"""Live D435 depth and segmentation diagnostics only. No grid IDs or motion."""
from pathlib import Path
import threading
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import rclpy
import yaml

from grid_depth import GridDepth
from shape_center import CameraNode, ShapeModel, stamp, unique_instances
from supply_grid import CENTRES, CORNERS, HALF_SIDE, Layout

WINDOW = "D435 | Live depth"
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
NEAR, FAR = 700, 880  # colour scale only, in mm


def colour(z):
    scale = np.clip((FAR-z)*(255./(FAR-NEAR)), 0, 255)
    valid = np.isfinite(z) & (z > 0)
    out = cv2.applyColorMap(np.where(valid, scale, 0).astype(np.uint8), cv2.COLORMAP_TURBO)
    out[~valid] = 0
    return out


def depth_edges(difference, centres):
    """Separate raised areas for rendering only, using no colour or YOLO input.

    Use the same local histogram concept as the grid, with a display floor
    at half the thinnest 40 mm side to suppress ripples on an empty mat.
    Never alter the source image or draw a closing edge along the crop.
    """
    edges = []
    for index, (cx, cy) in enumerate(centres):
        x, y = cx-60, cy-60
        patch = difference[y:y+120, x:x+120]
        if patch.shape != (120, 120):
            continue
        valid = np.isfinite(patch)
        if not valid.any():
            continue
        local = np.where(valid, patch-np.median(patch[valid]), 0.)
        local = cv2.medianBlur(local.clip(0, 255).astype(np.uint8), 3)
        split = cv2.threshold(local[valid], 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)[0]
        raised = ((local > max(20., split)) & valid).astype(np.uint8)
        outlines = cv2.findContours(raised, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        for contour in outlines:
            a, b, w, h = cv2.boundingRect(contour)
            if min(w, h) < 12 or cv2.contourArea(contour) < 144:
                continue
            if a == 0 or b == 0 or a+w == 120 or b+h == 120:
                continue
            midpoint = np.array([x+a+w/2, y+b+h/2])
            if np.argmin(np.linalg.norm(centres-midpoint, axis=1)) == index:
                edges.append(contour+np.int32([x, y]))
    return edges


def mark_depth(image, contours, valid, mode):
    """Return a new image with a dark halo and a white depth boundary."""
    if mode == 0:
        return image
    result = image.copy()
    if mode == 2:
        result[:] = (43, 32, 23)
        cv2.drawContours(result, contours, -1, (235, 244, 250), cv2.FILLED)
    else:
        cv2.drawContours(result, contours, -1, (27, 18, 10), 3, cv2.LINE_AA)
        cv2.drawContours(result, contours, -1, (255, 255, 255), 1, cv2.LINE_AA)
    result[~valid] = 0
    return result


class Diagnostics(GridDepth):
    """Report the two terms behind the existing box fit on the same fused frame."""

    def fit(self, obj, mask, depth, image, k, occupied):
        result = super().fit(obj, mask, depth, image, k, occupied)
        if (result and obj["class"] == "B" and result.get("class") == "B"
                and result.get("height_valid")):
            x, y, w, h = cv2.boundingRect(mask)
            crop = np.s_[max(0, y-30):y+h+30, max(0, x-30):x+w+30]
            roi = mask[crop]
            ring = cv2.dilate(roi, np.ones((53, 53), np.uint8)) != 0
            ring &= cv2.dilate(occupied[crop], np.ones((33, 33), np.uint8)) == 0
            valid = (depth[crop] > 0) & (self.ref[crop] > 0)
            delta = (self.ref[crop]-depth[crop]*1000.)*self.factor[crop]
            contour = max(cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
                          key=cv2.contourArea)
            (cx, cy), size, _ = cv2.minAreaRect(contour)
            v, u = np.indices(roi.shape)
            core = ((u-cx)**2+(v-cy)**2 < (.2*min(size))**2) & (roi > 0)
            floor = float(np.median(delta[ring & valid]))
            top = float(np.median(delta[core & valid]))
            if round(top-floor, 1) == result["height_mm"]:
                obj["terms"] = top, floor
        return result


class Screen:
    def __init__(self, layout):
        self.layout = layout
        self.zone = 2
        self.edges = 1
        self.font = {s: ImageFont.truetype(FONT, s, index=1) for s in (16, 18, 21, 25)}
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.moveWindow(WINDOW, 310, 280)

    def draw(self, rgb=None, depth=None, k=None, objects=(), ns=0, difference=None):
        canvas = np.full((652, 1192, 3), (35, 24, 15), np.uint8)
        gold, mint, white, grey = "#ffda71", "#62edc6", "#f0f5fc", "#b3c8d8"
        captions = []

        def label(x, y, msg, size=18, ink=white):
            captions.append((x, y, msg, size, ink))

        label(18, 16, "D435   /   깊이 영상", 25)
        label(688, 20, f"{self.zone+1}번 확대", 21, gold)
        label(811, 21, "1 ~ 4  칸 선택       E  경계 전환       Q  종료", 16, grey)
        if depth is None:
            label(380, 295, "동기화된 컬러·깊이 영상 대기 중", 25, gold)
        else:
            label(410, 22, "LIVE    "+time.strftime("%H:%M:%S KST", time.gmtime(ns/1e9+9*3600)), 18, mint)
            z = depth*1000.
            heat = colour(z)
            centres = np.rint(self.layout.project(CENTRES, k)).astype(int)
            mode = self.edges if difference is not None else 0
            edges = depth_edges(difference, centres) if mode else []
            valid = (z > 0) & np.isfinite(z)
            view = canvas[62:542, 18:658]
            overview = mark_depth(heat, edges, valid, int(bool(mode)))
            view[:] = cv2.resize(overview, (640, 480), interpolation=cv2.INTER_NEAREST)
            scale = [640./z.shape[1], 480./z.shape[0]]
            for i, xy in enumerate(CENTRES):
                pts = np.rint(self.layout.project(xy+CORNERS, k)*scale).astype(np.int32)
                cv2.polylines(view, [pts], True, (80, 220, 255) if i == self.zone else (232, 235, 238),
                              2 if i == self.zone else 1, cv2.LINE_AA)
                cv2.putText(view, str(i+1), tuple(pts[0]+[3, 17]), cv2.FONT_HERSHEY_SIMPLEX,
                            .52, (255, 255, 255), 2, cv2.LINE_AA)
            canvas[565:582, 18:658] = colour(np.linspace(NEAR, FAR, 640)[None, :]).repeat(17, 0)
            label(18, 594, f"가까움  {NEAR} mm", 16)
            label(490, 594, f"{FAR} mm  멂", 16)
            label(18, 623, "카메라 기준 Z 거리    /    검정은 깊이값 없음    /    범위 밖은 양 끝 색상", 16, grey)
            focus = CENTRES[self.zone]
            cx, cy = centres[self.zone]
            crop = np.s_[cy-60:cy+60, cx-60:cx+60]
            rgb_zoom = rgb[crop].copy()
            found = []
            for obj, contours, mask in objects:
                uv = obj.get("mask_centroid_px")
                if uv is None or np.any(np.abs(self.layout.plane(uv, k)-focus) > HALF_SIDE):
                    continue
                found.append((obj, mask))
                cv2.drawContours(rgb_zoom, contours, -1, (52, 251, 151), 1, offset=(60-cx, 60-cy))
            canvas[62:302, 688:928] = cv2.resize(rgb_zoom, (240, 240), interpolation=cv2.INTER_NEAREST)
            zoom = cv2.resize(heat[crop], (240, 240), interpolation=cv2.INTER_NEAREST)
            zoom_valid = valid[crop].repeat(2, axis=0).repeat(2, axis=1)
            outlines = [(edge-np.int32([cx-60, cy-60]))*2+1 for edge in edges]
            canvas[62:302, 938:1178] = mark_depth(zoom, outlines, zoom_valid, mode)
            label(688, 315, "컬러  ·  YOLO 윤곽", 16, mint)
            name = ("원본 깊이", "깊이  ·  흰색 경계", "깊이  ·  흑백 분리")[mode]
            label(938, 315, name if difference is not None else "원본  ·  빈 판 기준 대기", 16, white)
            if len(found) == 1:
                obj, mask = found[0]
                target = z[mask != 0]
                good = np.isfinite(target) & (target > 0)
                code = obj.get("yolo_class", obj["class"])
                family = {"B": "상자", "C": "원기둥", "H": "육각기둥"}.get(code, code)
                label(688, 362, f'YOLO   {family}    {obj["confidence"]:.1%}', 21, mint)
                label(688, 403, f"윤곽 안 유효 깊이    {good.mean():.1%}     ({good.sum()} / {len(good)} 화소)")
                if "terms" in obj:
                    top, floor = obj["terms"]
                    label(688, 455, "빈 판 대비 중앙", 16, grey)
                    label(853, 455, "주변 바닥 차이", 16, grey)
                    label(1023, 455, "상자 높이", 16, grey)
                    label(688, 485, f"{top:.1f} mm", 21)
                    label(822, 485, "−", 21, grey)
                    label(853, 485, f"{floor:.1f} mm" if floor >= 0 else f"({floor:.1f} mm)", 21)
                    label(988, 485, "≈", 21, grey)
                    label(1023, 485, f'{obj["height_mm"]:.1f} mm', 21, gold)
                    label(688, 535, "여러 프레임을 누적한 중앙값에서 바닥 차이를 뺍니다.", 16, grey)
                else:
                    label(688, 463, "상자 높이 계산 대기" if family == "상자" else "상자일 때 높이 계산을 표시합니다.", 18, grey)
            else:
                label(688, 380, "이 칸에 검출된 물체 없음" if not found else "한 칸에 여러 물체 검출", 21, gold)
            label(688, 580, "E    흰색 경계   →   흑백 분리   →   원본 깊이", 16, grey)
            label(688, 613, "표시 전용    ·    측정값과 ID 변경 없음    ·    구동 없음", 16, mint)
        frame = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        pen = ImageDraw.Draw(frame)
        for x, y, msg, size, ink in captions:
            pen.text((x, y), msg, font=self.font[size], fill=ink, anchor="lt")
        cv2.imshow(WINDOW, cv2.cvtColor(np.asarray(frame), cv2.COLOR_RGB2BGR))


def main():
    cv2.setNumThreads(1)
    cfg = yaml.safe_load(Path(__file__).with_name("field_setup.yaml").read_text())
    layout = Layout(cfg)
    model = ShapeModel()
    screen = Screen(layout)
    rclpy.init(args=["--ros-args", "-r", "__node:=supply_depth_viewer"])
    node = CameraNode()
    node.destroy_publisher(node.pub)
    heights = Diagnostics(cfg, layout, node)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    last, shown = None, False
    screen.draw()
    try:
        while rclpy.ok():
            key = cv2.waitKey(10) & 255
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) < 0:
                break
            if ord("1") <= key <= ord("4"):
                screen.zone = key-ord("1")
            if key in (ord("e"), ord("E")):
                screen.edges = (screen.edges+1) % 3
            packet = node.latest()
            if not packet or len(packet) != 4:
                if shown:
                    screen.draw()
                    shown = False
                    heights.parts.clear()
                    heights.tracks.clear()
                continue
            ns = stamp(packet[1])
            if ns == last:
                continue
            last = ns
            rgb, depth, k, status = node.images(packet)
            if depth is None:
                if shown:
                    screen.draw()
                    shown = False
                continue
            rect = (0, 0, rgb.shape[1], rgb.shape[0])
            detections = model.detect(rgb)
            objects = unique_instances(detections, rect)
            occupied = np.zeros(depth.shape, np.uint8)
            for _, _, _, mask in detections:
                occupied |= mask
            boxes = [row for row in objects if row[0]["class"] == "B"]
            heights.update(boxes, depth, k, rect, occupied, None, ns, status, rgb, object_only=True)
            difference = None
            if heights.reference(k):
                valid = (depth > 0) & (heights.ref > 0)
                difference = np.where(valid, (heights.ref-depth*1000.)*heights.factor, np.nan)
            screen.draw(rgb, depth, k, objects, ns, difference)
            shown = True
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        spin.join(1.)
        node.destroy_node()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
