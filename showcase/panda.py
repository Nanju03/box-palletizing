"""Panda geometry preview. No controller, trajectory execution, ROS or live ledger.

The packet returned by this module is a projected pallet position. It is never
an acknowledgement of a pick, release or handoff. A real NERO adapter must
provide the attitude at station 3, which can differ from the supply-grid yaw.
"""
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
import sys


# Fixed rehearsal inputs, with each tuple ordered by supply zones ② then ④.
# The V3-D planner receives them one at a time. No destinations are scripted.
PAIRS = (
    ("C4", "B4"), ("B6", "H3"), ("C3", "B2"), ("B1", "C2"),
    ("B3", "B5"), ("H1", "B1"), ("C1", "B3"), ("C1", "B2"),
    ("H2", "B1"), ("B2", "C1"), ("B1", "B1"),
)
HEIGHTS = dict(B1=70, B2=80, B3=72, B4=70, B5=76, B6=110,
               C1=80, C2=60, C3=110, C4=45, H1=70, H2=50, H3=90)


@contextmanager
def _project(root):
    """Use only the host's installed planner. Do not mix two Python installs."""
    path = (Path.home() / 'panda-stacking' if root is None else Path(root)).resolve()
    for filename in ('stacking/planner_v3.py', 'cell_demo/inventory_pose.py',
                     'taught/physical/move_targets.json', 'taught/physical/placement_offsets.json'):
        if not (path / filename).is_file():
            raise ValueError(f'Panda 설치 파일을 찾을 수 없습니다 · {path / filename}')
    for package in ('stacking', 'cell_demo', 'panda_stack'):
        module = sys.modules.get(package)
        if module and not Path(module.__file__).resolve().is_relative_to(path):
            raise ValueError('다른 버전의 Panda 프로그램이 로드되어 있습니다.')
    sys.path.insert(0, str(path))
    try:
        yield
    except (ImportError, OSError, KeyError, TypeError) as exc:
        raise ValueError(f'Panda V3-D 설치와 설정을 확인하세요 · {exc}') from exc
    finally:
        sys.path.remove(str(path))


def preflight(root=None):
    """Report installed calibration via the same readers as the operator UI."""
    with _project(root):
        from cell_demo.inventory_move import load_targets
        from cell_demo.inventory_placement import pick_offset_mm

        return dict(z_offset_mm=pick_offset_mm(),
                    c4_width_mm=load_targets()['C4', None].width_mm)


def _preview(rows, root):
    with _project(root):
        from cell_demo import inventory_pose as pose
        from cell_demo.inventory_move import load_targets, target_key
        from cell_demo.model import CellModel
        from stacking import Pose
        from stacking.infeed import HEX_GRASP
        from stacking.planner_v3 import plan
        from stacking.v3_config import load_config

        model = CellModel()
        frame = pose.frame_for(model)
        config = load_config()  # Both the D-only MIO build and the multi-policy build.
        if config.get('preset', 'D') != 'D':
            raise ValueError('V3-D 설정을 확인하세요.')
        heights = pose.grip_heights()
        registered = load_targets()
        state = dict(items={}, support_id={}, stopped=True, exit_plate='PLATE_3',
                     upstream_empty=True, hex_grasp=HEX_GRASP, grip_heights_mm=heights,
                     grips=pose.grip_rows(heights=heights))
        result = []
        for index, (code, height, label, yaw) in enumerate(rows, 1):
            tag = f'OBJ_{index:03d}'
            item = pose.make_item(model, tag, code, height, yaw, label)
            state['items'][tag] = item.to_dict()
            state['support_id'][tag] = None
            state.update(incoming_id=tag, feed_done=index == len(rows),
                         infeed_yaw_deg=None if yaw is None else (frame.yaw_w + yaw) % 360)
            mode, reason, moves = plan(state, frame, config)
            if mode not in ('PLACE', 'CLEAR_DIRECT') or len(moves) != 1:
                raise ValueError(f'{tag} · 모의 직행 배치 불가 · {mode} · {reason}')
            move, = moves
            if (move['id'] != tag or move['src'] != 'PLATE_3' or move['dst'] != 'PALLET'
                    or move['src_pose'] != state['items'][tag]['pose']
                    or target_key(item, move) not in registered):
                raise ValueError(f'{tag} · 모의 인계 경로 또는 파지폭 설정 불일치')
            placed = replace(item, location='PALLET', pose=Pose(**move['dst_pose']))
            pose.check_pallet_destination(frame, placed)
            packet = placed.to_dict()
            packet['height'] = height
            state['items'][tag] = packet
            state['support_id'][tag] = move['support_id']
            result.append(packet)
        return result


def make_plan(root=None):
    """Plan the 11 synthetic supply pairs, without touching any inventory."""
    codes = [code for pair in PAIRS for code in pair]
    labels = ['HEAVY'] * 7 + ['NORMAL'] * 14 + ['FRAGILE']
    rows = [(code, HEIGHTS[code], label, None if code.startswith('C') else 0)
            for code, label in zip(codes, labels, strict=True)]
    return _preview(rows, root)


def preview_arrival(code, height, label, yaw, root=None):
    """One-item geometry check on an empty virtual pallet. F yaw in degrees."""
    if (type(code) is not str or code not in HEIGHTS or type(height) is not int
            or label not in ('HEAVY', 'NORMAL', 'FRAGILE')):
        raise ValueError('물체 규격·높이·등급을 확인하세요.')
    valid_yaw = yaw is None if code.startswith('C') else type(yaw) is int and yaw in (0, 90)
    if not valid_yaw:
        raise ValueError('물체 규격·높이·등급과 3번 인계점의 F 기준 방향을 확인하세요.')
    return _preview([(code, height, label, yaw)], root)[0]
