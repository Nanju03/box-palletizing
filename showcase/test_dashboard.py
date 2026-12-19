"""Offline presentation checks. No camera, remote desktop or robot clients."""
import os
import unittest
from copy import deepcopy

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor
from PyQt5.QtTest import QSignalSpy
from PyQt5.QtWidgets import QApplication

from showcase.dashboard import Dashboard


def state(**options):
    packet = dict(
        trial='demo_20261219', phase='WAIT', ready=True, step='시연 준비 완료',
        detail='전체 시작을 누르면 시연이 시작됩니다.', message='',
        loaded=0, completed=0, indexes=0, spins=0, item='', zone=0, pair=0, log=[],
        peers=dict(nero='인식 대기', inspection='홈 정렬 대기', panda='배치 준비 완료'),
        plates=[dict(plate=i, id='', type='', label='') for i in (1, 2, 3)])
    return dict(packet, **options)


class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def window(self, mode='local', role='inspection'):
        window = Dashboard(mode, role)
        self.addCleanup(window.close)
        window.show()
        self.app.processEvents()
        return window

    def test_only_ready_coordinator_can_start_once(self):
        panel = self.window()
        started = QSignalSpy(panel.start_requested)
        for frame in (state(ready=False), state(ready=1), state(phase='HOLD'),
                      state(phase='RUN'), state(phase='STOPPED'), state(phase='DONE')):
            panel.render(frame)
            panel.start_button.click()
        self.assertEqual(len(started), 0)
        for _ in range(2):
            panel.render(state())
            panel.start_button.click()
        self.assertEqual(len(started), 1)
        self.assertFalse(panel.start_button.isEnabled())

    def test_mirror_can_stop_but_cannot_start(self):
        panel = self.window('lan', 'panda')
        started = QSignalSpy(panel.start_requested)
        stopped = QSignalSpy(panel.stop_requested)
        closed = QSignalSpy(panel.closing)
        self.assertTrue(panel.start_button.isHidden())
        for phase in ('WAIT', 'RUN', 'RUN', 'STOPPED'):
            panel.render(state(phase=phase))
            panel.start_button.click()
            panel.stop_button.click()
        self.assertEqual(len(started), 0)
        self.assertEqual(len(stopped), 1)
        panel.close()
        self.assertEqual(len(closed), 1)

    def test_field_stays_read_only_for_both_roles(self):
        for role in ('inspection', 'panda'):
            with self.subTest(role=role):
                panel = self.window('field', role)
                self.assertIn('실물 공정 모니터', panel.windowTitle())
                for phase in ('WAIT', 'RUN', 'HOLD', 'STOPPED', 'DONE'):
                    panel.render(state(phase=phase, message='검사판 신호 대기', plates=[]))
                    for button in (panel.start_button, panel.stop_button):
                        self.assertTrue(button.isHidden())
                        self.assertFalse(button.isEnabled())
                    self.assertIn('인계 처리', panel.loaded.text())
                    self.assertNotIn('공급 순서', panel.pair.text())
                    self.assertIn('검사판 신호 대기', panel.warning.text())

    def test_mirrored_snapshots_are_read_only_and_keep_labels_literal(self):
        panel = self.window('lan')
        entry = dict(id='OBJ_001', type='C4', label='HEAVY', location='PALLET',
                     pose=dict(x=-110., y=535., z=25., yaw=90.))
        frame = state(loaded=2, completed=1, item='OBJ_002', phase='RUN', zone=4, pair=1,
                      placements=[entry], log=['<b>수신 기록</b>', '정지 확인'],
                      step='<b>진행</b>', indexes=3, spins=2)
        frame['plates'][1].update(id='OBJ_002', type='H2', label='FRAGILE')
        original = deepcopy(frame)
        panel.render(frame)
        self.assertEqual(frame, original)
        self.assertEqual(panel.log.toPlainText(), '<b>수신 기록</b>\n정지 확인')
        self.assertEqual(panel.step.textFormat(), Qt.PlainText)
        self.assertIn('4번 칸', panel.pair.text())
        self.assertIn('OBJ_002', panel.current.text())
        self.assertIn('중량물', panel.placements.toPlainText())
        self.assertIn('Z 25 mm', panel.placements.toPlainText())
        self.assertEqual(panel.strip.completed, 1)
        panel.render(state(phase='HOLD', message='통신 두절'))
        self.assertTrue(panel.warning.isVisible())
        self.assertNotIn('OBJ_001', panel.placements.toPlainText())

    def test_panda_pallet_uses_centers_and_highlights_latest_stack(self):
        panel = self.window('lan', 'panda')
        self.assertIs(panel.tabs.currentWidget(), panel.pallet)
        first = dict(id='OBJ_001', type='C4', label='HEAVY', location='PALLET',
                     pose=dict(x=-148., y=556.5, z=25., yaw=0.))
        other = dict(first, id='OBJ_002', pose=dict(x=-155., y=333.5, z=25., yaw=0.))
        third = dict(first, id='OBJ_003', pose=dict(first['pose'], z=70.))
        panel.render(state(phase='RUN', completed=3, loaded=3, placements=[first, other, third]))
        self.app.processEvents()
        shot = panel.pallet.grab().toImage()
        ratio = shot.devicePixelRatio()
        w, h = panel.pallet.width(), panel.pallet.height()
        scale = min((w-30)/300, (h-57)/200)
        x, y = (w-300*scale)/2, (h-200*scale-32)/2
        for a, b, color in ((42,158,'#ffce83'), (265,165,'#a8ebdb')):
            pt = int((x+a*scale-18)*ratio), int((y+b*scale)*ratio)
            self.assertEqual(shot.pixelColor(*pt), QColor(color))

    def test_buffer_is_distinct_from_pallet_on_the_live_monitor(self):
        panel = self.window('field', 'panda')
        rows = [dict(id='OBJ_001', location='BUFFER_01'), dict(id='OBJ_002', location='PALLET')]
        panel.render(state(phase='RUN', completed=1, loaded=2, placements=rows))
        self.assertIsNone(panel.pallet)
        self.assertEqual(panel.strip.destinations, {'OBJ_001':'BUFFER_01', 'OBJ_002':'PALLET'})
        self.assertIn('인계 처리   2', panel.loaded.text())
        self.assertEqual(panel.completed.text(), '1 / 22')
        self.assertIn('자전 펄스 완료', panel.cycles.text())

    def test_controls_and_status_fit_laptop_and_desktop(self):
        for mode, role in (('lan', 'inspection'), ('field', 'inspection'), ('lan', 'panda')):
            p = self.window(mode, role)
            frame = state(phase='RUN', loaded=22, completed=20, indexes=22, spins=21,
                          item='OBJ_022', pair=11, zone=4,
                          message='다른 기기의 저장 응답을 기다립니다.')
            for i, code in enumerate(('B1', 'H3', 'C4')):
                frame['plates'][i].update(id=f'OBJ_{22-i:03d}', type=code, label='NORMAL')
            p.render(frame)
            for w, h in ((1280, 720), (1600, 900)):
                with self.subTest(mode=mode, role=role, size=(w, h)):
                    p.resize(w, h)
                    self.app.processEvents()
                    self.assertFalse(p.grab().isNull())
                    self.assertLessEqual(p.width(), w)
                    self.assertLessEqual(p.height(), h)
                    for control in (p.stop_button, p.start_button, p.stations,
                                    p.log, p.strip, p.peers['panda'], p.warning):
                        if control.isVisible():
                            self.assertTrue(p.rect().contains(control.mapTo(p, control.rect().bottomRight())))


if __name__ == '__main__':
    unittest.main()
