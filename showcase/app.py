"""One event loop per screen. The only outbound actions are display updates."""
from collections import deque
from hashlib import sha256
import os
from pathlib import Path
import sys
from time import monotonic

from PyQt5.QtCore import QProcess, QSocketNotifier, QTimer
from PyQt5.QtWidgets import QApplication
from .dashboard import Dashboard
from .flow import frames
from .link import Pipe, check, line, request, ssh


def digest(frame):
    return sha256(line(frame)).hexdigest()


def plan_data(mode):
    from .panda import preflight, make_plan
    cfg = preflight()
    check(cfg['z_offset_mm'] == 2.0 and cfg['c4_width_mm'] == 66.558,
          'Panda 설정 불일치 · 3번 Z +2 mm와 C4 66.558 mm를 확인하세요.')
    return dict(settings=cfg, plan=None if mode=='field' else make_plan())


def validate_observation(snapshot):
    text={'step','detail','message','item','event'}
    counts={'loaded':22, 'completed':22, 'indexes':44, 'spins':66, 'pair':11, 'zone':4}
    check(snapshot.keys()==text|counts.keys()|{'phase','plates','placements'} and
          all(type(snapshot[k]) is str and len(snapshot[k])<1024 for k in text) and
          all(type(snapshot[k]) is int and 0<=snapshot[k]<=upper for k,upper in counts.items()),
          '실물 공정 표시 형식 오류')
    slots,items=snapshot['plates'],snapshot['placements']
    check(type(slots) is list and len(slots) in (0,3) and type(items) is list and len(items)<=22,
          '실물 물체 수 확인 필요')
    for row in slots+items:
        check(type(row) is dict and all(type(row.get(k)) is str for k in ('id','type','label')),
              '실물 물체 정보 오류')
    for row in slots:
        check(type(row.get('plate')) is int and 1<=row['plate']<=3,'실판 번호 오류')
    for row in items:
        pose=row.get('pose')
        check(type(row.get('location')) is str and type(pose) is dict and
              all(type(pose.get(k)) in (int,float) and abs(pose[k])<1e6 for k in ('x','y','z','yaw')),
              '실물 배치 기록 오류')


class Session:
    def __init__(self, mode, trial, *, mirror=False, manual=False, smoke=False, speed=1,
                 assisted=False, vision=False):
        check(not assisted or (mode=='field' and not mirror and not smoke),
              '현장 운전은 검사대의 실물 창 전용입니다.')
        check(not vision or assisted, 'NERO 인식은 현장 보조 운전에서만 사용할 수 있습니다.')
        self.assisted, self.vision, self.operator = assisted, vision, None
        self.mode, self.trial, self.mirror = mode, trial, mirror
        self.manual, self.smoke, self.speed = manual, smoke, speed
        self.viewer = Dashboard(mode, 'panda' if mirror else 'inspection')
        self.viewer.start_requested.connect(self.start)
        self.viewer.stop_requested.connect(self.stop)
        self.viewer.closing.connect(self.close)
        self.log = deque(maxlen=60)
        self.conn = self.process = self.stdin = self.observer = None
        self.waiting = self.pending = None
        self.connected = self.closed = self.started = self.failed = False
        self.frames, self.pos = [], 0
        self.last_rx = self.last_tx = monotonic()
        self.next_due = float('inf')
        self.error_tail = ''
        self.state = dict(phase='WAIT', step='시연 화면 준비 중', ready=False, trial=trial,
                          detail='Panda 설치본과 통신 상태를 확인합니다.',
                          peers=dict(inspection='준비', nero='이송 연동 대기' if mode=='field' else '②·④ 모의 공급',
                                     panda='V3-D 확인 중'))
        self.viewer.render(self.state)
        self.clock = QTimer(self.viewer)
        self.clock.setInterval(20 if not smoke else 2)
        self.clock.timeout.connect(self.tick)

    def show(self):
        if not self.smoke:
            self.viewer.showMaximized()
        self.clock.start()
        QTimer.singleShot(0,self.open)

    def open(self):
        if self.closed or self.failed:
            return
        try:
            if self.mode=='local':
                self.prepare(plan_data(self.mode))
            elif self.mirror:
                # Do not accept a program, file path, code or a trajectory from stdin.
                self.conn = Pipe(self.mode,self.trial,self.write_stdout)
                packet = plan_data(self.mode)
                self.prepare(packet)
                self.stdin = QSocketNotifier(0, QSocketNotifier.Read,self.viewer)
                self.stdin.activated.connect(self.receive_stdin)
                self.send('ready',packet)
            else:
                command = ssh()+[request('smoke' if self.smoke else self.mode, self.trial)]
                self.process = proc = QProcess(self.viewer)
                self.conn = Pipe(self.mode,self.trial,self.write_ssh)
                proc.readyReadStandardOutput.connect(self.receive_ssh)
                proc.readyReadStandardError.connect(self.stderr)
                proc.finished.connect(self.exited)
                proc.errorOccurred.connect(self.process_error)
                proc.start(command[0], command[1:])
        except Exception as exc:
            self.fail(str(exc))

    def prepare(self, packet):
        check(not self.connected and type(packet) is dict and
              packet.keys()=={'settings','plan'}, '준비 정보 오류')
        cfg=packet['settings']
        check(cfg.get('z_offset_mm')==2.0 and cfg.get('c4_width_mm')==66.558,
              'Panda 설정 확인 실패')
        field = self.mode=='field'
        if field:
            check(packet['plan'] is None,'실물 관찰 화면에서 모의 계획을 수신했습니다.')
            if not self.mirror:
                from .field import FieldMonitor
                self.observer=FieldMonitor()
                self.next_due=monotonic()
        else:
            self.frames=list(frames(packet['plan']))
            check(self.frames and self.frames[-1]['phase']=='DONE','22개 모의 계획 오류')
        self.connected=True
        self.last_rx=monotonic()
        self.state['peers'].update(inspection='연결 완료' if self.conn else '로컬 실행',
                                   panda='MIO · 설정 확인' if field else 'V3-D · 22개 배치 계산 완료')
        self.record('3번 파지 Z +2 mm   ·   C4 닫힘 폭 66.558 mm')
        if field:
            self.display(dict(phase='WAIT',step='새 22개 실물 공정 대기',
                         detail='검사대의 새 공정 기록을 자동으로 표시합니다.',
                         message='실물 동작 권한 없음 · 장비 제어는 현장 제어 화면에서만 가능합니다.'))
            if self.assisted:
                from .assisted import Attended
                self.operator = Attended(self.vision)
        else:
            self.display(dict(phase='WAIT', step='모의 공정 준비 완료', ready=True,
                         detail='검사대에서 전체 시작을 기다립니다.' if self.manual or self.mirror
                         else '두 칸씩 11묶음 · 자동으로 시작합니다.'))
            if not self.manual and not self.mirror:
                QTimer.singleShot(1 if self.smoke else 1200, self.start)

    def record(self,text):
        self.log.append(text)
        self.state['log']=list(self.log)

    def display(self, snapshot):
        self.state.update(snapshot)
        self.state['trial']=self.trial
        if self.mode=='field' and snapshot.get('event') not in (None,'OBSERVATION_HOLD'):
            status='②·④ 인식 기록 · 수동 이송' if snapshot.get('zone') else '직접 등록 · 수동 이송'
            self.state['peers']['nero']=status
            self.state['peers']['inspection']='검사 기록 수신'
            if snapshot.get('placements'):
                self.state['peers']['panda']='인계 장부 수신'
        if 'event' in snapshot:
            self.record(f"{snapshot.get('item','') or '공정'}  ·  {snapshot['step']}")
        self.viewer.render(self.state)

    def send(self,kind,data=None):
        self.conn.send(kind,data)
        self.last_tx=monotonic()

    @staticmethod
    def write_stdout(raw):
        sys.stdout.buffer.write(raw)
        sys.stdout.buffer.flush()

    def write_ssh(self,raw):
        check(self.process.state()==QProcess.Running and self.process.write(raw)==len(raw),
              'MIO 전송 중단')

    def stderr(self):
        self.error_tail=(self.error_tail+bytes(self.process.readAllStandardError()).decode(errors='replace'))[-900:]

    def exited(self,*args):
        if not self.closed:
            self.stderr()
            msg = self.error_tail.strip().splitlines()
            self.fail('MIO 연결 종료 · '+(msg[-1][:180] if msg else '시연 창 또는 LAN을 확인하세요.'))

    def process_error(self,*_):
        if not self.closed:
            self.fail('MIO SSH 연결 오류 · 로그인과 설치 상태를 확인하세요.')

    def receive_ssh(self):
        self.consume(bytes(self.process.readAllStandardOutput()))

    def receive_stdin(self,*args):
        try:
            data=os.read(0,32768)
            if not data:
                self.finish_remote()
            else:
                self.consume(data)
        except OSError:
            self.finish_remote()

    def consume(self,raw):
        try:
            for kind,data in self.conn.feed(raw):
                if self.closed:
                    break
                self.on_packet(kind,data)
                self.last_rx=monotonic()
        except Exception as exc:
            self.fail(str(exc))

    def on_packet(self,kind,data):
        if kind=='close' and self.mirror:
            return self.finish_remote()
        if kind=='fault':
            self.fail(str(data)[:180],notify=False)
            return
        if self.failed:
            return
        if kind=='ready' and not self.mirror:
            return self.prepare(data)
        check(self.connected, '준비 전 데이터 수신')
        if kind=='pulse':
            return
        if kind=='stop' and self.mode!='field':
            self.stop(notify=False)
            return
        if self.state['phase']=='STOPPED':
            return
        if self.mirror:
            if self.mode=='field':
                check(kind=='observation' and type(data) is dict and data.get('phase') in
                      ('WAIT','HOLD','RUN','DONE'), '실물 관찰 정보 오류')
                validate_observation(data)
                snap=data
            else:
                check(kind=='frame' and type(data) is int and data==self.pos<len(self.frames),
                      '모의 화면 순서 불일치')
                snap=self.frames[self.pos]
            self.display(snap)
            self.send('seen',[self.pos,digest(snap)])
            self.pos+=1
        else:
            check(kind=='seen' and self.pending is not None and type(data) is list and len(data)==2
                  and type(data[0]) is int and data==[self.pos,digest(self.pending)],
                  'MIO 표시 확인 불일치')
            self.commit()

    def start(self):
        if (self.mode!='field' and not self.mirror and self.connected and not self.started
                and not self.failed and not self.closed and self.state['phase']=='WAIT'):
            self.started=True
            self.state['ready']=False
            self.next_due=monotonic()

    def commit(self):
        current,self.pending=self.pending,None
        self.display(current)
        self.pos+=1
        self.waiting=None
        if self.mode!='field':
            if current['phase']=='DONE':
                print(f"SHOW_OK {self.trial} · {self.pos} frames · {current['completed']}개 · "
                      f"INDEX {current['indexes']} · SPIN {current['spins']}",flush=True)
                if self.smoke:
                    QTimer.singleShot(10,QApplication.instance().quit)
            else:
                long_event=current.get('event') in ('INDEX_DONE','SPIN_START','PANDA_PLACED')
                self.next_due=monotonic()+(0 if self.smoke else (.70 if long_event else .34)/self.speed)

    def tick(self):
        if self.closed or self.failed:
            return
        try:
            now=monotonic()
            if not self.connected:
                check(now-self.last_rx<45,'MIO 준비 시간이 초과됐습니다. 설치 상태를 확인하세요.')
                return
            if self.conn:
                check(now-self.last_rx<12,'상대 화면 응답이 중단됐습니다.')
                if now-self.last_tx>2:
                    self.send('pulse')
            if self.mirror or self.state['phase']=='STOPPED':
                return
            if self.pending is not None:
                check(now-self.waiting<8,'현재 단계의 MIO 표시 확인이 지연됩니다.')
                return
            if now<self.next_due:
                return
            if self.mode=='field':
                self.next_due=now+.4
                if self.operator and not self.operator.ready():
                    return
                self.pending=self.observer.poll()
                if self.pending is None:
                    return
                if self.operator:
                    check(self.observer.trial == self.operator.trial, '실물 운전 창과 표시 회차가 다릅니다.')
            elif self.started and self.pos<len(self.frames):
                self.pending=self.frames[self.pos]
            else:
                return
            if self.conn:
                self.waiting=now
                if self.mode=='field':
                    self.send('observation',self.pending)
                else:
                    self.send('frame',self.pos)
            else:
                self.commit()
        except Exception as exc:
            self.fail(str(exc))

    def stop(self,notify=True):
        if (self.failed or self.mode=='field' or self.state['phase']=='STOPPED'
                or (self.state['phase']=='DONE' and (notify or not self.mirror))):
            return
        self.pending=None
        self.next_due=float('inf')
        self.display(dict(phase='STOPPED', ready=False, step='모의 시연 중지',
                     detail='재시작하려면 창을 닫고 새 회차를 실행하세요.'))
        if notify and self.conn:
            try:
                self.send('stop')
            except Exception as exc:
                self.fail(str(exc))

    def fail(self,reason,notify=True):
        if self.closed or self.failed:
            return
        self.failed=True
        self.pending=None
        detail = ('표시 갱신 중단 · 실물 장비 상태는 현장 운전 창에서 확인하세요.'
                  if self.mode=='field' else '임의 재개 없이 현재 회차를 중단했습니다.')
        self.display(dict(phase='HOLD',ready=False,step='연동 보류',
                     detail=detail,message=reason[:220]))
        print('시연 보류 · '+reason,file=sys.stderr,flush=True)
        if self.conn and notify:
            try:
                self.send('fault',reason[:180])
            except (OSError,ValueError):
                pass
        if self.smoke or self.mirror:
            QTimer.singleShot(200,QApplication.instance().quit)

    def finish_remote(self):
        self.close()
        QApplication.instance().quit()

    def close(self):
        if self.closed:
            return
        self.closed=True
        self.clock.stop()
        if self.stdin:
            self.stdin.setEnabled(False)
        if self.process and self.process.state()!=QProcess.NotRunning:
            proc=self.process
            if proc.state()==QProcess.Running:
                try:
                    self.send('close')
                    proc.closeWriteChannel()
                except (OSError,ValueError):
                    pass
            if not proc.waitForFinished(2600):
                proc.terminate()
                if not proc.waitForFinished(1000):
                    proc.kill()
                    proc.waitForFinished(1000)


def run(mode,trial,**kwargs):
    app=QApplication.instance() or QApplication(['Palletizing'])
    screen=Session(mode,trial,**kwargs)
    app.aboutToQuit.connect(screen.close)
    screen.show()
    app.exec_()
    screen.close()
    status = screen.operator.wait() if screen.operator else 0
    return int(bool(status) or screen.failed or (screen.smoke and screen.state['phase']!='DONE'))
