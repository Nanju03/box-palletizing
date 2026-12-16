"""Read-only G2 strip chart. No driver, CAN, service calls or motion publishers."""
from collections import deque
from datetime import datetime, timezone, timedelta
import math
from pathlib import Path
import sys
import time

from PyQt5.QtCore import Qt, QTimer, QPointF, QRectF
from PyQt5.QtGui import QPainter, QPen, QColor, QFont, QPainterPath
from PyQt5.QtWidgets import (QApplication, QWidget, QLabel, QVBoxLayout, QHBoxLayout,
                             QComboBox, QPushButton)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import yaml
from object_identity import MODELS

CFG = yaml.safe_load(Path(__file__).with_name('field_setup.yaml').read_text())
ZERO = float(CFG['jaw_zero_gap_mm'])
KST = timezone(timedelta(hours=9))
ON, OFF, GAP = '#007d74', '#65778f', '#3162c6'
INK, MUTED, RULE = '#142b43', '#52687e', '#dfe7ed'


def scale(values, include_zero):
    data = values + ([0] if include_zero else [])
    low, high = min(data), max(data)
    span = max(high-low, .02 if include_zero else .1)
    power = 10**math.floor(math.log10(span/4))
    tick = next(t*power for t in (1, 2, 2.5, 5, 10) if t*power >= span/4)
    lo, hi = math.floor(low/tick), math.ceil(high/tick)
    if hi-lo < 2:
        lo, hi = lo-1, hi+1
    return [i*tick for i in range(lo,hi+1)]


class Chart(QWidget):
    def __init__(self):
        super().__init__()
        self.view = [], [], 0, 30
        self.setMinimumSize(685, 380)

    def paintEvent(self, event):
        rows, marks, end, span = self.view
        paint = QPainter(self)
        paint.setRenderHint(QPainter.Antialiasing)
        paint.setFont(QFont('Noto Sans CJK KR', 10))
        left, right = 86, self.width()-32
        split = round(self.height()*.58)
        x = lambda t: left+(right-left)*(1+(t-end)/span)
        for col, title, top, bottom in [(1,'부하   /   SDK effort',38,split-17),
                                        (2,'계산한 팁 간격   /   mm',split+32,self.height()-43)]:
            paint.setPen(QColor(INK))
            paint.drawText(9,top-16,title)
            if not rows:
                paint.drawText(QRectF(left,top,right-left,bottom-top), Qt.AlignCenter,'새 G2 피드백 대기')
                continue
            vals = [r[col] for r in rows]
            paint.setPen(QColor(MUTED))
            paint.drawText(QRectF(left,top-38,right-left,30),Qt.AlignRight | Qt.AlignVCenter,
                           f'최소 {min(vals):.4f}     최대 {max(vals):.4f}' if col==1 else
                           f'최소 {min(vals):.2f}     최대 {max(vals):.2f}')
            ticks = scale(vals, col==1)
            y = lambda v: bottom-(bottom-top)*(v-ticks[0])/(ticks[-1]-ticks[0])
            for tick in ticks:
                paint.setPen(QPen(QColor('#92a7b9' if tick==0 else RULE),1))
                paint.drawLine(QPointF(left,y(tick)),QPointF(right,y(tick)))
                paint.setPen(QColor(MUTED))
                paint.drawText(QRectF(0,y(tick)-12,left-12,24),Qt.AlignRight|Qt.AlignVCenter,f'{tick:.5g}')
            for i in range(7):
                p=x(end-span*i/6)
                paint.setPen(QColor(RULE))
                paint.drawLine(QPointF(p,top),QPointF(p,bottom))
                if col==2:
                    paint.setPen(QColor(MUTED))
                    paint.drawText(QRectF(p-30,bottom+4,60,25),Qt.AlignCenter,
                                   '0 초' if not i else f'−{span*i/6:g} 초')
            for t, label in marks:
                paint.setPen(QPen(QColor('#aa551f'),1.5,Qt.DashLine))
                paint.drawLine(QPointF(x(t),top),QPointF(x(t),bottom))
                if col==1:
                    paint.drawText(int(min(x(t)+4,right-98)),top+18,label)
            prev=None
            line=QPainterPath()
            for t,load,gap,active in rows:
                color = (ON if col==1 else GAP) if active else OFF
                point = QPointF(x(t),y(load if col==1 else gap))
                if prev is None or active!=prev[1] or t-prev[0]>(.1 if active else .35):
                    if prev is not None:
                        paint.drawPath(line)
                    paint.setPen(QPen(QColor(color),2.0))
                    line=QPainterPath(point)
                    paint.drawEllipse(point,1.5,1.5)
                else:
                    line.lineTo(point)
                prev=t,active
            paint.drawPath(line)
            paint.setBrush(QColor(color))
            paint.drawEllipse(point,3.4,3.4)
            paint.setBrush(Qt.NoBrush)
        paint.end()


class Plot(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node=node
        self.rows=deque(maxlen=15000)
        self.marks=deque(maxlen=200)
        self.enabled=self.frozen=None
        self.enabled_at=0
        node.create_subscription(Bool,'/airbot/gripper/enabled',self.motor,10)
        node.create_subscription(JointState,'/airbot/gripper/joint_states',self.state,qos_profile_sensor_data)
        node.create_subscription(JointState,'/airbot/gripper/command_sent',self.command,10)
        self.setWindowTitle('G2 | 실시간 부하 그래프')
        self.resize(1110,675)
        screen=QApplication.primaryScreen().availableGeometry()
        self.move(screen.left()+max(0,(screen.width()-self.width())//2),
                  screen.top()+max(0,(screen.height()-self.height())//2))
        self.setStyleSheet('QWidget {background:#f9fbfd;color:#142b43;font:15px "Noto Sans CJK KR";}'
                           'QPushButton,QComboBox {background:white;border:1px solid #c6d3df;border-radius:5px;padding:6px 12px;}')
        layout=QVBoxLayout(self)
        layout.setContentsMargins(22,16,22,14)
        bar=QHBoxLayout()
        name=QLabel('G2   /   실시간 부하')
        name.setStyleSheet('font-size:21px;font-weight:bold')
        self.status=QLabel()
        self.span=QComboBox()
        for n in (10,30,60,120):
            self.span.addItem(f'최근 {n}초',n)
        self.span.setCurrentIndex(1)
        self.pause=QPushButton('그래프 일시정지')
        self.pause.clicked.connect(self.freeze)
        bar.addWidget(name)
        bar.addSpacing(18)
        bar.addWidget(self.status)
        bar.addStretch()
        bar.addWidget(self.span)
        bar.addWidget(self.pause)
        layout.addLayout(bar)
        self.values=QLabel('측정 대기')
        self.values.setStyleSheet('font-size:18px;font-weight:bold;padding:8px 0;')
        layout.addWidget(self.values)
        self.chart=Chart()
        layout.addWidget(self.chart,1)
        legend=QLabel('<font color="#65778f">●  모터 OFF</font>&nbsp;&nbsp;&nbsp; <font color="#007d74">●  부하 ON</font>&nbsp;&nbsp;&nbsp;'
                      '      <font color="#3162c6">●  팁 간격 ON</font>&nbsp;&nbsp;&nbsp;'
                      '      <font color="#aa551f">┆  최종 명령 전송</font>      ·      읽기 전용   /   부하는 파지력(N)으로 환산하지 않음')
        layout.addWidget(legend)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def motor(self,msg):
        self.enabled,self.enabled_at=msg.data,time.monotonic()

    def state(self,msg):
        t=Time.from_msg(msg.header.stamp).nanoseconds/1e9
        if (self.enabled is None or time.monotonic()-self.enabled_at>.25
                or list(msg.name)!=['g2_joint'] or len(msg.effort)!=1 or len(msg.position)!=1
                or not math.isfinite(msg.effort[0]) or not 0<=msg.position[0]<=.072
                or (self.rows and t<=self.rows[-1][0])):
            return
        self.rows.append((t,msg.effort[0],ZERO+1000*msg.position[0],self.enabled))

    def command(self,msg):
        if list(msg.name)==['g2_joint'] and len(msg.position)==1 and 0<=msg.position[0]<=.072:
            target=ZERO+1000*msg.position[0]
            label='목표'
            diameter = MODELS['C']['C2'][0]
            if round(target, 6) == round(diameter-CFG['close_inset_mm'], 6):
                label = '닫기'
            elif round(target, 6) == round(diameter+CFG['open_margin_mm'], 6):
                label = '열기'
            self.marks.append((Time.from_msg(msg.header.stamp).nanoseconds/1e9, f'{label} {target:.1f} mm'))

    def freeze(self):
        self.frozen=time.time() if self.frozen is None else None
        self.pause.setText('실시간 복귀' if self.frozen else '그래프 일시정지')

    def refresh(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(18):
            rclpy.spin_once(self.node,timeout_sec=0.)
        now=time.time()
        end=self.frozen or now
        span=self.span.currentData()
        rows=[r for r in self.rows if end-span<=r[0]<=end]
        marks=[m for m in self.marks if end-span<=m[0]<=end]
        self.chart.view=rows,marks,end,span
        self.chart.update()
        fresh=(rows and time.monotonic()-self.enabled_at<=.25 and now-rows[-1][0]<=(.1 if self.enabled else .35))
        self.status.setText('화면 고정' if self.frozen else
                            ('모터 ON' if self.enabled else '모터 OFF') if fresh else '새 피드백 대기')
        self.status.setStyleSheet('font-weight:bold;color:'+ (ON if self.enabled and fresh else MUTED))
        if rows and (fresh or self.frozen):
            t,v,gap,_=rows[-1]
            self.values.setText(f'부하   {v:+.5f}        팁 간격   {gap:.2f} mm        '
                                f'G2 개도   {gap-ZERO:.2f} mm        {datetime.fromtimestamp(t,KST):%H:%M:%S} KST')
        else:
            self.values.setText('측정값 없음  ·  G2 연결을 확인하세요.')


if __name__=='__main__':
    rclpy.init(args=[])
    node=rclpy.create_node('g2_effort_plot')
    app=QApplication([sys.argv[0]])
    plot=Plot(node)
    # On a graph-only restart, optionally retain the operator's desktop position.
    import os
    if os.environ.get('G2_PLOT_POSITION'):
        plot.move(*map(int, os.environ['G2_PLOT_POSITION'].split(',')))
    plot.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
