"""Display the D435 stream for robot-free board detection or sample capture."""

import argparse
import ast
from pathlib import Path
import re
import signal
import sys
import time

from PyQt5.QtCore import QPointF, QProcess, QTimer, Qt
from PyQt5.QtGui import QColor, QImage, QKeySequence, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import QApplication, QLabel, QShortcut, QSizePolicy, QVBoxLayout, QWidget
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


IMAGE_TOPIC = "/nero_supply/d435/color/image_raw"
CAPTURE_COMMAND = Path(__file__).with_name("run_moveit_calibration.sh")
DETECTION_WAITING = "D435 영상 수신 대기 중 · 카메라 터미널을 확인해 주세요."
DETECTION_INTERVAL_SECONDS = 0.10
FRAME_TIMEOUT_SECONDS = 2.0
IMAGE_FORMATS = {
    "rgb8": (QImage.Format_RGB888, 3),
    "bgr8": (QImage.Format_BGR888, 3),
    "mono8": (QImage.Format_Grayscale8, 1),
}


def overlay_charuco(frame):
    import numpy as np
    from nero_g2_calibration.charuco import MIN_CHARUCO_CORNERS, charuco_corners

    # Test the 8×6-square printed board using only the RGB frame.
    gray = frame.convertToFormat(QImage.Format_Grayscale8)
    pixels = np.frombuffer(gray.constBits().asstring(gray.sizeInBytes()), dtype=np.uint8)
    pixels = pixels.reshape(gray.height(), gray.bytesPerLine())[:, :gray.width()]
    try:
        _, corners = charuco_corners(pixels, 7, 5, 0.025)
    except ValueError:
        return frame, (
            f"인식 기준 미달 · 보드를 선명하게 전체가 보이도록 들어 주세요. "
            f"(교차점 최소 {MIN_CHARUCO_CORNERS}개, 가로·세로 각 3줄 이상)"
        )

    marked = frame.convertToFormat(QImage.Format_RGB32)
    painter = QPainter(marked)
    painter.setPen(QPen(QColor("#53f085"), 2))
    for x, y in corners.reshape(-1, 2):
        painter.drawEllipse(QPointF(float(x), float(y)), 3, 3)
    painter.end()
    return marked, f"인식 성공 · 교차점 {len(corners)}/35개"


class CaptureViewer(QWidget):
    def __init__(self, detect_board=False):
        super().__init__()
        self.detect_board = detect_board
        self.setWindowTitle("D435 · ChArUco 인식 시험" if detect_board else "D435 캘리브레이션")
        self.resize(960, 760)
        self.last_frame_at = None
        self.frame = None

        self.image_label = QLabel("D435 영상 수신 대기 중")
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.image_label.setStyleSheet("background: #151719; color: white;")
        self.status = QLabel(
            DETECTION_WAITING if detect_board else "영상이 표시되면 이 창에서 스페이스바를 눌러 저장"
        )
        self.status.setTextFormat(Qt.PlainText)
        self.status.setWordWrap(True)
        layout = QVBoxLayout(self)
        layout.addWidget(self.image_label, 1)
        layout.addWidget(self.status)

        self.capture_process = None
        if detect_board:
            return

        self.capture_process = QProcess(self)
        self.capture_process.setProcessChannelMode(QProcess.MergedChannels)
        self.capture_process.finished.connect(self.capture_finished)
        self.capture_process.errorOccurred.connect(self.capture_error)
        self.shortcut = QShortcut(QKeySequence(Qt.Key_Space), self)
        self.shortcut.setAutoRepeat(False)
        self.shortcut.activated.connect(self.capture)

    def receive_image(self, message):
        now = time.monotonic()
        if (
            self.detect_board and self.last_frame_at is not None
            and now - self.last_frame_at < DETECTION_INTERVAL_SECONDS
        ):
            return
        if message.encoding not in IMAGE_FORMATS:
            self.status.setText(f"지원하지 않는 영상 형식 · {message.encoding}")
            return
        image_format, bytes_per_pixel = IMAGE_FORMATS[message.encoding]
        if (
            message.width == 0 or message.height == 0
            or message.step < message.width * bytes_per_pixel
            or len(message.data) < message.step * message.height
        ):
            self.status.setText("D435 영상 크기 또는 데이터 길이를 확인해 주세요.")
            return

        frame = QImage(bytes(message.data), message.width, message.height, message.step, image_format).copy()
        first_frame = self.last_frame_at is None
        if first_frame:
            print(f"D435 RGB ready: {message.width}x{message.height}", flush=True)
        if self.detect_board:
            self.frame, status = overlay_charuco(frame)
            if self.status.text() != status:
                self.status.setText(status)
        else:
            if first_frame:
                self.status.setText("스페이스바 · 정지한 자세에서 보정용 샘플 1장 저장")
            self.frame = frame
        self.last_frame_at = now
        self.show_frame()

    def expire_detection_frame(self):
        if (
            self.detect_board and self.last_frame_at is not None
            and time.monotonic() - self.last_frame_at > FRAME_TIMEOUT_SECONDS
        ):
            self.last_frame_at = None
            self.frame = None
            self.image_label.setText("D435 영상 수신 대기 중")
            self.status.setText(DETECTION_WAITING)

    def show_frame(self):
        if self.frame is not None:
            pixmap = QPixmap.fromImage(self.frame)
            self.image_label.setPixmap(
                pixmap.scaled(self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.show_frame()

    def capture(self):
        if self.capture_process.state() != QProcess.NotRunning:
            return
        if self.last_frame_at is None or time.monotonic() - self.last_frame_at > FRAME_TIMEOUT_SECONDS:
            self.status.setText("최근 D435 영상이 없습니다. 영상 수신을 확인해 주세요.")
            return
        self.status.setText("저장 요청 중…")
        self.capture_process.start(str(CAPTURE_COMMAND), ["capture"])

    def capture_error(self, error):
        if error == QProcess.FailedToStart:
            self.status.setText(f"캡처 실행 실패 · {self.capture_process.errorString()}")

    def capture_finished(self, exit_code, _exit_status):
        output = bytes(self.capture_process.readAllStandardOutput()).decode("utf-8", errors="replace")
        # Use the same Humble Trigger command as terminal capture.
        response = re.search(r"Trigger_Response\(success=(True|False), message=(.*)\)", output)
        if response:
            success, encoded_message = response.groups()
            try:
                message = ast.literal_eval(encoded_message)
            except (SyntaxError, ValueError):
                message = encoded_message
            status = f"{'저장 완료' if success == 'True' else '저장 실패'} · {message}"
        elif exit_code == 124:
            status = "저장 실패 · 수집기 응답 시간이 초과됐습니다."
        else:
            error = next((line for line in reversed(output.splitlines()) if line.strip()), "")
            status = f"저장 실패 · {error or '수집기 응답을 확인해 주세요.'}"
        self.status.setText(status)
        print(status, flush=True)

    def stop_capture(self):
        if self.capture_process is not None and self.capture_process.state() != QProcess.NotRunning:
            self.capture_process.terminate()
            if not self.capture_process.waitForFinished(600):
                self.capture_process.kill()
                self.capture_process.waitForFinished(600)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detect-board", action="store_true", help="show live ChArUco recognition")
    args, qt_args = parser.parse_known_args()
    if args.detect_board:
        import cv2
        if not hasattr(getattr(cv2, "aruco", None), "CharucoBoard_create"):
            parser.exit(1, "D435 인식 시험에는 OpenCV ArUco(ChArUco)가 필요합니다.\n")
        cv2.setNumThreads(2)
    app = QApplication([sys.argv[0], *qt_args])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node_name = "nero_charuco_detection_viewer" if args.detect_board else "nero_calibration_camera_viewer"
    node = rclpy.create_node(node_name)
    window = CaptureViewer(detect_board=args.detect_board)
    node.create_subscription(Image, IMAGE_TOPIC, window.receive_image, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def poll_ros():
        executor.spin_once(timeout_sec=0.0)
        window.expire_detection_frame()

    timer = QTimer()
    timer.timeout.connect(poll_ros)
    timer.start(20)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    window.show()
    try:
        return app.exec_()
    finally:
        timer.stop()
        window.stop_capture()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
