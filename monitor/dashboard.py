"""Windows desktop instrument panel. Requires Python 3 and PyQt5 on the host."""
import json
import os
import sys
import time
from collections import deque
from pathlib import Path

if sys.platform == "win32":
    # 从桌面启动 Anaconda 时，资源管理器的环境可能不含 Qt 的运行库。
    library = Path(sys.prefix) / "Library"
    if (library / "plugins/platforms/qwindows.dll").exists():
        qt_dlls = os.add_dll_directory(str(library / "bin"))
        os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(library / "plugins/platforms")

from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QIcon, QPainter, QPixmap
from PyQt5.QtNetwork import QLocalServer, QLocalSocket
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QHBoxLayout, QLabel, QMainWindow, QPushButton,
    QSizePolicy, QVBoxLayout, QWidget,
)

from attitude import Attitude
from plots import (
    ANGLE_COLORS, BLUE, CENTER, FAINT, GOLD, LILAC, RIGHT, ROSE,
    SOFT, TEAL, TEXT, board, box, chart, dot, label, line, scale_for,
)

HERE = Path(__file__).resolve().parent
BACKGROUND = "#0a1321"


def logo():
    pixmap = QPixmap(96, 96)
    pixmap.fill(Qt.transparent)
    p = QPainter(pixmap)
    p.setRenderHint(QPainter.Antialiasing)
    box(p, QRectF(2, 2, 92, 92), "#113e43", "#30736f", 24)
    points = [(15, 51), (31, 51), (41, 25), (55, 72), (65, 45), (81, 45)]
    for a, b in zip(points, points[1:]):
        line(p, a, b, TEAL, 6)
    p.end()
    return pixmap


class Panel(QWidget):
    def __init__(self):
        super().__init__()
        self.setMouseTracking(True)
        self.setMinimumSize(950, 505)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.duration = 10
        self.frames = deque(maxlen=3600)
        self.frozen = None
        self.mouse = None
        self.status = "等待传感器"
        self.visible_angles = [True, True, True]
        self.legend = []

    def mouseMoveEvent(self, event):
        self.mouse = QPointF(event.pos())
        hover = any(rect.contains(self.mouse) for rect in self.legend)
        self.setCursor(Qt.PointingHandCursor if hover else Qt.ArrowCursor)
        self.update()

    def mousePressEvent(self, event):
        for i, rect in enumerate(self.legend):
            if rect.contains(QPointF(event.pos())):
                if sum(self.visible_angles) > 1 or not self.visible_angles[i]:
                    self.visible_angles[i] = not self.visible_angles[i]
                    self.update()

    def leaveEvent(self, event):
        self.mouse = None
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(BACKGROUND))
        width, height = self.width()-2, self.height()-2
        gap = 14
        top = round((height-gap) * 0.55)
        bottom = height - top - gap
        col = (width-2*gap) / 3
        samples = self.frames if self.frozen is None else self.frozen[0]
        status = self.status if self.frozen is None else self.frozen[1]
        last = samples[-1] if samples else (0,) + (None,) * 10 + ("off", None)
        end = last[0]
        frames = [frame for frame in samples if frame[0] >= end-self.duration]
        orientation = last[1:4] if last[1] is not None else None

        box(p, QRectF(1, 1, col, top))
        label(p, 22, 13, 138, 28, "空间姿态", 17, TEXT, bold=True)
        label(p, col-140, 13, 121, 28, "MPU6050", 14, SOFT, RIGHT, mono=True)
        if orientation is not None:
            board(p, QRectF(9, 46, col-16, top-88), orientation)
        else:
            label(p, 2, 46, col, top-88, status, 16, SOFT, CENTER)
        label(p, 19, top-38, col-36, 28, status if orientation else "校准时保持传感器静止",
              13, TEAL if orientation else SOFT, CENTER)

        ox, span = col + gap + 1, 2*col + gap
        box(p, QRectF(ox, 1, span, top))
        label(p, ox+20, 13, 175, 28, "姿态角变化", 17, TEXT, bold=True)
        label(p, ox+span-226, 13, 205, 28, "偏航为相对角度，随时间漂移", 12, FAINT, RIGHT)
        self.legend.clear()
        series = []
        for i, (name, color) in enumerate(zip(("偏航", "俯仰", "滚转"), ANGLE_COLORS)):
            value = last[i+1]
            start = ox+20 + i*(span-30)/3
            self.legend.append(QRectF(start-5, 44, (span-40)/3, 44))
            if self.visible_angles[i]:
                series.append((i+1, color))
            else:
                color = FAINT
            dot(p, start+4, 66, color, 4)
            label(p, start+16, 46, 48, 38, name, 14, color, bold=True)
            label(p, start+56, 44, (span-40)/3-54, 42,
                  f"{value:+.1f}°" if value is not None else "—", 24, color, bold=True, mono=True)
        values = [f[i] for f in frames for i, _ in series if f[i] is not None]
        limits = scale_for(values, 10, True)
        chart(p, QRectF(ox+60, 104, span-89, top-144), frames, series, self.duration,
              end, limits, self.mouse)

        by = top + gap + 1
        col = (width-3*gap) / 4
        for i, (title, color, channel, source) in enumerate((
            ("旋转编码器", LILAC, 4, "G5 / G6"),
            ("超声波测距", TEAL, 10, "G23 / G24"),
            ("雨滴传感器", BLUE, 5, "AIN0"),
            ("环境亮度", GOLD, 6, "AIN1"),
        )):
            bx = 1 + i*(col+gap)
            if channel == 4 and last[12] and last[12][1]:
                source = f"异常跳变 {last[12][1]}"
            box(p, QRectF(bx, by, col, bottom))
            label(p, bx+19, by+12, 146, 25, title, 16, TEXT, bold=True)
            warning = channel == 4 and last[12] and last[12][1] > 0
            label(p, bx+col-122, by+12, 103, 25, source, 13, ROSE if warning else FAINT,
                  RIGHT, mono=not warning)
            value = last[channel]
            big = "—" if value is None else str(value)
            hint = "引脚不可用" if i == 0 else "模块无应答"
            if not samples:
                hint = "等待采集"
            if channel == 4:
                if value is not None:
                    hint = f"累计 {last[7]} 脉冲  ·  {last[7]*0.01:.2f} m"
                limits = scale_for([f[4] for f in frames if f[4] is not None], 4, False)
                units = "脉冲"
            elif channel == 10:
                units = "cm"
                if value is None:
                    hint = {"off": "测距已关闭", "busy": "测距引脚不可用",
                            "on": "未收到回波"}[last[11]] if samples else "等待采集"
                else:
                    big = f"{value:.1f}"
                    hint = ("距离 < 10 cm" if value < 10 else "距离 10–20 cm" if value < 20
                            else "距离 20–40 cm" if value < 40 else "距离 40–80 cm" if value < 80
                            else "距离 ≥ 80 cm")
                peak = max((f[10] for f in frames if f[10] is not None), default=0)
                limits = (0, max(40, 20 * (int(peak / 20) + 1)))
            else:
                units = "/ 255"
                limits = (0, 255)
                if value is not None and channel == 5:
                    hint = {True: "湿润 · 检测到雨滴", False: "干燥", None: "滞回区 · 待判定"}[last[8]]
                if value is not None and channel == 6:
                    hint = f"原始 {last[9]}  ·  亮度 {value/255:.0%}"
            label(p, bx+19, by+35, col-35, 39, big, 28, color, bold=True, mono=True)
            num_width = max(1, len(big)) * 15.7
            label(p, bx+25+num_width, by+45, 60, 26, units, 12, SOFT)
            label(p, bx+20, by+70, col-36, 22, hint, 12, SOFT)
            chart(p, QRectF(bx+47, by+107, col-71, bottom-144), frames, [(channel, color)],
                  self.duration, end, limits, self.mouse, integer=True, distance=channel == 10)
        p.end()


class Monitor(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("车辆传感器 · 实时仪表")
        icon = logo()
        self.setWindowIcon(QIcon(icon))
        self.setStyleSheet("""
            QWidget { background: #0a1321; color: #edf4fc; font: 13px 'Microsoft YaHei UI'; }
            QPushButton { background: #142337; border: 1px solid #30435b;
                          border-radius: 7px; padding: 7px 13px; color: #c4d3e5; }
            QPushButton:hover { background: #21364c; color: white; }
            QPushButton:checked { background: #153b40; border-color: #307670; color: #61efcf; }
            QPushButton:disabled { color: #61748d; }
        """)
        center = QWidget()
        self.setCentralWidget(center)
        shell = QVBoxLayout(center)
        shell.setContentsMargins(22, 14, 22, 10)
        shell.setSpacing(11)
        head = QHBoxLayout()
        head.setSpacing(9)
        mark = QLabel()
        mark.setPixmap(icon.scaled(72, 72, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        mark.setFixedSize(36, 36)
        mark.setScaledContents(True)
        head.addWidget(mark)
        title = QLabel("车辆传感器")
        title.setStyleSheet("font: bold 21px 'Microsoft YaHei UI';")
        head.addWidget(title)
        self.connection = QLabel()
        head.addWidget(self.connection)
        head.addStretch()
        self.windows = QButtonGroup(self)
        for seconds in (10, 30, 60):
            button = self.button(head, f"{seconds} s")
            button.setCheckable(True)
            button.setChecked(seconds == 10)
            self.windows.addButton(button, seconds)
        self.windows.idClicked.connect(self.set_duration)
        head.addSpacing(7)
        self.sonar = self.button(head, "开启测距")
        self.sonar.setCheckable(True)
        self.sonar.setChecked("--sonar" in sys.argv)
        self.sonar.setToolTip("G23 触发，G24 回波。请先确认 Echo 电平不超过 3.3 V。")
        self.sonar.toggled.connect(self.set_sonar)
        self.set_sonar(self.sonar.isChecked())
        self.reset = self.button(head, "偏航归零")
        self.reset.clicked.connect(self.reset_heading)
        self.recalibrate = self.button(head, "静止校准")
        self.recalibrate.clicked.connect(self.calibrate)
        self.pause = self.button(head, "暂停曲线")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(self.toggle_pause)
        shell.addLayout(head)
        self.panel = Panel()
        shell.addWidget(self.panel, 1)
        footer = QHBoxLayout()
        self.message = QLabel()
        self.message.setStyleSheet("color: #a6b7cd; font-size: 12px;")
        footer.addWidget(self.message, 1)
        self.rate = QLabel()
        self.rate.setStyleSheet("color: #9fb4cb; font: 13px Consolas;")
        footer.addWidget(self.rate)
        shell.addLayout(footer)
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1380, screen.width()-40), min(850, screen.height()-72))

        self.attitude = Attitude()
        self.wet = None
        self.last_seen = None
        self.connected_at = 0
        self.error = ""
        self.buffer = bytearray()
        self.closing = False
        self.stream = QProcess(self)
        self.stream.started.connect(self.send_reader)
        self.stream.readyReadStandardOutput.connect(self.receive)
        self.stream.readyReadStandardError.connect(self.stderr)
        self.stream.finished.connect(self.ended)
        self.stream.errorOccurred.connect(self.process_error)
        self.retry = QTimer(self)
        self.retry.setSingleShot(True)
        self.retry.timeout.connect(self.connect_pi)
        self.clock = QTimer(self)
        self.clock.timeout.connect(self.refresh)
        self.clock.start(50)
        self.connect_pi()

    @staticmethod
    def button(layout, text):
        button = QPushButton(text)
        button.setCursor(Qt.PointingHandCursor)
        layout.addWidget(button)
        return button

    def set_duration(self, seconds):
        self.panel.duration = seconds
        self.panel.update()

    def set_sonar(self, enabled):
        self.sonar.setText("关闭测距" if enabled else "开启测距")
        if getattr(self, "last_seen", None) is not None and self.stream.state() == QProcess.Running:
            self.stream.write(b"1" if enabled else b"0")

    def toggle_pause(self, paused):
        self.panel.frozen = (list(self.panel.frames), self.panel.status) if paused else None
        self.pause.setText("继续曲线" if paused else "暂停曲线")
        self.panel.update()

    def clear_angles(self):
        for i, frame in enumerate(self.panel.frames):
            self.panel.frames[i] = (frame[0], None, None, None, *frame[4:])

    def reset_heading(self):
        self.attitude.zero_yaw()
        self.clear_angles()

    def calibrate(self):
        self.attitude = Attitude()
        self.clear_angles()

    def connect_pi(self):
        self.buffer.clear()
        self.connected_at = time.monotonic()
        self.last_seen = None
        self.attitude = Attitude()
        self.wet = None
        self.reader = (HERE / "collect_pi.py").read_bytes()
        self.stream.start("ssh.exe", [
            "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
            "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2",
            "rpi5b", f"python3 -u -c 'import sys; CONTROL=True; exec(sys.stdin.buffer.read({len(self.reader)}))'",
        ])
        self.refresh()

    def send_reader(self):
        self.stream.write(self.reader)

    def receive(self):
        self.buffer.extend(self.stream.readAllStandardOutput().data())
        while b"\n" in self.buffer:
            raw, _, self.buffer = self.buffer.partition(b"\n")
            try:
                stamp, imu, encoder, analog, distance, sonar_status, stats = json.loads(raw)
            except (TypeError, ValueError):
                continue
            if self.last_seen is None:
                self.panel.frames.clear()
                self.stream.write(b"1" if self.sonar.isChecked() else b"0")
            self.last_seen = time.monotonic()
            self.error = ""
            if imu is None:
                self.attitude = Attitude()
                self.attitude.status = "MPU6050 无应答"
                orientation = None
            else:
                orientation = self.attitude.update(stamp, imu)
            self.panel.status = self.attitude.status
            position, total = encoder or (None, None)
            rain, raw_light = analog or (None, None)
            # AIN1 遮光时原始值升高，曲线和百分比统一按亮度递增显示。
            brightness = None if raw_light is None else 255 - raw_light
            if rain is None:
                self.wet = None
            elif rain >= 120:
                self.wet = True
            elif rain <= 90:
                self.wet = False
            angles = orientation or (None, None, None)
            self.panel.frames.append((stamp, *angles, position, rain, brightness, total, self.wet,
                                      raw_light, distance, sonar_status, stats))

    def stderr(self):
        lines = self.stream.readAllStandardError().data().decode("utf-8", "replace").strip().splitlines()
        if lines:
            self.error = lines[-1][:160]

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.error = "找不到 Windows SSH 客户端"
            self.ended()

    def ended(self):
        self.last_seen = None
        if not self.closing:
            self.retry.start(3000)
            self.refresh()

    def refresh(self):
        now = time.monotonic()
        running = self.stream.state() != QProcess.NotRunning
        age = now - (self.last_seen or self.connected_at)
        live = self.last_seen is not None and age < 2
        if running and age > (6 if self.last_seen else 14):
            self.stream.kill()
        paused = self.panel.frozen is not None
        if live:
            text, tint = ("画面已暂停", GOLD) if paused else ("实时连接", TEAL)
        else:
            text, tint = ("连接中", GOLD) if running and self.last_seen is None else ("等待重连", ROSE)
        self.connection.setText(f"  ●  {text}   /   rpi5b")
        self.connection.setStyleSheet(f"color: {tint}; font-size: 13px;")
        frames = self.panel.frames
        self.reset.setEnabled(live and not paused and self.attitude.bias is not None)
        self.recalibrate.setEnabled(live and not paused)
        self.pause.setEnabled(live or paused)
        if not live:
            message = self.error or "正在通过 SSH 连接树莓派"
            if frames:
                message = "保留上次数据  ·  " + message
        elif paused:
            message = "曲线已冻结，后台继续采集。点击「继续曲线」返回实时画面。"
        else:
            missing = []
            if frames[-1][4] is None:
                missing.append("编码器引脚不可用，请检查是否正运行 vehicle --hardware")
            if frames[-1][5] is None:
                missing.append("PCF8591 无应答")
            if self.panel.status == "MPU6050 无应答":
                missing.append(self.panel.status)
            message = "   ·   ".join(missing) or "点击角度名称切换曲线   ·   悬停查看采样值   ·   横轴为相对时间"
        self.message.setToolTip(message)
        self.message.setText(self.message.fontMetrics().elidedText(message, Qt.ElideRight, max(450, self.width()-290)))
        if live and len(frames) >= 2:
            count = min(100, len(frames)-1)
            hz = count / max(0.001, frames[-1][0] - frames[-1-count][0])
            stats, earlier = frames[-1][12], frames[-1-count][12]
            rate = ""
            if stats and earlier and stats[0] >= earlier[0] and count >= 20:
                rate = f"编码器 {(stats[0]-earlier[0])*hz/count/1000:.1f} kHz   "
            self.rate.setText(f"{rate}{hz:.1f} Hz    {time.strftime('%H:%M:%S')}")
        else:
            self.rate.setText("— Hz")
        if not paused and (live or age < 2.2):
            self.panel.update()

    def closeEvent(self, event):
        self.closing = True
        self.clock.stop()
        self.retry.stop()
        if self.stream.state() != QProcess.NotRunning:
            self.stream.kill()
            self.stream.waitForFinished(1200)
        event.accept()

    def show_existing(self):
        connection = self.server.nextPendingConnection()
        if connection:
            connection.disconnectFromServer()
            connection.deleteLater()
        if self.isMinimized():
            self.showNormal()
        self.raise_()
        self.activateWindow()


if __name__ == "__main__":
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setHighDpiScaleFactorRoundingPolicy(Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QApplication(sys.argv)
    # 同一台电脑上重复启动时，唤回原窗口，避免争用编码器。
    server_name = "vehicle-monitor-rpi5b-" + os.environ.get("USERNAME", "user")
    existing = QLocalSocket()
    existing.connectToServer(server_name)
    if existing.waitForConnected(300):
        existing.disconnectFromServer()
        sys.exit(0)
    window = Monitor()
    window.server = QLocalServer(window)
    window.server.newConnection.connect(window.show_existing)
    window.server.listen(server_name)
    window.show()
    sys.exit(app.exec_())
