"""Qt drawing routines for the live instrument panel."""
from math import ceil, cos, floor, log10, radians, sin

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QLinearGradient, QPen, QPolygonF

TEXT = "#edf4fc"
SOFT = "#a6b7cd"
FAINT = "#8296b0"
GRID = "#26364b"
PANEL = "#111e30"
EDGE = "#273a51"
TEAL = "#4ce0c2"
BLUE = "#64acff"
GOLD = "#ffbd65"
LILAC = "#b49afa"
ROSE = "#ff8994"
ANGLE_COLORS = (TEAL, BLUE, GOLD)
LEFT = Qt.AlignLeft | Qt.AlignVCenter
CENTER = Qt.AlignCenter
RIGHT = Qt.AlignRight | Qt.AlignVCenter


def label(p, x, y, width, height, text, size=13, color=TEXT, align=LEFT, bold=False, mono=False):
    font = QFont("Consolas" if mono else "Microsoft YaHei UI")
    font.setPixelSize(size)
    font.setWeight(QFont.DemiBold if bold else QFont.Normal)
    p.setFont(font)
    p.setPen(QColor(color))
    p.drawText(QRectF(x, y, width, height), align | Qt.TextSingleLine, text)


def line(p, a, b, color, weight=1):
    p.setPen(QPen(QColor(color), weight))
    p.drawLine(QPointF(*a), QPointF(*b))


def box(p, rect, fill=PANEL, edge=EDGE, radius=13):
    p.setPen(QPen(QColor(edge), 1) if edge else Qt.NoPen)
    p.setBrush(QColor(fill))
    p.drawRoundedRect(rect, radius, radius)


def dot(p, x, y, color, radius=3):
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(color))
    p.drawEllipse(QPointF(x, y), radius, radius)


def scale_for(values, minimum, symmetric):
    low, high = min(values, default=0), max(values, default=0)
    origin = 0 if symmetric else (high + low) / 2
    span = max(minimum, high - origin, origin - low)
    unit = 10 ** floor(log10(span / 2))
    step = next(v * unit for v in (1, 2, 2.5, 5, 10) if v * unit >= span / 2)
    if not symmetric:
        step = max(1, ceil(step))
        origin = round(origin)
    return origin - 2 * step, origin + 2 * step


def chart(p, rect, frames, series, duration, end, limits, mouse, integer=False, distance=False):
    """Frames contain Pi monotonic time followed by independent nullable channels."""
    x, y, width, height = rect.x(), rect.y(), rect.width(), rect.height()
    low, high = limits
    start = end - duration
    for i in range(5):
        ypos = y + i * height / 4
        value = high - (high - low) * i / 4
        tick = f"{value:.0f}" if integer else f"{value:g}"
        label(p, x - 57, ypos - 10, 47, 20, tick, 12, FAINT, RIGHT, mono=True)
        line(p, (x, ypos), (x + width, ypos), "#40546c" if value == 0 else GRID)
    divisions = 2 if width < 215 else 5
    for i in range(divisions + 1):
        xpos = x + width * i / divisions
        line(p, (xpos, y), (xpos, y + height), GRID)
        tick = f"{(i - divisions) * duration // divisions} s"
        label(p, xpos - 24, y + height + 6, 48, 19, tick, 12, FAINT, CENTER, mono=True)

    p.save()
    p.setClipRect(rect.adjusted(-3, -3, 4, 3))
    present = False
    for channel, color in series:
        segments = []
        points = []
        previous = None
        for frame in frames:
            stamp, value = frame[0], frame[channel]
            if value is None or (previous is not None and stamp - previous > 0.25):
                if points:
                    segments.append(points)
                points = []
            if value is not None:
                px = x + width * (stamp - start) / duration
                py = y + height * (high - value) / (high - low)
                points.append(QPointF(px, py))
            previous = stamp
        if points:
            segments.append(points)
        for segment in segments:
            present = True
            if len(series) == 1:
                gradient = QLinearGradient(0, y, 0, y + height)
                gradient.setColorAt(0, QColor("#38" + color[1:]))
                gradient.setColorAt(1, QColor("#04" + color[1:]))
                p.setBrush(gradient)
                p.setPen(Qt.NoPen)
                p.drawPolygon(QPolygonF(segment + [
                    QPointF(segment[-1].x(), y + height), QPointF(segment[0].x(), y + height)
                ]))
            p.setPen(QPen(QColor(color), 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            p.setBrush(Qt.NoBrush)
            p.drawPolyline(QPolygonF(segment))
        if points:
            dot(p, points[-1].x(), points[-1].y(), color, 3)
    p.restore()
    if not present:
        label(p, x, y, width, height, "等待数据", 13, SOFT, CENTER)
    elif mouse is not None and rect.contains(mouse):
        target = start + (mouse.x() - x) / width * duration
        closest = min(frames, key=lambda frame: abs(frame[0] - target))
        if abs(closest[0] - target) > 0.2:
            return
        line(p, (mouse.x(), y), (mouse.x(), y + height), SOFT)
        left = min(mouse.x() + 10, x + width - 103)
        box(p, QRectF(left, y + 4, 101, 26 + 19*len(series)), "#091423", EDGE, 6)
        label(p, left + 9, y + 7, 84, 18, f"{closest[0] - end:.2f} s", 12, SOFT, mono=True)
        for i, (channel, color) in enumerate(series):
            value = closest[channel]
            text = "—" if value is None else (f"{value:.0f}" if integer else f"{value:.2f}°")
            if distance and value is not None:
                text = f"{value:.1f} cm"
            label(p, left + 9, y + 26 + 19*i, 84, 18, text, 13, color, mono=True)


def board(p, rect, orientation):
    """Orthographic projection, body X forward and Z normal to the board."""
    yaw, pitch, roll = map(radians, orientation or (0, 0, 0))
    cy, sy, cp, sp, cr, sr = cos(yaw), sin(yaw), cos(pitch), sin(pitch), cos(roll), sin(roll)
    scale = min(rect.width() / 4.4, rect.height() / 3.2)
    center = rect.center()
    p.save()
    p.setClipRect(rect)

    def project(u, v, w, fixed=False):
        if not fixed:
            v, w = cr*v - sr*w, sr*v + cr*w
            u, w = cp*u + sp*w, -sp*u + cp*w
            u, v = cy*u - sy*v, sy*u + cy*v
        lateral, depth = 0.82*u - 0.572*v, 0.572*u + 0.82*v
        return QPointF(center.x() + scale*lateral, center.y() - scale*(0.54*depth + 0.842*w))

    p.setPen(QPen(QColor("#203349"), 0.85))
    for n in range(-9, 10):
        d = n * 0.37
        p.drawLine(project(d, -4, -0.43, True), project(d, 4, -0.43, True))
        p.drawLine(project(-4, d, -0.43, True), project(4, d, -0.43, True))
    p.setPen(QPen(QColor("#36516a"), 1))
    p.setBrush(Qt.NoBrush)
    shadow = project(0, 0, -0.43, True)
    p.drawEllipse(shadow, scale * 1.65, scale * 0.89)

    def polygon(coords, fill, stroke):
        p.setBrush(QColor(fill))
        p.setPen(QPen(QColor(stroke), 1))
        p.drawPolygon(QPolygonF([project(*a) for a in coords]))

    # Determine which face points towards the observer, including after a rollover.
    normal = project(0, 0, 1) - center
    forward = project(1, 0, 0) - center
    across = project(0, 1, 0) - center
    top = forward.x()*across.y() - forward.y()*across.x() < 0
    face = 0.07 if top else -0.07
    corners = [(-1.23, -0.78), (1.23, -0.78), (1.23, 0.78), (-1.23, 0.78)]
    polygon([(u, v, -face) for u, v in corners], "#0c4652", "#368990")
    for i, (u, v) in enumerate(corners):
        a, b = corners[(i + 1) % 4]
        polygon([(u, v, -face), (a, b, -face), (a, b, face), (u, v, face)], "#0a4955", "#297980")
    polygon([(u, v, face) for u, v in corners], "#126869" if top else "#16495a", "#68e3d0")
    for i in range(8):
        v = (i - 3.5)*0.18
        hole = project(-1.08, v, face)
        dot(p, hole.x(), hole.y(), "#edc683", scale * 0.055)
        dot(p, hole.x(), hole.y(), "#162637", scale * 0.029)
    if top:
        for n in range(-3, 4):
            for direction in (-1, 1):
                p.setPen(QPen(QColor("#a6d0c5"), 1.7))
                p.drawLine(project(direction*0.32, 0.085*n, face), project(direction*0.44, 0.085*n, face))
                p.drawLine(project(0.085*n, direction*0.32, face), project(0.085*n, direction*0.44, face))
        polygon([(u, v, 0.10) for u, v in [(-0.35,-0.35),(0.35,-0.35),(0.35,0.35),(-0.35,0.35)]],
                "#142434", "#92b1bd")
        polygon([(0.61,-0.23,face),(1.03,0,face),(0.61,0.23,face),(0.72,0,face)], "#c0f9ee", "#c0f9ee")
    for axis, vec, color in (("X", forward, ROSE), ("Y", across, TEAL), ("Z", normal, BLUE)):
        point = center + vec * 1.46
        p.setPen(QPen(QColor(color), 2.0))
        p.drawLine(center, point)
        dot(p, point.x(), point.y(), color, 3)
        label(p, point.x()-10, point.y()-23, 20, 19, axis, 13, color, CENTER, True, True)
    p.restore()
