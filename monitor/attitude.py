"""Six-axis orientation estimate. Gravity corrects tilt, never heading."""
from math import asin, atan2, cos, degrees, hypot, radians, sin, sqrt
from statistics import mean, pstdev


def from_tilt(roll, pitch):
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    return cr * cp, sr * cp, cr * sp, -sr * sp


def angles(q):
    w, x, y, z = q
    yaw = atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    pitch = asin(max(-1, min(1, 2 * (w*y - x*z))))
    roll = atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    return degrees(yaw), degrees(pitch), degrees(roll)


class Attitude:
    def __init__(self):
        self.samples = []
        self.bias = None
        self.previous = None
        self.rotation = (1, 0, 0, 0)
        self.heading = self.last_yaw = self.origin = 0.0
        self.status = "等待传感器"

    def zero_yaw(self):
        self.origin = self.heading

    def calibrate(self, timestamp, acceleration, gyro):
        if not 0.82 < hypot(*acceleration) < 1.18 or hypot(*gyro) > 20:
            self.samples.clear()
            self.status = "校准中 · 请静置模块"
            return
        self.samples.append((timestamp, *acceleration, *gyro))
        elapsed = timestamp - self.samples[0][0]
        self.status = f"静止校准  {min(100, round(elapsed / 1.8 * 100))}%"
        if elapsed < 1.8 or len(self.samples) < 65:
            return
        columns = list(zip(*self.samples))[1:]
        if any(pstdev(c) > 0.025 for c in columns[:3]) or any(pstdev(c) > 0.65 for c in columns[3:]):
            self.samples.clear()
            self.status = "检测到移动 · 请静置模块"
            return
        ax, ay, az = map(mean, columns[:3])
        self.bias = tuple(map(mean, columns[3:]))
        self.rotation = from_tilt(atan2(ay, az), atan2(-ax, hypot(ay, az)))
        self.samples.clear()
        self.status = "六轴融合 · 相对航向"

    def update(self, timestamp, raw):
        dt = timestamp - self.previous if self.previous is not None else 0
        self.previous = timestamp
        accel = tuple(value / 16384 for value in raw[:3])
        gyro = tuple(value / 131 for value in raw[3:])
        if dt > 0.25 or dt < 0:
            self.samples.clear()
            dt = 0
        if self.bias is None:
            self.calibrate(timestamp, accel, gyro)
            if self.bias is None:
                return None
            dt = 0

        # 四元数在机体坐标系内积分。接近静止重力时，用叉乘误差修正倾角。
        w, x, y, z = self.rotation
        gx, gy, gz = (radians(rate - bias) for rate, bias in zip(gyro, self.bias))
        magnitude = hypot(*accel)
        if abs(magnitude - 1) < 0.17:
            ax, ay, az = (v / magnitude for v in accel)
            vx, vy, vz = 2*(x*z - w*y), 2*(w*x + y*z), 1 - 2*(x*x + y*y)
            gain = 2.2 * (1 - abs(magnitude - 1) / 0.17)
            gx += gain * (ay*vz - az*vy)
            gy += gain * (az*vx - ax*vz)
            gz += gain * (ax*vy - ay*vx)
        half = 0.5 * dt
        updated = (
            w - half * (x*gx + y*gy + z*gz),
            x + half * (w*gx + y*gz - z*gy),
            y + half * (w*gy + z*gx - x*gz),
            z + half * (w*gz + x*gy - y*gx),
        )
        norm = sqrt(sum(a*a for a in updated))
        self.rotation = tuple(a / norm for a in updated)
        yaw, pitch, roll = angles(self.rotation)
        # 跨过 ±180° 时连续展开，避免曲线出现 360° 的假跳变。
        self.heading += (yaw - self.last_yaw + 180) % 360 - 180
        self.last_yaw = yaw
        return self.heading - self.origin, pitch, roll
