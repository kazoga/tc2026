"""ネットワーク不要のENU経路図。地物・障害物は表さない。"""
import math
from PyQt5 import QtCore, QtGui, QtWidgets
from robot_console.core.nearby_waypoints import finite_xy
from robot_console.core.freshness import FreshnessLevel


class NearbyRouteMap(QtWidgets.QWidget):
    waypoint_selected = QtCore.pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(430, 360)
        self.snapshot = None
        self.candidates = []
        self.selected = None
        self.radius = 30.0
        self.hits = []

    def set_scene(self, snapshot, candidates, selected, radius):
        self.snapshot, self.candidates, self.selected, self.radius = snapshot, candidates, selected, radius
        self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#f5f8fa'))
        p.setPen(QtGui.QColor('#345'))
        p.drawText(16, 24, '北 ↑   経路図（背景地物なし）')
        self.hits = []
        if self.snapshot is None or not finite_xy(self.snapshot.localization_state):
            p.drawText(20, 65, '自己位置の受信を待っています')
            return
        loc = self.snapshot.localization_state
        route = self.snapshot.route_state
        if (loc.enu_freshness != FreshnessLevel.OK or not route.frame_id or loc.frame_id != route.frame_id
                or route.route_version != route.geometry_version):
            p.drawText(20, 65, '自己位置・座標系・最新ルートを確認してください')
            return
        scale = min(self.width() - 70, self.height() - 85) / (2 * self.radius)
        cx, cy = self.width() / 2, self.height() / 2 + 12
        def xy(x, y):
            return QtCore.QPointF(cx + (x - loc.x_m) * scale, cy - (y - loc.y_m) * scale)
        p.setPen(QtGui.QPen(QtGui.QColor('#dbe4e9'), 1))
        for i in range(-int(self.radius // 5), int(self.radius // 5) + 1):
            p.drawLine(QtCore.QPointF(cx + i * 5 * scale, 40), QtCore.QPointF(cx + i * 5 * scale, self.height()))
            p.drawLine(QtCore.QPointF(0, cy + i * 5 * scale), QtCore.QPointF(self.width(), cy + i * 5 * scale))
        p.setPen(QtGui.QColor('#567'))
        p.drawText(16, self.height() - 12, '格子：5 m／点をクリックして選択')
        route = self.snapshot.route_state
        previous = None
        p.setPen(QtGui.QPen(QtGui.QColor('#98aaa7'), 2))
        for wp in route.waypoints:
            if not finite_xy(wp):
                previous = None
                continue
            here = xy(wp.x_m, wp.y_m)
            if previous is not None:
                p.drawLine(previous, here)
            previous = here
        # 再開後の方向を選択点から数点だけ強調する。
        if self.selected is not None:
            segment = route.waypoints[self.selected:self.selected + 5]
            p.setPen(QtGui.QPen(QtGui.QColor('#df7410'), 4))
            for a, b in zip(segment, segment[1:]):
                if finite_xy(a) and finite_xy(b):
                    p.drawLine(xy(a.x_m, a.y_m), xy(b.x_m, b.y_m))
        labels = []
        for candidate in reversed(self.candidates):
            wp = route.waypoints[candidate.index]
            here = xy(wp.x_m, wp.y_m)
            color = '#e56c00' if candidate.index == self.selected else '#238456'
            p.setPen(QtGui.QPen(QtGui.QColor(color), 2))
            p.setBrush(QtGui.QColor('white'))
            p.drawEllipse(here, 7, 7)
            text = f'#{candidate.index}'
            width = p.fontMetrics().horizontalAdvance(text) + 6
            for shift in (-18, 6, -42, 30, -66, 54, -90, 78, -114, 102):
                rect = QtCore.QRectF(here.x() + 12, here.y() + shift, width, 21)
                if not any(rect.intersects(old) for old in labels):
                    break
            labels.append(rect)
            p.drawLine(here, rect.topLeft() + QtCore.QPointF(0, 10))
            p.fillRect(rect, QtGui.QColor('#f5f8fa'))
            p.drawText(rect, QtCore.Qt.AlignCenter, text)
            if candidate.heading_deg is not None:
                theta = math.radians(candidate.heading_deg)
                tip = here + QtCore.QPointF(22 * math.cos(theta), -22 * math.sin(theta))
                p.drawLine(here, tip)
                for d in (-0.6, 0.6):
                    p.drawLine(tip, tip - QtCore.QPointF(8 * math.cos(theta + d), -8 * math.sin(theta + d)))
            self.hits.append((here, candidate.index))
        center = xy(loc.x_m, loc.y_m)
        p.setPen(QtGui.QPen(QtGui.QColor('#067cce'), 3))
        p.setBrush(QtGui.QColor('#40baff'))
        p.drawEllipse(center, 6, 6)
        if loc.yaw_deg is not None and math.isfinite(loc.yaw_deg):
            yaw = math.radians(loc.yaw_deg)
            p.drawLine(center, center + QtCore.QPointF(28 * math.cos(yaw), -28 * math.sin(yaw)))
        p.drawText(center + QtCore.QPointF(-65, 24), '現在位置')

    def mousePressEvent(self, event):
        choices = [(math.hypot(pt.x() - event.x(), pt.y() - event.y()), i) for pt, i in self.hits]
        if choices:
            distance, index = min(choices)
            if distance <= 18:
                self.waypoint_selected.emit(index)
