"""走行開始ボタンと同じページに常設する、現在の判断の表示。"""

from PyQt5 import QtCore, QtWidgets

from robot_console.core.driving_status import driving_status


class DrivingStatusCard(QtWidgets.QGroupBox):
    def __init__(self, parent=None):
        super().__init__('いまの走行状況', parent)
        self.setObjectName('drivingStatusCard')
        layout = QtWidgets.QVBoxLayout(self)
        layout.setSpacing(7)
        self.headline = self._label(layout, 26, True)
        self.recognition = self._label(layout, 18, True)
        self.timing = self._label(layout, 16, True)
        self.detail = self._label(layout, 12)
        self.recognition.setToolTip('確信度はモデルの自己申告で、認識精度の実測値ではありません。')

    def _label(self, layout, size, bold=False):
        label = QtWidgets.QLabel()
        label.setTextFormat(QtCore.Qt.PlainText)
        label.setWordWrap(True)
        font = label.font()
        font.setPointSize(size)
        font.setBold(bold)
        label.setFont(font)
        layout.addWidget(label)
        return label

    def update_snapshot(self, snapshot):
        status = driving_status(snapshot)
        colors = {'good': ('#e6f4ec', '#166534'), 'active': ('#e8f1fc', '#1e40af'),
                  'warning': ('#fff4db', '#854d0e'), 'danger': ('#fee2e2', '#991b1b'),
                  'neutral': ('#f1f5f9', '#334155')}
        background, color = colors[status.tone]
        self.setProperty('tone', status.tone)
        self.setStyleSheet(f'QGroupBox#drivingStatusCard {{ background: {background}; border: 1px solid {color}; border-left: 8px solid {color};'
                           ' border-radius: 8px; margin-top: 10px; padding: 12px 8px 8px; }'
                           f'QGroupBox#drivingStatusCard QLabel {{ color: {color}; background: transparent; }}')
        for label, text in ((self.headline, status.headline), (self.recognition, status.recognition),
                            (self.timing, status.timing), (self.detail, status.detail)):
            label.setText(text)
            label.setVisible(bool(text))
