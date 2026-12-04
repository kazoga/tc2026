"""全タブに残るGPTテストモード表示と、停止状態での切替ボタン。"""
from PyQt5 import QtCore, QtWidgets
from ...core.gpt_test_mode import gpt_test_view


class GptTestBanner(QtWidgets.QFrame):
    change_requested = QtCore.pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('gptTestBanner')
        self._active = False
        self.title = QtWidgets.QLabel()
        self.detail = QtWidgets.QLabel()
        for label in (self.title, self.detail):
            label.setTextFormat(QtCore.Qt.PlainText)
            label.setWordWrap(True)
        detail_font = self.detail.font();detail_font.setPointSize(10);self.detail.setFont(detail_font)
        self.button = QtWidgets.QPushButton('GPTテストモードに切替')
        self.button.setMinimumHeight(38)
        self.button.setToolTip('走行前・STOP待機・走行完了時に切替。切替だけでは発進しません。')
        self.button.clicked.connect(lambda: self.change_requested.emit(not self._active))
        labels = QtWidgets.QVBoxLayout();labels.setSpacing(2)
        labels.addWidget(self.title);labels.addWidget(self.detail)
        layout = QtWidgets.QHBoxLayout(self);layout.setContentsMargins(12,6,12,6)
        layout.addLayout(labels,1);layout.addWidget(self.button)

    def update_snapshot(self, snapshot):
        view = gpt_test_view(snapshot)
        self._active = view['active']
        self.title.setText(view['title']);self.detail.setText(view['detail'])
        font=self.title.font();font.setBold(True);font.setPointSize(18 if self._active else 13)
        self.title.setFont(font)
        colors={'danger':('#a30e20','#ffffff'),'warning':('#fff0c2','#5e4300'),'normal':('#edf2f6','#233341')}
        background,foreground=colors[view['tone']]
        self.setStyleSheet(f'QFrame#gptTestBanner {{background:{background};border-bottom:3px solid {foreground};}} '
                          f'QLabel {{color:{foreground};background:transparent;border:0;}} '
                          'QPushButton {background:#ffffff;color:#233341;padding:4px 12px;border:1px solid #657484;border-radius:4px;} '
                          'QPushButton:disabled {color:#84909b;background:#dfe3e6;}')
        self.button.setText('切替確認中…' if view['pending'] else
                            '通常モードへ戻す' if self._active else 'GPTテストモードに切替')
        self.button.setEnabled(view['can_change'])
