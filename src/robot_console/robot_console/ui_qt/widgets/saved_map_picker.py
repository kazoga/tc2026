"""保存済み地図の選択と俯瞰確認。選択だけではROS構成を変更しない。"""
import json
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets
from icart_bringup.record_paths import site_record_root


def saved_maps():
    root = site_record_root('稲城').parent
    return sorted(root.rglob('map_manifest.json'), reverse=True) if root.is_dir() else []


class SavedMapPicker(QtWidgets.QWidget):
    selected = QtCore.pyqtSignal(str)

    def __init__(self, current='', parent=None):
        super().__init__(parent)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QtWidgets.QHBoxLayout()
        self.combo = QtWidgets.QComboBox()
        self.combo.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.combo.setMinimumContentsLength(16)
        self.combo.addItem('保存済み地図を選択（未選択）', '')
        paths = saved_maps()
        if current and Path(current) not in paths:
            paths.insert(0, Path(current))
        root = site_record_root('稲城').parent
        for path in paths:
            self.combo.addItem(str(path.relative_to(root)) if path.is_relative_to(root) else str(path), str(path))
        self.combo.setCurrentIndex(max(0, self.combo.findData(current)))
        row.addWidget(self.combo, 1)
        choose = QtWidgets.QPushButton('ファイルから選ぶ…')
        choose.clicked.connect(self.browse)
        row.addWidget(choose); layout.addLayout(row)
        self.summary = QtWidgets.QLabel(); self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.preview = QtWidgets.QLabel(); layout.addWidget(self.preview)
        self.combo.currentIndexChanged.connect(lambda _: self.select(self.combo.currentData()))
        if current:
            self.select(current, emit=False)

    def browse(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, '地図を選択', str(site_record_root('稲城').parent), '地図 (map_manifest.json)')
        if path:
            self.select(path)

    def select(self, path, emit=True):
        self.preview.clear()
        try:
            if path:
                from icp_localization.registration import load_manifest
                data = json.loads(Path(path).read_text())
                load_manifest(Path(path), data['projection'])
                self.summary.setText('読込確認済み：'+str(Path(path).parent)+'\n地図とルートの座標系は起動時に検査します。')
                png = Path(path).parent/'overview.png'
                if png.is_file():
                    self.preview.setPixmap(QtGui.QPixmap(str(png)).scaled(420, 180, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))
            else:
                self.summary.setText('地図未選択')
            if emit:
                self.selected.emit(path)
        except Exception as error:
            self.summary.setText('読込できません：'+str(error))
