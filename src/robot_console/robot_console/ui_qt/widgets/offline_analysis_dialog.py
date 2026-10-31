"""保存ログのRTK評価と完成地図からのルート生成。走行指令は発行しない。"""
import json
from pathlib import Path
import sys

from PyQt5 import QtCore, QtGui, QtWidgets
from icart_bringup.record_paths import site_record_root
from icart_mapping.recording_context import session_files, session_for_map
from icart_mapping.route_generation import validate_route_result


class OfflineAnalysisDialog(QtWidgets.QDialog):
    route_selected = QtCore.pyqtSignal(str, str)

    def __init__(self, operation, source='', parent=None):
        super().__init__(parent)
        self.operation = operation
        self.process = None
        self.route_result = None
        self._output = ''
        self._cancelled = False
        self._kill_timer = QtCore.QTimer(self)
        self._kill_timer.setSingleShot(True)
        self._kill_timer.setInterval(2000)
        self._kill_timer.timeout.connect(self._kill_if_running)
        self.setWindowTitle('保存ログのRTK評価' if operation == 'rtk' else '地図からルートを生成')
        self.resize(920, 680)
        layout = QtWidgets.QVBoxLayout(self)
        note = QtWidgets.QLabel('保存済みの入力から新しい結果を作成します。' if operation == 'rtk' else
            '完成地図の軌跡からルートと幅候補を生成します。途中の信号・停止点は自動設定しません。')
        note.setWordWrap(True)
        layout.addWidget(note)
        form = QtWidgets.QFormLayout()
        layout.addLayout(form)
        self.source = QtWidgets.QLineEdit(source)
        self._path_row(form, '保存bag' if operation == 'rtk' else 'map_manifest.json', self.source, operation == 'rtk')
        self.session = QtWidgets.QLineEdit()
        if operation == 'route':
            self._path_row(form, '記録時のsession', self.session, True)
        self.output_root = QtWidgets.QLineEdit(str(site_record_root('稲城')/'results'))
        self._path_row(form, '解析結果の保存先', self.output_root, True)
        self.status = QtWidgets.QLabel('入力を確認して解析を開始してください。')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.preview = QtWidgets.QLabel('結果の俯瞰を表示します')
        self.preview.setAlignment(QtCore.Qt.AlignCenter)
        self.preview.setMinimumHeight(180)
        self.preview.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        layout.addWidget(self.preview, 1)
        self._pixmap = QtGui.QPixmap()
        self.review = QtWidgets.QCheckBox('経路・始終点・停止属性・幅候補を俯瞰と現地で確認した')
        self.review.setVisible(operation == 'route')
        self.review.toggled.connect(lambda _: self._controls())
        layout.addWidget(self.review)
        row = QtWidgets.QHBoxLayout()
        layout.addLayout(row)
        self.start_button = QtWidgets.QPushButton('RTKを集計' if operation == 'rtk' else 'ルートを生成')
        self.start_button.clicked.connect(lambda: self.run(self.operation))
        self.cancel_button = QtWidgets.QPushButton('解析を中止')
        self.cancel_button.clicked.connect(self.cancel)
        self.open_button = QtWidgets.QPushButton('保存した結果を開く')
        self.open_button.clicked.connect(self.open_result)
        for widget in (self.start_button, self.cancel_button, self.open_button):
            row.addWidget(widget)
        self.widths_button = QtWidgets.QPushButton('確認した幅候補で別ルートを保存')
        self.widths_button.clicked.connect(lambda: self.run('widths'))
        self.apply_button = QtWidgets.QPushButton('このルートと地図を起動・設定へ渡す')
        self.apply_button.clicked.connect(self.apply_result)
        for widget in (self.widths_button, self.apply_button):
            widget.setVisible(operation == 'route')
            layout.addWidget(widget)
        self.source.editingFinished.connect(self._infer_session)
        self.source.textChanged.connect(self._invalidate_result)
        self.session.textChanged.connect(self._invalidate_result)
        self._infer_session()
        self._controls()

    def _path_row(self, form, title, edit, directory):
        row = QtWidgets.QHBoxLayout()
        row.addWidget(edit)
        button = QtWidgets.QPushButton('選択…')
        def choose():
            path = (QtWidgets.QFileDialog.getExistingDirectory(self, title, edit.text()) if directory else
                    QtWidgets.QFileDialog.getOpenFileName(self, title, edit.text(), '地図 (map_manifest.json)')[0])
            if path:
                edit.setText(path)
                if edit is self.source:
                    self._infer_session()
        button.clicked.connect(choose)
        row.addWidget(button)
        form.addRow(title, row)
        # 解析中に入力だけ変更されないようボタンも管理する。
        if not hasattr(self, '_inputs'):
            self._inputs = []
        self._inputs.extend((edit, button))

    def _infer_session(self):
        try:
            source = Path(self.source.text()).expanduser()
            if self.operation == 'route':
                self.session.setText(str(session_for_map(source)))
            for site in ('稲城', 'つくば'):
                root = site_record_root(site)
                if source.is_relative_to(root):
                    self.output_root.setText(str(root/'results'))
        except (OSError, ValueError, KeyError, IndexError, TypeError):
            if self.operation == 'route':
                self.session.clear()

    @property
    def busy(self):
        return self.process is not None and self.process.state() != QtCore.QProcess.NotRunning

    def _invalidate_result(self):
        self.route_result = None
        self.review.setChecked(False)
        self._pixmap = QtGui.QPixmap()
        self.preview.setText('結果の俯瞰を表示します')
        self._controls()

    def _controls(self):
        running = self.busy
        for widget in self._inputs + [self.start_button, self.open_button]:
            widget.setEnabled(not running)
        self.cancel_button.setEnabled(running)
        approved = bool(not running and self.route_result and self.review.isChecked())
        self.widths_button.setEnabled(approved)
        self.apply_button.setEnabled(approved)
        self.review.setEnabled(not running and self.route_result is not None)

    def run(self, operation):
        if self.busy or (operation == 'widths' and not self.widths_button.isEnabled()):
            return
        try:
            source = Path(self.source.text()).expanduser().resolve()
            if not self.source.text().strip():
                raise ValueError('保存済みの入力を選択してください')
            if not self.output_root.text().strip():
                raise ValueError('解析結果の保存先を指定してください')
            output = Path(self.output_root.text()).expanduser().resolve()
            protected = source if self.operation == 'rtk' else source.parent
            if output.is_relative_to(protected):
                raise ValueError('入力データの中を出力先に指定できません')
            args = ['-u', '-m', 'icart_mapping.offline', operation, '--output-root', str(output)]
            if operation == 'rtk':
                if not (source/'metadata.yaml').is_file():
                    raise ValueError('保存完了のbagを選択してください')
                args += ['--bag', str(source)]
            elif operation == 'route':
                session_files(self.session.text())
                args += ['--map', str(source), '--session', self.session.text()]
            else:
                validate_route_result(self.route_result)
                args += ['--source-result', self.route_result]
        except (OSError, ValueError, KeyError) as error:
            self.status.setText('開始できません：'+str(error))
            return
        self._invalidate_result()
        self._output = ''
        self._cancelled = False
        self._kill_timer.stop()
        self._operation = operation
        self.process = QtCore.QProcess(self)
        self.process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.process.start(sys.executable, args)
        self.status.setText('解析中…')
        self._controls()

    def _read(self):
        self._output = (self._output + bytes(self.process.readAllStandardOutput()).decode('utf-8', errors='replace'))[-24000:]

    def _error(self, error):
        if error == QtCore.QProcess.FailedToStart:
            self.status.setText('解析を起動できません：'+self.process.errorString())
            self._controls()

    def _finished(self, code, status):
        self._kill_timer.stop()
        self._read()
        if self._cancelled:
            self.status.setText('解析を中止しました。入力は保持されています。')
        elif code or status != QtCore.QProcess.NormalExit:
            self.status.setText('解析が完了しませんでした：\n'+self._output[-1600:])
        else:
            try:
                self.load_result(Path(json.loads(self._output.strip().splitlines()[-1])['output']))
            except (ValueError, KeyError, IndexError, OSError) as error:
                self.status.setText('結果を読めません：'+str(error))
        self._controls()

    def load_result(self, directory):
        self._invalidate_result()
        if self.operation == 'rtk':
            report = json.loads((directory/'rtk_summary.json').read_text())
            lines = []
            for key, title in [('moving', '走行中'), ('stopped', '停止中'), ('motion_unknown', '移動不明')]:
                group = report['groups'][key]
                rate = f"{group['fix_percent']:.1f}%" if group['fix_percent'] is not None else '対象なし'
                lines.append(f"{title} {group['duration_s']:.1f}秒 / FIX {rate} / RTK不明 {group['unknown_s']:.1f}秒")
            self.status.setText('\n'.join(lines)+'\n速度0.1 m/s以上を走行と分類。FIX率は絶対位置精度ではありません。\n'+str(directory))
            png = directory/'rtk_overview.png'
        else:
            route, data = validate_route_result(directory)
            self.route_result = str(directory)
            self.status.setText(f"ルート {route['count']}点。" +
                ('幅候補を採用済み。' if data['widths_applied'] else '回避幅は左右0。幅候補の採用は任意操作です。')+
                '\n途中の停止属性と接続区間の通行可否を確認してください。\n'+str(directory))
            png = directory/'route_overview.png'
        self._pixmap = QtGui.QPixmap(str(png))
        if self._pixmap.isNull():
            self.route_result = None
            raise ValueError('俯瞰画像を読めません。解析を再実行してください')
        self._render()
        self._controls()

    def open_result(self):
        directory = QtWidgets.QFileDialog.getExistingDirectory(self, '保存した解析結果', self.output_root.text())
        if directory:
            try:
                self.load_result(Path(directory))
            except (ValueError, KeyError, OSError) as error:
                self.status.setText('結果を読めません：'+str(error))

    def apply_result(self):
        if not self.apply_button.isEnabled():
            return
        try:
            route, data = validate_route_result(self.route_result)
            self.route_selected.emit(route['directory'], data['map_manifest'])
        except (ValueError, KeyError, OSError) as error:
            self.review.setChecked(False)
            self.status.setText('設定へ渡せません：'+str(error))

    def _render(self):
        if hasattr(self, '_pixmap') and not self._pixmap.isNull():
            self.preview.setPixmap(self._pixmap.scaled(self.preview.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._render()

    def cancel(self):
        if self.busy:
            self._cancelled = True
            self.process.terminate()
            self._kill_timer.start()

    def _kill_if_running(self):
        if self.busy:
            self.process.kill()

    def done(self, result):
        # Escape/rejectも含むすべての終了経路で、子プロセスを回収する。
        self._kill_timer.stop()
        if self.busy:
            self._cancelled = True
            self.process.terminate()
            if not self.process.waitForFinished(2000):
                self.process.kill()
                self.process.waitForFinished(1000)
        super().done(result)
