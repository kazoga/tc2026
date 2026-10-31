"""稲城での手動記録から地図・経路確認までの操作画面。"""
import json
from pathlib import Path
import sys

from PyQt5 import QtCore, QtGui, QtWidgets

from icart_bringup.record_paths import site_record_root
from icart_mapping.park_workflow import map_inputs, session_files, validate_route_result
from robot_console.core.freshness import FreshnessLevel


class ParkWorkflowTab(QtWidgets.QWidget):
    prepare_requested = QtCore.pyqtSignal(float, str)
    record_requested = QtCore.pyqtSignal(str)
    stop_record_requested = QtCore.pyqtSignal()
    mapping_requested = QtCore.pyqtSignal(dict)
    route_requested = QtCore.pyqtSignal(str, str)
    navigate_requested = QtCore.pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = None
        self.route_result = None
        self._output = ''
        self._snapshot = None
        outer = QtWidgets.QVBoxLayout(self)
        scroll = QtWidgets.QScrollArea(); scroll.setWidgetResizable(True)
        content = QtWidgets.QWidget(); layout = QtWidgets.QVBoxLayout(content)
        scroll.setWidget(content); outer.addWidget(scroll)
        guide = QtWidgets.QLabel('稲城：手動記録 → RTK確認 → 地図 → ルート・空き空間候補 → ICP走行\n'
            '最初は静止して20秒以上記録し、前進で一周して戻ります。地図のループ候補には60秒・60m以上の周回が必要です。')
        guide.setWordWrap(True); layout.addWidget(guide)
        form = QtWidgets.QFormLayout(); layout.addLayout(form)
        self.height = QtWidgets.QDoubleSpinBox(); self.height.setRange(0, 3); self.height.setDecimals(3)
        self.height.setSingleStep(.01); self.height.setSpecialValueText('実測値を入力'); self.height.setSuffix(' m')
        form.addRow('主アンテナ基準点の地面からの高さ', self.height)
        self.height.setToolTip('水平に接地した状態で地面から測定。車軸中心やLiDARからの差ではありません。主副アンテナは同じ高さを前提とします。')
        self.paths = {}
        for key, label, default in [('root', '保存先（稲城）', str(site_record_root('稲城'))),
                                    ('session', '記録時の走行設定フォルダ', ''),
                                    ('bag', '保存完了bagフォルダ', ''),
                                    ('map', '完成地図フォルダ', '')]:
            row = QtWidgets.QHBoxLayout(); line = QtWidgets.QLineEdit(default)
            self.paths[key] = line; row.addWidget(line)
            button = QtWidgets.QPushButton('選択…')
            button.clicked.connect(lambda _, k=key, title=label: self._choose(k, title))
            if key == 'root':
                line.setReadOnly(True)
                button.setEnabled(False)
            row.addWidget(button); form.addRow(label, row)
        self.prepare = QtWidgets.QPushButton('① 稲城・地図なし手動構成を準備')
        self.prepare.clicked.connect(self._prepare); layout.addWidget(self.prepare)
        self.check = QtWidgets.QPushButton('地図作成の環境チェック（走行前に実施）')
        self.check.clicked.connect(lambda: self._run('check')); layout.addWidget(self.check)
        row = QtWidgets.QHBoxLayout()
        for label, target in [('手動構成の起動・停止', 'launch'), ('現在のRTK詳細', 'gnss')]:
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(lambda _, t=target: self.navigate_requested.emit(t)); row.addWidget(button)
        layout.addLayout(row)
        self.live = QtWidgets.QLabel('RTK未受信'); self.live.setWordWrap(True); layout.addWidget(self.live)
        row = QtWidgets.QHBoxLayout()
        self.record = QtWidgets.QPushButton('② ログ記録開始')
        self.stop_record = QtWidgets.QPushButton('ログ終了・保存')
        self.record.clicked.connect(self._record)
        self.stop_record.clicked.connect(self.stop_record_requested.emit)
        row.addWidget(self.record); row.addWidget(self.stop_record); layout.addLayout(row)
        self.bag_status = QtWidgets.QLabel('手動構成の起動後にログ記録を開始してください。')
        self.bag_status.setWordWrap(True); layout.addWidget(self.bag_status)
        row = QtWidgets.QHBoxLayout()
        self.rtk = QtWidgets.QPushButton('③ 保存ログの走行中RTKを集計')
        self.mapping = QtWidgets.QPushButton('④ このログを地図作成へ渡す')
        self.rtk.clicked.connect(lambda: self._run('rtk')); self.mapping.clicked.connect(self._mapping)
        row.addWidget(self.rtk); row.addWidget(self.mapping); layout.addLayout(row)
        self.route = QtWidgets.QPushButton('⑤ 完成地図からルート・空き空間候補を生成')
        self.route.clicked.connect(lambda: self._run('route')); layout.addWidget(self.route)
        self.review = QtWidgets.QCheckBox('俯瞰と現地で経路・始終点・候補幅を確認した（途中の停止点は自動生成しません）')
        layout.addWidget(self.review)
        self.widths = QtWidgets.QPushButton('確認した空き空間の幅候補を採用して別ルートを保存（任意）')
        self.widths.setEnabled(False)
        self.widths.clicked.connect(lambda: self._run('widths'))
        self.review.toggled.connect(lambda checked: self.widths.setEnabled(checked and self.route_result is not None and not self.busy))
        layout.addWidget(self.widths)
        row = QtWidgets.QHBoxLayout()
        self.apply_route = QtWidgets.QPushButton('⑥ この地図とルートでICP走行を準備')
        self.apply_route.setEnabled(False)
        self.apply_route.clicked.connect(self._apply_route)
        self.review.toggled.connect(lambda checked: self.apply_route.setEnabled(checked and self.route_result is not None and not self.busy))
        self.open_route = QtWidgets.QPushButton('保存したルート結果を開く')
        self.open_route.clicked.connect(self._open_route)
        row.addWidget(self.apply_route); row.addWidget(self.open_route); layout.addLayout(row)
        self.status = QtWidgets.QLabel('準備後はダッシュボードで一斉起動。自律走行開始は利用者が別途操作します。')
        self.status.setWordWrap(True); layout.addWidget(self.status)
        self.preview = QtWidgets.QLabel(); self.preview.setMinimumHeight(200)
        self.preview.setAlignment(QtCore.Qt.AlignCenter); layout.addWidget(self.preview)
        self.cancel = QtWidgets.QPushButton('解析を中止'); self.cancel.setEnabled(False)
        self.cancel.clicked.connect(self.shutdown); layout.addWidget(self.cancel)
        self.record.setEnabled(False); self.stop_record.setEnabled(False)

    @property
    def busy(self):
        return self.process is not None and self.process.state() != QtCore.QProcess.NotRunning

    def _choose(self, key, title):
        value = QtWidgets.QFileDialog.getExistingDirectory(self, title, self.paths[key].text())
        if value:
            self.paths[key].setText(value)
            if key in ('session', 'map'):
                self.review.setChecked(False)

    def _prepare(self):
        if self.height.value() <= 0:
            self.status.setText('地面から主アンテナ基準点までの実測高さを入力してください。'); return
        self.prepare_requested.emit(self.height.value(), self.paths['root'].text().strip())

    def _record(self):
        try:
            directory, _ = session_files(self.paths['session'].text())
            self.record_requested.emit(str(directory.parent/'bags'))
        except Exception as error:
            self.status.setText(str(error))

    def _mapping(self):
        try:
            settings = map_inputs(self.paths['bag'].text(), self.paths['session'].text())
            settings['output_root'] = str(Path(self.paths['root'].text()).expanduser()/'maps')
            self.mapping_requested.emit(settings)
        except Exception as error:
            self.status.setText('地図作成へ渡せません：'+str(error))

    def update_snapshot(self, snapshot):
        self._snapshot = snapshot
        g = snapshot.gps_state
        if g.status_freshness == FreshnessLevel.OK:
            self.live.setText(f'現在：{g.rtk_state}　衛星{g.num_satellites}　HDOP {g.hdop:.2f}　補正齢 {g.correction_age_s:.1f}秒\n'
                              '走行中のFIX率・途絶・再FIX時間は保存ログの車輪速度と合わせて集計します。')
        else:
            self.live.setText('RTK情報が未受信または古い状態です。現在のFIXとは判定しません。')
        b = snapshot.bag_state
        self.bag_status.setText(f'ログ：{b.state}　{b.elapsed_s:.0f}秒　{b.size_bytes/1024**2:.0f} MB\n{b.message}')
        recording = b.state in ('STARTING', 'RECORDING', 'STOPPING')
        self.stop_record.setEnabled(b.state in ('STARTING', 'RECORDING'))
        survey = snapshot.survey_state
        if survey.get('connected') and survey.get('directory'):
            candidate = Path(survey['directory']).parent/'session'
            if (candidate/'session.yaml').is_file():
                self.paths['session'].setText(str(candidate))
        self.record.setEnabled(bool(survey.get('connected')) and not recording)
        if b.state == 'SAVED' and b.output and b.output != getattr(self, '_last_saved', None):
            self.paths['bag'].setText(b.output); self._last_saved = b.output
        self.rtk.setEnabled(not recording and not self.busy)
        self.mapping.setEnabled(not recording and not self.busy)
        self.prepare.setEnabled(not recording and not self.busy)

    def _run(self, operation):
        if self.busy:
            return
        if operation == 'widths' and (not self.review.isChecked() or not self.route_result):
            return
        self.review.setChecked(False)
        if operation == 'route':
            self.route_result = None
            self.preview.clear()
        args = ['-u', '-m', 'icart_mapping.park_workflow', operation, '--output-root',
                str(Path(self.paths['root'].text()).expanduser()/'results')]
        if operation == 'rtk':
            args += ['--bag', self.paths['bag'].text()]
        elif operation == 'widths':
            args += ['--source-result', self.route_result]
        elif operation == 'route':
            args += ['--map', str(Path(self.paths['map'].text())/'map_manifest.json'),
                     '--session', self.paths['session'].text()]
        self._output = ''; self._operation = operation
        self.process = QtCore.QProcess(self)
        self.process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.process.start(sys.executable, args)
        self.status.setText('解析中… 元ログ・地図は変更しません。')
        self._controls(True)

    def _controls(self, running):
        for widget in (self.rtk, self.mapping, self.route, self.open_route, self.check):
            widget.setEnabled(not running)
        self.cancel.setEnabled(running)
        self.apply_route.setEnabled(not running and self.route_result is not None and self.review.isChecked())
        self.widths.setEnabled(not running and self.route_result is not None and self.review.isChecked())

    def _read(self):
        self._output += bytes(self.process.readAllStandardOutput()).decode('utf-8', errors='replace')
        self._output = self._output[-24000:]

    def _error(self, error):
        if error == QtCore.QProcess.FailedToStart:
            self.status.setText('解析を起動できません：'+self.process.errorString()); self._controls(False)

    def _finished(self, code, _status):
        self._read(); self._controls(False)
        if code != 0:
            self.status.setText('解析が完了しませんでした：\n'+self._output[-1600:]); return
        try:
            result = json.loads(self._output.strip().splitlines()[-1])
            if self._operation == 'check':
                self.status.setText('地図作成環境：問題なし（実ログの成立性は未評価）' if not result['issues'] else
                    '地図作成の前に解消が必要です：\n'+'\n'.join(result['issues']))
                return
            output = Path(result['output'])
            if self._operation == 'rtk':
                s = json.loads((output/'rtk_summary.json').read_text())
                parts = []
                for key, label in [('moving', '走行中'), ('stopped', '停止中'), ('motion_unknown', '移動不明')]:
                    g = s['groups'][key]
                    rate = f"{g['fix_percent']:.1f}%" if g['fix_percent'] is not None else '対象なし'
                    parts.append(f"{label} {g['duration_s']:.1f}秒：FIX {rate}、RTK不明 {g['unknown_s']:.1f}秒、補正齢>1.5秒 {g['correction_stale_s']:.1f}秒")
                parts.append('FIX未確認' if s.get('first_fix_s') is None else f"初回FIX：記録開始から{s['first_fix_s']:.1f}秒")
                self.status.setText('\n'.join(parts)+f"\n最長FIX離脱（情報途絶含む）{s['max_fix_loss_s']:.1f}秒。走行判定 ≥0.1m/s。\n保存先：{output}")
                self._image(output/'rtk_overview.png')
            else:
                self.load_route_result(output)
        except Exception as error:
            self.status.setText('結果を読めません：'+str(error))

    def _image(self, path):
        pixmap = QtGui.QPixmap(str(path))
        self.preview.setPixmap(pixmap.scaled(1050, 420, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))

    def _open_route(self):
        directory = QtWidgets.QFileDialog.getExistingDirectory(self, 'route_review.jsonのある結果フォルダ', self.paths['root'].text())
        if directory:
            try:
                self.load_route_result(Path(directory))
            except Exception as error:
                self.status.setText(str(error))

    def load_route_result(self, output):
        self.review.setChecked(False); self.route_result = None
        route, data = validate_route_result(output)
        self.route_result = str(output)
        count = sum(r['left'] > 0 or r['right'] > 0 for r in data['candidates'])
        width_note = '確認した幅候補を採用済み。' if data['widths_applied'] else '回避幅は左右0で保存。候補採用は確認後の任意操作です。'
        self.status.setText(f"ルート {route['count']}点／空き空間候補あり {count}点。青：ルート、緑：観測に基づく幅候補。\n"+
            width_note+'未知・芝生・段差・現地障害物を確認してください。\n'+str(output))
        self._image(Path(output)/'route_overview.png')

    def _apply_route(self):
        if not self.review.isChecked() or not self.route_result or self.busy:
            return
        try:
            route, data = validate_route_result(self.route_result)
            self.route_requested.emit(route['directory'], data['map_manifest'])
        except Exception as error:
            self.review.setChecked(False); self.status.setText(str(error))

    def shutdown(self):
        if self.busy:
            self.process.terminate()
            if not self.process.waitForFinished(1500):
                self.process.kill(); self.process.waitForFinished(1000)
        self._controls(False)
