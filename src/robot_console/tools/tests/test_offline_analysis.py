"""解析の入力固定、未確認結果の拒否、通常タブからの導線。"""
import pytest
from PyQt5 import QtGui, QtWidgets
from robot_console.ui_qt.widgets import offline_analysis_dialog as module
from robot_console.ui_qt.main_window import MainWindow
from robot_console.core.snapshot_model import ConsoleSnapshot
from robot_console.core.bag_recorder import BagState


@pytest.fixture
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_analysis_is_reached_from_regular_tabs_and_active_log_cannot_be_analysed(app):
    window = MainWindow()
    calls = []
    window._open_analysis = lambda *args: calls.append(args)
    window.update_snapshot(ConsoleSnapshot(bag_state=BagState(state='SAVED', output='/saved/bag')))
    window.recording_tab.rtk_analysis_button.click()
    assert calls == [('rtk', '/saved/bag')]
    window.update_snapshot(ConsoleSnapshot(bag_state=BagState(state='RECORDING', output='/active/bag')))
    assert not window.recording_tab.rtk_analysis_button.isEnabled()
    window.map_creation_tab.route_generation_requested.emit('/map/map_manifest.json')
    assert calls[-1] == ('route', '/map/map_manifest.json')
    assert '公園テスト' not in [window.tab_widget.tabText(i) for i in range(window.tab_widget.count())]
    window.close()


def test_route_adoption_requires_review_and_rechecks_changed_files(app, tmp_path, monkeypatch):
    dialog = module.OfflineAnalysisDialog('route')
    image = QtGui.QPixmap(100, 100)
    image.fill(QtGui.QColor('white'))
    image.save(str(tmp_path/'route_overview.png'))
    def validate(path):
        return dict(directory=str(tmp_path/'route'), count=2), dict(
            map_manifest='/map/map_manifest.json', widths_applied=False)
    monkeypatch.setattr(module, 'validate_route_result', validate)
    dialog.load_result(tmp_path)
    assert not dialog.apply_button.isEnabled()
    calls = []
    dialog.route_selected.connect(lambda *args: calls.append(args))
    dialog.apply_result()
    assert calls == []
    dialog.review.setChecked(True)
    dialog.apply_result()
    assert calls == [(str(tmp_path/'route'), '/map/map_manifest.json')]
    def changed(path):
        raise ValueError('確認時から変更')
    monkeypatch.setattr(module, 'validate_route_result', changed)
    dialog.apply_result()
    assert len(calls) == 1
    assert not dialog.review.isChecked()
    dialog.close()


def test_rtk_input_must_be_saved_and_output_must_not_be_inside_input(app, tmp_path):
    dialog = module.OfflineAnalysisDialog('rtk', str(tmp_path))
    dialog.output_root.setText(str(tmp_path/'output'))
    dialog.run('rtk')
    assert dialog.process is None
    assert '入力データの中' in dialog.status.text()
    dialog.output_root.setText(str(tmp_path.parent/'output'))
    dialog.run('rtk')
    assert dialog.process is None
    assert '保存完了' in dialog.status.text()
    dialog.close()


def test_missing_route_preview_cannot_be_approved(app, tmp_path, monkeypatch):
    dialog = module.OfflineAnalysisDialog('route')
    monkeypatch.setattr(module, 'validate_route_result', lambda path: (
        dict(directory=str(tmp_path/'route'), count=2), dict(widths_applied=False)))
    with pytest.raises(ValueError, match='俯瞰画像'):
        dialog.load_result(tmp_path)
    assert dialog.route_result is None
    assert not dialog.apply_button.isEnabled()
    dialog.close()


def test_closed_analysis_dialogs_are_released_and_all_open_dialogs_close(app):
    window = MainWindow()
    first = window._open_analysis('rtk', '')
    second = window._open_analysis('rtk', '')
    assert len(window._analysis_dialogs) == 2
    first.close()
    assert window._analysis_dialogs == [second]
    third = window._open_analysis('rtk', '')
    window.close()
    assert window._analysis_dialogs == []


def test_reject_stops_analysis_process_and_owned_cancel_timer(app):
    import sys
    from PyQt5 import QtCore
    dialog = module.OfflineAnalysisDialog('rtk')
    dialog.process = QtCore.QProcess(dialog)
    dialog.process.start(sys.executable, ['-c', 'import time; time.sleep(20)'])
    assert dialog.process.waitForStarted(2000)
    dialog.cancel()
    dialog.reject()
    assert not dialog.busy
    assert not dialog._kill_timer.isActive()
