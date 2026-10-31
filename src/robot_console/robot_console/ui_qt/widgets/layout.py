"""実寸の文字と操作部品を保つページレイアウト。"""
from PyQt5 import QtWidgets


def make_scrollable(page):
    """ページの公開APIとshowEventを保ち、内容だけをスクロール可能にする。"""
    content = QtWidgets.QWidget()
    content.setLayout(page.layout())
    scroll = QtWidgets.QScrollArea(page)
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
    scroll.setWidget(content)
    layout = QtWidgets.QVBoxLayout(page)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.addWidget(scroll)
    return scroll


CONSOLE_STYLE = '''
QMainWindow, QTabWidget::pane { background: #f2f5f8; }
QWidget { color: #203047; }
QGroupBox { background: #ffffff; border: 1px solid #d8e0e8;
    border-radius: 8px; margin-top: 13px; padding: 6px 6px 4px; }
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px; }
QTabWidget::pane { border: 0; }
QTabBar::tab { padding: 10px 14px; background: #e8edf2; color: #53657a; }
QTabBar::tab:selected { background: #ffffff; color: #135c79; border-bottom: 3px solid #167b99; }
QPushButton, QToolButton { background: #ffffff; border: 1px solid #b9c8d6;
    border-radius: 5px; padding: 7px 12px; min-height: 22px; }
QPushButton:hover, QToolButton:hover { background: #eaf3f7; border-color: #167b99; }
QPushButton:pressed { background: #d3e7ee; }
QPushButton:disabled { color: #8996a5; background: #edf1f4; border-color: #dce3ea; }
QPushButton[primary="true"] { background: #176c89; color: white; border-color: #176c89; font-weight: bold; }
QPushButton[primary="true"]:disabled { background: #e3eaf0; color: #7a8998; border-color: #dce3ea; }
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox { padding: 5px; min-height: 22px;
    border: 1px solid #b9c8d6; border-radius: 4px; background: white; }
QLineEdit:read-only { background: #f2f5f8; }
QLabel[metric="true"] { font-size: 24px; font-weight: bold; }
QLabel[muted="true"] { color: #62758a; }
QScrollArea { border: none; }
QToolTip { background: white; color: #203047; border: 1px solid #b9c8d6; }
'''
