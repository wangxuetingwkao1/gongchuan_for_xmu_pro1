# -*- coding: utf-8 -*-
"""PID参考按钮的安全状态回归；不需要串口或硬件。"""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5 import QtWidgets

from pid_tuner import MainWindow


def test_pid_reference_is_invalidated_when_inputs_change():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = MainWindow()
    window.last_recommendation = {
        "primary_loop": "A",
        "angle": (22.5, 0.001, 0.3),
        "speed": (8.3, 0.25, 0.38),
        "source_angle": (25.0, 0.001, 0.3),
        "source_speed": (8.3, 0.25, 0.38),
        "changed": True,
        "blocked": False,
    }
    window.btn_apply_ref.setEnabled(True)

    window.ang[0].setValue(24.0)

    assert window.last_recommendation is None
    assert not window.btn_apply_ref.isEnabled()
    assert window.sp_target.maximum() == 20000.0
    window.chk_mm.setChecked(True)
    assert 164.0 < window.sp_target.maximum() < 165.0
    window.close()
    app.processEvents()
