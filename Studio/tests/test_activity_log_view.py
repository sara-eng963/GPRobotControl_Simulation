"""Real Qt widget construction and event dispatch; no motor or serial I/O."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QCoreApplication, QEvent
from PySide6.QtWidgets import QApplication, QWidget

from robot_studio.modules.activity_log.view import ActivityLogView


def test_activity_log_widget_lifecycle():
    app = QApplication.instance() or QApplication([])
    assert ActivityLogView.event is QWidget.event
    widget = ActivityLogView()
    try:
        widget.show()
        app.processEvents()
        QCoreApplication.sendEvent(widget, QEvent(QEvent.Type.User))
        widget.append_event("PASS", "Initialized", "Node 2")
        widget.capture("> MODE_STATUS,42")
        widget.capture("STUDIO,3,42,MODE_STATE,1,0,0,0,12,0,1076,NONE")
        assert widget.table.topLevelItemCount() == 1
        widget.view_mode.setCurrentIndex(1)
        assert widget.table.topLevelItemCount() == 2
        widget.search.setText("MODE_STATUS")
        assert widget.table.topLevelItemCount() == 1
        widget.search.clear()
        widget.view_mode.setCurrentIndex(0)
        assert widget.table.topLevelItemCount() == 1
        app.processEvents()
    finally:
        widget.close()
        widget.deleteLater()
        app.processEvents()
