#!/usr/bin/env python3
"""Launch the standard rqt ImageView plugin with per-window geometry for this SITL session."""
import sys

from rqt_gui.main import Main


class Viewer(Main):
    def __init__(self, panel, both):
        super().__init__(settings_filename="inlet_" + panel)
        self.panel, self.both = panel, both

    def create_application(self, argv):
        app = super().create_application(argv)
        from python_qt_binding.QtCore import QTimer
        from python_qt_binding.QtGui import QCursor
        from python_qt_binding.QtWidgets import QMainWindow

        def place():
            windows = [w for w in app.topLevelWidgets() if isinstance(w, QMainWindow) and w.isVisible()]
            if not windows:
                return
            window = windows[0]
            screen = app.screenAt(QCursor.pos()) or app.primaryScreen()
            area = screen.availableGeometry()
            if self.both and area.height() >= 800:
                height = min(640, area.height() // 2 - 50)
                width = min(area.width() // 2, max(440, int((height - 90)*4/3)))
                x, y = area.right() - width - 12, area.top() + 32
                if self.panel == "debug":
                    y += area.height() // 2
            else:
                width = min(800, area.width() // 2 - 16)
                height = min(area.height() - 64, int(width * .75) + 94)
                x, y = area.right() - width - 12, area.top() + 32
                if self.both and self.panel == "raw":
                    x = area.left() + 8
            window.setGeometry(x, y, width, height)
            window.setWindowTitle("Inlet / " + ("RGB" if self.panel == "raw" else "QR tracking"))
            print("[rqt] %s %dx%d" % (self.panel, width, height), flush=True)

        QTimer.singleShot(800, place)
        return app


def arguments(parser):
    parser.add_argument("topic", nargs="?")


if __name__ == "__main__":
    topic, pane, group = sys.argv[1:]
    sys.exit(Viewer(pane, group == "both").main(
        [sys.argv[0], topic], standalone="rqt_image_view/ImageView", plugin_argument_provider=arguments))
