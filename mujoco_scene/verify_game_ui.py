"""Exercise the actual game window and asynchronous solver. Use --trip for a full crossing."""

import argparse
import time

import numpy as np
from PySide6.QtCore import Qt, QEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from drive_app import DriveWindow
from stairs import Stage


def check_window(full_trip):
    app = QApplication([])
    window = DriveWindow()
    window.timer.stop()
    game = window.game

    def press(key):
        QTest.keyClick(window, key)

    try:
        window.show()
        app.processEvents()
        press(Qt.Key.Key_V)
        window.refresh()
        assert window.onboard and not window.optical.image.isNull()
        press(Qt.Key.Key_C)
        assert window.overhead and not window.onboard
        press(Qt.Key.Key_C)
        press(Qt.Key.Key_T)
        assert game.route
        press(Qt.Key.Key_Space)
        assert not game.route
        window.trip_button.click()
        for _ in range(800):
            game.drive(15)
            if game.active:
                break
        assert game.active
        press(Qt.Key.Key_Space)
        assert game.paused and game.future is None
        for _ in range(2):
            before = game.stairs.qpos.copy()
            press(Qt.Key.Key_T)
            assert not game.paused
            time.sleep(0.35)
            window.tick()
            assert not np.array_equal(game.stairs.qpos, before)
            app.sendEvent(window, QEvent(QEvent.Type.WindowDeactivate))
            assert game.paused and game.future is None
        press(Qt.Key.Key_T)
        if full_trip:
            deadline = time.monotonic() + 240
            observed = set()
            while game.active and not game.paused and time.monotonic() < deadline:
                time.sleep(0.045)
                window.tick()
                app.processEvents()
                if game.stairs.stage not in observed:
                    print(game.stairs.stage.name, game.stairs.frame[0], flush=True)
                    observed.add(game.stairs.stage)
            assert not game.active and game.stairs.done, game.status
            assert {Stage.HOOK, Stage.LOWER_REAR, Stage.LOWER_FRONT} <= observed
            assert game.stairs.frame[9:11].all() and not game.stairs.frame[11]
            QTest.keyPress(window, Qt.Key.Key_S)
            game.drive(200)
            QTest.keyRelease(window, Qt.Key.Key_S)
            assert game.flat.data.qpos[0] < 1.0
        window.reset()
        assert not game.active and game.future is None
        print("Camera, guidance, background physics, pause, focus loss, resume and reset passed.")
    finally:
        window.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trip", action="store_true")
    check_window(parser.parse_args().trip)
