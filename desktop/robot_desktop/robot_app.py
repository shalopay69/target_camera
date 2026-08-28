import socket
import struct
import sys
import time

import cv2
import numpy as np
import time
from collections import deque

from terminal_widgets import TerminalManager
from startup_manager import StartupManager

from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QLabel,
    QMainWindow,
    QSizePolicy,
    QWidget,
)


# ============================================================
# WSL -> WINDOWS ФИНАЛЬНЫЙ YOLO/HUD МОСТ
# ============================================================

HOST = "127.0.0.1"
PORT = 5001
HEADER_SIZE = 20


# ============================================================
# ПРИЁМ ГОТОВОГО YOLO/HUD-ПОТОКА
# ============================================================

class VisionBridgeClient(QThread):

    frame_received = Signal(object)
    connection_changed = Signal(bool)

    def __init__(self):
        super().__init__()

        self.running = True
        self.sock = None

    # --------------------------------------------------------
    # ПОЛУЧИТЬ РОВНО N БАЙТ
    # --------------------------------------------------------

    def recv_exact(self, size):

        data = bytearray()

        while (
            self.running
            and len(data) < size
        ):

            try:

                chunk = self.sock.recv(
                    size - len(data)
                )

            except socket.timeout:
                continue

            if not chunk:
                return None

            data.extend(
                chunk
            )

        if len(data) != size:
            return None

        return bytes(
            data
        )

    # --------------------------------------------------------
    # ДЕКОДИРОВАНИЕ КАДРА
    # --------------------------------------------------------

    def decode_frame(
        self,
        payload,
        width,
        height,
        step,
        encoding,
    ):

        """
        Формат encoding совпадает с
        vision_tcp_bridge.py:

        0 = bgr8
        1 = rgb8
        2 = bgra8
        3 = rgba8
        """

        if encoding in (0, 1):

            channels = 3

        elif encoding in (2, 3):

            channels = 4

        else:

            print(
                f"Unknown encoding: "
                f"{encoding}"
            )

            return None

        required_size = (
            height * step
        )

        if len(payload) < required_size:
            return None

        raw = np.frombuffer(
            payload,
            dtype=np.uint8,
            count=required_size,
        )

        rows = raw.reshape(
            height,
            step,
        )

        frame = rows[
            :,
            :width * channels
        ].reshape(
            height,
            width,
            channels,
        )

        # Qt получает RGB.
        if encoding == 0:

            frame = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2RGB,
            )

        elif encoding == 1:

            frame = frame.copy()

        elif encoding == 2:

            frame = cv2.cvtColor(
                frame,
                cv2.COLOR_BGRA2RGB,
            )

        elif encoding == 3:

            frame = cv2.cvtColor(
                frame,
                cv2.COLOR_RGBA2RGB,
            )

        return frame

    # --------------------------------------------------------
    # THREAD
    # --------------------------------------------------------

    def run(self):

        while self.running:

            try:

                print(
                    f"Connecting to WSL YOLO bridge "
                    f"{HOST}:{PORT}..."
                )

                self.sock = (
                    socket.create_connection(
                        (HOST, PORT),
                        timeout=2.0,
                    )
                )

                self.sock.settimeout(
                    1.0
                )

                print(
                    "WSL YOLO bridge connected"
                )

                self.connection_changed.emit(
                    True
                )

                while self.running:

                    # =========================================
                    # 20-БАЙТНЫЙ ЗАГОЛОВОК
                    # =========================================

                    header = self.recv_exact(
                        HEADER_SIZE
                    )

                    if header is None:
                        break

                    (
                        width,
                        height,
                        step,
                        encoding,
                        payload_len,
                    ) = struct.unpack(
                        "!IIIII",
                        header,
                    )

                    # =========================================
                    # ЗАЩИТА ОТ ПОВРЕЖДЁННОГО ПАКЕТА
                    # =========================================

                    if (
                        width <= 0
                        or height <= 0
                        or width > 10000
                        or height > 10000
                        or payload_len <= 0
                        or payload_len
                        > 200_000_000
                    ):

                        raise RuntimeError(
                            "Invalid video frame "
                            "header"
                        )

                    # =========================================
                    # ГОТОВЫЕ ПИКСЕЛИ YOLO/HUD-КАДРА
                    # =========================================

                    payload = self.recv_exact(
                        payload_len
                    )

                    if payload is None:
                        break

                    frame = self.decode_frame(
                        payload,
                        width,
                        height,
                        step,
                        encoding,
                    )

                    if frame is not None:

                        self.frame_received.emit(
                            frame
                        )

            except (
                ConnectionRefusedError,
                ConnectionResetError,
                ConnectionAbortedError,
                OSError,
                RuntimeError,
            ) as error:

                if self.running:

                    print(
                        "Bridge disconnected: "
                        f"{error}"
                    )

            finally:

                self.connection_changed.emit(
                    False
                )

                if self.sock is not None:

                    try:

                        self.sock.close()

                    except OSError:
                        pass

                    self.sock = None

            # Если Vision Bridge ещё не готов —
            # автоматически пытаемся снова.
            if self.running:

                time.sleep(
                    0.5
                )

    # --------------------------------------------------------
    # STOP
    # --------------------------------------------------------

    def stop(self):

        self.running = False

        if self.sock is not None:

            try:

                self.sock.shutdown(
                    socket.SHUT_RDWR
                )

            except OSError:
                pass

        self.wait()


# ============================================================
# ВИДЕОПАНЕЛЬ
# ============================================================

class VideoPanel(QLabel):

    def __init__(self):
        super().__init__()

        self.pixmap_original = None

        self.setAlignment(
            Qt.AlignmentFlag.AlignCenter
        )

        self.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Expanding,
        )

        self.setMinimumSize(
            320,
            240,
        )

        self.setText(
            "Waiting for WSL YOLO stream..."
        )

        self.setStyleSheet("""
            QLabel {
                background: #000000;
                color: #777777;
                font-size: 15px;
            }
        """)

        self._frame_times = deque()
        self._last_fps_update = 0.0

        self.fps_label = QLabel("FPS: --", self)
        self.fps_label.setStyleSheet("""
            QLabel {
                background-color: rgba(0, 0, 0, 160);
                color: white;
                font-size: 14px;
                font-weight: bold;
                padding: 4px 7px;
                border-radius: 4px;
            }
        """)
        self.fps_label.adjustSize()
        self.fps_label.move(10, 10)
        self.fps_label.raise_()

    # --------------------------------------------------------
    # НОВЫЙ КАДР
    # --------------------------------------------------------

    def set_frame(
        self,
        frame,
    ):

        height, width, channels = (
            frame.shape
        )

        bytes_per_line = (
            width * channels
        )

        image = QImage(
            frame.data,
            width,
            height,
            bytes_per_line,
            QImage.Format.Format_RGB888,
        ).copy()

        if not getattr(
            self,
            "_pipeline_capture_app_done",
            False,
        ):
            from pathlib import Path

            capture_root = (
                Path.home() /
                "robot_logs" /
                "video_pipeline_capture"
            )

            bridge_capture = (
                capture_root /
                "01_bridge_raw.jpg"
            )

            app_capture = (
                capture_root /
                "02_app_input.png"
            )

            if (
                bridge_capture.exists() and
                not app_capture.exists()
            ):
                capture_root.mkdir(
                    parents=True,
                    exist_ok=True,
                )

                if image.save(
                    str(app_capture)
                ):
                    self._pipeline_capture_app_done = True

                    print(
                        "PIPELINE CAPTURE: "
                        "APP INPUT SAVED | "
                        f"{width}x{height} | "
                        f"{app_capture}",
                        flush=True,
                    )

        self.pixmap_original = (
            QPixmap.fromImage(
                image
            )
        )

        self.update_video_size()

        # Кадр уже дошёл до финального Windows-видеовиджета.
        # Считаем именно фактический FPS, который видит пользователь.
        self.update_fps()

    # --------------------------------------------------------
    # МАСШТАБИРОВАНИЕ
    # --------------------------------------------------------

    def update_video_size(self):

        if self.pixmap_original is None:
            return

        scaled = (
            self.pixmap_original.scaled(
                self.size(),
                Qt.AspectRatioMode
                .KeepAspectRatio,
                Qt.TransformationMode
                .SmoothTransformation,
            )
        )

        self.setPixmap(
            scaled
        )

        if not getattr(
            self,
            "_pipeline_capture_widget_done",
            False,
        ):
            from pathlib import Path

            capture_root = (
                Path.home() /
                "robot_logs" /
                "video_pipeline_capture"
            )

            app_capture = (
                capture_root /
                "02_app_input.png"
            )

            widget_capture = (
                capture_root /
                "03_widget_render.png"
            )

            if (
                app_capture.exists() and
                not widget_capture.exists()
            ):
                if scaled.save(
                    str(widget_capture)
                ):
                    self._pipeline_capture_widget_done = True

                    print(
                        "PIPELINE CAPTURE: "
                        "WIDGET RENDER SAVED | "
                        f"{scaled.width()}x"
                        f"{scaled.height()} | "
                        f"{widget_capture}",
                        flush=True,
                    )

    def resizeEvent(
        self,
        event,
    ):

        super().resizeEvent(
            event
        )

        self.update_video_size()

    def update_fps(self):
        now = time.monotonic()

        self._frame_times.append(now)

        # Оставляем только кадры за последнюю секунду
        while self._frame_times and now - self._frame_times[0] > 1.0:
            self._frame_times.popleft()

        # Обновлять текст 4 раза в секунду достаточно
        if now - self._last_fps_update < 0.25:
            return

        self._last_fps_update = now

        if len(self._frame_times) >= 2:
            duration = self._frame_times[-1] - self._frame_times[0]

            if duration > 0:
                fps = (len(self._frame_times) - 1) / duration
                self.fps_label.setText(f"FPS: {fps:.1f}")
                self.fps_label.adjustSize()


# ============================================================
# ОСНОВНОЕ ОКНО
# ============================================================

class RobotApp(QMainWindow):

    def __init__(self):
        super().__init__()

        self.setWindowTitle(
            "Robot Control — starting..."
        )

        self.resize(
            1600,
            900,
        )

        self.setMinimumSize(
            1000,
            650,
        )

        self.setStyleSheet("""
            QMainWindow {
                background: #101010;
            }

            QFrame {
                background: #161616;
                border: 1px solid #252525;
            }
        """)

        # ====================================================
        # CENTRAL WIDGET
        # ====================================================

        central = QWidget()

        self.setCentralWidget(
            central
        )

        grid = QGridLayout(
            central
        )

        grid.setContentsMargins(
            8,
            8,
            8,
            8,
        )

        grid.setSpacing(
            8
        )

        # ====================================================
        # ЛЕВЫЙ ВЕРХ — YOLO/HUD VIDEO
        # ====================================================

        self.video = VideoPanel()

        grid.addWidget(
            self.video,
            0,
            0,
        )

        # ====================================================
        # ПРАВЫЙ ВЕРХ — БУДУЩАЯ МОДЕЛЬ РОБОТА
        # ====================================================

        model_placeholder = QFrame()

        grid.addWidget(
            model_placeholder,
            0,
            1,
        )

        # ====================================================
        # ЛЕВЫЙ НИЗ — TERMINALS
        # ====================================================

        self.terminals = (
            TerminalManager()
        )

        grid.addWidget(
            self.terminals,
            1,
            0,
        )

        # ====================================================
        # ПРАВЫЙ НИЗ — ПОКА ПУСТО
        # ====================================================

        terminal_right_placeholder = (
            QFrame()
        )

        grid.addWidget(
            terminal_right_placeholder,
            1,
            1,
        )

        # ====================================================
        # РАЗМЕРЫ 2x2
        # ====================================================

        grid.setColumnStretch(
            0,
            1,
        )

        grid.setColumnStretch(
            1,
            1,
        )

        grid.setRowStretch(
            0,
            1,
        )

        grid.setRowStretch(
            1,
            1,
        )

        # ====================================================
        # ДВА РУЧНЫХ TERMINAL CARD
        #
        # Возвращаем тот интерфейс,
        # который у нас уже работал.
        # ====================================================

        self.terminals.add_terminal(
            "WSL"
        )

        self.terminals.add_terminal(
            "PowerShell"
        )

        # ====================================================
        # STARTUP MANAGER
        #
        # Он будет создавать дополнительные
        # ProcessCard и последовательно запускать:
        #
        # Camera Publisher
        # USB Bridge
        # YOLO
        # Target Selector
        # HUD Renderer
        # Vision Bridge
        # ====================================================

        self.startup_manager = (
            StartupManager(
                self.terminals,
                self,
            )
        )

        # ====================================================
        # WINDOWS CLIENT ДЛЯ ФИНАЛЬНОГО HUD
        # ====================================================

        self.bridge = (
            VisionBridgeClient()
        )

        self.bridge.frame_received.connect(
            self.video.set_frame
        )

        self.bridge.connection_changed.connect(
            self.on_connection_changed
        )

        # ====================================================
        # ЗАПУСК
        # ====================================================

        print(
            "[APP] Starting automatic "
            "robot pipeline"
        )

        # Сначала запускаем ROS/USB цепочку.
        self.startup_manager.start()

        # Клиент сразу начинает ждать :5001.
        # Если bridge ещё не существует,
        # он просто переподключается каждые 0.5 сек.
        self.bridge.start()

    # ========================================================
    # СОСТОЯНИЕ ФИНАЛЬНОГО VIDEO BRIDGE
    # ========================================================

    def on_connection_changed(
        self,
        connected,
    ):

        if connected:

            self.setWindowTitle(
                "Robot Control — "
                "YOLO connected"
            )

        else:

            self.setWindowTitle(
                "Robot Control — "
                "waiting for WSL"
            )

        # ====================================================
        # ВАЖНО:
        #
        # Vision Bridge получает READY только
        # когда Robot Control действительно
        # подключился к TCP :5001.
        # ====================================================

        if hasattr(
            self,
            "startup_manager",
        ):

            self.startup_manager.set_vision_connected(
                connected
            )

    # ========================================================
    # ЗАКРЫТИЕ ПРИЛОЖЕНИЯ
    # ========================================================

    def closeEvent(
        self,
        event,
    ):

        # Останавливаем все TerminalCard
        # и ProcessCard.
        self.terminals.shutdown_all()

        # Останавливаем поток TCP video client.
        self.bridge.stop()

        event.accept()


# ============================================================
# START
# ============================================================

if __name__ == "__main__":

    app = QApplication(
        sys.argv
    )

    window = RobotApp()

    window.show()

    sys.exit(
        app.exec()
    )