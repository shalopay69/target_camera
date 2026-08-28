#!/usr/bin/env python3

import sys
from pathlib import Path

from PySide6.QtCore import (
    QObject,
    QProcess,
    QTimer,
)


class StartupManager(QObject):

    def __init__(
        self,
        terminal_manager,
        parent=None,
    ):
        super().__init__(parent)

        self.terminals = (
            terminal_manager
        )

        self.camera_card = None
        self.usb_card = None
        self.yolo_card = None
        self.selector_card = None
        self.hud_card = None
        self.vision_card = None

        self.usb_log = ""

        self.vision_connected = False

    # ========================================================
    # COMMON ROS ENVIRONMENT
    # ========================================================

    def ros_command(
        self,
        command,
    ):

        return (
            "source /opt/ros/jazzy/setup.bash && "
            "source ~/robot_ws/.venv/bin/activate && "
            "source ~/robot_ws/install/setup.bash && "
            "export ROS_DOMAIN_ID=17 && "
            "export RMW_IMPLEMENTATION="
            "rmw_cyclonedds_cpp && "
            "export RCUTILS_COLORIZED_OUTPUT=0 && "
            "export RCUTILS_LOGGING_BUFFERED_STREAM=0 && "
            "export PYTHONUNBUFFERED=1 && "
            + command
        )

    def start_wsl_process(
        self,
        card,
        command,
    ):

        card.start_process(
            "wsl.exe",
            [
                "--",
                "bash",
                "--noprofile",
                "--norc",
                "-c",
                self.ros_command(
                    command
                ),
            ],
        )

    # ========================================================
    # START PIPELINE
    # ========================================================

    def start(self):

        print(
            "[AUTO] Starting robot vision"
        )

        QTimer.singleShot(
            250,
            self.start_camera_publisher,
        )

    # ========================================================
    # 1. CAMERA PUBLISHER
    # ========================================================

    def start_camera_publisher(self):

        print(
            "[AUTO] Camera Publisher"
        )

        self.camera_card = (
            self.terminals.add_process(
                "WSL В· Camera Publisher"
            )
        )

        self.start_wsl_process(
            self.camera_card,
            (
                "echo '[AUTO] Starting "
                "tcp_camera_publisher' && "
                "exec ros2 run "
                "robot_vision "
                "tcp_camera_publisher"
            ),
        )

        # Р—РґРµСЃСЊ РќР• Р¶РґС‘Рј С‚РµРєСЃС‚Р° QProcess.
        # РџСЂРѕРІРµСЂСЏРµРј РЅРµРїРѕСЃСЂРµРґСЃС‚РІРµРЅРЅРѕ,
        # С‡С‚Рѕ WSL СЂРµР°Р»СЊРЅРѕ СЃР»СѓС€Р°РµС‚ TCP 5000.
        self.probe_camera_port()

    def probe_camera_port(
        self,
        attempt=0,
    ):

        if attempt >= 40:

            self.camera_card.set_error(
                "[AUTO] TCP 5000 did not open"
            )

            return

        probe = QProcess(
            self
        )

        def finished(
            exit_code,
            exit_status,
        ):

            probe.deleteLater()

            if exit_code == 0:

                print(
                    "[AUTO] Camera Publisher READY"
                )

                self.camera_card.set_ready()

                QTimer.singleShot(
                    150,
                    self.start_usb_bridge,
                )

                return

            QTimer.singleShot(
                250,
                lambda:
                self.probe_camera_port(
                    attempt + 1
                ),
            )

        probe.finished.connect(
            finished
        )

        probe.start(
            "wsl.exe",
            [
                "--",
                "bash",
                "--noprofile",
                "--norc",
                "-c",
                (
                    "ss -ltn | "
                    "grep -q ':5000'"
                ),
            ],
        )

    # ========================================================
    # 2. WINDOWS USB BRIDGE
    # ========================================================

    def start_usb_bridge(self):

        print(
            "[AUTO] Windows USB Bridge"
        )

        self.usb_card = (
            self.terminals.add_process(
                "Windows В· USB Bridge"
            )
        )

        self.usb_card.output_received.connect(
            self.on_usb_output
        )

        bridge_path = Path(
            r"C:\Users\Arsenii\Documents"
            r"\PlatformIO\Projects"
            r"\camera_test"
            r"\windows_usb_bridge.py"
        )

        python_executable = Path(
            sys.executable
        )

        if (
            python_executable
            .name
            .lower()
            == "pythonw.exe"
        ):

            python_executable = (
                python_executable
                .with_name(
                    "python.exe"
                )
            )

        self.usb_card.start_process(
            str(
                python_executable
            ),
            [
                "-u",
                str(
                    bridge_path
                ),
            ],
            working_directory=str(
                bridge_path.parent
            ),
        )

    def on_usb_output(
        self,
        text,
    ):

        self.usb_log += text

        self.usb_log = (
            self.usb_log[-12000:]
        )

        if (
            "RAW BRIDGE STARTED"
            not in self.usb_log
        ):
            return

        if (
            self.usb_card
            .status_label
            .text()
            == "READY"
        ):
            return

        print(
            "[AUTO] USB Bridge READY"
        )

        self.usb_card.set_ready()

        QTimer.singleShot(
            150,
            self.start_yolo,
        )

    # ========================================================
    # 3. YOLO
    # ========================================================

    def start_yolo(self):

        print(
            "[AUTO] YOLO"
        )

        self.yolo_card = (
            self.terminals.add_process(
                "WSL В· YOLO Detector"
            )
        )

        self.start_wsl_process(
            self.yolo_card,
            (
                "exec ~/robot_ws/.venv/bin/python -u -c "
                "'from robot_vision.yolo_detector_node "
                "import main; main()'"
            ),
        )

        self.probe_ros_node(
            "/yolo_detector",
            self.yolo_ready,
            self.yolo_card,
            max_attempts=80,
        )

    def yolo_ready(self):

        print(
            "[AUTO] YOLO READY"
        )

        self.yolo_card.set_ready()

        QTimer.singleShot(
            150,
            self.start_selector,
        )

        # ========================================================
    # 4. TARGET SELECTOR
    # ========================================================

    def start_selector(self):

        print(
            "[AUTO] Target Selector"
        )

        self.selector_card = (
            self.terminals.add_process(
                "WSL В· Target Selector"
            )
        )

        self.start_wsl_process(
            self.selector_card,
            (
                "exec ros2 run "
                "robot_vision "
                "target_selector"
            ),
        )

        self.probe_ros_node(
            "/target_selector",
            self.selector_ready,
            self.selector_card,
            max_attempts=40,
        )

    def selector_ready(self):

        print(
            "[AUTO] Target Selector READY"
        )

        self.selector_card.set_ready()

        QTimer.singleShot(
            150,
            self.start_hud,
        )

    # ========================================================
    # 5. HUD RENDERER
    # ========================================================

    def start_hud(self):

        print(
            "[AUTO] HUD Renderer"
        )

        self.hud_card = (
            self.terminals.add_process(
                "WSL В· HUD Renderer"
            )
        )

        self.start_wsl_process(
            self.hud_card,
            (
                "exec ros2 run "
                "robot_vision "
                "hud_renderer"
            ),
        )

        self.probe_ros_node(
            "/hud_renderer",
            self.hud_ready,
            self.hud_card,
            max_attempts=40,
        )

    def hud_ready(self):

        print(
            "[AUTO] HUD Renderer READY"
        )

        # HUD ?????? ????????????:
        # 1) ROS HUD renderer
        # 2) TCP server :5001 ??? Windows.
        #
        # ?????????? vision_tcp_bridge.py ?????? ???.
        self.vision_card = self.hud_card

        # Windows ??? ???????????? ? :5001 ??? ?? ????,
        # ??? ROS probe ????? ??????? hud_ready().
        if self.vision_connected:
            self.set_vision_connected(
                True
            )
        else:
            self.vision_card.status_label.setText(
                "WAITING"
            )

            print(
                "[AUTO] Waiting for Windows "
                "on HUD TCP :5001"
            )

    # ========================================================
    # ROS NODE PROBE
    # ========================================================

    def probe_ros_node(
        self,
        node_name,
        on_ready,
        card,
        attempt=0,
        max_attempts=40,
    ):

        if attempt >= max_attempts:

            card.set_error(
                (
                    "[AUTO] ROS node not found: "
                    + node_name
                )
            )

            return

        probe = QProcess(
            self
        )

        def finished(
            exit_code,
            exit_status,
        ):

            probe.deleteLater()

            if exit_code == 0:

                on_ready()

                return

            QTimer.singleShot(
                300,
                lambda:
                self.probe_ros_node(
                    node_name,
                    on_ready,
                    card,
                    attempt + 1,
                    max_attempts,
                ),
            )

        probe.finished.connect(
            finished
        )

        check_command = (
            self.ros_command(
                (
                    "timeout 6s ros2 node list "
                    "--no-daemon --spin-time 2 "
                    "2>/dev/null | "
                    "grep -Fxq "
                    f"'{node_name}'"
                )
            )
        )

        probe.start(
            "wsl.exe",
            [
                "--",
                "bash",
                "--noprofile",
                "--norc",
                "-c",
                check_command,
            ],
        )

    # ========================================================
    # ROBOT APP CONNECTION
    # ========================================================

    def set_vision_connected(
        self,
        connected,
    ):

        self.vision_connected = (
            connected
        )

        if self.vision_card is None:
            return

        if connected:

            self.vision_card.set_ready()

            append_text = (
                "\n[AUTO] Robot Control "
                "connected to YOLO/HUD stream\n"
            )

            self.vision_card.output.insertPlainText(
                append_text
            )

            print(
                "[AUTO] VISION ONLINE"
            )

        elif (
            self.vision_card
            .status_label
            .text()
            == "READY"
        ):

            self.vision_card.status_label.setText(
                "WAITING"
            )

