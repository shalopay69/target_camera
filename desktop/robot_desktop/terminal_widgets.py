#!/usr/bin/env python3

import re

from PySide6.QtCore import (
    QProcess,
    Signal,
)

from PySide6.QtGui import (
    QTextCursor,
)

from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMenu,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QToolButton,
    QVBoxLayout,
    QWidget,
)


ANSI_ESCAPE = re.compile(
    r"""
    \x1B
    (?:
        [@-Z\\-_]
        |
        \[
        [0-?]*
        [ -/]*
        [@-~]
    )
    """,
    re.VERBOSE,
)


# ============================================================
# ОБЩИЕ ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ
# ============================================================

def clean_terminal_text(text):

    return ANSI_ESCAPE.sub(
        "",
        text,
    )


def append_output(
    widget,
    text,
):

    if not text:
        return

    text = clean_terminal_text(
        text
    )

    cursor = widget.textCursor()

    cursor.movePosition(
        QTextCursor.MoveOperation.End
    )

    cursor.insertText(
        text
    )

    widget.setTextCursor(
        cursor
    )

    widget.ensureCursorVisible()


# ============================================================
# РУЧНОЙ TERMINAL CARD
# ============================================================

class TerminalCard(QFrame):

    close_requested = Signal(object)

    def __init__(
        self,
        terminal_type,
        number,
        parent=None,
    ):
        super().__init__(parent)

        self.terminal_type = (
            terminal_type
        )

        self.number = number

        self.process = QProcess(
            self
        )

        self.process.setProcessChannelMode(
            QProcess.ProcessChannelMode.MergedChannels
        )

        self.process.readyReadStandardOutput.connect(
            self.read_output
        )

        self.process.started.connect(
            self.process_started
        )

        self.process.finished.connect(
            self.process_finished
        )

        self.build_ui()

        self.start_terminal()

    # --------------------------------------------------------
    # UI
    # --------------------------------------------------------

    def build_ui(self):

        self.setObjectName(
            "TerminalCard"
        )

        layout = QVBoxLayout(
            self
        )

        layout.setContentsMargins(
            0, 0, 0, 0
        )

        layout.setSpacing(
            0
        )

        # HEADER
        header = QFrame()

        header.setObjectName(
            "TerminalHeader"
        )

        header_layout = QHBoxLayout(
            header
        )

        header_layout.setContentsMargins(
            8, 4, 4, 4
        )

        self.title_label = QLabel(
            f"{self.terminal_type} "
            f"{self.number}"
        )

        header_layout.addWidget(
            self.title_label
        )

        header_layout.addStretch()

        self.collapse_button = QPushButton(
            "−"
        )

        self.collapse_button.setFixedSize(
            34,
            26,
        )

        self.collapse_button.clicked.connect(
            self.toggle_collapsed
        )

        header_layout.addWidget(
            self.collapse_button
        )

        self.close_button = QPushButton(
            "×"
        )

        self.close_button.setFixedSize(
            34,
            26,
        )

        self.close_button.clicked.connect(
            lambda:
            self.close_requested.emit(
                self
            )
        )

        header_layout.addWidget(
            self.close_button
        )

        layout.addWidget(
            header
        )

        # BODY
        self.body = QWidget()

        body_layout = QVBoxLayout(
            self.body
        )

        body_layout.setContentsMargins(
            5, 5, 5, 5
        )

        body_layout.setSpacing(
            4
        )

        self.output = QPlainTextEdit()

        self.output.setReadOnly(
            True
        )

        self.output.setMinimumHeight(
            105
        )

        self.output.setMaximumBlockCount(
            3000
        )

        body_layout.addWidget(
            self.output
        )

        self.command_input = QLineEdit()

        self.command_input.setPlaceholderText(
            "Enter command..."
        )

        self.command_input.returnPressed.connect(
            self.send_command
        )

        body_layout.addWidget(
            self.command_input
        )

        layout.addWidget(
            self.body
        )

        self.setStyleSheet("""
            QFrame#TerminalCard {
                background: #0b0b0b;
                border: 1px solid #303030;
                border-radius: 5px;
            }

            QFrame#TerminalHeader {
                background: #1b1b1b;
                border: none;
            }

            QLabel {
                color: #dddddd;
                font-size: 11px;
                font-weight: bold;
            }

            QPlainTextEdit {
                background: #080808;
                color: #d7d7d7;
                border: none;
                font-family: Consolas;
                font-size: 11px;
            }

            QLineEdit {
                background: #111111;
                color: #eeeeee;
                border: 1px solid #303030;
                padding: 5px;
                font-family: Consolas;
            }

            QPushButton {
                background: #292929;
                color: #dddddd;
                border: none;
                border-radius: 3px;
            }

            QPushButton:hover {
                background: #3a3a3a;
            }
        """)

    # --------------------------------------------------------
    # START
    # --------------------------------------------------------

    def start_terminal(self):

        if self.terminal_type == "PowerShell":

            self.process.setWorkingDirectory(
                r"C:\Users\Arsenii"
            )

            self.process.start(
                "powershell.exe",
                [
                    "-NoLogo",
                    "-NoProfile",
                    "-NoExit",
                ],
            )

        else:

            self.process.start(
                "wsl.exe",
                [
                    "--",
                    "bash",
                    "--noprofile",
                    "--norc",
                ],
            )

    def process_started(self):

        if self.terminal_type == "PowerShell":

            append_output(
                self.output,
                "[PowerShell started]\n",
            )

            self.process.write(
                (
                    "[Console]::OutputEncoding = "
                    "[System.Text.Encoding]::UTF8\n"
                ).encode()
            )

        else:

            append_output(
                self.output,
                "[WSL started]\n"
                "[Robot WSL environment loading...]\n",
            )

            commands = (
                "source /opt/ros/jazzy/setup.bash\n"
                "source ~/robot_ws/.venv/bin/activate\n"
                "source ~/robot_ws/install/setup.bash\n"
                "export ROS_DOMAIN_ID=17\n"
                "export RMW_IMPLEMENTATION="
                "rmw_cyclonedds_cpp\n"
                "echo '[Robot WSL ready]'\n"
            )

            self.process.write(
                commands.encode()
            )

    # --------------------------------------------------------
    # I/O
    # --------------------------------------------------------

    def read_output(self):

        data = (
            self.process
            .readAllStandardOutput()
            .data()
            .decode(
                "utf-8",
                errors="replace",
            )
        )

        append_output(
            self.output,
            data,
        )

    def send_command(self):

        command = (
            self.command_input
            .text()
            .strip()
        )

        if not command:
            return

        append_output(
            self.output,
            f"> {command}\n",
        )

        self.process.write(
            (
                command
                + "\n"
            ).encode()
        )

        self.command_input.clear()

    def process_finished(
        self,
        exit_code,
        exit_status,
    ):

        append_output(
            self.output,
            "\n[Terminal stopped]\n",
        )

    # --------------------------------------------------------
    # COLLAPSE
    # --------------------------------------------------------

    def toggle_collapsed(self):

        visible = (
            self.body.isVisible()
        )

        self.body.setVisible(
            not visible
        )

        self.collapse_button.setText(
            "+"
            if visible
            else "−"
        )

    # --------------------------------------------------------
    # CLOSE
    # --------------------------------------------------------

    def shutdown(self):

        if (
            self.process.state()
            != QProcess.ProcessState.NotRunning
        ):

            self.process.terminate()

            if not self.process.waitForFinished(
                800
            ):

                self.process.kill()

                self.process.waitForFinished(
                    500
                )


# ============================================================
# АВТОМАТИЧЕСКИЙ PROCESS CARD
# ============================================================

class ProcessCard(QFrame):

    close_requested = Signal(object)

    # StartupManager получает через этот Signal
    # весь реальный stdout/stderr процесса.
    output_received = Signal(str)

    def __init__(
        self,
        title,
        parent=None,
    ):
        super().__init__(parent)

        self.process = QProcess(
            self
        )

        self.process.setProcessChannelMode(
            QProcess.ProcessChannelMode.MergedChannels
        )

        self.process.readyReadStandardOutput.connect(
            self.read_output
        )

        self.process.started.connect(
            self.process_started
        )

        self.process.finished.connect(
            self.process_finished
        )

        self.process.errorOccurred.connect(
            self.process_error
        )

        self.build_ui(
            title
        )

    def build_ui(
        self,
        title,
    ):

        self.setObjectName(
            "ProcessCard"
        )

        layout = QVBoxLayout(
            self
        )

        layout.setContentsMargins(
            0, 0, 0, 0
        )

        layout.setSpacing(
            0
        )

        header = QFrame()

        header.setObjectName(
            "ProcessHeader"
        )

        header_layout = QHBoxLayout(
            header
        )

        header_layout.setContentsMargins(
            8, 4, 4, 4
        )

        self.title_label = QLabel(
            title
        )

        header_layout.addWidget(
            self.title_label
        )

        header_layout.addStretch()

        self.status_label = QLabel(
            "STOPPED"
        )

        header_layout.addWidget(
            self.status_label
        )

        self.collapse_button = QPushButton(
            "−"
        )

        self.collapse_button.setFixedSize(
            34,
            26,
        )

        self.collapse_button.clicked.connect(
            self.toggle_collapsed
        )

        header_layout.addWidget(
            self.collapse_button
        )

        self.close_button = QPushButton(
            "×"
        )

        self.close_button.setFixedSize(
            34,
            26,
        )

        self.close_button.clicked.connect(
            lambda:
            self.close_requested.emit(
                self
            )
        )

        header_layout.addWidget(
            self.close_button
        )

        layout.addWidget(
            header
        )

        self.output = QPlainTextEdit()

        self.output.setReadOnly(
            True
        )

        self.output.setMinimumHeight(
            95
        )

        self.output.setMaximumBlockCount(
            3000
        )

        layout.addWidget(
            self.output
        )

        self.setStyleSheet("""
            QFrame#ProcessCard {
                background: #0b0b0b;
                border: 1px solid #303030;
                border-radius: 5px;
            }

            QFrame#ProcessHeader {
                background: #1b1b1b;
                border: none;
            }

            QLabel {
                color: #dddddd;
                font-size: 11px;
                font-weight: bold;
            }

            QPlainTextEdit {
                background: #080808;
                color: #d7d7d7;
                border: none;
                font-family: Consolas;
                font-size: 11px;
            }

            QPushButton {
                background: #292929;
                color: #dddddd;
                border: none;
            }

            QPushButton:hover {
                background: #3a3a3a;
            }
        """)

    # --------------------------------------------------------
    # PROCESS
    # --------------------------------------------------------

    def start_process(
        self,
        program,
        arguments,
        working_directory=None,
    ):

        if working_directory:

            self.process.setWorkingDirectory(
                working_directory
            )

        self.status_label.setText(
            "STARTING"
        )

        self.process.start(
            program,
            arguments,
        )

    def process_started(self):

        self.status_label.setText(
            "RUNNING"
        )

    def read_output(self):

        text = (
            self.process
            .readAllStandardOutput()
            .data()
            .decode(
                "utf-8",
                errors="replace",
            )
        )

        append_output(
            self.output,
            text,
        )

        self.output_received.emit(
            text
        )

    def set_ready(self):

        self.status_label.setText(
            "READY"
        )

    def set_error(
        self,
        message=None,
    ):

        self.status_label.setText(
            "ERROR"
        )

        if message:

            append_output(
                self.output,
                "\n"
                + message
                + "\n",
            )

    def process_error(
        self,
        error,
    ):

        self.set_error(
            f"[QProcess ERROR: {error}]"
        )

    def process_finished(
        self,
        exit_code,
        exit_status,
    ):

        if self.status_label.text() != "ERROR":

            self.status_label.setText(
                "STOPPED"
            )

        append_output(
            self.output,
            (
                "\n"
                f"[Process exited: "
                f"{exit_code}]\n"
            ),
        )

    def toggle_collapsed(self):

        visible = (
            self.output.isVisible()
        )

        self.output.setVisible(
            not visible
        )

        self.collapse_button.setText(
            "+"
            if visible
            else "−"
        )

    def shutdown(self):

        if (
            self.process.state()
            != QProcess.ProcessState.NotRunning
        ):

            self.process.terminate()

            if not self.process.waitForFinished(
                1000
            ):

                self.process.kill()

                self.process.waitForFinished(
                    500
                )


# ============================================================
# TERMINAL MANAGER
# ============================================================

class TerminalManager(QFrame):

    def __init__(
        self,
        parent=None,
    ):
        super().__init__(parent)

        self.wsl_count = 0
        self.powershell_count = 0

        self.build_ui()

    def build_ui(self):

        self.setObjectName(
            "TerminalManager"
        )

        main_layout = QVBoxLayout(
            self
        )

        main_layout.setContentsMargins(
            4, 4, 4, 4
        )

        main_layout.setSpacing(
            4
        )

        toolbar = QHBoxLayout()

        title = QLabel(
            "TERMINALS"
        )

        toolbar.addWidget(
            title
        )

        toolbar.addStretch()

        self.add_button = QToolButton()

        self.add_button.setText(
            "+"
        )

        self.add_button.setFixedSize(
            38,
            30,
        )

        menu = QMenu(
            self
        )

        wsl_action = menu.addAction(
            "WSL"
        )

        powershell_action = (
            menu.addAction(
                "PowerShell"
            )
        )

        wsl_action.triggered.connect(
            lambda:
            self.add_terminal(
                "WSL"
            )
        )

        powershell_action.triggered.connect(
            lambda:
            self.add_terminal(
                "PowerShell"
            )
        )

        self.add_button.setMenu(
            menu
        )

        self.add_button.setPopupMode(
            QToolButton
            .ToolButtonPopupMode
            .InstantPopup
        )

        toolbar.addWidget(
            self.add_button
        )

        main_layout.addLayout(
            toolbar
        )

        self.scroll = QScrollArea()

        self.scroll.setWidgetResizable(
            True
        )

        self.scroll.setFrameShape(
            QFrame.Shape.NoFrame
        )

        self.container = QWidget()

        self.cards_layout = QVBoxLayout(
            self.container
        )

        self.cards_layout.setContentsMargins(
            0, 0, 0, 0
        )

        self.cards_layout.setSpacing(
            6
        )

        self.cards_layout.addStretch()

        self.scroll.setWidget(
            self.container
        )

        main_layout.addWidget(
            self.scroll
        )

        self.setStyleSheet("""
            QFrame#TerminalManager {
                background: #151515;
                border: 1px solid #252525;
            }

            QToolButton {
                background: #252525;
                color: white;
                border: 1px solid #333333;
                border-radius: 4px;
                font-size: 17px;
            }

            QToolButton:hover {
                background: #363636;
            }
        """)

    # --------------------------------------------------------
    # MANUAL TERMINAL
    # --------------------------------------------------------

    def add_terminal(
        self,
        terminal_type,
    ):

        if terminal_type == "WSL":

            self.wsl_count += 1
            number = self.wsl_count

        else:

            self.powershell_count += 1
            number = self.powershell_count

        terminal = TerminalCard(
            terminal_type,
            number,
        )

        terminal.close_requested.connect(
            self.remove_terminal
        )

        index = (
            self.cards_layout.count()
            - 1
        )

        self.cards_layout.insertWidget(
            index,
            terminal,
        )

        return terminal

    # --------------------------------------------------------
    # AUTOMATIC PROCESS
    # --------------------------------------------------------

    def add_process(
        self,
        title,
    ):

        process_card = ProcessCard(
            title
        )

        process_card.close_requested.connect(
            self.remove_terminal
        )

        index = (
            self.cards_layout.count()
            - 1
        )

        self.cards_layout.insertWidget(
            index,
            process_card,
        )

        return process_card

    # --------------------------------------------------------
    # REMOVE
    # --------------------------------------------------------

    def remove_terminal(
        self,
        terminal,
    ):

        terminal.shutdown()

        self.cards_layout.removeWidget(
            terminal
        )

        terminal.deleteLater()

    # --------------------------------------------------------
    # SHUTDOWN ALL
    # --------------------------------------------------------

    def shutdown_all(self):

        cards = []

        for index in range(
            self.cards_layout.count()
        ):

            widget = (
                self.cards_layout
                .itemAt(index)
                .widget()
            )

            if isinstance(
                widget,
                (
                    TerminalCard,
                    ProcessCard,
                ),
            ):

                cards.append(
                    widget
                )

        for card in cards:

            card.shutdown()