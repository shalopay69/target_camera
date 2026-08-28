import time

import rclpy
from rclpy.node import Node

import serial
from serial import SerialException

from std_msgs.msg import Empty
from std_msgs.msg import Int32
from std_msgs.msg import String


# Пока используем небольшой безопасный диапазон возле центра.
PAN_MIN_POSITION = 1700
PAN_MAX_POSITION = 2400

TILT_MIN_POSITION = 1700
TILT_MAX_POSITION = 2400


class SerialServoBridge(Node):
    def __init__(self) -> None:
        super().__init__("serial_servo_bridge")

        # Параметры можно будет изменять при запуске узла.
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)

        port = (
            self.get_parameter("port")
            .get_parameter_value()
            .string_value
        )

        baud_rate = (
            self.get_parameter("baud_rate")
            .get_parameter_value()
            .integer_value
        )

        try:
            self.serial_port = serial.Serial(
                port=port,
                baudrate=baud_rate,
                timeout=0.05,
                write_timeout=0.5,
            )
        except SerialException as error:
            raise RuntimeError(
                f"Не удалось открыть порт {port}: {error}"
            ) from error

        # ESP32 может перезапуститься при открытии USB-порта.
        time.sleep(2.0)
        self.serial_port.reset_input_buffer()

        # Публикуем ответы ESP32 в эту тему.
        self.status_publisher = self.create_publisher(
            String,
            "/servo/status",
            10,
        )

        # Принимаем целевую позицию PAN.
        self.pan_subscription = self.create_subscription(
            Int32,
            "/servo/pan_target",
            self.pan_callback,
            10,
        )

        # Принимаем целевую позицию TILT.
        self.tilt_subscription = self.create_subscription(
            Int32,
            "/servo/tilt_target",
            self.tilt_callback,
            10,
        )

        # Команда аварийного отключения момента.
        self.stop_subscription = self.create_subscription(
            Empty,
            "/servo/stop",
            self.stop_callback,
            10,
        )

        # Запрос текущего положения.
        self.status_request_subscription = self.create_subscription(
            Empty,
            "/servo/status_request",
            self.status_request_callback,
            10,
        )

        # Проверяем ответы ESP32 20 раз в секунду.
        self.read_timer = self.create_timer(
            0.05,
            self.read_serial,
        )

        self.get_logger().info(
            f"Мост запущен: {port}, {baud_rate} бод"
        )

        self.send_command("STATUS")

    def send_command(self, command: str) -> None:
        """Отправляет одну текстовую команду ESP32."""

        packet = f"{command}\n".encode("ascii")

        try:
            self.serial_port.write(packet)
            self.serial_port.flush()
        except SerialException as error:
            self.get_logger().error(
                f"Ошибка отправки в ESP32: {error}"
            )
            return

        self.get_logger().info(
            f"Отправлено: {command}"
        )

    def pan_callback(self, message: Int32) -> None:
        position = int(message.data)

        if not (
            PAN_MIN_POSITION
            <= position
            <= PAN_MAX_POSITION
        ):
            self.get_logger().error(
                f"PAN {position} вне безопасного диапазона "
                f"{PAN_MIN_POSITION}–{PAN_MAX_POSITION}"
            )
            return

        self.send_command(f"PAN {position}")

    def tilt_callback(self, message: Int32) -> None:
        position = int(message.data)

        if not (
            TILT_MIN_POSITION
            <= position
            <= TILT_MAX_POSITION
        ):
            self.get_logger().error(
                f"TILT {position} вне безопасного диапазона "
                f"{TILT_MIN_POSITION}–{TILT_MAX_POSITION}"
            )
            return

        self.send_command(f"TILT {position}")

    def stop_callback(self, _: Empty) -> None:
        self.send_command("STOP")

    def status_request_callback(self, _: Empty) -> None:
        self.send_command("STATUS")

    def read_serial(self) -> None:
        """Читает строки, которые присылает ESP32."""

        try:
            while self.serial_port.in_waiting > 0:
                raw_line = self.serial_port.readline()

                if not raw_line:
                    return

                line = raw_line.decode(
                    "utf-8",
                    errors="replace",
                ).strip()

                if not line:
                    continue

                status_message = String()
                status_message.data = line

                self.status_publisher.publish(status_message)

                self.get_logger().info(
                    f"ESP32: {line}"
                )

        except SerialException as error:
            self.get_logger().error(
                f"Ошибка чтения порта: {error}"
            )

    def stop_and_close(self) -> None:
        """Останавливает сервоприводы и закрывает порт."""

        if self.serial_port.is_open:
            try:
                self.send_command("STOP")
                time.sleep(0.1)
            except SerialException:
                pass

            self.serial_port.close()


def main(args=None) -> None:
    rclpy.init(args=args)

    node = None

    try:
        node = SerialServoBridge()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except RuntimeError as error:
        print(error)

    finally:
        if node is not None:
            node.stop_and_close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
