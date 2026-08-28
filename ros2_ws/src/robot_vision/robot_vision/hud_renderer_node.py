#!/usr/bin/env python3

from collections import deque
from dataclasses import dataclass
import copy
import math
import time
import socket
import struct
import threading

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2D, Detection2DArray


@dataclass
class _VisualTrack:
    class_name: str
    x: float
    y: float
    w: float
    h: float
    score: float
    template: Detection2D
    hits: int
    last_seen: float


class HudVisualStabilizer:
    """
    ????????????? ?????? ??????????? bounding boxes.

    YOLO detections ? Target Selector ????????
    ????????? realtime ? ?? ???????? ???? ????????.
    """

    def __init__(
        self,
        alpha=0.35,
        hold_sec=0.35,
        confirm_frames=2,
        match_threshold=1.5,
    ):
        self.alpha = float(alpha)
        self.hold_sec = float(hold_sec)
        self.confirm_frames = int(confirm_frames)
        self.match_threshold = float(match_threshold)

        self.tracks = []

    @staticmethod
    def bbox(detection):
        center = detection.bbox.center.position

        return (
            float(center.x),
            float(center.y),
            float(detection.bbox.size_x),
            float(detection.bbox.size_y),
        )

    @staticmethod
    def best_result(detection):
        if not detection.results:
            return "object", 0.0

        result = max(
            detection.results,
            key=lambda item:
            item.hypothesis.score,
        )

        return (
            result.hypothesis.class_id or "object",
            float(result.hypothesis.score),
        )

    def match_cost(
        self,
        track,
        detection,
    ):
        class_name, _ = self.best_result(
            detection
        )

        if class_name != track.class_name:
            return None

        x, y, w, h = self.bbox(
            detection
        )

        scale_x = max(
            track.w,
            w,
            1.0,
        )

        scale_y = max(
            track.h,
            h,
            1.0,
        )

        center_distance = math.hypot(
            (x - track.x) / scale_x,
            (y - track.y) / scale_y,
        )

        size_difference = (
            abs(w - track.w)
            / max(track.w, 1.0)
            +
            abs(h - track.h)
            / max(track.h, 1.0)
        )

        return (
            center_distance
            + 0.25 * size_difference
        )

    def update(
        self,
        detections,
        now=None,
    ):
        if now is None:
            now = time.monotonic()

        unmatched_tracks = set(
            range(len(self.tracks))
        )

        for detection in detections:

            best_index = None
            best_cost = None

            for index in unmatched_tracks:

                cost = self.match_cost(
                    self.tracks[index],
                    detection,
                )

                if cost is None:
                    continue

                if cost > self.match_threshold:
                    continue

                if (
                    best_cost is None
                    or cost < best_cost
                ):
                    best_cost = cost
                    best_index = index

            x, y, w, h = self.bbox(
                detection
            )

            class_name, score = (
                self.best_result(
                    detection
                )
            )

            if best_index is None:

                self.tracks.append(
                    _VisualTrack(
                        class_name=class_name,
                        x=x,
                        y=y,
                        w=w,
                        h=h,
                        score=score,
                        template=copy.deepcopy(
                            detection
                        ),
                        hits=1,
                        last_seen=now,
                    )
                )

                continue

            unmatched_tracks.remove(
                best_index
            )

            track = self.tracks[
                best_index
            ]

            a = self.alpha

            track.x = (
                track.x * (1.0 - a)
                + x * a
            )

            track.y = (
                track.y * (1.0 - a)
                + y * a
            )

            track.w = (
                track.w * (1.0 - a)
                + w * a
            )

            track.h = (
                track.h * (1.0 - a)
                + h * a
            )

            track.score = (
                track.score * (1.0 - a)
                + score * a
            )

            track.class_name = (
                class_name
            )

            track.template = (
                copy.deepcopy(
                    detection
                )
            )

            track.hits += 1
            track.last_seen = now

        # ??????? ??????????? ??????? ???????
        # ?????? ????? hold_sec.
        self.tracks = [
            track
            for track in self.tracks
            if (
                now - track.last_seen
                <= self.hold_sec
            )
        ]

        output = []

        for track in self.tracks:

            # ????? ????????? detection ?? ??????
            # ?? ?????? ?? ?????? ?????.
            if track.hits < self.confirm_frames:
                continue

            detection = copy.deepcopy(
                track.template
            )

            detection.bbox.center.position.x = (
                float(track.x)
            )

            detection.bbox.center.position.y = (
                float(track.y)
            )

            detection.bbox.size_x = (
                float(track.w)
            )

            detection.bbox.size_y = (
                float(track.h)
            )

            if detection.results:
                best = max(
                    detection.results,
                    key=lambda item:
                    item.hypothesis.score,
                )

                best.hypothesis.score = (
                    float(track.score)
                )

            output.append(
                detection
            )

        return output




class DirectVideoServer:
    """
    Direct HUD -> Windows TCP stream.

    Protocol is intentionally identical to the old
    vision_tcp_bridge.py:

        !IIIII
        width
        height
        step
        encoding
        payload_len

    encoding:
        0 = bgr8
    """

    HOST = "0.0.0.0"
    PORT = 5001
    ENCODING_BGR8 = 0

    def __init__(self, logger):
        self.logger = logger

        self.condition = threading.Condition()

        self.client = None
        self.latest_frame = None
        self.latest_sequence = 0

        self.stop_requested = False

        self.server = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM,
        )

        self.server.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1,
        )

        self.server.bind(
            (
                self.HOST,
                self.PORT,
            )
        )

        self.server.listen(1)
        self.server.settimeout(0.5)

        self.accept_thread = threading.Thread(
            target=self.accept_loop,
            daemon=True,
            name="hud_tcp_accept",
        )

        self.sender_thread = threading.Thread(
            target=self.sender_loop,
            daemon=True,
            name="hud_tcp_sender",
        )

        self.accept_thread.start()
        self.sender_thread.start()

        self.logger.info(
            "Direct HUD TCP server listening "
            "on port 5001"
        )

    def accept_loop(self):
        while True:
            with self.condition:
                if self.stop_requested:
                    return

            try:
                client, address = (
                    self.server.accept()
                )

            except socket.timeout:
                continue

            except OSError:
                return

            client.setsockopt(
                socket.IPPROTO_TCP,
                socket.TCP_NODELAY,
                1,
            )

            with self.condition:
                old_client = self.client
                self.client = client
                self.condition.notify_all()

            if old_client is not None:
                try:
                    old_client.close()
                except OSError:
                    pass

            self.logger.info(
                f"Windows viewer connected: "
                f"{address}"
            )

    def submit(self, frame):
        """
        Latest-frame buffer.

        ???????? TCP ?????? ROS callback.
        """
        with self.condition:
            self.latest_frame = frame
            self.latest_sequence += 1
            self.condition.notify_all()

    def sender_loop(self):
        last_sent_sequence = -1

        while True:
            with self.condition:

                self.condition.wait_for(
                    lambda:
                    self.stop_requested
                    or (
                        self.client is not None
                        and self.latest_frame is not None
                        and self.latest_sequence
                        != last_sent_sequence
                    ),
                    timeout=0.5,
                )

                if self.stop_requested:
                    return

                client = self.client
                frame = self.latest_frame
                sequence = self.latest_sequence

            if (
                client is None
                or frame is None
            ):
                continue

            try:
                height, width, channels = (
                    frame.shape
                )

                if channels != 3:
                    self.logger.warning(
                        "Direct HUD TCP expected "
                        f"3 channels, got {channels}"
                    )
                    last_sent_sequence = sequence
                    continue

                # ??????? HUD ??? BGR.
                # ?????????? ??? ???????????????
                # ? TCP payload ? ???????? ROS Image.
                payload = frame.tobytes(
                    order="C"
                )

                step = width * channels

                header = struct.pack(
                    "!IIIII",
                    int(width),
                    int(height),
                    int(step),
                    self.ENCODING_BGR8,
                    len(payload),
                )

                client.sendall(header)
                client.sendall(payload)

                last_sent_sequence = sequence

            except (
                BrokenPipeError,
                ConnectionResetError,
                ConnectionAbortedError,
                OSError,
            ):

                with self.condition:
                    if self.client is client:
                        self.client = None

                try:
                    client.close()
                except OSError:
                    pass

                self.logger.warning(
                    "Windows viewer disconnected"
                )

    def close(self):
        with self.condition:
            if self.stop_requested:
                return

            self.stop_requested = True

            client = self.client
            self.client = None

            self.condition.notify_all()

        if client is not None:
            try:
                client.shutdown(
                    socket.SHUT_RDWR
                )
            except OSError:
                pass

            try:
                client.close()
            except OSError:
                pass

        try:
            self.server.close()
        except OSError:
            pass

        self.accept_thread.join(
            timeout=1.0
        )

        self.sender_thread.join(
            timeout=1.0
        )


class HudRendererNode(Node):
    """Draw the final HUD and stream it directly to Windows."""

    # Target Selector is asynchronous relative to YOLO.
    # Its last state may be reused briefly, but it must never stall video.
    # ??????? ??????? target metadata
    # ?????? ?? ???????? ?????????? ???????.
    TARGET_STATE_TTL = 0.60

    # Bounding box EMA:
    # 0 = ????? ???????????,
    # 1 = ????????? ????? YOLO.
    BBOX_ALPHA = 0.35

    # ??????? ?????? detection ?? ??????? ?????.
    TRACK_HOLD_SEC = 0.35

    # ????? ?????? ?????? ?????????????
    # ????? ???????.
    TRACK_CONFIRM_FRAMES = 2

    # Target Error ????????? ?????????
    # ???????? ???????? 10 ???/???.
    ERROR_DISPLAY_INTERVAL = 0.10
    ERROR_ALPHA = 0.25

    def __init__(self):
        super().__init__('hud_renderer')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.bridge = CvBridge()

        self.video_server = (
            DirectVideoServer(
                self.get_logger()
            )
        )

        # ?????? ????????? JPEG, ? ?? raw BGR.
        # 16 ?????? * ~9 KB ~= ????? ~144 KB.
        self.images = deque(maxlen=16)

        self.visual_stabilizer = (
            HudVisualStabilizer(
                alpha=self.BBOX_ALPHA,
                hold_sec=self.TRACK_HOLD_SEC,
                confirm_frames=(
                    self.TRACK_CONFIRM_FRAMES
                ),
            )
        )

        # ????????? ?????????? ?????????
        # ?????? ??? ?????? Target Error.
        self.display_error = None
        self.last_error_display_update = 0.0

        # Used only if detections arrive before the matching raw image.
        # We never wait here for Target Selector.
        self.pending_detections = None

        # Target Selector is optional asynchronous metadata.
        self.selected_target = None
        self.selected_target_received_at = None
        self.target_error = None
        self.target_error_received_at = None

        self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            qos,
        )
        self.create_subscription(
            Detection2DArray,
            '/vision/detections',
            self.detections_callback,
            qos,
        )
        self.create_subscription(
            Detection2D,
            '/vision/selected_target',
            self.selected_callback,
            qos,
        )
        self.create_subscription(
            Vector3Stamped,
            '/vision/target_error',
            self.error_callback,
            qos,
        )
        self.get_logger().info(
            'HUD input: camera JPEG + detections | '
            'output: direct TCP :5001 | '
            'visual stabilization enabled'
        )

    @staticmethod
    def stamp_ns(message):
        stamp = message.header.stamp
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def image_callback(self, message):
        stamp = self.stamp_ns(
            message
        )

        # ?????? ???????? JPEG.
        # Decode ??????????? ?????? ???? YOLO
        # ????????????? ????????? ???? ????.
        self.images.append(
            (
                stamp,
                message,
            )
        )

        pending = (
            self.pending_detections
        )

        if (
            pending is not None
            and self.stamp_ns(pending)
            == stamp
        ):
            if self.render_detection_frame(
                pending
            ):
                self.pending_detections = None

    def detections_callback(self, message):
        # YOLO detections are the clock for the HUD.
        # Render immediately. Target Selector is never a prerequisite.
        if self.render_detection_frame(message):
            self.pending_detections = None
        else:
            # Only wait for the matching image, never for target metadata.
            self.pending_detections = message

    def selected_callback(self, message):
        self.selected_target = message
        self.selected_target_received_at = time.monotonic()

    def error_callback(self, message):
        self.target_error = message
        self.target_error_received_at = time.monotonic()

    def fresh_message(self, message, received_at):
        if message is None or received_at is None:
            return None

        if time.monotonic() - received_at > self.TARGET_STATE_TTL:
            return None

        return message

    def current_target_state(self):
        selected = self.fresh_message(
            self.selected_target,
            self.selected_target_received_at,
        )

        if selected is None:
            self.display_error = None
            return None, None

        error = self.fresh_message(
            self.target_error,
            self.target_error_received_at,
        )

        if error is None:
            self.display_error = None
            return selected, None

        now = time.monotonic()

        new_error = (
            float(error.vector.x),
            float(error.vector.y),
        )

        if self.display_error is None:
            self.display_error = new_error
            self.last_error_display_update = now

        elif (
            now
            - self.last_error_display_update
            >= self.ERROR_DISPLAY_INTERVAL
        ):
            a = self.ERROR_ALPHA

            old_x, old_y = (
                self.display_error
            )

            self.display_error = (
                old_x * (1.0 - a)
                + new_error[0] * a,
                old_y * (1.0 - a)
                + new_error[1] * a,
            )

            self.last_error_display_update = (
                now
            )

        return (
            selected,
            self.display_error,
        )

    def find_image(self, stamp):
        for item in reversed(self.images):
            if item[0] == stamp:
                return item
        return None

    def render_detection_frame(
        self,
        detections_message,
    ):
        stamp = self.stamp_ns(
            detections_message
        )

        image_entry = self.find_image(
            stamp
        )

        if image_entry is None:
            return False

        _, compressed_image = (
            image_entry
        )

        try:
            frame = (
                self.bridge
                .compressed_imgmsg_to_cv2(
                    compressed_image,
                    'bgr8',
                )
            )

        except Exception as error:
            self.get_logger().error(
                f'JPEG decode failed: {error}'
            )
            return True

        stable_detections = (
            self.visual_stabilizer.update(
                detections_message.detections
            )
        )

        selected, error = (
            self.current_target_state()
        )

        self.draw_hud(
            frame,
            stable_detections,
            selected,
            error,
        )

        self.video_server.submit(frame)
        return True

    def destroy_node(self):
        if hasattr(
            self,
            "video_server",
        ):
            self.video_server.close()

        return super().destroy_node()

    def draw_hud(self, frame, detections, selected, error):
        height, width = frame.shape[:2]
        selected_index = self.find_selected(detections, selected)

        for index, detection in enumerate(detections):
            self.draw_detection(
                frame,
                detection,
                index == selected_index,
            )

        self.draw_reticle(frame, width // 2, height // 2)

        target_name = 'NONE'
        if selected_index is not None:
            target_name, _ = self.best_result(
                detections[selected_index]
            )

        self.draw_panel(
            frame,
            12,
            12,
            [
                'ROBOT VISION',
                f'OBJECTS  {len(detections)}',
                f'TARGET   {target_name}',
            ],
            text_color=(230, 230, 230),
            accent_color=(255, 210, 0),
        )

        error_lines = ['TARGET ERROR', 'X   ---', 'Y   ---']
        if selected_index is not None and error is not None:
            error_lines = [
                'TARGET ERROR',
                f'X  {error[0]:+.3f}',
                f'Y  {error[1]:+.3f}',
            ]

        self.draw_panel(
            frame,
            max(12, width - 182),
            12,
            error_lines,
            text_color=(70, 70, 255),
            accent_color=(70, 70, 255),
            fixed_width=170,
        )

    def draw_detection(self, frame, detection, is_selected):
        height, width = frame.shape[:2]
        center_x, center_y, box_w, box_h = self.bbox(detection)

        x1 = max(0, min(width - 1, round(center_x - box_w / 2)))
        y1 = max(0, min(height - 1, round(center_y - box_h / 2)))
        x2 = max(0, min(width - 1, round(center_x + box_w / 2)))
        y2 = max(0, min(height - 1, round(center_y + box_h / 2)))

        color = (0, 255, 255) if is_selected else (255, 210, 0)
        thickness = 3 if is_selected else 2
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)

        class_name, score = self.best_result(detection)
        prefix = 'TARGET  ' if is_selected else ''
        self.draw_label(
            frame,
            f'{prefix}{class_name}  {score:.2f}',
            x1,
            max(20, y1 - 5),
            color,
        )

        if is_selected:
            cv2.circle(
                frame,
                (round(center_x), round(center_y)),
                4,
                color,
                -1,
            )

    @staticmethod
    def bbox(detection):
        center = detection.bbox.center.position
        return (
            float(center.x),
            float(center.y),
            float(detection.bbox.size_x),
            float(detection.bbox.size_y),
        )

    @staticmethod
    def best_result(detection):
        if not detection.results:
            return 'object', 0.0

        result = max(
            detection.results,
            key=lambda item: item.hypothesis.score,
        )
        return (
            result.hypothesis.class_id or 'object',
            float(result.hypothesis.score),
        )

    def find_selected(self, detections, selected):
        if selected is None:
            return None

        wanted_x, wanted_y, wanted_w, wanted_h = self.bbox(selected)
        wanted_class, _ = self.best_result(selected)

        best_index = None
        best_score = None

        # Target Selector is asynchronous. Its selected box normally belongs
        # to the immediately preceding YOLO frame, so match it to the nearest
        # same-class detection instead of requiring an identical timestamp.
        for index, detection in enumerate(detections):
            class_name, _ = self.best_result(detection)
            if class_name != wanted_class:
                continue

            current_x, current_y, current_w, current_h = self.bbox(detection)

            scale_x = max(wanted_w, 1.0)
            scale_y = max(wanted_h, 1.0)

            center_distance = math.hypot(
                (current_x - wanted_x) / scale_x,
                (current_y - wanted_y) / scale_y,
            )

            size_difference = (
                abs(current_w - wanted_w) / max(wanted_w, 1.0)
                + abs(current_h - wanted_h) / max(wanted_h, 1.0)
            )

            score = center_distance + 0.25 * size_difference

            if best_score is None or score < best_score:
                best_index = index
                best_score = score

        # Do not attach an old target state to a completely different object.
        if best_score is None or best_score > 1.0:
            return None

        return best_index

    @staticmethod
    def draw_reticle(frame, x, y):
        color = (235, 235, 235)
        cv2.line(frame, (x - 15, y), (x - 5, y), color, 1, cv2.LINE_AA)
        cv2.line(frame, (x + 5, y), (x + 15, y), color, 1, cv2.LINE_AA)
        cv2.line(frame, (x, y - 15), (x, y - 5), color, 1, cv2.LINE_AA)
        cv2.line(frame, (x, y + 5), (x, y + 15), color, 1, cv2.LINE_AA)
        cv2.circle(frame, (x, y), 3, color, 1, cv2.LINE_AA)

    @staticmethod
    def draw_label(frame, text, x, baseline_y, color):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.48
        (text_w, text_h), baseline = cv2.getTextSize(
            text, font, scale, 1
        )

        x = max(0, min(frame.shape[1] - text_w - 8, x))
        overlay = frame.copy()
        cv2.rectangle(
            overlay,
            (x, baseline_y - text_h - 6),
            (x + text_w + 8, baseline_y + baseline + 3),
            (8, 8, 8),
            -1,
        )
        cv2.addWeighted(overlay, 0.72, frame, 0.28, 0, frame)
        cv2.putText(
            frame,
            text,
            (x + 4, baseline_y),
            font,
            scale,
            color,
            1,
            cv2.LINE_AA,
        )

    @staticmethod
    def draw_panel(
        frame,
        x,
        y,
        lines,
        text_color,
        accent_color,
        fixed_width=None,
    ):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.48
        padding = 8
        line_height = 21

        width = fixed_width or max(
            cv2.getTextSize(line, font, scale, 1)[0][0]
            for line in lines
        ) + padding * 2
        height = line_height * len(lines) + padding * 2 - 4

        overlay = frame.copy()
        cv2.rectangle(
            overlay,
            (x, y),
            (x + width, y + height),
            (10, 10, 10),
            -1,
        )
        cv2.addWeighted(overlay, 0.68, frame, 0.32, 0, frame)
        cv2.line(
            frame,
            (x, y),
            (x + width, y),
            accent_color,
            2,
            cv2.LINE_AA,
        )

        for index, line in enumerate(lines):
            cv2.putText(
                frame,
                line,
                (x + padding, y + padding + 14 + index * line_height),
                font,
                scale,
                text_color,
                1,
                cv2.LINE_AA,
            )


def main(args=None):
    rclpy.init(args=args)
    node = HudRendererNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
