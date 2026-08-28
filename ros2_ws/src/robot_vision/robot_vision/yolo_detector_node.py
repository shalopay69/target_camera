#!/usr/bin/env python3

import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import torch

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from sensor_msgs.msg import CameraInfo, CompressedImage
from ultralytics import YOLO

from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)


class YoloDetectorNode(Node):
    """
    ROS 2 YOLO detector.

    ROS callback только принимает самый свежий кадр.
    Сам YOLO работает в отдельном worker-потоке.

    Поэтому во время inference ROS продолжает принимать
    новые изображения, а старые необработанные кадры
    автоматически заменяются новыми.
    """

    def __init__(self) -> None:

        super().__init__('yolo_detector')

        # -------------------------------------------------
        # PARAMETERS
        # -------------------------------------------------

        default_model_path = str(
            Path.home()
            / 'robot_ws'
            / 'models'
            / 'yolo26s.pt'
        )

        self.declare_parameter(
            'model_path',
            default_model_path,
        )

        self.declare_parameter(
            'confidence',
            0.25,
        )

        self.declare_parameter(
            'iou_threshold',
            0.45,
        )

        self.declare_parameter(
            'image_size',
            640,
        )

        self.model_path = str(
            self.get_parameter(
                'model_path'
            ).value
        )

        self.confidence = float(
            self.get_parameter(
                'confidence'
            ).value
        )

        self.iou_threshold = float(
            self.get_parameter(
                'iou_threshold'
            ).value
        )

        self.image_size = int(
            self.get_parameter(
                'image_size'
            ).value
        )

        if not Path(self.model_path).is_file():
            raise FileNotFoundError(
                f'Файл модели не найден: '
                f'{self.model_path}'
            )

        # -------------------------------------------------
        # ROS
        # -------------------------------------------------

        self.bridge = CvBridge()

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.image_subscription = (
            self.create_subscription(
                CompressedImage,
                '/camera/image_raw/compressed',
                self.image_callback,
                image_qos,
            )
        )

        self.frame_info_publisher = (
            self.create_publisher(
                CameraInfo,
                '/vision/frame_info',
                1,
            )
        )

        self.detections_publisher = (
            self.create_publisher(
                Detection2DArray,
                '/vision/detections',
                10,
            )
        )

        # -------------------------------------------------
        # LATEST FRAME BUFFER
        # -------------------------------------------------

        # Здесь хранится только ОДИН кадр:
        # самый свежий.
        self.latest_image: Optional[CompressedImage] = None

        # Lock защищает latest_image от одновременного
        # обращения ROS callback и YOLO worker.
        self.image_lock = threading.Lock()

        # Event сообщает worker:
        # появился новый кадр.
        self.frame_ready = threading.Event()

        # Для корректного завершения worker.
        self.stop_event = threading.Event()

        # -------------------------------------------------
        # CUDA / YOLO
        # -------------------------------------------------

        self.device = (
            0
            if torch.cuda.is_available()
            else 'cpu'
        )

        self.use_half = bool(
            torch.cuda.is_available()
        )

        self.get_logger().info(
            f'Загрузка модели: {self.model_path}'
        )

        self.get_logger().info(
            f'Устройство: {self.device}; '
            f'FP16: {self.use_half}'
        )

        self.model = YOLO(
            self.model_path
        )

        # -------------------------------------------------
        # WARMUP
        # -------------------------------------------------

        self.get_logger().info(
            'Прогрев модели...'
        )

        warmup_image = np.zeros(
            (
                self.image_size,
                self.image_size,
                3,
            ),
            dtype=np.uint8,
        )

        self.model.predict(
            source=warmup_image,
            imgsz=self.image_size,
            conf=self.confidence,
            iou=self.iou_threshold,
            device=self.device,
            quantize=(
                16
                if self.use_half
                else 32
            ),
            verbose=False,
        )

        # -------------------------------------------------
        # STATISTICS
        # -------------------------------------------------

        self.frames_since_log = 0
        self.last_log_time = time.perf_counter()

        self.last_inference_ms = 0.0
        self.last_total_ms = 0.0

        # -------------------------------------------------
        # YOLO WORKER
        # -------------------------------------------------

        self.worker_thread = threading.Thread(
            target=self.inference_worker,
            daemon=True,
            name='yolo_worker',
        )

        self.worker_thread.start()

        self.get_logger().info(
            'YOLO-узел готов. '
            'Worker запущен. '
            'Ожидание /camera/image_raw/compressed'
        )

    # -----------------------------------------------------
    # ROS IMAGE CALLBACK
    # -----------------------------------------------------

    def image_callback(
        self,
        message: CompressedImage,
    ) -> None:

        # Очень короткий callback.
        #
        # Никакого YOLO,
        # никакого OpenCV,
        # никакого рисования.
        #
        # Только заменяем старый кадр новым.

        with self.image_lock:
            self.latest_image = message

        self.frame_ready.set()

    # -----------------------------------------------------
    # YOLO WORKER
    # -----------------------------------------------------

    def inference_worker(self) -> None:

        while not self.stop_event.is_set():

            # Ждём новый кадр.
            if not self.frame_ready.wait(
                timeout=0.1
            ):
                continue

            # Забираем самый свежий кадр.
            with self.image_lock:

                image_message = (
                    self.latest_image
                )

                self.latest_image = None

                self.frame_ready.clear()

            if image_message is None:
                continue

            try:
                self.process_image(
                    image_message
                )

            except Exception as error:
                self.get_logger().error(
                    f'Ошибка обработки кадра: '
                    f'{error}'
                )

    # -----------------------------------------------------
    # PROCESS ONE IMAGE
    # -----------------------------------------------------

    def process_image(
        self,
        image_message: CompressedImage,
    ) -> None:

        total_started = time.perf_counter()

        # ---------------------------------------------
        # ROS Image -> OpenCV
        # ---------------------------------------------

        frame = self.bridge.compressed_imgmsg_to_cv2(
            image_message,
            desired_encoding='bgr8',
        )

        # ---------------------------------------------
        # YOLO
        # ---------------------------------------------

        inference_started = (
            time.perf_counter()
        )

        results = self.model.predict(
            source=frame,
            imgsz=self.image_size,
            conf=self.confidence,
            iou=self.iou_threshold,
            device=self.device,
            quantize=(
                16
                if self.use_half
                else 32
            ),
            verbose=False,
        )

        inference_ms = (
            time.perf_counter()
            - inference_started
        ) * 1000.0

        result = results[0]

        # ---------------------------------------------
        # ROS Detection2DArray
        # ---------------------------------------------

        detections_message = (
            Detection2DArray()
        )

        detections_message.header = (
            image_message.header
        )

        boxes = result.boxes

        if (
            boxes is not None
            and len(boxes) > 0
        ):

            # Одним вызовом переносим результаты
            # GPU -> CPU.
            xyxy = (
                boxes.xyxy
                .detach()
                .cpu()
                .numpy()
            )

            confidences = (
                boxes.conf
                .detach()
                .cpu()
                .numpy()
            )

            class_ids = (
                boxes.cls
                .detach()
                .cpu()
                .numpy()
                .astype(int)
            )

            for (
                coordinates,
                score,
                class_id,
            ) in zip(
                xyxy,
                confidences,
                class_ids,
            ):

                x1, y1, x2, y2 = (
                    coordinates.tolist()
                )

                detection = Detection2D()

                detection.header = (
                    image_message.header
                )

                # Центр объекта.
                detection.bbox.center.position.x = (
                    float(
                        (x1 + x2) / 2.0
                    )
                )

                detection.bbox.center.position.y = (
                    float(
                        (y1 + y2) / 2.0
                    )
                )

                detection.bbox.center.theta = 0.0

                # Размер bounding box.
                detection.bbox.size_x = float(
                    max(
                        0.0,
                        x2 - x1,
                    )
                )

                detection.bbox.size_y = float(
                    max(
                        0.0,
                        y2 - y1,
                    )
                )

                class_name = str(
                    result.names[
                        class_id
                    ]
                )

                hypothesis = (
                    ObjectHypothesisWithPose()
                )

                hypothesis.hypothesis.class_id = (
                    class_name
                )

                hypothesis.hypothesis.score = (
                    float(score)
                )

                detection.results.append(
                    hypothesis
                )

                detections_message.detections.append(
                    detection
                )

        # ---------------------------------------------
        # Publish EXACT frame processed by YOLO.
        #
        # /vision/yolo_frame and /vision/detections
        # keep the same original camera timestamp.
        # ---------------------------------------------

        frame_info = CameraInfo()
        frame_info.header = image_message.header
        frame_info.width = int(frame.shape[1])
        frame_info.height = int(frame.shape[0])

        self.frame_info_publisher.publish(
            frame_info
        )

        self.detections_publisher.publish(
            detections_message
        )

        # НИКАКОГО result.plot()
        # НИКАКОГО /vision/debug_image
        #
        # Отрисовка будет выполняться HUD renderer.

        total_ms = (
            time.perf_counter()
            - total_started
        ) * 1000.0

        self.log_statistics(
            inference_ms,
            total_ms,
            len(
                detections_message.detections
            ),
        )

    # -----------------------------------------------------
    # STATISTICS
    # -----------------------------------------------------

    def log_statistics(
        self,
        inference_ms: float,
        total_ms: float,
        object_count: int,
    ) -> None:

        self.frames_since_log += 1

        self.last_inference_ms = (
            inference_ms
        )

        self.last_total_ms = (
            total_ms
        )

        current_time = (
            time.perf_counter()
        )

        elapsed = (
            current_time
            - self.last_log_time
        )

        if elapsed < 2.0:
            return

        processing_fps = (
            self.frames_since_log
            / elapsed
        )

        self.get_logger().info(
            f'FPS узла: '
            f'{processing_fps:.1f}; '
            f'YOLO: '
            f'{self.last_inference_ms:.1f} мс; '
            f'FULL: '
            f'{self.last_total_ms:.1f} мс; '
            f'объектов: '
            f'{object_count}'
        )

        self.frames_since_log = 0

        self.last_log_time = (
            current_time
        )

    # -----------------------------------------------------
    # SHUTDOWN
    # -----------------------------------------------------

    def stop_worker(self) -> None:

        self.stop_event.set()

        # Будим worker, если он ждёт Event.
        self.frame_ready.set()

        if self.worker_thread.is_alive():
            self.worker_thread.join(
                timeout=2.0
            )


def main(args=None) -> None:

    rclpy.init(args=args)

    node = None

    try:

        node = YoloDetectorNode()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:

            node.stop_worker()

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
