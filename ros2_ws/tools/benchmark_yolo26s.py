from pathlib import Path
import time

import cv2
import torch
from ultralytics import YOLO


ROOT = Path.home() / "robot_ws"
MODEL_PATH = ROOT / "models" / "yolo26s.pt"
IMAGE_PATH = ROOT / "test_data" / "bus.jpg"

WARMUP_RUNS = 5
TEST_RUNS = 50
IMAGE_SIZE = 640


def main():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA недоступна")

    frame = cv2.imread(str(IMAGE_PATH))

    if frame is None:
        raise RuntimeError(f"Не удалось открыть {IMAGE_PATH}")

    model = YOLO(str(MODEL_PATH))

    args = {
        "source": frame,
        "imgsz": IMAGE_SIZE,
        "device": 0,
        "conf": 0.25,
        "save": False,
        "verbose": False,
    }

    print("GPU:", torch.cuda.get_device_name(0))
    print("Прогрев модели...")

    for _ in range(WARMUP_RUNS):
        model.predict(**args)

    torch.cuda.synchronize()
    torch.cuda.reset_peak_memory_stats()

    started = time.perf_counter()

    for _ in range(TEST_RUNS):
        result = model.predict(**args)[0]

    torch.cuda.synchronize()

    elapsed = time.perf_counter() - started
    average_ms = elapsed / TEST_RUNS * 1000
    fps = TEST_RUNS / elapsed

    allocated = torch.cuda.max_memory_allocated() / 1024**3
    reserved = torch.cuda.max_memory_reserved() / 1024**3

    print("\n=== Результат ===")
    print(f"Среднее время кадра: {average_ms:.2f} мс")
    print(f"Расчётная скорость: {fps:.2f} FPS")
    print(f"Объектов найдено: {len(result.boxes)}")
    print(f"Пиковая занятая VRAM: {allocated:.2f} GB")
    print(f"Пиковая зарезервированная VRAM: {reserved:.2f} GB")


if __name__ == "__main__":
    main()
