import struct
import time
import zlib

import cv2
import numpy as np
import serial


PORT = "/dev/ttyACM0"

MAGIC = b"ESPJ"
HEADER_SIZE = 16
MAX_JPEG_SIZE = 500_000


ser = serial.Serial(
    PORT,
    115200,
    timeout=0.1
)

buffer = bytearray()

good_frames = 0
crc_errors = 0
jpeg_errors = 0
lost_frames = 0

last_frame_id = None

fps_frames = 0
fps = 0.0
fps_start = time.monotonic()

print(f"OPEN: {PORT}")
print("Waiting for ESP32 video...")
print("Press Q in the video window to exit")


while True:

    # =================================================
    # READ USB
    # =================================================

    data = ser.read(65536)

    if data:
        buffer.extend(data)

    # =================================================
    # FIND ESPJ
    # =================================================

    pos = buffer.find(MAGIC)

    if pos < 0:

        # ESPJ consists of 4 bytes.
        # Keep last 3 bytes in case MAGIC is split
        # between two USB reads.
        if len(buffer) > 3:
            del buffer[:-3]

        cv2.waitKey(1)
        continue

    if pos > 0:
        del buffer[:pos]

    # =================================================
    # HEADER
    #
    # ESPJ
    # JPEG_SIZE
    # FRAME_ID
    # CRC32
    # =================================================

    if len(buffer) < HEADER_SIZE:
        continue

    jpeg_size, frame_id, expected_crc = struct.unpack_from(
        "<III",
        buffer,
        4
    )

    if not 100 <= jpeg_size <= MAX_JPEG_SIZE:

        print(
            f"BAD HEADER | "
            f"ID={frame_id} | "
            f"SIZE={jpeg_size}"
        )

        del buffer[0]
        continue

    packet_size = HEADER_SIZE + jpeg_size

    if len(buffer) < packet_size:
        continue

    # =================================================
    # EXTRACT JPEG
    # =================================================

    jpeg = bytes(
        buffer[
            HEADER_SIZE:
            packet_size
        ]
    )

    del buffer[:packet_size]

    # =================================================
    # FRAME ID CHECK
    # =================================================

    if last_frame_id is not None:

        expected_id = (
            last_frame_id + 1
        ) & 0xFFFFFFFF

        if frame_id != expected_id:

            difference = (
                frame_id - expected_id
            ) & 0xFFFFFFFF

            lost_frames += difference

            print(
                f"FRAME GAP | "
                f"expected={expected_id} "
                f"got={frame_id} "
                f"lost={difference}"
            )

    last_frame_id = frame_id

    # =================================================
    # CRC32 CHECK
    # =================================================

    actual_crc = (
        zlib.crc32(jpeg)
        & 0xFFFFFFFF
    )

    if actual_crc != expected_crc:

        crc_errors += 1

        print(
            f"CRC FAIL | "
            f"ID={frame_id} | "
            f"TOTAL CRC ERRORS={crc_errors}"
        )

        continue

    # =================================================
    # JPEG MARKERS
    #
    # FF D8 = JPEG START
    # FF D9 = JPEG END
    # =================================================

    if not (
        jpeg[:2] == b"\xff\xd8"
        and
        jpeg[-2:] == b"\xff\xd9"
    ):

        jpeg_errors += 1

        print(
            f"CORRUPT JPEG | "
            f"ID={frame_id} | "
            f"TOTAL JPEG ERRORS={jpeg_errors}"
        )

        continue

    # =================================================
    # JPEG -> OPENCV IMAGE
    # =================================================

    jpeg_array = np.frombuffer(
        jpeg,
        dtype=np.uint8
    )

    frame = cv2.imdecode(
        jpeg_array,
        cv2.IMREAD_COLOR
    )

    if frame is None:

        jpeg_errors += 1

        print(
            f"JPEG DECODE FAIL | "
            f"ID={frame_id}"
        )

        continue

    good_frames += 1
    fps_frames += 1

    # =================================================
    # FPS
    # =================================================

    now = time.monotonic()
    elapsed = now - fps_start

    if elapsed >= 1.0:

        fps = fps_frames / elapsed

        print(
            f"VIDEO | "
            f"FPS={fps:.1f} | "
            f"ID={frame_id} | "
            f"JPEG={jpeg_size / 1024:.1f} KB | "
            f"CRC_ERR={crc_errors} | "
            f"JPEG_ERR={jpeg_errors} | "
            f"LOST={lost_frames}"
        )

        fps_frames = 0
        fps_start = now

    # =================================================
    # HUD
    # =================================================

    cv2.putText(
        frame,
        f"{fps:.1f} FPS",
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 0),
        2
    )

    cv2.putText(
        frame,
        f"Frame {frame_id}",
        (10, 58),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0),
        2
    )

    cv2.putText(
        frame,
        (
            f"CRC {crc_errors} | "
            f"JPEG {jpeg_errors} | "
            f"Lost {lost_frames}"
        ),
        (10, 86),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 0),
        2
    )

    # =================================================
    # VIDEO WINDOW
    # =================================================

    cv2.imshow(
        "ESP32-S3 USB Video",
        frame
    )

    key = cv2.waitKey(1) & 0xFF

    if key == ord("q"):
        break


ser.close()
cv2.destroyAllWindows()

print()
print("STOPPED")
print("Good frames:", good_frames)
print("CRC errors:", crc_errors)
print("JPEG errors:", jpeg_errors)
print("Lost frames:", lost_frames)
