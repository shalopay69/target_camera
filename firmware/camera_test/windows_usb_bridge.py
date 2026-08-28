import ctypes
import socket
import time
from ctypes import wintypes


# =====================================================
# CONFIG
# =====================================================

PORT = r"\\.\COM10"

TCP_HOST = "127.0.0.1"
TCP_PORT = 5000


# =====================================================
# WINDOWS USB / COM API
# =====================================================

kernel32 = ctypes.WinDLL(
    "kernel32",
    use_last_error=True
)

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000

OPEN_EXISTING = 3

SETRTS = 3
SETDTR = 5

INVALID_HANDLE_VALUE = (
    ctypes.c_void_p(-1).value
)


kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR,
    wintypes.DWORD,
    wintypes.DWORD,
    wintypes.LPVOID,
    wintypes.DWORD,
    wintypes.DWORD,
    wintypes.HANDLE,
]

kernel32.CreateFileW.restype = (
    wintypes.HANDLE
)


kernel32.ReadFile.argtypes = [
    wintypes.HANDLE,
    wintypes.LPVOID,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    wintypes.LPVOID,
]

kernel32.ReadFile.restype = (
    wintypes.BOOL
)


kernel32.CloseHandle.argtypes = [
    wintypes.HANDLE
]

kernel32.CloseHandle.restype = (
    wintypes.BOOL
)


kernel32.EscapeCommFunction.argtypes = [
    wintypes.HANDLE,
    wintypes.DWORD,
]

kernel32.EscapeCommFunction.restype = (
    wintypes.BOOL
)


# =====================================================
# CONNECT TO WSL FIRST
#
# Important:
# COM10 is not opened until WSL is ready.
# =====================================================

print(
    f"Connecting to WSL "
    f"{TCP_HOST}:{TCP_PORT}..."
)

sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_STREAM
)

sock.setsockopt(
    socket.IPPROTO_TCP,
    socket.TCP_NODELAY,
    1
)

sock.connect(
    (
        TCP_HOST,
        TCP_PORT
    )
)

print(
    "WSL TCP CONNECTED"
)


# =====================================================
# WINDOWS COM READ TIMEOUTS
# =====================================================

class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


MAXDWORD = 0xFFFFFFFF

kernel32.SetCommTimeouts.argtypes = [
    wintypes.HANDLE,
    ctypes.POINTER(COMMTIMEOUTS),
]

kernel32.SetCommTimeouts.restype = (
    wintypes.BOOL
)


# =====================================================
# OPEN ESP32 NATIVE USB
# =====================================================

handle = kernel32.CreateFileW(
    PORT,
    GENERIC_READ | GENERIC_WRITE,
    0,
    None,
    OPEN_EXISTING,
    0,
    None
)

if handle == INVALID_HANDLE_VALUE:

    error = ctypes.get_last_error()

    sock.close()

    raise OSError(
        error,
        f"Cannot open {PORT}. WinError={error}"
    )


print(
    f"{PORT} OPEN"
)


# =====================================================
# CONFIGURE COM READ BEHAVIOUR
# =====================================================

timeouts = COMMTIMEOUTS()

# Documented Win32 special mode:
#
# - return already buffered bytes immediately;
# - if buffer is empty, wait for the first byte;
# - if nothing arrives within 10 ms, return by timeout.
#
# The 65536-byte ReadFile buffer remains only a MAXIMUM
# read size. It is no longer a required batch size.

timeouts.ReadIntervalTimeout = MAXDWORD
timeouts.ReadTotalTimeoutMultiplier = MAXDWORD
timeouts.ReadTotalTimeoutConstant = 10

timeouts.WriteTotalTimeoutMultiplier = 0
timeouts.WriteTotalTimeoutConstant = 0

if not kernel32.SetCommTimeouts(
    handle,
    ctypes.byref(timeouts)
):
    error = ctypes.get_last_error()

    raise OSError(
        error,
        f"SetCommTimeouts failed. WinError={error}"
    )


print(
    "COM READ MODE: immediate bytes / 10 ms timeout"
)


# =====================================================
# ACTIVATE CDC
# =====================================================

if not kernel32.EscapeCommFunction(
    handle,
    SETDTR
):
    raise OSError(
        ctypes.get_last_error(),
        "Cannot set DTR"
    )

if not kernel32.EscapeCommFunction(
    handle,
    SETRTS
):
    raise OSError(
        ctypes.get_last_error(),
        "Cannot set RTS"
    )


print(
    "USB CDC ACTIVE"
)

print(
    "RAW BRIDGE STARTED"
)

print(
    "COM10 -> TCP -> WSL"
)


_bridge_capture_buffer = bytearray()
_bridge_capture_done = False


def capture_bridge_jpeg_once(chunk):
    """
    Passive one-shot parser.

    It observes a copy of the raw ESPJ stream.
    Forwarding to WSL remains unchanged.
    """

    global _bridge_capture_done

    if _bridge_capture_done:
        return

    _bridge_capture_buffer.extend(chunk)

    while True:
        magic_position = (
            _bridge_capture_buffer.find(
                b"ESPJ"
            )
        )

        if magic_position < 0:
            if len(_bridge_capture_buffer) > 3:
                del _bridge_capture_buffer[:-3]

            return

        if magic_position > 0:
            del _bridge_capture_buffer[
                :magic_position
            ]

        if len(_bridge_capture_buffer) < 16:
            return

        jpeg_size = int.from_bytes(
            _bridge_capture_buffer[4:8],
            "little",
        )

        frame_id = int.from_bytes(
            _bridge_capture_buffer[8:12],
            "little",
        )

        expected_crc = int.from_bytes(
            _bridge_capture_buffer[12:16],
            "little",
        )

        if (
            jpeg_size <= 0 or
            jpeg_size > 2000000
        ):
            del _bridge_capture_buffer[:4]
            continue

        complete_size = (
            16 + jpeg_size
        )

        if (
            len(_bridge_capture_buffer) <
            complete_size
        ):
            return

        jpeg = bytes(
            _bridge_capture_buffer[
                16:complete_size
            ]
        )

        del _bridge_capture_buffer[
            :complete_size
        ]

        import zlib

        actual_crc = (
            zlib.crc32(jpeg) &
            0xFFFFFFFF
        )

        if actual_crc != expected_crc:
            continue

        if (
            not jpeg.startswith(b"\xFF\xD8") or
            not jpeg.endswith(b"\xFF\xD9")
        ):
            continue

        import os
        from pathlib import Path

        capture_root = (
            Path.home() /
            "robot_logs" /
            "video_pipeline_capture"
        )

        capture_root.mkdir(
            parents=True,
            exist_ok=True,
        )

        final_path = (
            capture_root /
            "01_bridge_raw.jpg"
        )

        temporary_path = (
            capture_root /
            "01_bridge_raw.tmp"
        )

        temporary_path.write_bytes(jpeg)

        os.replace(
            temporary_path,
            final_path,
        )

        metadata_path = (
            capture_root /
            "01_bridge_raw.txt"
        )

        metadata_path.write_text(
            (
                f"FRAME_ID={frame_id}\n"
                f"JPEG_BYTES={jpeg_size}\n"
                f"CRC32=0x{actual_crc:08X}\n"
            ),
            encoding="utf-8",
        )

        _bridge_capture_done = True

        print(
            "PIPELINE CAPTURE: BRIDGE RAW SAVED | "
            f"FRAME_ID={frame_id} | "
            f"JPEG={jpeg_size} bytes | "
            f"{final_path}",
            flush=True,
        )

        return

# =====================================================
# RAW TRANSFER
#
# NO ESPJ parsing.
# NO CRC.
# NO JPEG decoding.
# NO OpenCV.
#
# Bytes received from ESP are sent unchanged to WSL.
# =====================================================

read_buffer = (
    ctypes.c_ubyte * 65536
)()

bytes_read = (
    wintypes.DWORD()
)

total_bytes = 0

stats_bytes = 0
stats_start = time.monotonic()


try:

    while True:

        ok = kernel32.ReadFile(
            handle,
            read_buffer,
            65536,
            ctypes.byref(
                bytes_read
            ),
            None
        )

        if not ok:

            error = (
                ctypes.get_last_error()
            )

            raise OSError(
                error,
                f"USB READ ERROR {error}"
            )

        count = (
            bytes_read.value
        )

        if count == 0:
            continue

        data = bytes(
            read_buffer[:count]
        )

        capture_bridge_jpeg_once(data)

        # The critical line:
        #
        # Send EXACTLY the bytes received from ESP.
        sock.sendall(
            data
        )

        total_bytes += count
        stats_bytes += count

        now = (
            time.monotonic()
        )

        elapsed = (
            now - stats_start
        )

        if elapsed >= 1.0:

            mbit = (
                stats_bytes
                * 8.0
                / elapsed
                / 1_000_000.0
            )

            print(
                f"BRIDGE | "
                f"USB->TCP={mbit:.2f} Mbit/s | "
                f"TOTAL={total_bytes}"
            )

            stats_bytes = 0
            stats_start = now


except KeyboardInterrupt:

    print()
    print("Stopping bridge...")


finally:

    kernel32.CloseHandle(
        handle
    )

    sock.close()

    print(
        "BRIDGE STOPPED"
    )