#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>
#include <poll.h>

// =====================================================
// ESP32 USB VIDEO PROTOCOL
//
// 4 bytes  MAGIC      "ESPJ"
// 4 bytes  JPEG_SIZE  uint32 little-endian
// 4 bytes  FRAME_ID   uint32 little-endian
// 4 bytes  CRC32      uint32 little-endian
// N bytes  JPEG
// =====================================================

static const char* PORT = "/dev/ttyACM0";

static const uint8_t MAGIC[4] =
{
    'E', 'S', 'P', 'J'
};

static const size_t HEADER_SIZE = 16;

static const uint32_t MAX_JPEG_SIZE =
    500000;

// =====================================================
// LITTLE-ENDIAN UINT32
// =====================================================

uint32_t readU32LE(
    const uint8_t* p
)
{
    return
        ((uint32_t)p[0]) |
        ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) |
        ((uint32_t)p[3] << 24);
}

// =====================================================
// CRC32
//
// Same polynomial as ESP32 usb_video.cpp.
// =====================================================

uint32_t calculateCRC32(
    const uint8_t* data,
    size_t length
)
{
    uint32_t crc =
        0xFFFFFFFF;

    for (
        size_t i = 0;
        i < length;
        i++
    )
    {
        crc ^=
            data[i];

        for (
            int bit = 0;
            bit < 8;
            bit++
        )
        {
            if (
                crc & 1
            )
            {
                crc =
                    (crc >> 1) ^
                    0xEDB88320;
            }
            else
            {
                crc >>=
                    1;
            }
        }
    }

    return
        crc ^ 0xFFFFFFFF;
}

// =====================================================
// OPEN /dev/ttyACM0
//
// O_NONBLOCK is important:
//
// read() takes whatever bytes are already available.
// It does NOT wait for 64 KB or for a 100 ms timeout.
// =====================================================

int openUsbPort()
{
    int fd =
        open(
            PORT,
            O_RDWR |
            O_NOCTTY |
            O_NONBLOCK
        );

    if (
        fd < 0
    )
    {
        std::cerr
            << "Cannot open "
            << PORT
            << ": "
            << std::strerror(errno)
            << std::endl;

        return -1;
    }

    termios tty = {};

    if (
        tcgetattr(
            fd,
            &tty
        ) != 0
    )
    {
        std::cerr
            << "tcgetattr failed: "
            << std::strerror(errno)
            << std::endl;

        close(fd);

        return -1;
    }

    // Raw binary mode.
    //
    // Linux must not interpret JPEG bytes as
    // terminal control characters.
    cfmakeraw(
        &tty
    );

    // CDC compatibility value.
    // Native USB itself is NOT physically limited
    // to 115200 bit/s by this setting.
    cfsetispeed(
        &tty,
        B115200
    );

    cfsetospeed(
        &tty,
        B115200
    );

    tty.c_cflag |=
        CLOCAL |
        CREAD;

    tty.c_cflag &=
        ~CRTSCTS;

    tty.c_cc[VMIN] =
        0;

    tty.c_cc[VTIME] =
        0;

    if (
        tcsetattr(
            fd,
            TCSANOW,
            &tty
        ) != 0
    )
    {
        std::cerr
            << "tcsetattr failed: "
            << std::strerror(errno)
            << std::endl;

        close(fd);

        return -1;
    }

    return fd;
}

// =====================================================
// MAIN
// =====================================================

int main()
{
    int fd =
        openUsbPort();

    if (
        fd < 0
    )
    {
        return 1;
    }

    std::cout
        << "OPEN: "
        << PORT
        << std::endl;

    std::cout
        << "C++ LOW-LATENCY USB VIDEO"
        << std::endl;

    std::cout
        << "Press Q in video window to exit"
        << std::endl;

    // =================================================
    // RECEIVE BUFFER
    // =================================================

    std::vector<uint8_t> rxBuffer;

    rxBuffer.reserve(
        1024 * 1024
    );

    uint8_t readBuffer[
        65536
    ];

    // Only the newest complete valid JPEG from each
    // processing cycle is decoded/displayed.
    //
    // This prevents an old-frame queue from building.
    std::vector<uint8_t> latestJpeg;

    // =================================================
    // STATISTICS
    // =================================================

    uint64_t rxBytes =
        0;

    uint64_t rxFrames =
        0;

    uint64_t displayFrames =
        0;

    uint64_t crcErrors =
        0;

    uint64_t jpegErrors =
        0;

    uint64_t frameGaps =
        0;

    uint64_t jpegBytes =
        0;

    bool haveLastFrameId =
        false;

    uint32_t lastFrameId =
        0;

    uint32_t latestFrameId =
        0;

    using Clock =
        std::chrono::steady_clock;

    auto statsStart =
        Clock::now();

    // =================================================
    // WINDOW
    //
    // WINDOW_AUTOSIZE keeps VGA at native 640x480.
    // This is better for judging actual image quality.
    // =================================================

    const std::string windowName =
        "ESP32-S3 USB Video C++";

    cv::namedWindow(
        windowName,
        cv::WINDOW_AUTOSIZE
    );

    bool running =
        true;

    // =================================================
    // MAIN LOOP
    // =================================================

    while (
        running
    )
    {
        // ---------------------------------------------
        // Wait briefly for incoming USB data.
        //
        // 2 ms maximum wait:
        // no artificial 100 ms latency.
        // ---------------------------------------------

        pollfd pfd = {};

        pfd.fd =
            fd;

        pfd.events =
            POLLIN;

        poll(
            &pfd,
            1,
            2
        );

        // ---------------------------------------------
        // DRAIN ALL CURRENTLY AVAILABLE USB BYTES
        //
        // This is a major difference from the old
        // Python viewer.
        // ---------------------------------------------

        while (
            true
        )
        {
            ssize_t count =
                read(
                    fd,
                    readBuffer,
                    sizeof(readBuffer)
                );

            if (
                count > 0
            )
            {
                rxBuffer.insert(
                    rxBuffer.end(),
                    readBuffer,
                    readBuffer + count
                );

                rxBytes +=
                    (uint64_t)count;

                continue;
            }

            if (
                count < 0 &&
                (
                    errno == EAGAIN ||
                    errno == EWOULDBLOCK
                )
            )
            {
                break;
            }

            if (
                count == 0
            )
            {
                break;
            }

            if (
                count < 0
            )
            {
                std::cerr
                    << "USB READ ERROR: "
                    << std::strerror(errno)
                    << std::endl;

                running =
                    false;

                break;
            }
        }

        // ---------------------------------------------
        // SAFETY
        //
        // If synchronization were completely lost,
        // do not allow RAM usage to grow forever.
        // ---------------------------------------------

        if (
            rxBuffer.size()
            > 2 * 1024 * 1024
        )
        {
            std::cerr
                << "RX BUFFER OVERFLOW - RESYNC"
                << std::endl;

            if (
                rxBuffer.size() > 3
            )
            {
                std::vector<uint8_t> tail(
                    rxBuffer.end() - 3,
                    rxBuffer.end()
                );

                rxBuffer.swap(
                    tail
                );
            }
        }

        // ---------------------------------------------
        // PARSE EVERY COMPLETE ESPJ PACKET
        //
        // Important:
        // We process ALL accumulated packets,
        // but keep only the newest JPEG for display.
        // ---------------------------------------------

        latestJpeg.clear();

        while (
            true
        )
        {
            auto magicPos =
                std::search(
                    rxBuffer.begin(),
                    rxBuffer.end(),
                    MAGIC,
                    MAGIC + 4
                );

            // No ESPJ found.
            if (
                magicPos ==
                rxBuffer.end()
            )
            {
                // Keep only last 3 bytes because ESPJ
                // may be split across two USB reads.
                if (
                    rxBuffer.size() > 3
                )
                {
                    rxBuffer.erase(
                        rxBuffer.begin(),
                        rxBuffer.end() - 3
                    );
                }

                break;
            }

            // Delete garbage before ESPJ.
            if (
                magicPos !=
                rxBuffer.begin()
            )
            {
                rxBuffer.erase(
                    rxBuffer.begin(),
                    magicPos
                );
            }

            // Need full 16-byte header.
            if (
                rxBuffer.size()
                < HEADER_SIZE
            )
            {
                break;
            }

            uint32_t jpegSize =
                readU32LE(
                    rxBuffer.data() + 4
                );

            uint32_t frameId =
                readU32LE(
                    rxBuffer.data() + 8
                );

            uint32_t expectedCrc =
                readU32LE(
                    rxBuffer.data() + 12
                );

            // Header sanity check.
            if (
                jpegSize < 100 ||
                jpegSize > MAX_JPEG_SIZE
            )
            {
                std::cerr
                    << "BAD HEADER | SIZE="
                    << jpegSize
                    << std::endl;

                rxBuffer.erase(
                    rxBuffer.begin()
                );

                continue;
            }

            size_t packetSize =
                HEADER_SIZE +
                (size_t)jpegSize;

            // Packet has not completely arrived yet.
            if (
                rxBuffer.size()
                < packetSize
            )
            {
                break;
            }

            const uint8_t* jpeg =
                rxBuffer.data()
                + HEADER_SIZE;

            rxFrames++;

            jpegBytes +=
                jpegSize;

            // -----------------------------------------
            // FRAME ID
            // -----------------------------------------

            if (
                haveLastFrameId
            )
            {
                uint32_t delta =
                    frameId -
                    lastFrameId;

                if (
                    delta > 1 &&
                    delta < 0x80000000u
                )
                {
                    uint32_t lost =
                        delta - 1;

                    frameGaps +=
                        lost;

                    std::cerr
                        << "FRAME GAP | "
                        << "last="
                        << lastFrameId
                        << " current="
                        << frameId
                        << " lost="
                        << lost
                        << std::endl;
                }
            }

            lastFrameId =
                frameId;

            haveLastFrameId =
                true;

            // -----------------------------------------
            // CRC32
            // -----------------------------------------

            uint32_t actualCrc =
                calculateCRC32(
                    jpeg,
                    jpegSize
                );

            bool crcOk =
                (
                    actualCrc ==
                    expectedCrc
                );

            if (
                !crcOk
            )
            {
                crcErrors++;

                std::cerr
                    << "CRC FAIL | ID="
                    << frameId
                    << std::endl;
            }

            // -----------------------------------------
            // JPEG START / END MARKERS
            // -----------------------------------------

            bool jpegMarkersOk =
                (
                    jpegSize >= 4 &&
                    jpeg[0] == 0xFF &&
                    jpeg[1] == 0xD8 &&
                    jpeg[jpegSize - 2] == 0xFF &&
                    jpeg[jpegSize - 1] == 0xD9
                );

            if (
                !jpegMarkersOk
            )
            {
                jpegErrors++;

                std::cerr
                    << "CORRUPT JPEG | ID="
                    << frameId
                    << std::endl;
            }

            // -----------------------------------------
            // KEEP ONLY NEWEST GOOD JPEG
            // -----------------------------------------

            if (
                crcOk &&
                jpegMarkersOk
            )
            {
                latestJpeg.assign(
                    jpeg,
                    jpeg + jpegSize
                );

                latestFrameId =
                    frameId;
            }

            // Remove complete packet.
            rxBuffer.erase(
                rxBuffer.begin(),
                rxBuffer.begin() + packetSize
            );
        }

        // ---------------------------------------------
        // DECODE ONLY THE NEWEST FRAME
        //
        // If USB delivered 4 frames while OpenCV was
        // busy, frames 1-3 are validated but only
        // frame 4 is displayed.
        //
        // Result:
        // no multi-second video backlog.
        // ---------------------------------------------

        if (
            !latestJpeg.empty()
        )
        {
            cv::Mat encoded(
                1,
                (int)latestJpeg.size(),
                CV_8UC1,
                latestJpeg.data()
            );

            cv::Mat frame =
                cv::imdecode(
                    encoded,
                    cv::IMREAD_COLOR
                );

            if (
                frame.empty()
            )
            {
                jpegErrors++;

                std::cerr
                    << "JPEG DECODE FAIL | ID="
                    << latestFrameId
                    << std::endl;
            }
            else
            {
                cv::imshow(
                    windowName,
                    frame
                );

                displayFrames++;
            }
        }

        // ---------------------------------------------
        // WINDOW EVENTS
        // ---------------------------------------------

        int key =
            cv::waitKey(1)
            & 0xFF;

        if (
            key == 'q' ||
            key == 27
        )
        {
            running =
                false;
        }

        // ---------------------------------------------
        // STATS ONCE PER SECOND
        // ---------------------------------------------

        auto now =
            Clock::now();

        double elapsed =
            std::chrono::duration<double>(
                now -
                statsStart
            ).count();

        if (
            elapsed >= 1.0
        )
        {
            double rxFps =
                rxFrames /
                elapsed;

            double displayFps =
                displayFrames /
                elapsed;

            double mbit =
                (
                    rxBytes *
                    8.0
                ) /
                elapsed /
                1000000.0;

            double avgJpegKb =
                rxFrames > 0
                ?
                (
                    jpegBytes /
                    (double)rxFrames /
                    1024.0
                )
                :
                0.0;

            std::cout
                << "VIDEO"
                << " | RX_FPS="
                << rxFps
                << " | DISPLAY_FPS="
                << displayFps
                << " | USB="
                << mbit
                << " Mbit/s"
                << " | JPEG="
                << avgJpegKb
                << " KB"
                << " | ID="
                << (
                    haveLastFrameId
                    ? lastFrameId
                    : 0
                )
                << " | CRC_ERR="
                << crcErrors
                << " | JPEG_ERR="
                << jpegErrors
                << " | GAPS="
                << frameGaps
                << std::endl;

            rxBytes =
                0;

            rxFrames =
                0;

            displayFrames =
                0;

            jpegBytes =
                0;

            statsStart =
                now;
        }
    }

    // =================================================
    // CLEANUP
    // =================================================

    close(
        fd
    );

    cv::destroyAllWindows();

    std::cout
        << "STOPPED"
        << std::endl;

    std::cout
        << "CRC errors: "
        << crcErrors
        << std::endl;

    std::cout
        << "JPEG errors: "
        << jpegErrors
        << std::endl;

    std::cout
        << "Frame gaps: "
        << frameGaps
        << std::endl;

    return 0;
}
