#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <unistd.h>
#include <vector>
#include <poll.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>


// =====================================================
// TCP
// Windows bridge -> WSL
// =====================================================

static const uint16_t TCP_PORT = 5000;


// =====================================================
// ESP32 VIDEO PROTOCOL
//
// ESPJ
// JPEG_SIZE
// FRAME_ID
// CRC32
// JPEG
// =====================================================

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
// Same algorithm as ESP usb_video.cpp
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
// CREATE TCP SERVER
// =====================================================

int createServer()
{
    int serverFd =
        socket(
            AF_INET,
            SOCK_STREAM,
            0
        );

    if (
        serverFd < 0
    )
    {
        std::cerr
            << "socket() failed: "
            << std::strerror(errno)
            << std::endl;

        return -1;
    }

    int reuse = 1;

    setsockopt(
        serverFd,
        SOL_SOCKET,
        SO_REUSEADDR,
        &reuse,
        sizeof(reuse)
    );

    sockaddr_in address = {};

    address.sin_family =
        AF_INET;

    address.sin_addr.s_addr =
        htonl(INADDR_ANY);

    address.sin_port =
        htons(TCP_PORT);

    if (
        bind(
            serverFd,
            reinterpret_cast<sockaddr*>(
                &address
            ),
            sizeof(address)
        ) < 0
    )
    {
        std::cerr
            << "bind() failed: "
            << std::strerror(errno)
            << std::endl;

        close(serverFd);

        return -1;
    }

    if (
        listen(
            serverFd,
            1
        ) < 0
    )
    {
        std::cerr
            << "listen() failed: "
            << std::strerror(errno)
            << std::endl;

        close(serverFd);

        return -1;
    }

    return serverFd;
}


// =====================================================
// MAIN
// =====================================================

int main()
{
    // =================================================
    // TCP SERVER
    // =================================================

    int serverFd =
        createServer();

    if (
        serverFd < 0
    )
    {
        return 1;
    }

    std::cout
        << "================================"
        << std::endl;

    std::cout
        << "WSL TCP VIDEO RECEIVER"
        << std::endl;

    std::cout
        << "LISTENING ON TCP PORT "
        << TCP_PORT
        << std::endl;

    std::cout
        << "Waiting for Windows bridge..."
        << std::endl;

    std::cout
        << "================================"
        << std::endl;


    // =================================================
    // ACCEPT WINDOWS CONNECTION
    // =================================================

    sockaddr_in clientAddress = {};

    socklen_t clientLength =
        sizeof(clientAddress);

    int clientFd =
        accept(
            serverFd,
            reinterpret_cast<sockaddr*>(
                &clientAddress
            ),
            &clientLength
        );

    if (
        clientFd < 0
    )
    {
        std::cerr
            << "accept() failed: "
            << std::strerror(errno)
            << std::endl;

        close(serverFd);

        return 1;
    }


    // We only need one Windows bridge.
    close(
        serverFd
    );


    // =================================================
    // LOW LATENCY TCP
    // =================================================

    int noDelay = 1;

    setsockopt(
        clientFd,
        IPPROTO_TCP,
        TCP_NODELAY,
        &noDelay,
        sizeof(noDelay)
    );


    // Non-blocking receive.
    int flags =
        fcntl(
            clientFd,
            F_GETFL,
            0
        );

    fcntl(
        clientFd,
        F_SETFL,
        flags | O_NONBLOCK
    );


    std::cout
        << "WINDOWS BRIDGE CONNECTED"
        << std::endl;

    std::cout
        << "C++ LOW-LATENCY VIDEO STARTED"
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


    // Most recent complete good JPEG.
    std::vector<uint8_t> latestJpeg;

    uint32_t latestFrameId =
        0;


    // =================================================
    // STATISTICS
    // =================================================

    uint64_t tcpBytes =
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


    using Clock =
        std::chrono::steady_clock;

    auto statsStart =
        Clock::now();


    // =================================================
    // VIDEO WINDOW
    // =================================================

    const std::string windowName =
        "ESP32-S3 TCP Video - WSL";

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
        // Wait max 2 ms for TCP data.
        // ---------------------------------------------

        pollfd pfd = {};

        pfd.fd =
            clientFd;

        pfd.events =
            POLLIN;

        poll(
            &pfd,
            1,
            2
        );


        // ---------------------------------------------
        // DRAIN EVERYTHING CURRENTLY AVAILABLE
        // ---------------------------------------------

        while (
            true
        )
        {
            ssize_t count =
                recv(
                    clientFd,
                    readBuffer,
                    sizeof(readBuffer),
                    0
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

                tcpBytes +=
                    (uint64_t)count;

                continue;
            }


            // Windows bridge closed connection.
            if (
                count == 0
            )
            {
                std::cerr
                    << "WINDOWS BRIDGE DISCONNECTED"
                    << std::endl;

                running =
                    false;

                break;
            }


            if (
                errno == EAGAIN ||
                errno == EWOULDBLOCK
            )
            {
                break;
            }


            std::cerr
                << "TCP READ ERROR: "
                << std::strerror(errno)
                << std::endl;

            running =
                false;

            break;
        }


        // ---------------------------------------------
        // SAFETY AGAINST LOST SYNCHRONIZATION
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
        // PARSE EVERY COMPLETE ESPJ FRAME
        //
        // All frames are validated.
        // Only newest valid frame is displayed.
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


            // No ESPJ.
            if (
                magicPos ==
                rxBuffer.end()
            )
            {
                // ESPJ can be split between recv() calls.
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


            // Remove anything before ESPJ.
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


            // Need complete header.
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


            // -----------------------------------------
            // HEADER SANITY
            // -----------------------------------------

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


            // Full JPEG not received yet.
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
            // FRAME ID / LOST FRAMES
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
            // CRC32 CHECK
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
            // JPEG MARKERS
            //
            // FF D8 = start
            // FF D9 = end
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
            // KEEP ONLY NEWEST GOOD FRAME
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
                    tcpBytes *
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
                << " | TCP="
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


            tcpBytes =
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
        clientFd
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
