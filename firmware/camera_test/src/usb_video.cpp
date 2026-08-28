#include <Arduino.h>
#include "USB.h"
#include "esp_camera.h"

// =====================================================
// USB
//
// Serial    -> CH343 -> COM8 -> DEBUG
// USBSerial -> Native USB-OTG -> JPEG DATA
// =====================================================

USBCDC USBSerial;

// =====================================================
// CAMERA PINS
// Freenove ESP32-S3 WROOM
// =====================================================

#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1

#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5

#define Y2_GPIO_NUM     11
#define Y3_GPIO_NUM      9
#define Y4_GPIO_NUM      8
#define Y5_GPIO_NUM     10
#define Y6_GPIO_NUM     12
#define Y7_GPIO_NUM     18
#define Y8_GPIO_NUM     17
#define Y9_GPIO_NUM     16

#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define PCLK_GPIO_NUM   13

// =====================================================
// USB FRAME PROTOCOL
//
// Every frame:
//
// 4 bytes  MAGIC      "ESPJ"
// 4 bytes  JPEG_SIZE  uint32 little-endian
// 4 bytes  FRAME_ID   uint32 little-endian
// 4 bytes  CRC32      uint32 little-endian
// N bytes  JPEG
//
// Example:
//
// ESPJ | 18342 | 105 | CRC32 | FF D8 ... FF D9
// =====================================================

static const uint8_t FRAME_MAGIC[4] =
{
    'E', 'S', 'P', 'J'
};

static const size_t HEADER_SIZE =
    16;

static const size_t USB_CHUNK_SIZE =
    16384;

static uint32_t frameId =
    0;

// =====================================================
// STATISTICS
// =====================================================

static uint32_t sentFrames =
    0;

static uint32_t droppedFrames =
    0;

static uint64_t sentBytes =
    0;

static unsigned long statsStartMs =
    0;

// =====================================================
// DIAGNOSTIC TIMING: ENABLED
//
// FB_GET     = waiting for a ready framebuffer.
// CRC        = software CRC32 calculation.
// USB_WRITE  = header + JPEG native USB write.
// TOTAL      = complete loop cycle for one valid frame.
// =====================================================

static uint64_t diagnosticFbGetUs =
    0;

static uint64_t diagnosticCrcUs =
    0;

static uint64_t diagnosticUsbUs =
    0;

static uint64_t diagnosticTotalUs =
    0;

static uint64_t diagnosticJpegBytes =
    0;

static uint32_t diagnosticFrames =
    0;

static unsigned long diagnosticFbGetMaxUs =
    0;

static unsigned long diagnosticCrcMaxUs =
    0;

static unsigned long diagnosticUsbMaxUs =
    0;

static unsigned long diagnosticTotalMaxUs =
    0;

// =====================================================
// CAMERA INITIALIZATION
//
// IMPORTANT:
// These are the settings from the working video stream.
// =====================================================

bool initCamera()
{
    camera_config_t config = {};

    config.ledc_channel =
        LEDC_CHANNEL_0;

    config.ledc_timer =
        LEDC_TIMER_0;

    config.pin_d0 =
        Y2_GPIO_NUM;

    config.pin_d1 =
        Y3_GPIO_NUM;

    config.pin_d2 =
        Y4_GPIO_NUM;

    config.pin_d3 =
        Y5_GPIO_NUM;

    config.pin_d4 =
        Y6_GPIO_NUM;

    config.pin_d5 =
        Y7_GPIO_NUM;

    config.pin_d6 =
        Y8_GPIO_NUM;

    config.pin_d7 =
        Y9_GPIO_NUM;

    config.pin_xclk =
        XCLK_GPIO_NUM;

    config.pin_pclk =
        PCLK_GPIO_NUM;

    config.pin_vsync =
        VSYNC_GPIO_NUM;

    config.pin_href =
        HREF_GPIO_NUM;

    config.pin_sccb_sda =
        SIOD_GPIO_NUM;

    config.pin_sccb_scl =
        SIOC_GPIO_NUM;

    config.pin_pwdn =
        PWDN_GPIO_NUM;

    config.pin_reset =
        RESET_GPIO_NUM;

    config.xclk_freq_hz =
        17500000;

    config.pixel_format =
        PIXFORMAT_JPEG;

    config.frame_size =
        FRAMESIZE_VGA;

    config.jpeg_quality =
        10;

    // Working configuration:
    config.fb_count =
        3;

    config.fb_location =
        CAMERA_FB_IN_PSRAM;

    config.grab_mode =
        CAMERA_GRAB_LATEST;

    Serial.println(
        "Initializing camera..."
    );

    esp_err_t result =
        esp_camera_init(
            &config
        );

    if (
        result != ESP_OK
    )
    {
        Serial.printf(
            "CAMERA INIT FAILED: 0x%x\n",
            result
        );

        return false;
    }

    Serial.println(
        "CAMERA INIT: OK"
    );

    sensor_t *sensor =
        esp_camera_sensor_get();

    if (sensor != nullptr)
    {
        Serial.printf(
            "CAMERA SENSOR: OV3660 | PID=0x%04X\n",
            sensor->id.PID
        );
        if (
            sensor->set_reg == nullptr ||
            sensor->get_reg == nullptr
        )
        {
            Serial.println(
                "OV3660 PLL TEST FAILED: register API unavailable"
            );

            return false;
        }

        // Change only SC_PLLS_CTRL1 multiplier bits:
        // 0x1E (30) -> 0x1F (31).
        int pllWriteResult =
            sensor->set_reg(
                sensor,
                0x303B,
                0x1F,
                0x1F
            );

        if (pllWriteResult != 0)
        {
            Serial.printf(
                "OV3660 PLL TEST FAILED: write result=%d\n",
                pllWriteResult
            );

            return false;
        }

        int pllMultiplier =
            sensor->get_reg(
                sensor,
                0x303B,
                0x1F
            );

        if (pllMultiplier != 0x1F)
        {
            Serial.printf(
                "OV3660 PLL TEST FAILED: readback=0x%02X\n",
                pllMultiplier
            );

            return false;
        }

        Serial.println(
            "OV3660 PLL TEST: XCLK=17500000 | MUL=31"
        );
    }
    else
    {
        Serial.println(
            "CAMERA SENSOR PID: READ FAILED"
        );
    }

    return true;
}

// =====================================================
// CRC32
//
// ESP calculates CRC32 over JPEG bytes BEFORE USB.
// WSL calculates CRC32 again AFTER USB.
//
// Same CRC:
//   bytes arrived unchanged.
//
// Different CRC:
//   bytes were changed/lost during transport.
// =====================================================

// CRC32 TABLE TEST: ENABLED
//
// 256 entries * 4 bytes = 1024 bytes internal RAM.
static uint32_t crc32Table[256];

static bool crc32TableReady = false;
static bool crc32FrameSelfTestDone = false;
static bool crc32FrameSelfTestPassed = false;

static void initializeCRC32Table()
{
    for (uint32_t index = 0; index < 256; index++)
    {
        uint32_t value = index;

        for (int bit = 0; bit < 8; bit++)
        {
            value =
                (value >> 1) ^
                (
                    0xEDB88320u &
                    (0u - (value & 1u))
                );
        }

        crc32Table[index] = value;
    }

    crc32TableReady = true;
}

// Returns internal CRC state.
// Final XOR remains inside calculateCRC32().
static uint32_t calculateCRC32TableState(
    const uint8_t* data,
    size_t length
)
{
    if (!crc32TableReady)
    {
        initializeCRC32Table();
    }

    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < length; i++)
    {
        uint8_t tableIndex =
            static_cast<uint8_t>(
                crc ^ data[i]
            );

        crc =
            (crc >> 8) ^
            crc32Table[tableIndex];
    }

    return crc;
}

// Old method is retained only for self-tests.
static uint32_t calculateCRC32BitwiseReference(
    const uint8_t* data,
    size_t length
)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (int bit = 0; bit < 8; bit++)
        {
            crc =
                (crc >> 1) ^
                (
                    0xEDB88320u &
                    (0u - (crc & 1u))
                );
        }
    }

    return crc ^ 0xFFFFFFFFu;
}

static bool runCRC32TableSelfTest()
{
    static const uint8_t testData[] =
    {
        '1', '2', '3',
        '4', '5', '6',
        '7', '8', '9'
    };

    initializeCRC32Table();

    uint32_t referenceResult =
        calculateCRC32BitwiseReference(
            testData,
            sizeof(testData)
        );

    uint32_t tableResult =
        calculateCRC32TableState(
            testData,
            sizeof(testData)
        ) ^
        0xFFFFFFFFu;

    const uint32_t expectedResult =
        0xCBF43926u;

    if (
        referenceResult != expectedResult ||
        tableResult != expectedResult ||
        tableResult != referenceResult
    )
    {
        Serial.printf(
            "CRC32 TABLE SELF-TEST FAILED: "
            "reference=0x%08X | table=0x%08X\n",
            referenceResult,
            tableResult
        );

        return false;
    }

    Serial.printf(
        "CRC32 TABLE SELF-TEST: PASS | CRC=0x%08X\n",
        tableResult
    );

    Serial.println(
        "CRC32 MODE: TABLE-256"
    );

    return true;
}
uint32_t calculateCRC32(
    const uint8_t* data,
    size_t length
)
{
    unsigned long crcStartUs =
        micros();
    uint32_t crc =
        calculateCRC32TableState(
            data,
            length
        );

    uint32_t result =
        crc ^ 0xFFFFFFFF;

    unsigned long crcDurationUs =
        micros() - crcStartUs;

    diagnosticCrcUs +=
        crcDurationUs;

    if (
        crcDurationUs >
        diagnosticCrcMaxUs
    )
    {
        diagnosticCrcMaxUs =
            crcDurationUs;
    }

    return result;
}

// =====================================================
// BUILD FRAME HEADER
// =====================================================

void buildHeader(
    uint8_t* header,
    uint32_t jpegSize,
    uint32_t id,
    uint32_t crc
)
{
    // MAGIC

    header[0] =
        FRAME_MAGIC[0];

    header[1] =
        FRAME_MAGIC[1];

    header[2] =
        FRAME_MAGIC[2];

    header[3] =
        FRAME_MAGIC[3];

    // JPEG SIZE

    header[4] =
        (jpegSize >> 0) & 0xFF;

    header[5] =
        (jpegSize >> 8) & 0xFF;

    header[6] =
        (jpegSize >> 16) & 0xFF;

    header[7] =
        (jpegSize >> 24) & 0xFF;

    // FRAME ID

    header[8] =
        (id >> 0) & 0xFF;

    header[9] =
        (id >> 8) & 0xFF;

    header[10] =
        (id >> 16) & 0xFF;

    header[11] =
        (id >> 24) & 0xFF;

    // CRC32

    header[12] =
        (crc >> 0) & 0xFF;

    header[13] =
        (crc >> 8) & 0xFF;

    header[14] =
        (crc >> 16) & 0xFF;

    header[15] =
        (crc >> 24) & 0xFF;
}

// =====================================================
// ROBUST USB WRITE
//
// This is the version from the working video stream.
// =====================================================

bool writeUsbData(
    const uint8_t* data,
    size_t length
)
{
    unsigned long usbStartUs =
        micros();
    size_t totalWritten =
        0;

    unsigned long startMs =
        millis();

    while (
        totalWritten < length
    )
    {
        size_t remaining =
            length - totalWritten;

        size_t chunk =
            remaining > USB_CHUNK_SIZE
                ? USB_CHUNK_SIZE
                : remaining;

        size_t written =
            USBSerial.write(
                data + totalWritten,
                chunk
            );

        if (
            written > 0
        )
        {
            totalWritten +=
                written;

            // Host accepted data,
            // therefore reset timeout.
            startMs =
                millis();
        }
        else
        {
            if (
                millis() - startMs > 1000
            )
            {
                unsigned long usbDurationUs =
                    micros() - usbStartUs;

                diagnosticUsbUs +=
                    usbDurationUs;

                if (
                    usbDurationUs >
                    diagnosticUsbMaxUs
                )
                {
                    diagnosticUsbMaxUs =
                        usbDurationUs;
                }

                return false;
            }

            delay(
                1
            );
        }

        yield();
    }

    
    unsigned long usbDurationUs =
        micros() - usbStartUs;

    diagnosticUsbUs +=
        usbDurationUs;

    if (
        usbDurationUs >
        diagnosticUsbMaxUs
    )
    {
        diagnosticUsbMaxUs =
            usbDurationUs;
    }

    return true;
}

// =====================================================
// SEND ONE JPEG FRAME
// =====================================================

bool sendFrame(
    camera_fb_t* frame
)
{
    if (
        frame == nullptr ||
        frame->buf == nullptr ||
        frame->len == 0
    )
    {
        return false;
    }

    // CRC is calculated while framebuffer
    // still belongs to us.
    uint32_t crc =
        calculateCRC32(
            frame->buf,
            frame->len
        );

    // Compare both algorithms on the first real JPEG.
    if (!crc32FrameSelfTestDone)
    {
        uint32_t referenceCrc =
            calculateCRC32BitwiseReference(
                frame->buf,
                frame->len
            );

        crc32FrameSelfTestDone = true;

        crc32FrameSelfTestPassed =
            (referenceCrc == crc);

        if (!crc32FrameSelfTestPassed)
        {
            Serial.printf(
                "CRC32 FRAME SELF-TEST FAILED: "
                "reference=0x%08X | table=0x%08X\n",
                referenceCrc,
                crc
            );
        }

        if (crc32FrameSelfTestPassed)
        {
            Serial.printf(
                "CRC32 FRAME SELF-TEST: PASS | "
                "JPEG=%u bytes | CRC=0x%08X\n",
                (unsigned int)frame->len,
                crc
            );
        }
    }

    if (!crc32FrameSelfTestPassed)
    {
        return false;
    }

    uint8_t header[
        HEADER_SIZE
    ];

    buildHeader(
        header,
        (uint32_t)frame->len,
        frameId,
        crc
    );

    // -------------------------------------------------
    // Send header
    // ESPJ + SIZE + ID + CRC32
    // -------------------------------------------------

    if (
        !writeUsbData(
            header,
            HEADER_SIZE
        )
    )
    {
        return false;
    }

    // -------------------------------------------------
    // Send JPEG
    // -------------------------------------------------

    if (
        !writeUsbData(
            frame->buf,
            frame->len
        )
    )
    {
        return false;
    }

    sentBytes +=
        HEADER_SIZE +
        frame->len;

    frameId++;

    return true;
}

// =====================================================
// PRINT STATISTICS TO COM8
// =====================================================

void printStats()
{
    unsigned long now =
        millis();

    unsigned long elapsedMs =
        now -
        statsStartMs;

    if (
        elapsedMs < 1000
    )
    {
        return;
    }

    float seconds =
        elapsedMs /
        1000.0f;

    float fps =
        sentFrames /
        seconds;

    float mbps =
        (sentBytes * 8.0f) /
        seconds /
        1000000.0f;

    Serial.printf(
        "VIDEO | FPS=%.1f | USB=%.2f Mbit/s | SENT=%u | DROP=%u\n",
        fps,
        mbps,
        sentFrames,
        droppedFrames
    );

    if (
        diagnosticFrames > 0
    )
    {
        float diagnosticCount =
            (float)diagnosticFrames;

        float averageJpegKb =
            (float)diagnosticJpegBytes /
            diagnosticCount /
            1024.0f;

        float averageFbGetMs =
            (float)diagnosticFbGetUs /
            diagnosticCount /
            1000.0f;

        float averageCrcMs =
            (float)diagnosticCrcUs /
            diagnosticCount /
            1000.0f;

        float averageUsbMs =
            (float)diagnosticUsbUs /
            diagnosticCount /
            1000.0f;

        float averageTotalMs =
            (float)diagnosticTotalUs /
            diagnosticCount /
            1000.0f;

        Serial.printf(
            "DIAG | N=%u | JPEG=%.1f KB | "
            "FB_GET=%.2f/%.2f ms | "
            "CRC=%.2f/%.2f ms | "
            "USB_WRITE=%.2f/%.2f ms | "
            "TOTAL=%.2f/%.2f ms\n",
            diagnosticFrames,
            averageJpegKb,
            averageFbGetMs,
            diagnosticFbGetMaxUs / 1000.0f,
            averageCrcMs,
            diagnosticCrcMaxUs / 1000.0f,
            averageUsbMs,
            diagnosticUsbMaxUs / 1000.0f,
            averageTotalMs,
            diagnosticTotalMaxUs / 1000.0f
        );
    }

    diagnosticFbGetUs =
        0;

    diagnosticCrcUs =
        0;

    diagnosticUsbUs =
        0;

    diagnosticTotalUs =
        0;

    diagnosticJpegBytes =
        0;

    diagnosticFrames =
        0;

    diagnosticFbGetMaxUs =
        0;

    diagnosticCrcMaxUs =
        0;

    diagnosticUsbMaxUs =
        0;

    diagnosticTotalMaxUs =
        0;


    sentFrames =
        0;

    droppedFrames =
        0;

    sentBytes =
        0;

    statsStartMs =
        now;
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
    // -------------------------------------------------
    // CH343 / COM8
    // Debug only.
    // -------------------------------------------------

    Serial.begin(
        115200
    );

    delay(
        1500
    );

    Serial.println();

    Serial.println(
        "================================"
    );

    Serial.println(
        "ESP32-S3 USB VIDEO + CRC32"
    );

    Serial.println(
        "COM8       = DEBUG"
    );

    Serial.println(
        "NATIVE USB = JPEG STREAM"
    );

    Serial.println(
        "================================"
    );

    // CRC32 table startup validation.
    if (!runCRC32TableSelfTest())
    {
        Serial.println(
            "STOP: CRC32 TABLE SELF-TEST FAILED"
        );

        while (true)
        {
            delay(1000);
        }
    }

    // -------------------------------------------------
    // -------------------------------------------------
    // PSRAM
    // -------------------------------------------------

    if (
        !psramFound()
    )
    {
        Serial.println(
            "PSRAM: NOT FOUND"
        );

        Serial.println(
            "STOP"
        );

        while (
            true
        )
        {
            delay(
                1000
            );
        }
    }

    Serial.printf(
        "PSRAM: FOUND | %u bytes\n",
        ESP.getPsramSize()
    );

    // -------------------------------------------------
    // CAMERA
    // -------------------------------------------------

    if (
        !initCamera()
    )
    {
        Serial.println(
            "STOP: CAMERA FAILED"
        );

        while (
            true
        )
        {
            delay(
                1000
            );
        }
    }

    // -------------------------------------------------
    // Native USB
    // -------------------------------------------------

    USBSerial.setTxTimeoutMs(
        100
    );

    USBSerial.begin();

    USB.begin();

    Serial.println(
        "NATIVE USB: STARTED"
    );

    Serial.println(
        "USB VIDEO READY"
    );

    Serial.println(
        "Waiting for host reader..."
    );

    Serial.println(
        "================================"
    );

    statsStartMs =
        millis();
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
    unsigned long totalStartUs =
        micros();

    unsigned long fbGetStartUs =
        totalStartUs;
    camera_fb_t* frame =
        esp_camera_fb_get();

    unsigned long fbGetDurationUs =
        micros() - fbGetStartUs;

    if (
        frame == nullptr
    )
    {
        droppedFrames++;

        Serial.println(
            "CAMERA ERROR: FRAME CAPTURE FAILED"
        );

        delay(
            5
        );

        return;
    }

    size_t diagnosticJpegLength =
        frame->len;

    bool ok =
        sendFrame(
            frame
        );

    // IMPORTANT:
    // framebuffer is returned exactly ONCE.
    //
    // After this line we NEVER access frame->buf,
    // frame->len or any other frame fields.
    esp_camera_fb_return(
        frame
    );

    unsigned long totalDurationUs =
        micros() - totalStartUs;

    diagnosticFbGetUs +=
        fbGetDurationUs;

    diagnosticTotalUs +=
        totalDurationUs;

    diagnosticJpegBytes +=
        diagnosticJpegLength;

    diagnosticFrames++;

    if (
        fbGetDurationUs >
        diagnosticFbGetMaxUs
    )
    {
        diagnosticFbGetMaxUs =
            fbGetDurationUs;
    }

    if (
        totalDurationUs >
        diagnosticTotalMaxUs
    )
    {
        diagnosticTotalMaxUs =
            totalDurationUs;
    }

    if (
        ok
    )
    {
        sentFrames++;
    }
    else
    {
        droppedFrames++;
    }

    printStats();
}