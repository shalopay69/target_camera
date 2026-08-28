#include <Arduino.h>
#include <SCServo.h>
#include "esp_camera.h"

// =====================================================
// PC / DEBUG SERIAL
// =====================================================

static const uint32_t PC_BAUD = 115200;

// =====================================================
// STS3215 BUS
// =====================================================

SMS_STS st;

static const int SERVO_RX_PIN = 41;
static const int SERVO_TX_PIN = 42;
static const uint32_t SERVO_BAUD = 1000000;

// =====================================================
// SERVO IDS
// =====================================================

static const uint8_t PAN_ID  = 1;
static const uint8_t TILT_ID = 2;

// =====================================================
// SERVO COORDINATE SYSTEM
//
// STS3215 position scale:
//   0 ... 4095 ~= 360°
//
// Physical coordinate center:
//   RAW 2048 = 0°
//
// From this common zero both servos expose their
// full single-turn position spectrum:
//
//   nominal angle: -180° ... 0° ... +180°
//   raw position :     0 ... 2048 ... 4095
//
// +180° is clamped to RAW 4095 because the digital
// position register is 0..4095.
// Mechanical limits of the finished assembly will be
// calibrated separately and must not be confused with
// the servo's own electronic range.
// =====================================================

static const int SERVO_CENTER_RAW = 2048;

static const float SERVO_UNITS_PER_DEGREE =
    4096.0f / 360.0f;

// Full electronic position range on both axes.
static const float PAN_MIN_DEG = -180.0f;
static const float PAN_MAX_DEG =  180.0f;

static const float TILT_MIN_DEG = -180.0f;
static const float TILT_MAX_DEG =  180.0f;

static const int SERVO_RAW_MIN = 0;
static const int SERVO_RAW_MAX = 4095;

// If physical direction turns out reversed,
// change only the corresponding 1 to -1.
static const int PAN_DIRECTION  = 1;
static const int TILT_DIRECTION = 1;

// =====================================================
// MOVEMENT PARAMETERS
// =====================================================

static const uint16_t MOVE_SPEED = 180;
static const uint8_t  MOVE_ACC   = 10;

// =====================================================
// SERVO STATE
// =====================================================

// These flags describe whether the firmware has enabled
// holding torque on each axis.
static bool panHolding = false;
static bool tiltHolding = false;

String inputLine;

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

static bool cameraReady = false;

// =====================================================
// ANGLE <-> RAW CONVERSION
// =====================================================

int degreesToRaw(float degrees, int direction)
{
    float rawOffset =
        degrees *
        SERVO_UNITS_PER_DEGREE *
        direction;

    int raw =
        SERVO_CENTER_RAW +
        (int)roundf(rawOffset);

    // The STS3215 position register is 0..4095.
    // Nominal +180° mathematically gives 4096, therefore
    // clamp the endpoint to the real maximum register value.
    if (raw < SERVO_RAW_MIN)
    {
        raw = SERVO_RAW_MIN;
    }

    if (raw > SERVO_RAW_MAX)
    {
        raw = SERVO_RAW_MAX;
    }

    return raw;
}

float rawToDegrees(int raw, int direction)
{
    return
        ((raw - SERVO_CENTER_RAW) /
         SERVO_UNITS_PER_DEGREE) *
        direction;
}

bool angleIsValid(
    float degrees,
    float minDegrees,
    float maxDegrees
)
{
    return
        degrees >= minDegrees &&
        degrees <= maxDegrees;
}

bool rawIsValid(int raw)
{
    return
        raw >= SERVO_RAW_MIN &&
        raw <= SERVO_RAW_MAX;
}

// =====================================================
// SERVO HELPERS
// =====================================================

// Forward declaration because CENTER uses sendStatus()
// before its full definition appears later in this file.
void sendStatus();

int readServoPosition(uint8_t id)
{
    if (st.FeedBack(id) == -1)
    {
        return -1;
    }

    int position =
        st.ReadPos(-1);

    if (
        position < 0 ||
        position > 4095 ||
        position == 32769
    )
    {
        return -1;
    }

    return position;
}

void disableServo(uint8_t id)
{
    st.EnableTorque(id, 0);
}

void stopServos()
{
    disableServo(PAN_ID);
    disableServo(TILT_ID);

    panHolding = false;
    tiltHolding = false;

    Serial.println("OK STOP | PAN HOLD=OFF | TILT HOLD=OFF");
}

void moveServoRaw(
    uint8_t id,
    int rawPosition,
    const char* name
)
{
    if (!rawIsValid(rawPosition))
    {
        Serial.printf(
            "ERR %s RAW RANGE %d\n",
            name,
            rawPosition
        );

        return;
    }

    // IMPORTANT:
    // We no longer disable the other axis here.
    // PAN and TILT may hold their positions simultaneously.
    st.EnableTorque(id, 1);

    int result =
        st.WritePosEx(
            id,
            rawPosition,
            MOVE_SPEED,
            MOVE_ACC
        );

    if (result == -1)
    {
        Serial.printf(
            "ERR %s WRITE\n",
            name
        );

        st.EnableTorque(id, 0);

        if (id == PAN_ID)
        {
            panHolding = false;
        }
        else if (id == TILT_ID)
        {
            tiltHolding = false;
        }

        return;
    }

    if (id == PAN_ID)
    {
        panHolding = true;
    }
    else if (id == TILT_ID)
    {
        tiltHolding = true;
    }

    Serial.printf(
        "OK %s RAW=%d | HOLD=ON\n",
        name,
        rawPosition
    );
}

// Wait until a servo reports that it reached the requested
// position, or stop waiting after a safety timeout.
//
// This is used by CENTER so that ID 2 starts only after
// ID 1 has actually arrived near RAW 2048.
bool waitForServoTarget(
    uint8_t id,
    int targetRaw,
    unsigned long timeoutMs = 15000,
    int toleranceRaw = 8
)
{
    unsigned long startMs =
        millis();

    while (
        millis() - startMs < timeoutMs
    )
    {
        int actualRaw =
            readServoPosition(id);

        if (actualRaw >= 0)
        {
            int error =
                abs(actualRaw - targetRaw);

            if (error <= toleranceRaw)
            {
                return true;
            }
        }

        delay(25);
    }

    return false;
}

// Move both axes to their real coordinate center:
// first PAN (ID 1), then TILT (ID 2).
void centerServosSequentially()
{
    Serial.println(
        "CENTER START | STEP 1: PAN ID=1 -> 0deg / RAW=2048"
    );

    moveServoRaw(
        PAN_ID,
        SERVO_CENTER_RAW,
        "PAN"
    );

    bool panCentered =
        waitForServoTarget(
            PAN_ID,
            SERVO_CENTER_RAW
        );

    if (panCentered)
    {
        int panActual =
            readServoPosition(PAN_ID);

        Serial.printf(
            "CENTER PAN OK | RAW=%d\n",
            panActual
        );
    }
    else
    {
        int panActual =
            readServoPosition(PAN_ID);

        Serial.printf(
            "CENTER PAN TIMEOUT | RAW=%d | continuing to TILT\n",
            panActual
        );
    }

    Serial.println(
        "CENTER STEP 2: TILT ID=2 -> 0deg / RAW=2048"
    );

    moveServoRaw(
        TILT_ID,
        SERVO_CENTER_RAW,
        "TILT"
    );

    bool tiltCentered =
        waitForServoTarget(
            TILT_ID,
            SERVO_CENTER_RAW
        );

    if (tiltCentered)
    {
        int tiltActual =
            readServoPosition(TILT_ID);

        Serial.printf(
            "CENTER TILT OK | RAW=%d\n",
            tiltActual
        );
    }
    else
    {
        int tiltActual =
            readServoPosition(TILT_ID);

        Serial.printf(
            "CENTER TILT TIMEOUT | RAW=%d\n",
            tiltActual
        );
    }

    Serial.println(
        "CENTER DONE | PAN HOLD=ON | TILT HOLD=ON"
    );

    sendStatus();
}

void movePanDegrees(float degrees)
{
    if (
        !angleIsValid(
            degrees,
            PAN_MIN_DEG,
            PAN_MAX_DEG
        )
    )
    {
        Serial.printf(
            "ERR PAN ANGLE %.1f | ALLOWED %.1f..%.1f deg\n",
            degrees,
            PAN_MIN_DEG,
            PAN_MAX_DEG
        );

        return;
    }

    int raw =
        degreesToRaw(
            degrees,
            PAN_DIRECTION
        );

    Serial.printf(
        "PAN TARGET %.1f deg -> RAW %d\n",
        degrees,
        raw
    );

    moveServoRaw(
        PAN_ID,
        raw,
        "PAN"
    );
}

void moveTiltDegrees(float degrees)
{
    if (
        !angleIsValid(
            degrees,
            TILT_MIN_DEG,
            TILT_MAX_DEG
        )
    )
    {
        Serial.printf(
            "ERR TILT ANGLE %.1f | ALLOWED %.1f..%.1f deg\n",
            degrees,
            TILT_MIN_DEG,
            TILT_MAX_DEG
        );

        return;
    }

    int raw =
        degreesToRaw(
            degrees,
            TILT_DIRECTION
        );

    Serial.printf(
        "TILT TARGET %.1f deg -> RAW %d\n",
        degrees,
        raw
    );

    moveServoRaw(
        TILT_ID,
        raw,
        "TILT"
    );
}

// =====================================================
// STATUS
// Reports ACTUAL measured servo positions.
// Angles are calculated from the real feedback,
// not from the commanded target.
// =====================================================

void sendStatus()
{
    int panRaw =
        readServoPosition(PAN_ID);

    int tiltRaw =
        readServoPosition(TILT_ID);

    if (
        panRaw < 0 ||
        tiltRaw < 0
    )
    {
        Serial.printf(
            "STATUS PAN_RAW=%d TILT_RAW=%d PAN_HOLD=%s TILT_HOLD=%s CAMERA=%s\n",
            panRaw,
            tiltRaw,
            panHolding ? "ON" : "OFF",
            tiltHolding ? "ON" : "OFF",
            cameraReady ? "OK" : "NOT_READY"
        );

        return;
    }

    float panDeg =
        rawToDegrees(
            panRaw,
            PAN_DIRECTION
        );

    float tiltDeg =
        rawToDegrees(
            tiltRaw,
            TILT_DIRECTION
        );

    Serial.printf(
        "STATUS PAN=%.1fdeg RAW=%d HOLD=%s | TILT=%.1fdeg RAW=%d HOLD=%s | CAMERA=%s\n",
        panDeg,
        panRaw,
        panHolding ? "ON" : "OFF",
        tiltDeg,
        tiltRaw,
        tiltHolding ? "ON" : "OFF",
        cameraReady ? "OK" : "NOT_READY"
    );
}

// =====================================================
// COMMAND PARSER
//
// Normal commands:
//   PAN 45
//   PAN -90
//   TILT 20
//   TILT -30
//   CENTER
//   STATUS
//   STOP
//
// Diagnostic raw commands:
//   PAN_RAW 2048
//   TILT_RAW 2048
// =====================================================

void processCommand(String command)
{
    command.trim();

    if (command.length() == 0)
    {
        return;
    }

    if (command.startsWith("PAN_RAW "))
    {
        int raw =
            command.substring(8).toInt();

        moveServoRaw(
            PAN_ID,
            raw,
            "PAN"
        );

        return;
    }

    if (command.startsWith("TILT_RAW "))
    {
        int raw =
            command.substring(9).toInt();

        moveServoRaw(
            TILT_ID,
            raw,
            "TILT"
        );

        return;
    }

    if (command.startsWith("PAN "))
    {
        float degrees =
            command.substring(4).toFloat();

        movePanDegrees(degrees);

        return;
    }

    if (command.startsWith("TILT "))
    {
        float degrees =
            command.substring(5).toFloat();

        moveTiltDegrees(degrees);

        return;
    }

    if (command == "CENTER")
    {
        centerServosSequentially();
        return;
    }

    if (command == "STATUS")
    {
        sendStatus();
        return;
    }

    if (command == "STOP")
    {
        stopServos();
        return;
    }

    Serial.print(
        "ERR UNKNOWN COMMAND: "
    );

    Serial.println(command);
}

// =====================================================
// CAMERA INITIALIZATION
// =====================================================

bool initCamera()
{
    camera_config_t config = {};

    config.ledc_channel =
        LEDC_CHANNEL_0;

    config.ledc_timer =
        LEDC_TIMER_0;

    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz =
        20000000;

    config.pixel_format =
        PIXFORMAT_JPEG;

    config.frame_size =
        FRAMESIZE_VGA;

    config.jpeg_quality =
        18;

    config.fb_count =
        2;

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

    if (result != ESP_OK)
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

    return true;
}

// =====================================================
// SERVO INITIALIZATION
// =====================================================

void initServos()
{
    Serial1.begin(
        SERVO_BAUD,
        SERIAL_8N1,
        SERVO_RX_PIN,
        SERVO_TX_PIN
    );

    st.pSerial =
        &Serial1;

    disableServo(PAN_ID);
    disableServo(TILT_ID);

    panHolding = false;
    tiltHolding = false;

    Serial.printf(
        "SERVO BUS: OK | %lu baud | RX=%d TX=%d\n",
        (unsigned long)SERVO_BAUD,
        SERVO_RX_PIN,
        SERVO_TX_PIN
    );

    Serial.printf(
        "CENTER RAW=%d = 0 deg\n",
        SERVO_CENTER_RAW
    );

    Serial.printf(
        "PAN ID=%u | RANGE %.0f..%.0f deg | RAW %d..%d\n",
        PAN_ID,
        PAN_MIN_DEG,
        PAN_MAX_DEG,
        degreesToRaw(PAN_MIN_DEG, PAN_DIRECTION),
        degreesToRaw(PAN_MAX_DEG, PAN_DIRECTION)
    );

    Serial.printf(
        "TILT ID=%u | RANGE %.0f..%.0f deg | RAW %d..%d\n",
        TILT_ID,
        TILT_MIN_DEG,
        TILT_MAX_DEG,
        degreesToRaw(TILT_MIN_DEG, TILT_DIRECTION),
        degreesToRaw(TILT_MAX_DEG, TILT_DIRECTION)
    );
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
    Serial.begin(
        PC_BAUD
    );

    delay(
        2000
    );

    Serial.println();
    Serial.println(
        "================================"
    );

    Serial.println(
        "ESP32-S3 ROBOT CAMERA + PAN/TILT"
    );

    Serial.println(
        "CENTERED ANGLE CONTROL"
    );

    Serial.println(
        "================================"
    );

    initServos();

    if (
        psramFound()
    )
    {
        Serial.printf(
            "PSRAM: FOUND | %u bytes\n",
            ESP.getPsramSize()
        );

        cameraReady =
            initCamera();
    }
    else
    {
        Serial.println(
            "CAMERA DISABLED: PSRAM NOT FOUND"
        );

        cameraReady =
            false;
    }

    sendStatus();

    Serial.println(
        "================================"
    );

    Serial.println(
        "COMMANDS:"
    );

    Serial.println(
        "PAN <deg>       -180 .. +180"
    );

    Serial.println(
        "TILT <deg>      -180 .. +180"
    );

    Serial.println(
        "CENTER          ID1 -> 0 deg, then ID2 -> 0 deg"
    );

    Serial.println(
        "STATUS"
    );

    Serial.println(
        "STOP"
    );

    Serial.println(
        "================================"
    );

    Serial.println(
        cameraReady
            ? "SYSTEM READY: CAMERA + PAN/TILT"
            : "SYSTEM READY: PAN/TILT ONLY"
    );

    Serial.println(
        "================================"
    );
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
    while (
        Serial.available() > 0
    )
    {
        char c =
            (char)Serial.read();

        if (
            c == '\n'
        )
        {
            processCommand(
                inputLine
            );

            inputLine =
                "";
        }
        else if (
            c != '\r'
        )
        {
            inputLine +=
                c;

            if (
                inputLine.length() > 80
            )
            {
                inputLine =
                    "";

                Serial.println(
                    "ERR COMMAND TOO LONG"
                );
            }
        }
    }

    delay(
        2
    );
}