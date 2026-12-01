/*
 * Xbox controller to twist commands, on an ESP32.
 *
 * Replaces the Raspberry Pi in docs/design.md section 2. It does exactly what
 * the Pi did and nothing more: read the controller, shape the command, and put
 * twelve bytes a frame down the UART. The Mega cannot tell the difference,
 * which is the point of keeping that interface narrow.
 *
 * Wiring, and the two things that bite:
 *
 *   ESP32 GPIO25 (TX) ---> Mega pin 19 (RX1)
 *   ESP32 GND        ---> Mega GND
 *
 * GPIO16 and GPIO17 are wired to the PSRAM on WROVER modules and are not
 * available, which is awkward because they are the default Serial2 pins. Hence
 * the remap below.
 *
 * Only the one direction is wired. The ESP32 is not 5 V tolerant, so the
 * Mega's 5 V TX would damage it; protocol.md v1 is Pi to Mega only and
 * requires the Mega to stay silent, so the dangerous direction is not needed.
 * Do not add it "for later" without a level shifter.
 *
 * Power it from the 5 V rail, not from the Mega's 5 V pin: it draws 250 to
 * 500 mA in radio bursts and a USB-powered Mega has 500 mA for everything.
 */

#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include "frame.h"

static const int PIN_TX = 25;
static const int PIN_RX = 26;          /* unused in v1, reserved */
static const uint32_t UART_BAUD = 115200;

static const uint32_t TICK_US = 20000; /* 50 Hz, protocol.md section 6 */
static const float DEADZONE = 0.12f;
static const float TRIG_DEADZONE = 0.05f;

/* Pass a controller's BLE address here to bind to one specific pad; empty
   matches any Xbox controller that advertises. */
XboxSeriesXControllerESP32_asukiaaa::Core pad;

static uint8_t seq = 0;
static uint8_t mode = MODE_IDLE;
static bool estop = false;
static uint32_t frames = 0, drops = 0;

static float stick(uint16_t raw)
{
    /* 0..0xffff unsigned, centred on half scale. */
    const float mid = (float)XboxControllerNotificationParser::maxJoy * 0.5f;
    return ((float)raw - mid) / mid;
}

static float trigger(uint16_t raw)
{
    return (float)raw / (float)XboxControllerNotificationParser::maxTrig;
}

static void read_pad(Command *c)
{
    const XboxControllerNotificationParser &n = pad.xboxNotif;

    /* Estop latches. Letting go of the button must not resume walking, so it
       clears on Start and on nothing else. */
    if (n.btnB) estop = true;
    if (n.btnStart) estop = false;

    if (n.btnA) mode = MODE_IDLE;
    else if (n.btnX) mode = MODE_CRAWL;
    else if (n.btnY) mode = MODE_TROT;

    c->mode = mode;
    c->estop = estop;
    if (estop) {
        c->vx = c->vy = c->omega = c->roll = c->pitch = c->height = 0.0f;
        return;
    }

    /* Xbox reports stick Y increasing downwards, so up is a negation. */
    float lx = stick(n.joyLHori), ly = -stick(n.joyLVert);
    float rx = stick(n.joyRHori);

    float dx, dy;
    radial_deadzone(lx, ly, DEADZONE, &dx, &dy);

    /* Body frame is x forward, y to the robot's left, so stick right is the
       robot's -y. Positive omega is counter-clockwise, which turns left, so
       pushing the stick right has to come out negative. */
    c->vx = dy;
    c->vy = -dx;
    c->omega = -axis_deadzone(rx, DEADZONE);

    const float lt = axis_deadzone(trigger(n.trigLT), TRIG_DEADZONE);
    const float rt = axis_deadzone(trigger(n.trigRT), TRIG_DEADZONE);
    c->height = rt - lt;

    /* The D-pad commands a lean directly: held means leaning. Roll and pitch
       are right-handed about the body axes, so positive roll raises the left
       side and positive pitch drops the nose; D-pad up should raise it. */
    const float px = (n.btnDirRight ? 1.0f : 0.0f) - (n.btnDirLeft ? 1.0f : 0.0f);
    const float py = (n.btnDirUp ? 1.0f : 0.0f) - (n.btnDirDown ? 1.0f : 0.0f);
    c->roll = -px;
    c->pitch = -py;
}

static void send(const Command *c)
{
    uint8_t buf[FRAME_LEN];
    frame_build(c, seq++, buf);
    Serial2.write(buf, FRAME_LEN);
    frames++;
}

void setup()
{
    Serial.begin(115200);
    Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);

    Serial.println();
    Serial.println(F("Quadrudog controller bridge"));
    Serial.print(F("UART "));
    Serial.print(UART_BAUD);
    Serial.print(F(" on GPIO"));
    Serial.print(PIN_TX);
    Serial.println(F(" (TX) to the Mega's pin 19"));
    Serial.println(F("Pair: hold the controller's Pair button for 3 seconds"));

    pad.begin();
}

void loop()
{
    static uint32_t next = 0;
    static uint32_t last_log = 0;

    pad.onLoop();

    const uint32_t now = micros();
    if ((int32_t)(now - next) < 0) return;
    next = now + TICK_US;

    /* Transmit unconditionally, 50 Hz, even with nothing to say. Continuous
       traffic is what gives the Mega's 200 ms timeout meaning: silence has to
       mean a dead link, not an operator holding still. A disconnected
       controller therefore sends zeros rather than nothing. */
    Command c = {};
    c.mode = mode;
    c.estop = estop;

    const bool live = pad.isConnected() && !pad.isWaitingForFirstNotification();
    if (live) read_pad(&c);
    else drops++;

    send(&c);

    if (millis() - last_log > 2000) {
        last_log = millis();
        Serial.print(live ? F("connected  ") : F("waiting    "));
        Serial.print(F("frames ")); Serial.print(frames);
        Serial.print(F("  idle ")); Serial.print(drops);
        if (live) {
            /* All six, not three. Every one of them has a sign that can be
               wrong, and the ones left off a status line are the ones nobody
               checks until the robot leans the wrong way. */
            Serial.print(F("  vx ")); Serial.print(c.vx, 2);
            Serial.print(F(" vy ")); Serial.print(c.vy, 2);
            Serial.print(F(" w ")); Serial.print(c.omega, 2);
            Serial.print(F(" | roll ")); Serial.print(c.roll, 2);
            Serial.print(F(" pitch ")); Serial.print(c.pitch, 2);
            Serial.print(F(" h ")); Serial.print(c.height, 2);
            Serial.print(F(" | mode ")); Serial.print(c.mode);
            Serial.print(F(" batt ")); Serial.print(pad.battery);
            Serial.print('%');
        }
        if (estop) Serial.print(F("  ESTOP"));
        Serial.println();

        /* The library's own recovery. Restarting is safe here: the UART goes
           quiet, the Mega times out after 200 ms and ramps to a stand, which
           is the failsafe the protocol already specifies. */
        if (!live && pad.getCountFailedConnection() > 10) {
            Serial.println(F("too many failed connections, restarting"));
            ESP.restart();
        }
    }
}
