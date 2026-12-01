/*
 * One leg, walking.
 *
 * Traces the gait of docs/kinematics.md section 5 on a single leg, with the
 * leg on a stand and the foot in the air. Roadmap step 3.
 *
 * The structure is the loop from section 5.5: a phase clock advanced by dt
 * from micros(), a foot position generated as a continuous function of that
 * phase, inverse kinematics on it every tick, then the joint-to-servo mapping
 * and the calibration table. Smoothness is structural rather than tuned, which
 * is why there are no keyframes and no per-direction animations anywhere.
 *
 * Commands, over serial at 115200:
 *
 *   stand        drive to the neutral stance, ramping over two seconds
 *   walk         start the gait
 *   stop         ramp the stride out and hold the stand
 *   off          release every channel
 *   speed <n>    0 to 100 percent
 *   status       state, angles, pulses, loop cost
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "legmath.h"

/* ------------------------------------------------------------ the robot */

static const LegGeom GEOM = { 42.0f, 80.0f, 80.0f, +1 };
static const float BELT_N = 0.5f;          /* hip pulley over knee pulley */

/* Which leg this is, in the fixed order 0 FL, 1 FR, 2 RL, 3 RR. The channel
   map allows four per leg with the fourth spare, so moving a leg's plugs is a
   change to this one number. See docs/design.md section 3.

   Nothing else in this sketch is leg-specific: one leg lives entirely in its
   own leg frame, so the side sign from kinematics.md section 1 never comes
   into it. That starts to matter at four legs, with a body frame to convert
   through. */
static const uint8_t LEG = 1;              /* front right */

/* Joint indices, which are what the calibration table is subscripted by. The
   PCA9685 channel is LEG * 4 + joint; keeping the two apart is deliberate,
   since conflating them is how a hip's pulse width ends up in a knee. */
static const uint8_t J_ROLL = 0, J_PITCH = 1, J_KNEE = 2;
static uint8_t channel_of(uint8_t joint) { return LEG * 4 + joint; }

/* Measured on the bench; see docs/kinematics.md section 8. us_per_rad is
   signed, so a servo that turns the other way is simply a negative slope. */
static const ServoCal CAL[3] = {
    /* Hip roll's zero is the pulse at which the leg plane is vertical,
       measured directly. Its slope magnitude is the mean the four knees imply
       rather than a sweep of its own, and its sign came from watching which
       way the foot swings. Limits are tight because this gait never abducts;
       widen them when strafing arrives. */
    { 1470.0f,  642.0f, 1400, 1540 },
    /* Limits are the range actually swept, not what the geometry allows. The
       old mounting stopped hard at 1770 and nothing has yet shown this one
       goes further. */
    { 2002.8f,  663.5f, 1150, 1750 },
    /* Takes q3, not t3. Same reasoning on the limits. */
    {  155.8f,  645.9f, 1150, 1750 },
};

/* Deliberately small, because it is bounded by what has been *verified*
   rather than by what the geometry allows. Both joints were only ever swept
   over 1150 to 1750 us, so that is the only range known to be free of
   mechanical stops, and this gait stays inside it with margin:

       hip pitch  1317 to 1737 us
       knee       1151 to 1747 us

   The 10 mm step height is what buys the stride. Lifting the foot folds the
   knee hard, and the knee's verified window is only about 290 us either side
   of its neutral, so a 30 mm lift alone consumes most of it: at 30 mm no
   stride fits at all.

   Open this up once the limit hunt is done. The geometry would allow 90 mm at
   a 125 mm stance, and more than that if the knee stops turn out to be servo
   side rather than in the leg. */
static const Gait BASE = { 66.0f, 0.50f, 10.0f, 122.0f, -6.0f };

/* What "speed 100" means. The knee servo sets the ceiling: the 2:1 belt that
   doubled its torque also doubled its speed demand, and peak demand falls in
   swing, scaling as stride*frequency/(1-duty).

   Measured on the bench: at 1.00 Hz and a 90 mm stride the knee is being asked
   for 612 deg/s, already past what the servo manages unloaded. So the unloaded
   ceiling is about 0.98 Hz, and scaling by the 400 deg/s a loaded servo
   manages gives 0.65. That was estimated at 0.70 before any of this ran, so
   the estimate held.

   Raise it with "freq" and watch the rate status reports, but treat anything
   found with the foot in the air as optimistic. The same trajectory under load
   will lag, and a servo that cannot keep up does not say so: it simply stops
   following the commanded path, which on the ground shows as scuffing at
   touchdown. */
static float max_gait_hz = 0.65f;
static const float FREQ_CEILING = 2.0f;

/* From the calibration: 646.1 us/rad, so this many microseconds per degree of
   the servo's own rotation, whatever linkage sits after it. Used to report the
   rate each servo is actually being asked for. */
static const float US_PER_SERVO_DEG = 646.1f / 57.29578f;

static const uint16_t PWM_HZ = 100;        /* calibration is specific to this */
static const uint8_t  PCA_ADDR = 0x40;
static const uint32_t STEP_US = 10000;     /* 100 Hz control rate */
static const float    CMD_TAU = 0.15f;     /* command filter, section 5.5 */
static const float    STAND_RAMP_S = 2.0f;
static const float    STAND_SLEW_US = 300.0f;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

/* ------------------------------------------------------------------ state */

enum State { OFF, STANDING, HOLDING, WALKING };
static State state = OFF;

static float phi = 0.0f;                   /* gait phase, [0, 1) */
static float stride = 0.0f, stride_cmd = 0.0f;
static float freq = 0.0f, freq_cmd = 0.0f;
static float speed_pct = 60.0f;

static float out_us[3] = { 1650.0f, 1500.0f, 1470.0f };
static bool  driven = false;
static float ramp_left = 0.0f;             /* seconds of slew-limited approach */

static float last_deg[3] = { 0, 0, 0 };
static uint32_t ik_fails = 0, clamp_hits = 0;
static uint16_t step_cost_us = 0, loop_hz = 0;

/* Peak rate demanded of each servo, in degrees per second of its own shaft,
   held over the last second. Nothing on this robot can measure what a servo
   actually did, so this is the demand side only: compare it against roughly
   600 deg/s unloaded and 400 loaded. */
static float peak_rate[3] = { 0, 0, 0 }, rate_acc[3] = { 0, 0, 0 };
static float prev_us[3];
static bool  have_prev = false;

/* ------------------------------------------------------------------- i2c */

static bool i2c_probe(uint8_t a)
{
    Wire.beginTransmission(a);
    return Wire.endTransmission() == 0;
}

static void scan_bus(void)
{
    uint8_t n = 0;
    for (uint8_t a = 1; a < 127; a++) {
        if (!i2c_probe(a)) continue;
        Serial.print(F("  device at 0x"));
        if (a < 16) Serial.print('0');
        Serial.println(a, HEX);
        n++;
    }
    if (!n) Serial.println(F("  nothing answered on the bus"));
}

/* Re-probed rather than remembered from boot, so that fixing a loose wire and
   retrying works without reflashing. */
static bool driver_ready(void)
{
    if (i2c_probe(PCA_ADDR)) return true;
    Serial.println(F("PCA9685 is not answering at 0x40, so nothing can move."));
    Serial.println(F("  SDA to Mega pin 20, SCL to pin 21, VCC to 5 V, grounds"));
    Serial.println(F("  common. V+ on the terminal block is the servo supply and"));
    Serial.println(F("  is separate. Try \"scan\" to see what is on the bus."));
    return false;
}

static void write_us(uint8_t c, float us)
{
    const float per_count = 1000000.0f / (4096.0f * (float)PWM_HZ);
    uint32_t n = (uint32_t)(us / per_count + 0.5f);
    if (n > 4095) n = 4095;
    pwm.setPWM(c, 0, n);
}

static void release_all(void)
{
    for (uint8_t j = 0; j < 3; j++) pwm.setPWM(channel_of(j), 0, 4096);
    driven = false;
    state = OFF;
}

/* ------------------------------------------------------------------- loop */

static float filt(float cur, float target, float dt, float tau)
{
    const float a = dt / (tau + dt);
    return cur + (target - cur) * a;
}

static void control_step(float dt)
{
    /* Filter the command, never the output. Filtering joint angles would only
       add lag to a trajectory that is already smooth. */
    stride = filt(stride, stride_cmd, dt, CMD_TAU);
    freq   = filt(freq,   freq_cmd,   dt, CMD_TAU);

    if (state == WALKING || (state == HOLDING && stride > 0.5f))
        phi = fmodf(phi + freq * dt, 1.0f);

    Gait g = BASE;
    g.stride = stride;

    float s, z;
    foot_path(&g, phi, &s, &z);

    /* Straight ahead, so the heading vector is (1, 0) and the foot stays in
       the leg's own plane at y = l1. */
    float t1, t2, t3;
    if (!leg_ik(&GEOM, s, GEOM.l1, z, &t1, &t2, &t3)) {
        ik_fails++;
        return;                            /* hold the previous pose */
    }

    const float q3 = knee_servo_angle(t2, t3, GEOM.ks, BELT_N);
    bool clamped = false;
    const float want[3] = {
        (float)servo_pulse(&CAL[J_ROLL],  t1, &clamped),
        (float)servo_pulse(&CAL[J_PITCH], t2, &clamped),
        (float)servo_pulse(&CAL[J_KNEE],  q3, &clamped),
    };
    if (clamped) clamp_hits++;

    last_deg[0] = degrees(t1);
    last_deg[1] = degrees(t2);
    last_deg[2] = degrees(t3);

    if (have_prev && dt > 1e-6f) {
        for (uint8_t c = 0; c < 3; c++) {
            const float r = fabsf(want[c] - prev_us[c]) / dt / US_PER_SERVO_DEG;
            if (r > rate_acc[c]) rate_acc[c] = r;
        }
    }
    for (uint8_t c = 0; c < 3; c++) prev_us[c] = want[c];
    have_prev = true;

    for (uint8_t c = 0; c < 3; c++) {
        if (ramp_left > 0.0f) {
            /* Slew-limited only while standing up. During the gait the
               trajectory is already continuous and limiting it would just
               distort the foot path. */
            const float step = STAND_SLEW_US * dt;
            const float d = want[c] - out_us[c];
            out_us[c] += (d > step) ? step : (d < -step ? -step : d);
        } else {
            out_us[c] = want[c];
        }
        if (driven) write_us(channel_of(c), out_us[c]);
    }
    if (ramp_left > 0.0f) ramp_left -= dt;
}

/* ---------------------------------------------------------------- command */

/* What a commanded speed works out to. Section 5.3 asks for stride and
   frequency to ramp together with speed. Stride keeps a floor under it so the
   low end is a slow walk rather than a shuffle; frequency scales all the way
   down. */
static float stride_for(float pct) { return BASE.stride * (0.45f + 0.55f * pct / 100.0f); }
static float freq_for(float pct)   { return max_gait_hz * pct / 100.0f; }

static void set_speed(float pct)
{
    speed_pct = constrain(pct, 0.0f, 100.0f);
    /* Only walking commands a stride. Setting the speed while stood still
       records the intent, for the next walk to apply. */
    if (state == WALKING) {
        stride_cmd = stride_for(speed_pct);
        freq_cmd   = freq_for(speed_pct);
    }
}

static void status(void)
{
    static const char *names[] = { "off", "standing", "holding", "walking" };
    Serial.print(F("state ")); Serial.print(names[state]);
    Serial.print(F("  speed ")); Serial.print(speed_pct, 0); Serial.print('%');
    Serial.print(F("  phi ")); Serial.print(phi, 3);
    Serial.print(F("  stride ")); Serial.print(stride, 1);
    Serial.print(F(" mm  freq ")); Serial.print(freq, 2); Serial.println(F(" Hz"));
    Serial.print(F("  t1 ")); Serial.print(last_deg[0], 1);
    Serial.print(F("  t2 ")); Serial.print(last_deg[1], 1);
    Serial.print(F("  t3 ")); Serial.print(last_deg[2], 1);
    Serial.print(F(" deg   pulses "));
    for (uint8_t c = 0; c < 3; c++) { Serial.print(out_us[c], 0); Serial.print(' '); }
    Serial.println();
    Serial.print(F("  loop ")); Serial.print(loop_hz);
    Serial.print(F(" Hz, step costs ")); Serial.print(step_cost_us);
    Serial.print(F(" us of the ")); Serial.print(STEP_US);
    Serial.println(F(" us budget"));
    Serial.print(F("  peak servo rate  roll ")); Serial.print(peak_rate[0], 0);
    Serial.print(F("  pitch ")); Serial.print(peak_rate[1], 0);
    Serial.print(F("  knee ")); Serial.print(peak_rate[2], 0);
    Serial.print(F(" deg/s   (about 600 unloaded, 400 loaded)"));
    if (peak_rate[0] > 600.0f || peak_rate[1] > 600.0f || peak_rate[2] > 600.0f)
        Serial.print(F("  <-- OVER"));
    Serial.println();
    Serial.print(F("  ik failures ")); Serial.print(ik_fails);
    Serial.print(F(", limit hits ")); Serial.println(clamp_hits);
}

static void command(char *s)
{
    while (*s == ' ') s++;
    char *arg = strchr(s, ' ');
    if (arg) { *arg++ = 0; while (*arg == ' ') arg++; }

    if (!strcmp(s, "scan")) {
        Serial.println(F("scanning:"));
        scan_bus();

    } else if (!strcmp(s, "stand")) {
        if (!driver_ready()) return;
        stride_cmd = 0.0f; freq_cmd = 0.0f;
        stride = 0.0f; freq = 0.0f; phi = 0.0f;
        ramp_left = STAND_RAMP_S;
        driven = true;
        state = STANDING;
        Serial.println(F("standing, two second ramp"));

    } else if (!strcmp(s, "walk")) {
        if (state == OFF) { Serial.println(F("stand first")); return; }
        if (!driver_ready()) return;
        state = WALKING;
        set_speed(speed_pct);
        Serial.println(F("walking"));

    } else if (!strcmp(s, "stop")) {
        /* Ramp the stride out and let the clock keep running, so whichever
           foot is mid-swing finishes it. Freezing the phase would strand it in
           the air. */
        stride_cmd = 0.0f; freq_cmd = 0.0f;
        state = HOLDING;
        Serial.println(F("stopping, legs finish their swing"));

    } else if (!strcmp(s, "off")) {
        release_all();
        Serial.println(F("released"));

    } else if (!strcmp(s, "speed") && arg) {
        set_speed((float)atof(arg));
        const float st = stride_for(speed_pct), fr = freq_for(speed_pct);
        Serial.print(F("speed ")); Serial.print(speed_pct, 0);
        Serial.print(F("%  stride ")); Serial.print(st, 0);
        Serial.print(F(" mm  freq ")); Serial.print(fr, 2);
        Serial.print(F(" Hz  ->  ")); Serial.print(st * fr, 0);
        Serial.print(F(" mm/s"));
        Serial.println(state == WALKING ? F("") : F("   (applied when you walk)"));

    } else if (!strcmp(s, "freq") && arg) {
        max_gait_hz = constrain((float)atof(arg), 0.0f, FREQ_CEILING);
        freq_cmd = max_gait_hz * (speed_pct / 100.0f);
        Serial.print(F("full speed is now ")); Serial.print(max_gait_hz, 2);
        Serial.println(F(" Hz. Watch the peak rate in status."));

    } else if (!strcmp(s, "stride") && arg) {
        stride_cmd = constrain((float)atof(arg), 0.0f, BASE.stride);
        Serial.print(F("stride ")); Serial.print(stride_cmd, 0);
        Serial.println(F(" mm. 90 is the most this leg reaches."));

    } else if (!strcmp(s, "status")) {
        status();

    } else if (!strcmp(s, "?") || !strcmp(s, "help")) {
        Serial.println(F("stand / walk / stop / off / status / scan"));
        Serial.println(F("speed <0-100>   scales stride and frequency together"));
        Serial.println(F("freq <hz>       what speed 100 means, up to 2.0"));
        Serial.println(F("stride <mm>     override the stride, up to 90"));

    } else if (*s) {
        Serial.print(F("unknown: ")); Serial.println(s);
    }
}

/* -------------------------------------------------------------------- main */

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000) { }

    Wire.begin();
    Serial.println(F("\nQuadrudog, one leg walking"));
    if (!i2c_probe(PCA_ADDR)) {
        Serial.println(F("\nPCA9685 is not answering at 0x40."));
        Serial.println(F("  SDA to Mega pin 20, SCL to pin 21, VCC to 5 V, grounds"));
        Serial.println(F("  common. V+ on the terminal block is the servo supply"));
        Serial.println(F("  and is separate. Scanning the bus:"));
        scan_bus();
        Serial.println(F("Fix it and type stand; the check runs again then.\n"));
    }

    pwm.begin();
    pwm.setPWMFreq(PWM_HZ);
    /* Three servo writes per tick is most of the step cost at the 100 kHz
       default, and twelve of them will not fit in the budget at all. The
       PCA9685 is good for 1 MHz; 400 kHz is the safe, universally supported
       step up. */
    Wire.setClock(400000);
    release_all();

    Serial.print(F("PWM ")); Serial.print(PWM_HZ);
    Serial.print(F(" Hz, control ")); Serial.print(1000000UL / STEP_US);
    Serial.println(F(" Hz"));
    Serial.print(F("leg ")); Serial.print(LEG);
    Serial.print(F(" on channels ")); Serial.print(channel_of(0));
    Serial.print('-'); Serial.println(channel_of(2));
    Serial.print(F("stride ")); Serial.print(BASE.stride, 0);
    Serial.print(F(" mm, step ")); Serial.print(BASE.step_h, 0);
    Serial.print(F(" mm, stance ")); Serial.print(BASE.stance_h, 0);
    Serial.print(F(" mm, neutral ")); Serial.print(BASE.neutral_s, 0);
    Serial.print(F(" mm, max ")); Serial.print(max_gait_hz, 2);
    Serial.println(F(" Hz"));
    Serial.println(F("Conservative: bounded by the swept range, not the geometry."));
    Serial.println(F("All channels released. Type stand, then walk."));
}

void loop()
{
    static char buf[40];
    static uint8_t len = 0;
    static uint32_t last_step = 0, last_dt = 0, sec_mark = 0;
    static uint16_t loops = 0;

    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') { if (len) { buf[len] = 0; command(buf); len = 0; } }
        else if (c == 8 || c == 127) { if (len) len--; }
        else if (len < sizeof(buf) - 1) buf[len++] = c;
    }

    const uint32_t now = micros();
    if (now - last_step >= STEP_US) {
        const float dt = last_dt ? (now - last_dt) * 1e-6f : (STEP_US * 1e-6f);
        last_dt = now;
        last_step += STEP_US;
        if (now - last_step > STEP_US * 4) last_step = now;   /* fell behind */

        const uint32_t t0 = micros();
        control_step(dt);
        step_cost_us = (uint16_t)(micros() - t0);
        loops++;
    }

    if (millis() - sec_mark >= 1000) {
        sec_mark = millis();
        loop_hz = loops; loops = 0;
        for (uint8_t c = 0; c < 3; c++) { peak_rate[c] = rate_acc[c]; rate_acc[c] = 0.0f; }
    }
}
