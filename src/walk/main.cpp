/*
 * Four legs, walking.
 *
 * The loop of docs/kinematics.md section 5.5: a phase clock advanced by dt
 * from micros(), each leg's foot position generated as a continuous function
 * of that phase plus its own offset, inverse kinematics on it every tick, then
 * the belt mapping and the calibration table. No keyframes, so smoothness is
 * structural rather than tuned.
 *
 * Walking straight needs no body frame at all. Every leg solves in its own
 * frame, where x is forward and y outward on all four, so they all get the
 * identical foot path and differ only in phase. The left-right mirroring lives
 * entirely in the sign of us_per_rad, which the calibration measured. Turning
 * is what needs the body frame, because omega has to multiply each hip's
 * moment arm, and those are still unmeasured.
 *
 * Commands, over serial at 115200:
 *
 *   stand           drive to the neutral stance, ramping over two seconds
 *   walk / stop     start the gait, or ramp it out and hold
 *   off             release every channel
 *   gait crawl|trot phase offsets and duty, section 5.1
 *   speed <0-100>   scales stride and frequency together
 *   stride <mm>  step <mm>  stance <mm>  freq <hz>
 *   legs <mask>     which legs to drive, e.g. 0100 for front right alone
 *   status / scan
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "legmath.h"

/* ------------------------------------------------------------ the robot */

static const LegGeom GEOM = { 42.0f, 80.0f, 80.0f, +1 };
static const float BELT_N = 0.5f;
static const uint8_t NLEG = 4;
static const char *LEGN[] = { "FL", "FR", "RL", "RR" };

/* Subscripted by PCA9685 channel, so leg * 4 + joint, joints being roll,
   pitch, knee. The fourth of each group is spare. See docs/design.md
   section 3 and kinematics.md section 8.

   Limits are the range each joint was actually swept over, not what the
   geometry allows. Nothing outside 1150 to 1750 has been shown free of
   mechanical stops, so nothing outside it gets commanded. The hip rolls are
   tighter still: this gait never abducts, so there is no reason to leave them
   free to swing while their own limits are unmeasured. */
static const ServoCal CAL[16] = {
    { 1430.0f, -642.0f, 1360, 1500 },   /*  0 FL hip roll */
    {  884.2f, -663.5f, 1150, 1750 },   /*  1 FL hip pitch */
    { 2782.4f, -661.8f, 1150, 1750 },   /*  2 FL knee */
    {    0.0f,    0.0f, 1000, 2000 },   /*  3 spare */
    { 1470.0f,  642.0f, 1400, 1540 },   /*  4 FR hip roll */
    { 2002.8f,  663.5f, 1150, 1750 },   /*  5 FR hip pitch */
    {  155.8f,  645.9f, 1150, 1750 },   /*  6 FR knee */
    {    0.0f,    0.0f, 1000, 2000 },   /*  7 spare */
    { 1450.0f, -642.0f, 1380, 1520 },   /*  8 RL hip roll */
    {  977.7f, -652.9f, 1150, 1750 },   /*  9 RL hip pitch */
    { 2866.3f, -631.6f, 1150, 1750 },   /* 10 RL knee */
    {    0.0f,    0.0f, 1000, 2000 },   /* 11 spare */
    { 1500.0f,  642.0f, 1430, 1570 },   /* 12 RR hip roll */
    { 2024.3f,  663.5f, 1150, 1750 },   /* 13 RR hip pitch */
    {  283.3f,  629.4f, 1150, 1750 },   /* 14 RR knee */
    {    0.0f,    0.0f, 1000, 2000 },   /* 15 spare */
};

static uint8_t channel_of(uint8_t leg, uint8_t joint) { return leg * 4 + joint; }

/* Small, because it is bounded by what has been verified rather than by what
   the geometry allows, and because four legs have to share one window. Each
   leg's horn landed in a different place, so their neutrals sit at different
   heights inside the common 1150 to 1750, and the tightest of them sets the
   limit for all. 42 mm against the 66 one leg alone managed.

   Open this up once the limit hunt is done. The geometry would allow 90 mm at
   a 125 mm stance with a 30 mm lift. */
static Gait base = { 42.0f, 0.50f, 8.0f, 126.0f, 2.0f };

/* Section 5.1. Leg order is the fixed 0 FL, 1 FR, 2 RL, 3 RR. */
static const float CRAWL_OFF[4] = { 0.00f, 0.50f, 0.75f, 0.25f };
static const float TROT_OFF[4]  = { 0.00f, 0.50f, 0.50f, 0.00f };
static bool trot = false;

static float max_gait_hz = 0.65f;
static const float FREQ_CEILING = 2.0f;
static const float US_PER_SERVO_DEG = 642.0f / 57.29578f;

static const uint16_t PWM_HZ = 100;
static const uint8_t  PCA_ADDR = 0x40;
/* 50 Hz, not 100. Four legs is roughly 8.8 ms of arithmetic plus the bus,
   which does not fit a 10 ms tick; see kinematics.md section 7. 50 Hz is the
   documented fallback and the point below which motion starts to look
   stepped. The status line reports the real cost, so this can be revisited. */
static const uint32_t STEP_US = 20000;
static const float    CMD_TAU = 0.15f;
static const float    STAND_RAMP_S = 2.0f;
static const float    STAND_SLEW_US = 300.0f;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

/* ------------------------------------------------------------------ state */

enum State { OFF, STANDING, HOLDING, WALKING };
static State state = OFF;

static float phi = 0.0f;
static float stride = 0.0f, stride_cmd = 0.0f;
static float freq = 0.0f, freq_cmd = 0.0f;
static float speed_pct = 40.0f;
static uint8_t leg_mask = 0x0F;

static float out_us[NLEG][3];
static bool  driven = false;
static float ramp_left = 0.0f;

static float last_deg[NLEG][3];
static uint32_t ik_fails = 0, clamp_hits = 0;
static uint16_t step_cost_us = 0, loop_hz = 0;
static float peak_rate = 0.0f, rate_acc = 0.0f;
static float prev_us[NLEG][3];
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

static bool driver_ready(void)
{
    if (i2c_probe(PCA_ADDR)) return true;
    Serial.println(F("PCA9685 is not answering at 0x40, so nothing can move."));
    Serial.println(F("  SDA to Mega pin 20, SCL to pin 21, grounds common."));
    return false;
}

static void write_us(uint8_t ch, float us)
{
    const float per_count = 1000000.0f / (4096.0f * (float)PWM_HZ);
    uint32_t n = (uint32_t)(us / per_count + 0.5f);
    if (n > 4095) n = 4095;
    pwm.setPWM(ch, 0, n);
}

static void release_all(void)
{
    for (uint8_t l = 0; l < NLEG; l++)
        for (uint8_t j = 0; j < 3; j++)
            pwm.setPWM(channel_of(l, j), 0, 4096);
    driven = false;
    state = OFF;
}

/* ------------------------------------------------------------------- loop */

static float filt(float cur, float target, float dt, float tau)
{
    return cur + (target - cur) * (dt / (tau + dt));
}

static void control_step(float dt)
{
    /* Filter the command, never the output. Filtering joint angles would only
       add lag to a trajectory that is already smooth. */
    stride = filt(stride, stride_cmd, dt, CMD_TAU);
    freq   = filt(freq,   freq_cmd,   dt, CMD_TAU);

    if (state == WALKING || (state == HOLDING && stride > 0.5f))
        phi = fmodf(phi + freq * dt, 1.0f);

    Gait g = base;
    g.stride = stride;
    g.duty = trot ? 0.50f : 0.75f;
    const float *off = trot ? TROT_OFF : CRAWL_OFF;

    for (uint8_t l = 0; l < NLEG; l++) {
        if (!(leg_mask & (1 << l))) continue;

        float p = fmodf(phi + off[l], 1.0f);
        float s, z;
        foot_path(&g, p, &s, &z);

        /* Straight ahead, so the heading is (1, 0) in every leg's own frame
           and the foot stays in that leg's plane at y = l1. */
        float t1, t2, t3;
        if (!leg_ik(&GEOM, s, GEOM.l1, z, &t1, &t2, &t3)) {
            ik_fails++;
            continue;                       /* hold this leg's previous pose */
        }

        const float q3 = knee_servo_angle(t2, t3, GEOM.ks, BELT_N);
        const float ang[3] = { t1, t2, q3 };
        bool clamped = false;
        float want[3];
        for (uint8_t j = 0; j < 3; j++)
            want[j] = (float)servo_pulse(&CAL[channel_of(l, j)], ang[j], &clamped);
        if (clamped) clamp_hits++;

        last_deg[l][0] = degrees(t1);
        last_deg[l][1] = degrees(t2);
        last_deg[l][2] = degrees(t3);

        for (uint8_t j = 0; j < 3; j++) {
            if (have_prev && dt > 1e-6f) {
                const float r = fabsf(want[j] - prev_us[l][j]) / dt / US_PER_SERVO_DEG;
                if (r > rate_acc) rate_acc = r;
            }
            prev_us[l][j] = want[j];

            if (ramp_left > 0.0f) {
                /* Slew limited only while standing up. During the gait the
                   trajectory is already continuous and limiting it would just
                   distort the foot path. */
                const float step = STAND_SLEW_US * dt;
                const float d = want[j] - out_us[l][j];
                out_us[l][j] += (d > step) ? step : (d < -step ? -step : d);
            } else {
                out_us[l][j] = want[j];
            }
            if (driven) write_us(channel_of(l, j), out_us[l][j]);
        }
    }
    have_prev = true;
    if (ramp_left > 0.0f) ramp_left -= dt;
}

/* ---------------------------------------------------------------- command */

static float stride_for(float pct) { return base.stride * (0.45f + 0.55f * pct / 100.0f); }
static float freq_for(float pct)   { return max_gait_hz * pct / 100.0f; }

static void set_speed(float pct)
{
    speed_pct = constrain(pct, 0.0f, 100.0f);
    if (state == WALKING) {
        stride_cmd = stride_for(speed_pct);
        freq_cmd   = freq_for(speed_pct);
    }
}

static void status(void)
{
    static const char *names[] = { "off", "standing", "holding", "walking" };
    Serial.print(F("state ")); Serial.print(names[state]);
    Serial.print(F("  ")); Serial.print(trot ? F("trot") : F("crawl"));
    Serial.print(F("  speed ")); Serial.print(speed_pct, 0); Serial.print('%');
    Serial.print(F("  phi ")); Serial.print(phi, 3);
    Serial.print(F("  stride ")); Serial.print(stride, 1);
    Serial.print(F(" mm  freq ")); Serial.print(freq, 2); Serial.println(F(" Hz"));

    for (uint8_t l = 0; l < NLEG; l++) {
        Serial.print(F("  ")); Serial.print(LEGN[l]);
        if (!(leg_mask & (1 << l))) { Serial.println(F("  off")); continue; }
        Serial.print(F("  t1 ")); Serial.print(last_deg[l][0], 1);
        Serial.print(F(" t2 ")); Serial.print(last_deg[l][1], 1);
        Serial.print(F(" t3 ")); Serial.print(last_deg[l][2], 1);
        Serial.print(F(" deg   us "));
        for (uint8_t j = 0; j < 3; j++) { Serial.print(out_us[l][j], 0); Serial.print(' '); }
        Serial.println();
    }

    Serial.print(F("  loop ")); Serial.print(loop_hz);
    Serial.print(F(" Hz, step ")); Serial.print(step_cost_us);
    Serial.print(F(" us of ")); Serial.print(STEP_US);
    Serial.print(F("   peak servo rate ")); Serial.print(peak_rate, 0);
    Serial.println(F(" deg/s  (600 unloaded, 400 loaded)"));
    Serial.print(F("  ik failures ")); Serial.print(ik_fails);
    Serial.print(F(", limit hits ")); Serial.println(clamp_hits);
}

static void command(char *s)
{
    while (*s == ' ') s++;
    char *arg = strchr(s, ' ');
    if (arg) { *arg++ = 0; while (*arg == ' ') arg++; }

    if (!strcmp(s, "scan")) {
        Serial.println(F("scanning:")); scan_bus();

    } else if (!strcmp(s, "stand")) {
        if (!driver_ready()) return;
        stride_cmd = freq_cmd = stride = freq = phi = 0.0f;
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
        /* Let the clock keep running so a foot mid-swing finishes it.
           Freezing the phase would strand it in the air. */
        stride_cmd = freq_cmd = 0.0f;
        state = HOLDING;
        Serial.println(F("stopping, legs finish their swing"));

    } else if (!strcmp(s, "off")) {
        release_all();
        Serial.println(F("released"));

    } else if (!strcmp(s, "gait") && arg) {
        trot = (arg[0] == 't');
        Serial.print(F("gait is now ")); Serial.print(trot ? F("trot") : F("crawl"));
        Serial.println(trot ? F(", duty 0.50") : F(", duty 0.75"));
        Serial.println(F("Crawl is statically stable and harder on the knee"
                         " servo, since a shorter swing has to be faster."));

    } else if (!strcmp(s, "legs") && arg) {
        uint8_t m = 0;
        for (uint8_t i = 0; i < 4 && arg[i]; i++) if (arg[i] == '1') m |= (1 << i);
        leg_mask = m;
        Serial.print(F("driving"));
        for (uint8_t l = 0; l < NLEG; l++)
            if (leg_mask & (1 << l)) { Serial.print(' '); Serial.print(LEGN[l]); }
        if (!leg_mask) Serial.print(F(" nothing"));
        Serial.println();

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
        base.stride = constrain((float)atof(arg), 0.0f, 120.0f);
        set_speed(speed_pct);
        Serial.print(F("stride ")); Serial.print(base.stride, 0);
        Serial.println(F(" mm. Past 42 it leaves the range that was swept."));

    } else if (!strcmp(s, "step") && arg) {
        base.step_h = constrain((float)atof(arg), 0.0f, 40.0f);
        Serial.print(F("step height ")); Serial.print(base.step_h, 0);
        Serial.println(F(" mm. Lifting folds the knee, so this costs stride."));

    } else if (!strcmp(s, "stance") && arg) {
        base.stance_h = constrain((float)atof(arg), 100.0f, 140.0f);
        Serial.print(F("stance ")); Serial.print(base.stance_h, 0);
        Serial.println(F(" mm"));

    } else if (!strcmp(s, "status")) {
        status();

    } else if (!strcmp(s, "?") || !strcmp(s, "help")) {
        Serial.println(F("stand / walk / stop / off / status / scan"));
        Serial.println(F("gait crawl|trot   legs <mask>, e.g. 0100 for FR alone"));
        Serial.println(F("speed <0-100>   freq <hz>   stride <mm>   step <mm>   stance <mm>"));

    } else if (*s) {
        Serial.print(F("unknown: ")); Serial.println(s);
    }
}

/* -------------------------------------------------------------------- main */

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000) { }

    for (uint8_t l = 0; l < NLEG; l++)
        for (uint8_t j = 0; j < 3; j++)
            out_us[l][j] = 1500.0f;

    Wire.begin();
    Serial.println(F("\nQuadrudog, four legs walking"));
    if (!i2c_probe(PCA_ADDR)) {
        Serial.println(F("PCA9685 is not answering at 0x40."));
        Serial.println(F("  SDA to pin 20, SCL to pin 21. Scanning:"));
        scan_bus();
    }

    pwm.begin();
    pwm.setPWMFreq(PWM_HZ);
    Wire.setClock(400000);
    release_all();

    Serial.print(F("PWM ")); Serial.print(PWM_HZ);
    Serial.print(F(" Hz, control ")); Serial.print(1000000UL / STEP_US);
    Serial.println(F(" Hz"));
    Serial.print(F("stride ")); Serial.print(base.stride, 0);
    Serial.print(F(" mm, step ")); Serial.print(base.step_h, 0);
    Serial.print(F(" mm, stance ")); Serial.print(base.stance_h, 0);
    Serial.print(F(" mm, neutral ")); Serial.print(base.neutral_s, 0);
    Serial.print(F(" mm, max ")); Serial.print(max_gait_hz, 2);
    Serial.println(F(" Hz"));
    Serial.println(F("Bounded by the range each joint was swept over, not by"));
    Serial.println(F("the geometry. Feet off the ground. stand, then walk."));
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
        if (now - last_step > STEP_US * 4) last_step = now;

        const uint32_t t0 = micros();
        control_step(dt);
        step_cost_us = (uint16_t)(micros() - t0);
        loops++;
    }

    if (millis() - sec_mark >= 1000) {
        sec_mark = millis();
        loop_hz = loops; loops = 0;
        peak_rate = rate_acc; rate_acc = 0.0f;
    }
}
