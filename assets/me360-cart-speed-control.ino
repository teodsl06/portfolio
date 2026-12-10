/*
  Cart_Speed_Control.ino
  ME 360 Assignment 2, team cart.

  Drives the cart out and back with a speed profile that stays under the
  bar's tipping limit. A proportional controller on the wheel encoder keeps
  the cart on the plan (P on position plus P on speed), and a feedforward
  push makes it brake on purpose instead of coasting.

  Wiring (same as Encoder_Reader.ino):
    encoder -> pins 2 and 3 (swap ENC_A_PIN / ENC_B_PIN if they're reversed)
    motor driver: pin 6 = forward PWM, pin 5 = reverse PWM

  SET THE DISTANCE: change DISTANCE_FT and upload, or open the Serial
  Monitor at 115200 baud, type the distance in feet and press Enter.

  FIRST TIME: run TEST_MODE 1, 2 and 3 once each (see SETTINGS).

  The cart starts moving START_DELAY_MS after every upload or reset,
  so have it on the start line (or hold it) when you upload.
*/
// hole on bar faces heatsink and blackside up 
// ============================ SETTINGS ============================
const float DISTANCE_FT     = 4.9;  // one-way distance in feet (5 to 10)

// SPEED KNOBS. Start on row 1 to check the distance, then go up one row
// at a time, and only if the bar stayed steady and the distance printed
// at the end was right.
//
//          ACCEL_SHARE   SPEED_SHARE   DWELL_S   round trip at 10 ft
//   row 1     0.40          0.50         1.0        11.6 s
//   row 2     0.55          0.65         1.0         9.8 s
//   row 3     0.65          0.75         0.0         8.1 s
//   row 4     0.75          0.90         0.0         7.5 s
//
// ACCEL_SHARE = share of the bar's tipping limit (1.00 = right at it)
// SPEED_SHARE = share of the motor's top speed
// DWELL_S     = pause at the far end so you can check the distance
// before .47 and .9  .37  .5
const float ACCEL_SHARE     = 0.38;
const float SPEED_SHARE     = 0.90;
const float DWELL_S         = .5;

const bool  BAR_DIAGONAL    = true;  // true = bar turned 45 deg, corner forward

const float WHEEL_RADIUS_IN = 2.94;  // center of the axle to the ground
const float MOTOR_MAX_RPM   = 202.0; // your motor's real top speed, from TEST_MODE 3
const float COUNTS_PER_REV  = 2444.0/10; // encoder counts per WHEEL turn, from TEST_MODE 1

const int   ENC_A_PIN       = 3;     // encoder wires. If the count runs backward in
const int   ENC_B_PIN       = 2;     // TEST_MODE 1, swap these two numbers
const int   MOTOR_SIGN      = 1;     // -1 if TEST_MODE 2 rolls the cart backward

const float KP_POS          = 3.0;   // main gain: in/s of correction per inch off the plan
const float KP              = 0.3;   // speed gain. Keep it small; the encoder is coarse
const float TAU             = 0.15;  // motor lag in seconds, from TEST_MODE 3
const float FRICTION_PWM    = 0;     // from TEST_MODE 2. 0 = off

const unsigned long START_DELAY_MS = 2000; // wait after reset/upload before moving

const int   TEST_MODE       = 0;     // 0 = normal run
                                     // 1 = encoder test: motor off, prints the count
                                     // 2 = direction + friction test: creeps forward
                                     // 3 = top speed + lag test: hold the cart up
// ==================================================================

const float G_IN          = 386.09; // gravity, in/s^2
const float BAR_HEIGHT_IN = 12.0;
const float BAR_WIDTH_IN  = 1.0;
const unsigned long DT_MS = 10;     // control loop period (100 times a second)
const int   SPEED_TAPS    = 4;      // speed is measured over 4 ticks (40 ms)

volatile long counter = 0;          // changed by the encoder interrupt

float distanceFt = DISTANCE_FT;
float aLimit, aUse, vFull, vPeak, tRamp, tCruise, tLeg, tTotal, inPerCount;

enum State { COUNTDOWN, RUNNING, SETTLING, DONE, STOPPED };
State state = COUNTDOWN;
unsigned long tCountdown = 0, tStart = 0, lastTick = 0;
long c0 = 0;
float posHist[SPEED_TAPS];
int histIdx = 0, tick = 0, wrongWay = 0;
float maxPos = 0;

// ---------------------------- encoder ----------------------------
void encoderISR() {
  if (digitalRead(ENC_B_PIN) == HIGH) counter++;
  else counter--;
}

long readCount() {                 // copy the 4-byte counter without the interrupt changing it mid-read
  noInterrupts();
  long c = counter;
  interrupts();
  return c;
}

// ----------------------------- motor -----------------------------
void drive(float pwm) {            // + = toward the far end, - = back toward the start
  pwm = constrain(pwm * MOTOR_SIGN, -255, 255);
  if (pwm >= 0) { analogWrite(5, 0); analogWrite(6, (int)pwm); }
  else          { analogWrite(6, 0); analogWrite(5, (int)(-pwm)); }
}

// ------------------------- speed profile -------------------------
void makePlan() {
  float lever = BAR_DIAGONAL ? BAR_WIDTH_IN / sqrt(2.0) : BAR_WIDTH_IN / 2.0;
  aLimit = G_IN * lever / (BAR_HEIGHT_IN / 2.0);                // tipping limit, in/s^2
  aUse   = ACCEL_SHARE * aLimit;
  float L = distanceFt * 12.0;                                   // inches
  vFull  = MOTOR_MAX_RPM / 60.0 * 2.0 * PI * WHEEL_RADIUS_IN;    // cart speed at full power, in/s
  float vCap = SPEED_SHARE * vFull;
  float vTri = sqrt(aUse * L);                                   // peak speed of the ideal triangle
  if (vTri <= vCap) { vPeak = vTri; tCruise = 0; }               // triangle
  else { vPeak = vCap; tCruise = (L - vPeak * vPeak / aUse) / vPeak; }  // trapezoid: cruises
  tRamp  = vPeak / aUse;
  tLeg   = 2 * tRamp + tCruise;
  tTotal = 2 * tLeg + DWELL_S;
  inPerCount = 2.0 * PI * WHEEL_RADIUS_IN / COUNTS_PER_REV;
}

// one leg, s seconds in: speed v (in/s), distance x (in), acceleration a (in/s^2)
void legAt(float s, float &v, float &x, float &a) {
  float L = distanceFt * 12.0, x1 = 0.5 * aUse * tRamp * tRamp;
  if (s <= 0)                   { v = 0; x = 0; a = 0; }
  else if (s < tRamp)           { v = aUse * s; x = 0.5 * aUse * s * s; a = aUse; }      // speed up
  else if (s < tRamp + tCruise) { v = vPeak; x = x1 + vPeak * (s - tRamp); a = 0; }      // cruise
  else if (s < tLeg)            { float r = tLeg - s; v = aUse * r;                      // brake
                                  x = L - 0.5 * aUse * r * r; a = -aUse; }
  else                          { v = 0; x = L; a = 0; }                                 // stopped
}

// whole run at time t: out, pause at the far end, back (a mirror of the way out)
void profileAt(float t, float &v, float &x, float &a) {
  float tBack = tLeg + DWELL_S;
  if (t < tBack) legAt(t, v, x, a);
  else { legAt(t - tBack, v, x, a); v = -v; x = distanceFt * 12.0 - x; a = -a; }
}

void printPlan() {
  Serial.println(F("------------- plan -------------"));
  Serial.print(F("Distance:   ")); Serial.print(distanceFt, 1); Serial.println(F(" ft each way"));
  Serial.print(F("Bar:        ")); Serial.println(BAR_DIAGONAL ? F("diagonal") : F("square"));
  Serial.print(F("Accel:      ")); Serial.print(aUse, 1); Serial.print(F(" in/s^2 = "));
  Serial.print(ACCEL_SHARE * 100, 0); Serial.print(F("% of the "));
  Serial.print(aLimit, 1); Serial.println(F(" in/s^2 tipping limit"));
  Serial.print(F("Peak speed: ")); Serial.print(vPeak, 1); Serial.print(F(" in/s = "));
  Serial.print(vPeak / (2.0 * PI * WHEEL_RADIUS_IN) * 60.0, 0); Serial.print(F(" rpm (motor max "));
  Serial.print(MOTOR_MAX_RPM, 0); Serial.println(F(" rpm)"));
  Serial.println(tCruise > 0 ? F("Profile:    trapezoid (speeds up, cruises, brakes)")
                             : F("Profile:    triangle (speeds up, brakes)"));
  Serial.print(F("One way:    ")); Serial.print(tLeg, 2); Serial.println(F(" s"));
  Serial.print(F("Pause:      ")); Serial.print(DWELL_S, 1); Serial.println(F(" s at the far end"));
  Serial.print(F("Round trip: ")); Serial.print(tTotal, 2); Serial.println(F(" s"));
}

void startCountdown() {
  state = COUNTDOWN;
  tCountdown = millis();
  Serial.print(F("Starting in ")); Serial.print(START_DELAY_MS / 1000.0, 1);
  Serial.println(F(" s. Type a distance in ft + Enter to change it."));
}

bool readDistance() {              // true if a new distance was typed in the Serial Monitor
  if (!Serial.available()) return false;
  float ft = Serial.parseFloat();
  while (Serial.available()) Serial.read();   // clear the rest of the line
  if (ft >= 1.0 && ft <= 15.0) {
    distanceFt = ft;
    makePlan();
    printPlan();
    return true;
  }
  Serial.println(F("Type a distance between 1 and 15 ft."));
  return false;
}

// ----------------------------- tests -----------------------------
void encoderTest() {
  static unsigned long last = 0;
  if (millis() - last < 250) return;
  last = millis();
  long c = readCount();
  Serial.print(F("count ")); Serial.print(c);
  Serial.print(F("   wheel turns ")); Serial.print(c / COUNTS_PER_REV, 2);
  Serial.print(F("   cart moved ")); Serial.print(c * inPerCount, 2); Serial.println(F(" in"));
}

void directionTest() {
  static bool done = false;
  if (done) return;
  done = true;
  delay(START_DELAY_MS);
  long c1 = readCount();
  int pwmStart = -1;
  for (int p = 0; p <= 150; p++) {           // raise the power slowly until the wheels turn
    drive(p);
    delay(20);
    if (abs(readCount() - c1) >= 3) { pwmStart = p; break; }
  }
  delay(300);                                // roll a little to check the direction
  drive(0);
  float moved = (readCount() - c1) * inPerCount;
  if (pwmStart < 0) {
    Serial.println(F("Never started rolling, even at PWM 150. Check the motor wiring and power."));
    return;
  }
  Serial.print(F("Started rolling at PWM ")); Serial.print(pwmStart);
  Serial.print(F(". Set FRICTION_PWM to about ")); Serial.println((int)(0.8 * pwmStart));
  Serial.print(F("Encoder says it moved ")); Serial.print(moved, 2); Serial.println(F(" in."));
  Serial.println(F("It should have rolled toward the far end, with a positive number."));
  Serial.println(F("Rolled toward the start? Set MOTOR_SIGN = -1."));
  Serial.println(F("Rolled forward but the number is negative? Swap ENC_A_PIN and ENC_B_PIN."));
}

void topSpeedTest() {
  static bool done = false;
  if (done) return;
  done = true;
  delay(START_DELAY_MS);
  const int N = 50;                            // 50 x 20 ms = 1 s of spin-up
  float rpmAt[N];
  long cPrev = readCount();
  unsigned long tPrev = millis();
  drive(255);
  for (int i = 0; i < N; i++) {
    delay(20);
    long c = readCount(); unsigned long tn = millis();
    rpmAt[i] = (c - cPrev) / COUNTS_PER_REV * 60000.0 / (tn - tPrev);
    cPrev = c; tPrev = tn;
  }
  long c1 = readCount(); unsigned long t1 = millis();
  delay(1000);
  long c2 = readCount(); unsigned long t2 = millis();
  drive(0);
  float rpm = (c2 - c1) / COUNTS_PER_REV * 60000.0 / (t2 - t1);
  float lag = 0;
  for (int i = 0; i < N; i++) if (rpmAt[i] >= 0.632 * rpm) { lag = (i + 1) * 0.020; break; }
  Serial.print(F("Top speed: ")); Serial.print(rpm, 0); Serial.println(F(" rpm. Put it in MOTOR_MAX_RPM."));
  Serial.print(F("Lag: ")); Serial.print(lag, 2); Serial.println(F(" s. Put it in TAU (a bit more is fine; the floor adds load)."));
  if (rpm < 0) Serial.println(F("Negative means it spun backward: fix MOTOR_SIGN first (TEST_MODE 2)."));
}

// --------------------------- controller ---------------------------
void stopRun(const __FlashStringHelper *why) {
  drive(0);
  state = STOPPED;
  Serial.println(why);
}

void control(unsigned long now) {
  lastTick = now;
  float t = (now - tStart) / 1000.0;

  float pos = (readCount() - c0) * inPerCount;                 // inches from the start
  float old = posHist[histIdx];                                // position 4 ticks ago
  posHist[histIdx] = pos;
  histIdx = (histIdx + 1) % SPEED_TAPS;
  float speed = (pos - old) / (SPEED_TAPS * DT_MS / 1000.0);   // in/s over the last 40 ms
  if (pos > maxPos) maxPos = pos;

  float vT, xT, aT;
  profileAt(t, vT, xT, aT);
  float u = vT + TAU * aT                 // the plan, plus a push to speed up or brake on time
          + KP_POS * (xT - pos)           // P on position: catch up or ease off
          + KP * (vT - speed);            // P on speed
  float d = u / vFull;                    // share of full power
  if (FRICTION_PWM > 0) {                 // get the motor past its sticking point
    float f = FRICTION_PWM / 255.0;
    float s = constrain(vT / 3.0, -1.0, 1.0);   // fades in over the first 3 in/s
    d = f * s + (1.0 - f) * d;
  }
  float pwm = constrain(255.0 * d, -255, 255);
  drive(pwm);

  // safety stops
  if ((vT > 3 && speed < -3) || (vT < -3 && speed > 3)) wrongWay++;
  else wrongWay = 0;
  if (wrongWay >= 5) { stopRun(F("STOPPED: the cart moved opposite to the plan. Run TEST_MODE 1 and 2.")); return; }
  if (abs(xT - pos) > 12.0) { stopRun(F("STOPPED: more than 12 in off the plan. Check the settings and wiring.")); return; }

  if (++tick % 2 == 0) {                  // CSV log every 20 ms: paste into Excel
    Serial.print(t, 3);     Serial.print(',');
    Serial.print(vT, 2);    Serial.print(',');
    Serial.print(speed, 2); Serial.print(',');
    Serial.print(xT, 2);    Serial.print(',');
    Serial.print(pos, 2);   Serial.print(',');
    Serial.println((int)pwm);
  }

  if (state == RUNNING && t >= tTotal) state = SETTLING;     // hold the start spot for 1 s
  if (state == SETTLING && t >= tTotal + 1.0) {
    drive(0);
    state = DONE;
    float L = distanceFt * 12.0;
    Serial.print(F("DONE. Planned round trip ")); Serial.print(tTotal, 2); Serial.println(F(" s."));
    Serial.print(F("Farthest point: ")); Serial.print(maxPos, 1); Serial.print(F(" in (target "));
    Serial.print(L, 1); Serial.print(F(", off by ")); Serial.print(maxPos - L, 1); Serial.println(F(" in)"));
    Serial.print(F("Ended ")); Serial.print(pos, 1); Serial.println(F(" in from the start."));
    Serial.println(F("Type a distance in ft + Enter to run again, or press reset."));
  }
}

// ------------------------------------------------------------------
void setup() {
  pinMode(ENC_A_PIN, INPUT);       // try INPUT_PULLUP if the count jumps around on its own
  pinMode(ENC_B_PIN, INPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  drive(0);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), encoderISR, RISING);
  Serial.begin(115200);
  Serial.setTimeout(200);
  makePlan();

  if (TEST_MODE == 1) {
    Serial.println(F("ENCODER TEST: motor off."));
    Serial.println(F("Push the cart toward the far end: the count should go UP."));
    Serial.println(F("If it goes down, swap ENC_A_PIN and ENC_B_PIN."));
    Serial.println(F("Roll the cart exactly 12 in along a tape: 'cart moved' should read 12.0."));
  } else if (TEST_MODE == 2) {
    Serial.println(F("DIRECTION + FRICTION TEST: cart on the floor. It creeps forward after the delay."));
  } else if (TEST_MODE == 3) {
    Serial.println(F("TOP SPEED + LAG TEST: hold the cart up so the wheels spin free. Full power for 2 s after the delay."));
  } else {
    printPlan();
    startCountdown();
  }
}

void loop() {
  if (TEST_MODE == 1) { encoderTest(); return; }
  if (TEST_MODE == 2) { directionTest(); return; }
  if (TEST_MODE == 3) { topSpeedTest(); return; }

  unsigned long now = millis();
  switch (state) {
    case COUNTDOWN:
      if (readDistance()) { startCountdown(); break; }
      if (now - tCountdown >= START_DELAY_MS) {
        c0 = readCount();
        for (int i = 0; i < SPEED_TAPS; i++) posHist[i] = 0;
        histIdx = 0; tick = 0; wrongWay = 0; maxPos = 0;
        tStart = now;
        lastTick = now;
        state = RUNNING;
        Serial.println(F("t_s,target_in_s,speed_in_s,target_in,position_in,pwm"));
      }
      break;

    case RUNNING:
    case SETTLING:
      if (now - lastTick >= DT_MS) control(now);
      break;

    case DONE:
    case STOPPED:
      if (readDistance()) startCountdown();
      break;
  }
}
