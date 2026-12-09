// =====================================================================
//  ME 360 – Project 2: Cart speed control (out-and-back, no tipping)
//
//  Closed loop on the ENCODER:
//    1. A trapezoid/triangle profile gives the reference position and
//       speed for each leg (limited by the bar-tipping acceleration).
//    2. POSITION loop: speed command = profile speed + KPOS * position error
//    3. ACCELERATION LIMIT: the speed command can never change faster than
//       A_LIMIT, so corrections can't jerk the bar over.
//    4. SPEED loop: PWM = KFF * command + KP * (command - measured)
//    5. Each leg ends only when the ENCODER says the cart is at the target
//       distance and stopped – not just when the clock runs out.
//    6. Acceleration is MEASURED from the encoder during the run and the
//       peak is reported at the end, so you can check it against the limit.
//
//  ON COMPETITION DAY: change DISTANCE_FT, upload, press reset.
// =====================================================================

// ------------------------- USER SETTINGS -----------------------------
const float DISTANCE_FT       = 10;   // <-- one-way distance (5–10 ft)

// Tipping acceleration. Theory for a 1"x1"x12" 8020 1010 bar:
//   a_tip = g * (width/2)/(height/2) = 32.17 * 0.5/6 = 2.68 ft/s^2
// Replace with YOUR Stage 1/3 value.
const float A_TIP_FTPS2       = 2.68;
const float A_SAFETY          = 0.35;   // profile uses 40% of a_tip (raise in 0.1 steps)
const float A_LIMIT_FRAC      = 0.60;   // corrections capped at 60% of a_tip
                                        // (keep ~0.2 above A_SAFETY)

// ---- Return-leg / turnaround settings (bar tipping on the way back) ----
const float TURN_PAUSE_S      = 0.50;   // wait at the far end so the bar stops
                                        // rocking before the cart reverses
const float BACK_A_SCALE      = 0.85;   // return leg uses 85% of the out accel
const float REV_KFF_SCALE     = 1.00;  // reverse feed-forward multiplier: set to
                                        // (forward RPM / reverse RPM) from the
                                        // calibration 's' and 'r' tests
const int   MIN_PWM_REV       = 50;     // same, for reverse (~80% of 'b' test)

const float WHEEL_DIAMETER_IN = 3.987;  // effective rolling diameter (calibrated)
// Belt drive: teeth on AXLE pulley / teeth on MOTOR pulley
// (= motor output-shaft revs per wheel rev; 1.0 if both pulleys match).
// The 20:1 gearbox is NOT entered here - it is already in COUNTS_PER_MOTOR_REV.
const float BELT_RATIO        = 1.0;
const float MOTOR_MAX_RPM     = 240.0;  // RPM at PWM 255 from motor_calibration 's' test
const float SPEED_HEADROOM    = 0.90;   // plan at 90% of max so the controller
                                        // still has room to correct errors
const unsigned long START_DELAY_MS = 3000; // countdown after reset

// Controller gains (tune in this order: KFF, KP, KPOS)
const float KFF     = 0.99; // PWM per RPM (feed-forward)
const float KP      = 0.8;              // PWM per RPM of speed error
const float KPOS    = 2.0;              // (ft/s) per ft of position error  [1/s]
const int   MIN_PWM = 50;               // L298N deadband compensation: use ~80%
                                        // of the PWM where the cart starts moving
                                        // ('d' test). Too high = lurch at start

// End-of-leg check (encoder)
const float POS_TOL_FT    = 0.05;       // within ~0.6 inch of target
const float STOP_SPEED    = 0.05;       // ft/s – counts as stopped
const float STUCK_S       = 0.30;       // stopped this long (deadband) -> go on
const float SETTLE_MAX_S  = 1.0;        // give up waiting after this long

// Encoder counts per revolution of the motor OUTPUT shaft
const float COUNTS_PER_MOTOR_REV = 975.0;   // measured counts per wheel turn
const int   SIGN_ENCODER = +1;          // flip to -1 if speed reads negative going out
const int   SIGN_MOTOR   = +1;          // flip to -1 if cart drives the wrong way

// Pins – from the Red board wiring diagram
//   Motor RED -> OUT1, BLACK -> OUT2      (Red board motor output)
//   Encoder GREEN -> GND, BLUE -> +5V
//   Encoder YELLOW -> D2 (A), WHITE -> D3 (B)
//   Red board IN1 -> D5, IN2 -> D6       (PWM on one input = direction)
//   Red board 12V/G -> Arduino VIN/GND
const int ENC_A = 2;                    // yellow (interrupt pin)
const int ENC_B = 3;                    // white  (interrupt pin)
const int IN1   = 5;                    // PWM -> forward
const int IN2   = 6;                    // PWM -> reverse

const unsigned long CONTROL_DT_MS = 40; // 25 Hz control loop
const unsigned long PRINT_DT_MS   = 80; // logging rate (Serial Plotter)
const int ACC_N = 5;                    // accel measured over 5 x 40 ms = 0.2 s
// ---------------------------------------------------------------------

// Derived values (computed in setup)
float A, A_LIMIT, vMax, vPeak, tA, tC, tLeg, tPlan;
float Ab, vPeakB, tAb, tCb, tLegB;   // return leg (gentler)
float ftPerCount, ftPerRev;

volatile long encCount = 0;
void isrA() { if (digitalRead(ENC_A) == digitalRead(ENC_B)) encCount++; else encCount--; }
void isrB() { if (digitalRead(ENC_A) != digitalRead(ENC_B)) encCount++; else encCount--; }

long readCount() {
  noInterrupts(); long c = encCount; interrupts();
  return c * SIGN_ENCODER;
}

// ---------------------- velocity profile -----------------------------
// One leg of length DISTANCE_FT from rest to rest. Returns v (ft/s), x (ft).
void legProfile(float tau, float &v, float &x, bool back) {
  float a  = back ? Ab : A,     vp = back ? vPeakB : vPeak;
  float ta = back ? tAb : tA,   tc = back ? tCb : tC,   tl = back ? tLegB : tLeg;
  if (tau <= 0) {                   v = 0;      x = 0; }
  else if (tau < ta) {              v = a*tau;  x = 0.5*a*tau*tau; }
  else if (tau < ta + tc) {         v = vp;     x = 0.5*vp*ta + vp*(tau - ta); }
  else if (tau < tl) { float r = tl - tau;
                                    v = a*r;    x = DISTANCE_FT - 0.5*a*r*r; }
  else {                            v = 0;      x = DISTANCE_FT; }
}

// Plan one leg (trapezoid or triangle) for acceleration a
void planLeg(float a, float &vp, float &ta, float &tc, float &tl) {
  if (DISTANCE_FT >= vMax * vMax / a) { vp = vMax; ta = vp / a; tc = (DISTANCE_FT - vp * ta) / vp; }
  else                                { vp = sqrt(DISTANCE_FT * a); ta = vp / a; tc = 0; }
  tl = 2 * ta + tc;
}

// ---------------------- motor output ---------------------------------
void setMotor(int pwm) {
  pwm *= SIGN_MOTOR;
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(IN2, 0); analogWrite(IN1, pwm);  }
  else          { analogWrite(IN1, 0); analogWrite(IN2, -pwm); }
}

// ---------------------- setup ----------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  setMotor(0);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), isrB, CHANGE);

  ftPerRev   = PI * (WHEEL_DIAMETER_IN / 12.0) / BELT_RATIO;  // per motor output rev
  ftPerCount = ftPerRev / COUNTS_PER_MOTOR_REV;
  A       = A_TIP_FTPS2 * A_SAFETY;
  A_LIMIT = A_TIP_FTPS2 * A_LIMIT_FRAC;
  vMax    = MOTOR_MAX_RPM * SPEED_HEADROOM / 60.0 * ftPerRev;

  Ab = A * BACK_A_SCALE;
  planLeg(A,  vPeak,  tA,  tC,  tLeg);
  planLeg(Ab, vPeakB, tAb, tCb, tLegB);
  tPlan = tLeg + TURN_PAUSE_S + tLegB;

  Serial.println(F("# ---- Planned profile ----"));
  Serial.print(F("# Distance (ft):          ")); Serial.println(DISTANCE_FT, 2);
  Serial.print(F("# Profile accel (ft/s^2): ")); Serial.println(A, 3);
  Serial.print(F("# Hard accel limit:       ")); Serial.println(A_LIMIT, 3);
  Serial.print(F("# Peak speed (ft/s):      ")); Serial.println(vPeak, 3);
  Serial.print(F("# Profile:                ")); Serial.println(tC > 0 ? F("trapezoid") : F("triangle"));
  Serial.print(F("# Planned cycle (s):      ")); Serial.println(tPlan, 3);
  Serial.print(F("# Encoder resolution (in):")); Serial.println(ftPerCount * 12.0, 4);
  Serial.println(F("# Starting in 3 s ..."));
  delay(START_DELAY_MS);
}

// ---------------------- state ----------------------------------------
enum State { OUT, SETTLE_OUT, PAUSE, BACK, SETTLE_BACK, DONE, FAULT };
State state = OUT;

unsigned long t0 = 0, tLegStart = 0, tSettleStart = 0, lastCtrl = 0, lastPrint = 0;
bool started = false;
long lastCount = 0;
long cntHist[2 * ACC_N + 1];             // count history for acceleration
int  histFill = 0;
float vMeas = 0, aMeas = 0, vCmdPrev = 0, vRef = 0, xRef = 0, xMeas = 0;
float peakAccel = 0, overLimitTime = 0, badTime = 0, outDist = 0, tFinish = 0;
int pwmOut = 0;

float stoppedTime = 0;
void report();
// (int, not State: the Arduino IDE auto-declares functions above the enum)
void startLeg(int s, unsigned long now) { state = (State)s; tLegStart = now; stoppedTime = 0; }

// Encoder says the leg is over: at the target and stopped, or stopped and
// not moving any closer (motor deadband), or settle timeout.
bool legFinished(float target, unsigned long now, float dt) {
  bool stopped = fabs(vMeas) < STOP_SPEED;
  stoppedTime = stopped ? stoppedTime + dt : 0;
  if (stopped && fabs(xMeas - target) < POS_TOL_FT) return true;
  if (stoppedTime > STUCK_S) return true;
  return (now - tSettleStart) * 1e-3 > SETTLE_MAX_S;
}

// ---------------------- control loop ---------------------------------
void loop() {
  unsigned long now = millis();
  if (!started) {
    started = true; t0 = tLegStart = lastCtrl = lastPrint = now;
    lastCount = readCount();
  }
  if (now - lastCtrl < CONTROL_DT_MS) return;

  float dt = (now - lastCtrl) * 1e-3;
  lastCtrl = now;

  // ---- 1. Encoder: position, speed, acceleration ----
  long c = readCount();
  xMeas = c * ftPerCount;
  float vRaw = (c - lastCount) * ftPerCount / dt;
  lastCount = c;
  vMeas = 0.6 * vMeas + 0.4 * vRaw;

  // acceleration from 2nd difference of position over ACC_N steps (0.2 s):
  // a = (x_k - 2 x_{k-N} + x_{k-2N}) / (N dt)^2   -> low noise with 240 cpr
  for (int i = 2 * ACC_N; i > 0; i--) cntHist[i] = cntHist[i - 1];
  cntHist[0] = c;
  if (histFill < 2 * ACC_N + 1) histFill++;
  if (histFill == 2 * ACC_N + 1) {
    float T = ACC_N * CONTROL_DT_MS * 1e-3;
    aMeas = (cntHist[0] - 2 * cntHist[ACC_N] + cntHist[2 * ACC_N]) * ftPerCount / (T * T);
  }
  if (state != DONE && state != FAULT) {
    if (fabs(aMeas) > peakAccel) peakAccel = fabs(aMeas);
    if (fabs(aMeas) > A_TIP_FTPS2) overLimitTime += dt;
  }

  // ---- 2. Reference from the state machine ----
  float tau = (now - tLegStart) * 1e-3;
  float v, x;
  switch (state) {
    case OUT:
      legProfile(tau, v, x, false); vRef = v; xRef = x;
      if (tau >= tLeg) { state = SETTLE_OUT; tSettleStart = now; stoppedTime = 0; }
      break;
    case SETTLE_OUT:
      vRef = 0; xRef = DISTANCE_FT;
      if (legFinished(DISTANCE_FT, now, dt)) {
        outDist = xMeas;
        state = PAUSE; tSettleStart = now;     // let the bar settle
      }
      break;
    case PAUSE:
      vRef = 0; xRef = DISTANCE_FT;
      if ((now - tSettleStart) * 1e-3 >= TURN_PAUSE_S) startLeg(BACK, now);
      break;
    case BACK:
      legProfile(tau, v, x, true); vRef = -v; xRef = DISTANCE_FT - x;
      if (tau >= tLegB) { state = SETTLE_BACK; tSettleStart = now; stoppedTime = 0; }
      break;
    case SETTLE_BACK:
      vRef = 0; xRef = 0;
      if (legFinished(0.0, now, dt)) {
        state = DONE; tFinish = (now - t0) * 1e-3;
        report();
      }
      break;
    default:
      vRef = 0; xRef = xMeas;
      break;
  }

  if (state == DONE || state == FAULT) { setMotor(0); pwmOut = 0; return; }

  // ---- 3. Position loop -> speed command ----
  float vCmd = vRef + KPOS * (xRef - xMeas);

  // ---- 4. Acceleration limit on the command (protects the bar) ----
  float dv = A_LIMIT * dt;
  vCmd = constrain(vCmd, vCmdPrev - dv, vCmdPrev + dv);
  float vAbsMax = MOTOR_MAX_RPM / 60.0 * ftPerRev;
  vCmd = constrain(vCmd, -vAbsMax, vAbsMax);
  vCmdPrev = vCmd;

  // ---- 5. Speed loop (proportional + feed-forward), in motor RPM ----
  float cmdRPM  = vCmd  / ftPerRev * 60.0;
  float measRPM = vMeas / ftPerRev * 60.0;
  float kff = (cmdRPM >= 0) ? KFF : KFF * REV_KFF_SCALE;
  float u = kff * cmdRPM + KP * (cmdRPM - measRPM);
  // Deadband compensation, blended in smoothly (full MIN_PWM above 15 RPM,
  // fading to 0 at standstill) so it can't flip +/-MIN_PWM and jerk the bar
  u += (cmdRPM >= 0 ? MIN_PWM : MIN_PWM_REV) * constrain(cmdRPM / 15.0, -1.0, 1.0);
  pwmOut = (int)constrain(u, -255.0, 255.0);
  setMotor(pwmOut);

  // ---- 6. Safety stop: encoder backwards or runaway ----
  bool wrongDir = (vMeas * vCmd < 0) && fabs(vMeas) > 0.3 && fabs(vCmd) > 0.3;
  bool tooFast  = fabs(vMeas) > 1.5 * fabs(vCmd) + 0.7;
  if (wrongDir || tooFast) badTime += dt; else badTime = 0;
  if (badTime > 0.3) {
    state = FAULT; setMotor(0);
    Serial.println(wrongDir ? F("# STOPPED: encoder reads wrong direction -> flip SIGN_ENCODER")
                            : F("# STOPPED: much faster than command -> check COUNTS_PER_MOTOR_REV / KFF"));
    Serial.print(F("#   v_cmd (ft/s) = "));  Serial.print(vCmd, 2);
    Serial.print(F("   v_meas = "));         Serial.print(vMeas, 2);
    Serial.print(F("   pwm = "));            Serial.print(pwmOut);
    Serial.print(F("   x_meas (ft) = "));    Serial.println(xMeas, 2);
    return;
  }

  // ---- Log (Arduino IDE 2 Serial Plotter labels) ----
  if (now - lastPrint >= PRINT_DT_MS) {
    lastPrint = now;
    Serial.print(F("v_ref:"));    Serial.print(vRef, 2);
    Serial.print(F(" v_meas:"));  Serial.print(vMeas, 2);
    Serial.print(F(" a_meas:"));  Serial.print(aMeas, 2);
    Serial.print(F(" a_tip:"));   Serial.print(A_TIP_FTPS2, 2);
    Serial.print(F(" -a_tip:"));  Serial.print(-A_TIP_FTPS2, 2);
    Serial.print(F(" x_err_in:"));Serial.println((xRef - xMeas) * 12.0, 2);
  }
}

void report() {
  setMotor(0);
  Serial.println(F("# ---- Run result ----"));
  Serial.print(F("# Out distance (ft):     ")); Serial.print(outDist, 3);
  Serial.print(F("  (target ")); Serial.print(DISTANCE_FT, 2); Serial.println(F(")"));
  Serial.print(F("# Final position (in):   ")); Serial.println(xMeas * 12.0, 2);
  Serial.print(F("# Cycle time (s):        ")); Serial.print(tFinish, 3);
  Serial.print(F("  (planned ")); Serial.print(tPlan, 3); Serial.println(F(")"));
  Serial.print(F("# Peak accel (ft/s^2):   ")); Serial.print(peakAccel, 2);
  Serial.print(F("  (tip limit ")); Serial.print(A_TIP_FTPS2, 2); Serial.println(F(")"));
  if (overLimitTime > 0) {
    Serial.print(F("# WARNING: above tip limit for ")); Serial.print(overLimitTime, 2);
    Serial.println(F(" s -> lower KP/KPOS or A_SAFETY"));
  }
  Serial.println(F("# Press reset to run again."));
}