/*
  3-LDR Tracker with decisive left/right override
  - LDRs: A0 = Left (L1), A1 = Mid (L2), A2 = Right (L3)
  - Servo: D2
  - Uses circular mean normally, but if left vs right differs a lot,
    move decisively to that side (0 or 180).
  - EMA smoothing, gamma contrast, non-blocking, stability lock.
*/

#include <Servo.h>
#include <math.h>

Servo myservo;
const int servoPin = 2;
const int L1_pin = A0;
const int L2_pin = A1;
const int L3_pin = A2;
const float sensorAnglesDeg[3] = {-60.0f, 0.0f, 60.0f};
const unsigned long SAMPLE_INTERVAL_MS = 25UL;
const unsigned long PRINT_INTERVAL_MS = 300UL;
const float ALPHA_SENSOR = 0.18f;
const float ALPHA_ANGLE = 0.12f;
const float GAMMA = 1.6f;
const int MIN_ANGLE_CHANGE_DEG = 3;
const unsigned long STABLE_TIME_MS = 220;
const float INTENSITY_MIN = 30.0f;
const float SIDE_DIFF_RATIO = 0.50f;
const float SIDE_DIFF_ABS = 180.0f;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
const uint8_t SERVO_STEP = 1;
float sL[3];
float sAngleDeg = 90;
unsigned long lastSample = 0;
unsigned long lastPrint = 0;
int candidateAngle = 90;
int lockedAngle = 90;
unsigned long candidateSince = 0;
bool candidateActive = false;
void setup()
{
  Serial.begin(115200);
  myservo.attach(servoPin, SERVO_MIN_US, SERVO_MAX_US);
  myservo.write(90);
  delay(50);
  sL[0] = analogRead(L1_pin);
  sL[1] = analogRead(L2_pin);
  sL[2] = analogRead(L3_pin);
  sAngleDeg = 90.0f;
  lastSample = millis();
  lastPrint = millis();
  lockedAngle = 90;
  candidateAngle = 90;
  candidateSince = millis();
  candidateActive = false;
}
void loop()
{
  unsigned long now = millis();
  if (now - lastSample >= SAMPLE_INTERVAL_MS)
  {
    lastSample += SAMPLE_INTERVAL_MS;
    float r0 = analogRead(L1_pin);
    float r1 = analogRead(L2_pin);
    float r2 = analogRead(L3_pin);
    sL[0] = ALPHA_SENSOR * r0 + (1.0f - ALPHA_SENSOR) * sL[0];
    sL[1] = ALPHA_SENSOR * r1 + (1.0f - ALPHA_SENSOR) * sL[1];
    sL[2] = ALPHA_SENSOR * r2 + (1.0f - ALPHA_SENSOR) * sL[2];
    float totalRaw = sL[0] + sL[1] + sL[2];
    float leftRightDiff = sL[0] - sL[2];
    float maxI = max(sL[0], max(sL[1], sL[2]));
    bool decisive = false;
    int decisiveAngle = 90;

    if (maxI > INTENSITY_MIN)
    {
      if (fabs(leftRightDiff) >= max(SIDE_DIFF_RATIO * maxI, SIDE_DIFF_ABS))
      {
        decisive = true;
        decisiveAngle = (leftRightDiff > 0) ? 0 : 180;
      }
    }

    if (decisive)
    {
      int newCand = decisiveAngle;
      if (newCand != candidateAngle)
      {
        candidateAngle = newCand;
        candidateSince = now;
        candidateActive = true;
      }
    }
    else
    {
      float w[3];
      for (int i = 0; i < 3; i++)
      {
        float norm = constrain(sL[i] / 1023.0f, 0.0f, 1.0f);
        norm = pow(norm, GAMMA);
        w[i] = norm;
      }

      if (totalRaw < INTENSITY_MIN)
      {
      }
      else
      {
        float sumX = 0.0f;
        float sumY = 0.0f;
        for (int i = 0; i < 3; i++)
        {
          float theta = sensorAnglesDeg[i] * (PI / 180.0f);
          sumX += w[i] * cos(theta);
          sumY += w[i] * sin(theta);
        }
        float mag = sqrt(sumX * sumX + sumY * sumY);
        float angleRad = 0.0f;
        if (mag < 1e-6f)
          angleRad = 0.0f;
        else
          angleRad = atan2(sumY, sumX);

        float bearingDeg = angleRad * (180.0f / PI);
        float maxSpan = max(fabs(sensorAnglesDeg[0]), fabs(sensorAnglesDeg[2]));
        float clamped = constrain(bearingDeg, -maxSpan, maxSpan);
        float desiredServo = mapFloat(clamped, -maxSpan, maxSpan, 0.0f, 180.0f);

        sAngleDeg = ALPHA_ANGLE * desiredServo + (1.0f - ALPHA_ANGLE) * sAngleDeg;

        int newCand = constrain((int)round(sAngleDeg), 0, 180);
        if (newCand != candidateAngle)
        {
          candidateAngle = newCand;
          candidateSince = now;
          candidateActive = true;
        }
      }
    }

    if (candidateActive && (now - candidateSince >= STABLE_TIME_MS))
    {
      int diff = abs(candidateAngle - lockedAngle);
      float secondMax = 0.0f;
      if (maxI == sL[0])
        secondMax = max(sL[1], sL[2]);
      else if (maxI == sL[1])
        secondMax = max(sL[0], sL[2]);
      else
        secondMax = max(sL[0], sL[1]);

      bool clearWinner = (maxI - secondMax) > (0.08f * maxI + 8.0f);

      if (diff >= MIN_ANGLE_CHANGE_DEG && (clearWinner || maxI > INTENSITY_MIN * 2))
      {
        lockedAngle = candidateAngle;
        candidateActive = false;
      }
      else
      {
        if (candidateAngle == lockedAngle)
          candidateActive = false;
      }
    }
    int cur = myservo.read();
    if (cur < lockedAngle)
    {
      int next = min(cur + SERVO_STEP, lockedAngle);
      myservo.write(next);
    }
    else if (cur > lockedAngle)
    {
      int next = max(cur - SERVO_STEP, lockedAngle);
      myservo.write(next);
    }
  }
  if (now - lastPrint >= PRINT_INTERVAL_MS)
  {
    lastPrint += PRINT_INTERVAL_MS;
    Serial.print("L1:");
    Serial.print((int)round(sL[0]));
    Serial.print(" L2:");
    Serial.print((int)round(sL[1]));
    Serial.print(" L3:");
    Serial.print((int)round(sL[2]));
    Serial.print(" cand:");
    Serial.print(candidateAngle);
    Serial.print(" locked:");
    Serial.print(lockedAngle);
    Serial.print(" sAng:");
    Serial.println((int)round(sAngleDeg));
  }
}
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
