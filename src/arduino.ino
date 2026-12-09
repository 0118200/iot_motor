#include <LiquidCrystal.h>
#include <Encoder.h>

#define ENCODER_OPTIMIZE_INTERRUPTS

Encoder encModule(24, 25);
Encoder encMotor(50, 52);
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

#define dirMotor 2
#define pwmMotor 3

// BUTTON LCD SHIELD
#define btnRIGHT  0
#define btnUP     1
#define btnDOWN   2
#define btnLEFT   3
#define btnSELECT 4
#define btnNONE   5

// Konfigurasi Encoder & Sampling
const float PULSES_PER_REV = 800.0;
const unsigned long SAMPLING_MS = 40; // 25 Hz sampling rate

// Variabel Kontrol & PID
double Kp = 0.25, Ki = 0.8, Kd = 0.0;
double Kff = 0.0;
double setpointRPM = 0.0;
double rampedSetpoint = 0.0;       // Target bertahap agar IBT-2 tidak over-current
const double RAMP_RATE = 3000.0;   // Maksimal akselerasi 3000 RPM/detik

double actualRPM = 0.0;
double filteredRPM = 0.0;
int pwmOutput = 0;

double integral = 0.0;
double lastError = 0.0;
bool motorRunning = false;
int encoderSign = 1;

// Variabel Auto-Tuning FOPDT
bool isAutoTuning = false;
int tunePhase = 0;
unsigned long stepStartTime = 0;
unsigned long lastRampTime = 0;
double deadTimeL = 0.04;
double timeConstantTau = 0.22;
double steadyRPM = 0.0;
bool deadTimeRecorded = false;
int stepPWM = 140;

// Timer & Serial Buffer Statis
unsigned long lastSampleTime = 0;
unsigned long lastLcdTime = 0;
long lastMotorPosition = 0;
long lastModule = 0;

char serialBuf[64];
uint8_t serialIdx = 0;

// Debounce Button
int lastButton = btnNONE;
unsigned long lastButtonTime = 0;
const unsigned long debounceDelay = 250;

int read_LCD_buttons() {
  int a1 = analogRead(0);
  int a2 = analogRead(0);
  int a3 = analogRead(0);
  if (abs(a1 - a2) > 30 || abs(a2 - a3) > 30) return btnNONE;

  int adc_key_in = a2;
  if (adc_key_in > 1000) return btnNONE;
  if (adc_key_in < 50)   return btnRIGHT;
  if (adc_key_in < 250)  return btnUP;
  if (adc_key_in < 450)  return btnDOWN;
  if (adc_key_in < 650)  return btnLEFT;
  if (adc_key_in < 950)  return btnSELECT;
  return btnNONE;
}

void setMotorPWM(int pwm) {
  pwm = constrain(pwm, -255, 255);
  pwmOutput = pwm;

  if (pwm > 0) {
    digitalWrite(dirMotor, LOW);
    analogWrite(pwmMotor, pwm);
  } else if (pwm < 0) {
    digitalWrite(dirMotor, HIGH);
    int reversePWM = 255 - abs(pwm);
    analogWrite(pwmMotor, reversePWM);
  } else {
    digitalWrite(dirMotor, LOW);
    analogWrite(pwmMotor, 0);
  }
}

void resetPID() {
  integral = 0.0;
  lastError = 0.0;
  rampedSetpoint = 0.0;
  setMotorPWM(0);
}

void startAutoTune() {
  isAutoTuning = true;
  motorRunning = true;
  tunePhase = 0;
  stepPWM = 140;
  resetPID();
  lastRampTime = millis();
}

void processSerialCommand(char* cmd) {
  char* comma = strchr(cmd, ',');
  if (!comma) return;

  *comma = '\0';
  char* key = cmd;
  double val = atof(comma + 1);

  if (strcmp(key, "KP") == 0) {
    Kp = val;
  } else if (strcmp(key, "KI") == 0) {
    Ki = val;
  } else if (strcmp(key, "KD") == 0) {
    Kd = val;
  } else if (strcmp(key, "KFF") == 0) {
    Kff = val;
  } else if (strcmp(key, "SP") == 0) {
    if ((setpointRPM > 0 && val < 0) || (setpointRPM < 0 && val > 0)) {
      integral = 0.0;
    }
    setpointRPM = constrain(val, -4500.0, 4500.0);
    if (abs(setpointRPM) < 0.1 && !isAutoTuning) {
      integral = 0.0;
      lastError = 0.0;
      rampedSetpoint = 0.0;
    }
  } else if (strcmp(key, "RUN") == 0) {
    if (val > 0.5) {
      motorRunning = true;
    } else {
      motorRunning = false;
      isAutoTuning = false;
      resetPID();
    }
  } else if (strcmp(key, "TUNE") == 0) {
    if (val > 0.5) {
      startAutoTune();
    } else {
      isAutoTuning = false;
      resetPID();
    }
  }
}

void runAutoTuneStep(unsigned long now) {
  if (tunePhase == 0) {
    setMotorPWM(0);
    if (abs(filteredRPM) < 5.0 && (now - lastRampTime >= 400)) {
      tunePhase = 1;
      stepStartTime = now;
      deadTimeRecorded = false;
      steadyRPM = 0.0;
      setMotorPWM(stepPWM);
    }
    return;
  }

  double elapsed = (now - stepStartTime) / 1000.0;
  setMotorPWM(stepPWM);

  if (elapsed > 0.25 && filteredRPM < -10.0) {
    encoderSign = -encoderSign;
    filteredRPM = -filteredRPM;
  }

  if (!deadTimeRecorded && filteredRPM > 5.0) {
    deadTimeL = max(elapsed, 0.02);
    deadTimeRecorded = true;
  }

  if (elapsed >= 1.5 && elapsed <= 2.2) {
    if (steadyRPM == 0.0) steadyRPM = filteredRPM;
    else steadyRPM = 0.75 * steadyRPM + 0.25 * filteredRPM;
  }

  if (elapsed > 2.2) {
    if (steadyRPM < 20.0 && stepPWM < 220) {
      stepPWM = 220;
      tunePhase = 0;
      lastRampTime = now;
      return;
    }

    double processGainK = steadyRPM / (double)stepPWM;
    timeConstantTau = 0.22;
    double tauC = max(0.12, 1.2 * deadTimeL);

    if (processGainK > 0.01) {
      Kff = 0.65 / processGainK;
      Kp = (0.85 * timeConstantTau) / (processGainK * (tauC + deadTimeL));
      double Ti = min(timeConstantTau * 0.9, 3.0 * (tauC + deadTimeL));
      Ki = Kp / Ti;
      Kd = 0.015 * Kp;
    }

    isAutoTuning = false;
    motorRunning = false;
    resetPID();

    Serial.print("TUNED,");
    Serial.print(Kp, 4);
    Serial.print(",");
    Serial.print(Ki, 4);
    Serial.print(",");
    Serial.print(Kd, 4);
    Serial.print(",");
    Serial.print(Kff, 4);
    Serial.print(",");
    Serial.print(processGainK, 4);
    Serial.print(",");
    Serial.println(deadTimeL, 4);
  }
}

void runPIDStep(double dt) {
  if (abs(setpointRPM) < 0.1) {
    rampedSetpoint = 0.0;
    integral = 0.0;
    lastError = 0.0;
    setMotorPWM(0);
    return;
  }

  // Soft-start ramping agar driver IBT-2 tidak trip over-current saat akselerasi
  double maxStep = RAMP_RATE * dt;
  if (rampedSetpoint < setpointRPM) {
    rampedSetpoint = min(rampedSetpoint + maxStep, setpointRPM);
  } else if (rampedSetpoint > setpointRPM) {
    rampedSetpoint = max(rampedSetpoint - maxStep, setpointRPM);
  }

  double error = rampedSetpoint - filteredRPM;
  double FF = Kff * rampedSetpoint;
  double P = Kp * error;

  integral += error * dt;
  double maxIntegral = (Ki > 0.0001) ? (255.0 / Ki) : 0.0;
  integral = constrain(integral, -maxIntegral, maxIntegral);
  double I = Ki * integral;

  double derivative = (error - lastError) / dt;
  double D = Kd * derivative;
  lastError = error;

  double output = FF + P + I + D;

  if (abs(filteredRPM) < 5.0 && abs(error) > 10.0) {
    if (output > 0.0 && output < 32.0) output = 32.0;
    if (output < 0.0 && output > -32.0) output = -32.0;
  }

  setMotorPWM((int)round(output));
}

void setup() {
  Serial.begin(115200);
  lcd.begin(16, 2);

  pinMode(dirMotor, OUTPUT);
  pinMode(pwmMotor, OUTPUT);

  encModule.write(0);
  encMotor.write(0);
  setMotorPWM(0);

  lastMotorPosition = encMotor.read();
  lastSampleTime = millis();
}

void loop() {
  unsigned long now = millis();

  // 1. Baca perintah serial dari Python Dashboard
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialIdx > 0) {
        serialBuf[serialIdx] = '\0';
        processSerialCommand(serialBuf);
        serialIdx = 0;
      }
    } else if (serialIdx < sizeof(serialBuf) - 1) {
      serialBuf[serialIdx++] = c;
    }
  }

  // 2. Tombol LCD UP/DOWN ubah SP
  int currentButton = read_LCD_buttons();
  if (currentButton != btnNONE && currentButton != lastButton && (now - lastButtonTime >= debounceDelay)) {
    lastButtonTime = now;
    if (currentButton == btnUP) setpointRPM += 50.0;
    else if (currentButton == btnDOWN) setpointRPM -= 50.0;
    setpointRPM = constrain(setpointRPM, -4500.0, 4500.0);
  }
  lastButton = currentButton;

  // Rotary encoder panel
  long currentModule = encModule.read() / 4;
  long diffModule = currentModule - lastModule;
  if (diffModule != 0) {
    setpointRPM += diffModule * 25.0;
    setpointRPM = constrain(setpointRPM, -4500.0, 4500.0);
    lastModule = currentModule;
  }

  // 3. Loop Sampling & Kontrol PID (Setiap 40 ms)
  if (now - lastSampleTime >= SAMPLING_MS) {
    double dt = (now - lastSampleTime) / 1000.0;
    long motorPosition = encMotor.read();
    long pulseDiff = motorPosition - lastMotorPosition;

    actualRPM = encoderSign * (pulseDiff * 60.0) / (PULSES_PER_REV * dt);
    filteredRPM = 0.55 * filteredRPM + 0.45 * actualRPM;

    lastMotorPosition = motorPosition;
    lastSampleTime = now;

    if (motorRunning) {
      if (isAutoTuning) {
        runAutoTuneStep(now);
      } else {
        runPIDStep(dt);
      }
    } else {
      resetPID();
    }

    Serial.print("DATA,");
    Serial.print(now);
    Serial.print(",");
    Serial.print(setpointRPM, 2);
    Serial.print(",");
    Serial.print(rampedSetpoint, 2); // <-- Tambahan: kurva ramp aktual
    Serial.print(",");
    Serial.print(filteredRPM, 2);
    Serial.print(",");
    Serial.println(pwmOutput);
  }

  // 4. Update LCD setiap 250 ms
  if (now - lastLcdTime >= 250) {
    lastLcdTime = now;
    lcd.setCursor(0, 0);
    if (isAutoTuning) {
      lcd.print("AUTO-TUNING...  ");
    } else if (!motorRunning) {
      lcd.print("STOP SP:");
      lcd.print(setpointRPM, 0);
      lcd.print("      ");
    } else {
      lcd.print("SP:");
      lcd.print(setpointRPM, 0);
      lcd.print(" P:");
      lcd.print(pwmOutput);
      lcd.print("     ");
    }

    lcd.setCursor(0, 1);
    lcd.print("RPM:");
    lcd.print(filteredRPM, 1);
    lcd.print("        ");
  }
}
