#include <Wire.h>
#include <U8g2lib.h>
#include <HardwareTimer.h>


#define Scroll_btn PC14
#define Select_btn PB14
// --- Config ---
#define PPM_PIN PA1
#define ESC_PIN PA8
#define ESC_PIN2 PA9
#define ESC_PIN3 PA10
#define ESC_PIN4 PB8

#define NUM_CHANNELS 8
#define THROTTLE_CH 2  // CH3

U8G2_SSD1306_128X64_NONAME_F_SW_I2C display(
  U8G2_R0,
  PB10,
  PB3,
  U8X8_PIN_NONE);

const char *menuItems[] = {
  "ESC_Cal",
  "MPU_Cal",
  "PID_Tune",  // 🔥 NEW
  "Reset",
  "Exit"
};
int menuLength = 5;

enum State {
  NORMAL,
  MENU,
  ACTION,
  FLIGHT
};

State Current_state = NORMAL;

int Scroll_index = 0;
int selectedAction = -1;

volatile uint32_t ReceiverValue[NUM_CHANNELS];
volatile uint32_t last_time = 0;
volatile uint8_t current_chan = 0;
uint32_t lastSignalTime = 0;

bool Armed = false;
// ===== IMU VARIABLES =====
float AccX, AccY, AccZ;
float RateRoll, RatePitch, RateYaw;
float AngleRoll, AnglePitch;
float RateCalRoll, RateCalPitch, RateCalYaw;
float LoopTime = 0.004;
float offangleroll, offanglepitch;
// ===== PID =====
float kp = 1.0;
float ki = 0.0;
float kd = 0.0;
float i_roll, i_pitch, i_yaw;
float prev_roll, prev_pitch, prev_yaw;
int pid_index = 0;  // 0=P, 1=I, 2=D
// ===== MOTORS =====
int m1, m2, m3, m4;
unsigned long FlightLoopTimer = 0;

void PID_tune() {

  static bool lastScroll = HIGH;
  static bool lastSelect = HIGH;
  static uint32_t pressStartTime = 0;
  static bool selectHeld = false;

  bool scrollState = digitalRead(Scroll_btn);
  bool selectState = digitalRead(Select_btn);

  // ===== SCROLL → SWITCH P/I/D =====
  if (lastScroll == HIGH && scrollState == LOW) {
    pid_index++;
    if (pid_index > 2) pid_index = 0;
  }

  // ===== SELECT PRESS HANDLING =====
  if (lastSelect == HIGH && selectState == LOW) {
    // Button pressed
    pressStartTime = millis();
    selectHeld = true;
  }

  if (selectHeld && selectState == LOW) {
    // If held for more than 1 second → EXIT
    if (millis() - pressStartTime > 1000) {
      Current_state = MENU;
      selectHeld = false;
      return;  // 🔥 EXIT FUNCTION
    }
  }

  if (lastSelect == LOW && selectState == HIGH) {
    // Button released → SHORT PRESS → INCREASE VALUE
    if (millis() - pressStartTime < 1000) {

      if (pid_index == 0) kp += 0.01;
      if (pid_index == 1) ki += 0.001;
      if (pid_index == 2) kd += 0.001;
    }

    selectHeld = false;
  }

  lastScroll = scrollState;
  lastSelect = selectState;

  // ===== DISPLAY =====
  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);

    // 🔲 Frame
    display.drawFrame(2, 0, 128, 64);

    // 🧠 Title
    display.drawStr(25, 10, "PID TUNING");

    // ➖ Line
    display.drawLine(0, 12, 128, 12);

    // Values
    display.setCursor(10, 25);
    display.print("P: ");
    display.print(kp, 3);

    display.setCursor(10, 40);
    display.print("I: ");
    display.print(ki, 4);

    display.setCursor(10, 55);
    display.print("D: ");
    display.print(kd, 4);

    // 👉 Pointer arrow (selection indicator)
    display.drawStr(90, 25 + pid_index * 15, "<");
    // Footer
    display.drawStr(5, 63, "Hold Select = Exit");

  } while (display.nextPage());
}
void mpu_read() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(0x68, 14);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();

  AccX = ax / 4096.0;
  AccY = ay / 4096.0;
  AccZ = az / 4096.0;

  RateRoll = gx / 65.5;
  RatePitch = gy / 65.5;
  RateYaw = gz / 65.5;
}
void updateIMU() {
  mpu_read();

  RateRoll -= RateCalRoll;
  RatePitch -= RateCalPitch;
  RateYaw -= RateCalYaw;

  float accRoll = atan2(AccY, AccZ) * 57.3;
  float accPitch = atan2(-AccX, sqrt(AccY * AccY + AccZ * AccZ)) * 57.3;

  AngleRoll = 0.85 * (AngleRoll + RateRoll * LoopTime) + 0.15 * accRoll;
  AnglePitch = 0.85 * (AnglePitch + RatePitch * LoopTime) + 0.15 * accPitch;
  AngleRoll -= offangleroll;
  AnglePitch -= offanglepitch;
}
float pid(float set, float rate, float &i, float &prev) {

  float err = set - rate;

  // Integral with limit (prevents windup)
  i += err * LoopTime;
  i = constrain(i, -150, 150);

  float d = (rate - prev) / LoopTime;  // D on measurement only
  prev = rate;

  float output = kp * err + ki * i - kd * d;

  // 🔥 LIMIT PID OUTPUT (VERY IMPORTANT)
  return constrain(output, -400, 400);
}
void Load_flight() {

  while (micros() - FlightLoopTimer < 4000)
    ;
  FlightLoopTimer = micros();

  check_arm_disarm();

  if (millis() - lastSignalTime > 1000) Armed = false;

  updateIMU();

  uint32_t rx[NUM_CHANNELS];
  // Atomic snapshot of receiver values
  for (int i = 0; i < NUM_CHANNELS; i++) {
    rx[i] = ReceiverValue[i];
  }

  int throttle = rx[2];

  float roll_cmd = (rx[0] - 1500) * 0.15;
  float pitch_cmd = (rx[1] - 1500) * 0.15;
  float yaw_cmd = (rx[3] - 1500) * 0.15;
  int baseThrottle = constrain(throttle, 1000, 1800);




  float rPID = pid(roll_cmd, AngleRoll, i_roll, prev_roll);
  float pPID = pid(pitch_cmd, AnglePitch, i_pitch, prev_pitch);
  float yPID = pid(yaw_cmd, RateYaw, i_yaw, prev_yaw);

  // Kill PID at low throttle
  if (baseThrottle < 1100 || !Armed) {
    m1 = m2 = m3 = m4 = 1000;
    i_roll = i_pitch = i_yaw = 0;
    prev_roll = prev_pitch = prev_yaw = 0;  // reset whatever you name these
  } else {

    m1 = baseThrottle + rPID + pPID - yPID;  // Front Right(CW)
    m2 = baseThrottle - rPID + pPID + yPID;  // Front Left(CCW)
    m3 = baseThrottle + rPID - pPID + yPID;  // Rear Right(CCW)
    m4 = baseThrottle - rPID - pPID - yPID;  // Rear Left(CW)
  }

  // Constrain
  m1 = constrain(m1, 1000, 2000);
  m2 = constrain(m2, 1000, 2000);
  m3 = constrain(m3, 1000, 2000);
  m4 = constrain(m4, 1000, 2000);

  pwm_start((PinName)ESC_PIN, 50, m1, MICROSEC_COMPARE_FORMAT);
  pwm_start((PinName)ESC_PIN2, 50, m2, MICROSEC_COMPARE_FORMAT);
  pwm_start((PinName)ESC_PIN3, 50, m3, MICROSEC_COMPARE_FORMAT);
  pwm_start((PinName)ESC_PIN4, 50, m4, MICROSEC_COMPARE_FORMAT);

  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);
    display.drawFrame(2, 0, 128, 64);

    // Title
    display.drawStr(35, 10, "FLIGHT MODE");

    // Horizon line (simple artificial horizon)
    int horizon = 32 + AngleRoll;
    display.drawLine(20, horizon, 108, horizon);

    // Angles
    display.setCursor(0, 20);
    display.print("R:");
    display.print(AngleRoll, 1);

    display.setCursor(70, 20);
    display.print("P:");
    display.print(AnglePitch, 1);

    // Motors
    display.setCursor(0, 45);
    display.print("M1:");
    display.print(m1);

    display.setCursor(64, 45);
    display.print("M2:");
    display.print(m2);

    display.setCursor(0, 60);
    display.print("M3:");
    display.print(m3);

    display.setCursor(64, 60);
    display.print("M4:");
    display.print(m4);

  } while (display.nextPage());
}
// ===== PPM INTERRUPT =====
void ppm_interrupt() {
  uint32_t now = micros();
  uint32_t diff = now - last_time;
  last_time = now;

  if (diff > 3000) {
    current_chan = 0;
  } else {
    if (current_chan < NUM_CHANNELS) {
      ReceiverValue[current_chan] = diff;
      current_chan++;
      lastSignalTime = millis();
    }
  }
}

// ===== FUNCTION 1: RECEIVER READ (CALL IN SETUP ONCE) =====

void receiverRead() {
  static bool initDone = false;

  if (!initDone) {
    pinMode(PPM_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppm_interrupt, RISING);

    // Start ESC at minimum
    pwm_start((PinName)ESC_PIN, 50, 1000, MICROSEC_COMPARE_FORMAT);
    pwm_start((PinName)ESC_PIN2, 50, 1000, MICROSEC_COMPARE_FORMAT);
    pwm_start((PinName)ESC_PIN3, 50, 1000, MICROSEC_COMPARE_FORMAT);
    pwm_start((PinName)ESC_PIN4, 50, 1000, MICROSEC_COMPARE_FORMAT);

    initDone = true;
  }
}

// 🔧 Scroll button (fixed + edge detection)
void Check_scroll_press() {
  static bool lastState = HIGH;
  bool currentState = digitalRead(Scroll_btn);

  if (Current_state == MENU) {
    if (lastState == HIGH && currentState == LOW) {
      Scroll_index++;

      if (Scroll_index >= menuLength) {
        Scroll_index = 0;
      }
    }
  }

  lastState = currentState;
}


// 🔧 Select button (handles enter + emergency exit)
void Check_select_press() {
  static bool lastState = HIGH;
  bool currentState = digitalRead(Select_btn);

  if (lastState == HIGH && currentState == LOW) {

    if (Current_state == NORMAL) {
      Current_state = MENU;
    } else if (Current_state == MENU) {
      selectedAction = Scroll_index;
      Current_state = ACTION;
    } else if (Current_state == ACTION) {
      // 🚨 Emergency Exit
      Current_state = MENU;
    }
  }

  lastState = currentState;
}


// NORMAL SCREEN
void Load_normal() {
  check_arm_disarm();
  Check_scroll_press();
  Check_select_press();

  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);
    display.drawFrame(2, 0, 128, 64);

    display.setFont(u8g2_font_6x12_tr);
    display.drawStr(32, 10, "FALCON FC");

    display.drawLine(2, 12, 128, 12);

    display.setCursor(9, 30);
    display.print("STATUS: ");
    display.print(Armed ? "ARMED" : "SAFE");

    display.setCursor(7, 50);
    display.print("SIGNAL: ");
    display.print((millis() - lastSignalTime < 1000) ? "OK" : "LOST");
  } while (display.nextPage());
}


// MENU SCREEN
void Load_menu() {
  Check_scroll_press();
  Check_select_press();
  drawMenu(Scroll_index);
}

//ESC calibration function
void ESC_cal() {
  static uint8_t stage = 0;
  uint32_t throttle = ReceiverValue[THROTTLE_CH];

  // Constrain safety
  throttle = constrain(throttle, 900, 2100);

  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);

    switch (stage) {

      // ===== WAIT FOR MAX THROTTLE =====
      case 0:
        display.drawStr(7, 20, "CALIBRATION MODE");
        display.drawStr(7, 40, "Set Throttle MAX");

        // Wait until user gives MAX (>1800)
        if (throttle > 1800) {
          stage = 1;
          delay(1000);  // small stability delay
        }

        break;

      // ===== SEND MAX SIGNAL =====
      case 1:
        display.drawStr(7, 20, "Connect Battery");
        display.drawStr(7, 40, "Sending MAX Signal");

        // Send MAX signal
        pwm_start((PinName)ESC_PIN, 50, 2000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN2, 50, 2000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN3, 50, 2000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN4, 50, 2000, MICROSEC_COMPARE_FORMAT);

        display.drawStr(7, 60, "Wait for Beep");

        // Wait until user brings throttle LOW
        if (throttle < 1200) {
          stage = 2;
          delay(1000);
        }

        break;

      // ===== SEND MIN SIGNAL =====
      case 2:
        display.drawStr(7, 20, "Throttle MIN Detected");
        display.drawStr(7, 40, "Sending MIN Signal");

        pwm_start((PinName)ESC_PIN, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN2, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN3, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN4, 50, 1000, MICROSEC_COMPARE_FORMAT);

        delay(3000);  // wait for ESC confirmation beeps
        stage = 3;
        break;

      // ===== DONE =====
      case 3:
        display.drawStr(12, 30, "Calibration Done");
        display.drawStr(12, 50, "Ready to Fly");

        // Keep safe minimum
        pwm_start((PinName)ESC_PIN, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN2, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN3, 50, 1000, MICROSEC_COMPARE_FORMAT);
        pwm_start((PinName)ESC_PIN4, 50, 1000, MICROSEC_COMPARE_FORMAT);
        break;
    }

  } while (display.nextPage());
}

// MENU DRAW FUNCTION
void drawMenu(int selectedIndex) {
  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);

    // 🔲 Border
    display.drawFrame(2, 0, 128, 64);

    // 🧭 Title
    display.drawStr(47, 10, "MENU");

    // ➖ Divider
    display.drawLine(0, 12, 128, 12);

    for (int i = 0; i < menuLength; i++) {
      int y = 25 + (i * 10);

      if (i == selectedIndex) {
        display.drawBox(5, y - 8, 118, 10);
        display.setDrawColor(0);
        display.drawStr(12, y, menuItems[i]);
        display.setDrawColor(1);
      } else {
        display.drawStr(12, y, menuItems[i]);
      }
    }

  } while (display.nextPage());
}

void check_arm_disarm() {

  static bool armCommandGiven = false;
  static uint32_t commandStartTime = 0;

  float throttle = ReceiverValue[2];
  float yaw = ReceiverValue[3];

  // ===== ARM CONDITION =====
  if (!Armed && throttle < 1050 && yaw > 1900) {

    if (!armCommandGiven) {
      armCommandGiven = true;
      AngleRoll = 0;
      AnglePitch = 0;
      commandStartTime = millis();
    }

    // Hold stick for 1 sec
    if (millis() - commandStartTime > 2000) {
      Armed = true;
      Current_state = FLIGHT;
      // 🔥 CRITICAL: Reset derivative state
      prev_roll = RateRoll;
      prev_pitch = RatePitch;
      prev_yaw = RateYaw;


      display.firstPage();
      do {
        display.setFont(u8g2_font_6x12_tr);
        display.drawStr(22, 30, "ARMED");
      } while (display.nextPage());

      Serial.println("ARMED");
      delay(1000);
      armCommandGiven = false;
    }
  }

  // ===== DISARM CONDITION =====
  else if (Armed && throttle < 1050 && yaw < 1100) {

    if (!armCommandGiven) {
      armCommandGiven = true;
      commandStartTime = millis();
    }

    // Hold stick for 1 sec
    if (millis() - commandStartTime > 1000) {
      Armed = false;
      Current_state = NORMAL;

      display.firstPage();
      do {
        display.setFont(u8g2_font_6x12_tr);
        display.drawStr(12, 30, "DISARMED");
      } while (display.nextPage());

      Serial.println("DISARMED");
      delay(1000);
      armCommandGiven = false;
    }
  }

  // ===== RESET WHEN STICK RELEASED =====
  else {
    armCommandGiven = false;
  }
}

// 🔥 ACTION HANDLER (with emergency exit support)
void handleAction() {

  while (Current_state == ACTION) {

    Check_select_press();  // exit support

    switch (selectedAction) {

      case 0:
        ESC_cal();
        break;

      case 1:
        cal_mpu();
        Current_state = MENU;   // 🔥 auto return
        break;

      case 2:
        PID_tune();
        break;

      case 3:
        display.firstPage();
        do {
          display.setFont(u8g2_font_6x12_tr);
          display.drawStr(12, 30, "Resetting...");
        } while (display.nextPage());
        delay(1000);
        NVIC_SystemReset();   // 🔥 real reset
        break;

      case 4:
        Current_state = NORMAL;
        break;
    }
  }
}
void cal_mpu() {

  // Startup screen
  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);
    display.drawStr(22, 30, "Mpu calibrating");
  } while (display.nextPage());

  for (int i = 0; i < 2000; i++) {
    mpu_read();
    RateCalRoll += RateRoll;
    RateCalPitch += RatePitch;
    RateCalYaw += RateYaw;
    delay(2);
  }

  RateCalRoll /= 2000;
  RateCalPitch /= 2000;
  RateCalYaw /= 2000;
  float accRoll = atan2(AccY, AccZ) * 57.3;
  float accPitch = atan2(-AccX, sqrt(AccY * AccY + AccZ * AccZ)) * 57.3;
  AngleRoll = 0.90 * (AngleRoll + RateRoll * LoopTime) + 0.10 * accRoll;
  AnglePitch = 0.90 * (AnglePitch + RatePitch * LoopTime) + 0.10 * accPitch;
  offangleroll = AngleRoll;
  offanglepitch = AnglePitch;
}
void setup() {
  pinMode(Scroll_btn, INPUT_PULLUP);
  pinMode(Select_btn, INPUT_PULLUP);

  Serial.begin(115200);
  display.begin();
  // try 2, 4, or 6
  Wire.setSCL(PB6);
  Wire.setSDA(PB7);
  Wire.begin();

  //set the transfer rate
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();

  //set the gyro callibration here we start the register first and then write value to it that is 08 hex it means we select the +-500deg/sec
  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  //here we set the accelerometer we set the 1c register and then store 10 hex value so it means +-8g
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  receiverRead();
  cal_mpu();

  // Startup screen
  display.firstPage();
  do {
    display.setFont(u8g2_font_6x12_tr);
    display.drawStr(12, 20, "FALCONX FC");
    display.drawStr(12, 40, "v1.0 ");
  } while (display.nextPage());

  delay(2000);
}


void loop() {

  switch (Current_state) {

    case NORMAL:
      Load_normal();
      break;

    case MENU:
      Load_menu();
      break;

    case ACTION:
      handleAction();
      break;

    case FLIGHT:
      Load_flight();  // 🔥 THIS LINE ONLY CHANGE
      break;
  }
}