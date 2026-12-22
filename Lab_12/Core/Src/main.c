/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "debug_uart.h"
#include <stdio.h>
#include <stdlib.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { STOPPED, FOLLOW, REVERSE, MANUAL } RobotState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DEFAULT_BASE_SPEED  85
#define MIN_BASE_SPEED      30
#define MAX_BASE_SPEED      90

#define MIN_FOLLOW_PWM       20
#define MAX_PWM              90
#define MAX_CORRECTION       25.0f
#define MAX_INTEGRAL_PWM      5.0f

// Gains are scaled to the nominal 10 ms steering interval for UART tuning.
#define KP_DEFAULT            6.5f
#define KI_DEFAULT            0.05f
#define KD_DEFAULT          100.0f
#define DERIV_ALPHA           0.25f
#define CURVE_SLOWDOWN        4.0f
#define MAX_DUTY_STEP         4
#define ADAPT_MIN_SCALE       0.60f
#define ADAPT_WINDOW_MS     1000U

// Recovery thresholds are in 10 ms control ticks.
#define LINE_SEARCH_TIMEOUT_TICKS 300U
#define GRID_BASE_SPEED       60
#define STRAIGHT_SPEED        90
#define STRAIGHT_CONFIRM_MS  200U

#define ENCODER_SAMPLE_MS   100U
#define ENCODER_TIMEOUT_MS  300U
#define ENCODER_TRIM_LIMIT    8.0f
#define ENCODER_BALANCE_KP   24.0f
#define ENCODER_BALANCE_KI   12.0f
// Pulses per wheel revolution, including gearing if the disc is on a motor shaft.
// Equal values suffice for balance when both wheels have identical encoders.
#define LEFT_PULSES_PER_REV    1.0f
#define RIGHT_PULSES_PER_REV   1.0f
// For one-sensor operation, enter its measured pulses/s at 70% duty in MANUAL.
// Zero leaves that channel measurement-only when the other encoder is absent.
#define LEFT_PPS_AT_70_PWM     0.0f
#define RIGHT_PPS_AT_70_PWM    0.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

volatile uint8_t uartRxByte    = 0;
volatile uint8_t startCommand  = 0;
volatile uint8_t stopCommand   = 0;
volatile uint8_t reverseCommand = 0;
volatile int     baseSpeed     = DEFAULT_BASE_SPEED;
volatile uint8_t speedChanged  = 0;
volatile uint8_t manualMode = 0;
volatile uint8_t modeChanged = 0;
volatile uint8_t modeReportPending = 0;
volatile uint8_t manualSpeedReportPending = 0;
volatile int manualLeftSpeed = 0;
volatile int manualRightSpeed = 0;
volatile char motorCommandTarget = 0;
volatile uint8_t motorCommandDigits = 0;
volatile uint8_t motorCommandValue = 0;

// ── Live-tunable PID gains ───────────────────────────────────────────────────
volatile float Kp = KP_DEFAULT;
volatile float Ki = KI_DEFAULT;
volatile float Kd = KD_DEFAULT;
volatile uint8_t pidChanged = 0;  // set in ISR; message is formatted in main loop

RobotState robotState = STOPPED;

uint32_t lastControlTick = 0;
uint32_t lastTelemetryTick = 0;

#define CONTROL_INTERVAL_MS 10U
#define TELEMETRY_INTERVAL_MS 100U

int correction = 0;

int leftDuty = 0;
int rightDuty = 0;
uint8_t sensor[8];
uint8_t lineValid = 0;
volatile uint16_t invalidCount = 0;
float linePosition    = 0.0f;
float lineError       = 0.0f;
float prevError       = 0.0f;
volatile int8_t turnDir = 0; // +1 = RIGHT branch, -1 = LEFT branch
volatile float integralError = 0.0f;   // I-accumulator (reset from ISR on Ki change)
float filteredDeriv   = 0.0f;   // low-passed derivative state
static uint8_t linePidReady;
static float adaptiveScale = 1.0f;
static float effectiveKp = KP_DEFAULT;
static int8_t lastErrorSign;
static uint8_t errorCrossings;
static uint32_t adaptWindowTick;
static uint32_t straightSince;
static uint8_t straightTiming;
static uint8_t pidReportOnStart = 1;
static uint32_t encoderSampleTick;
typedef struct {
  volatile uint32_t pulses;
  uint32_t previousPulses;
  uint32_t lastSampleWithPulses;
  float pps;
  uint8_t fresh;
} WheelEncoder;
static WheelEncoder leftEncoder;
static WheelEncoder rightEncoder;
static float encoderIntegral;
static float encoderTrim;
static uint8_t encoderFeedbackMode;

/* Grid coordinates are zero-based; every route starts on the approach to C1. */
typedef enum { NAV_OFF, NAV_TRACK, NAV_CENTER, NAV_TURN } NavPhase;
static NavPhase navPhase;
static volatile uint8_t navFrame, navColumn, navRequest;
static volatile uint8_t navTargetX, navTargetY;
static volatile uint8_t navStartX, navStartY, navStartHeading;
static uint8_t navX, navY, navHeading, navFirst, navNextHeading, navTurnClear;
static uint32_t navLeftMark, navRightMark, navPhaseTick;
static const char *navReport;

int slewLeft  = 0;              // slew-limited duty actually applied in FOLLOW
int slewRight = 0;
uint32_t reverseHoldUntil = 0;  // non-blocking coast window before reversing
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void PID_Controller(float elapsedTicks, uint8_t encoderSampled, float encoderDt);
void Read_Sensors(void);
void Calculate_Line_Position(void);
void Set_Motor_PWM(uint8_t left, uint8_t right);
void Set_Motor_Directions(int8_t leftDir, int8_t rightDir);
void Set_Motor_Direction_Forward(void);
void Set_Motor_Direction_Reverse(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    uint8_t commandHandled = 0;

    if (uartRxByte == '@') { navFrame = 1; commandHandled = 1; }
    else if (navFrame == 1 && uartRxByte >= 'A' && uartRxByte <= 'D') {
      navStartX = uartRxByte - 'A'; navFrame = 2; commandHandled = 1;
    } else if (navFrame == 2 && uartRxByte >= '1' && uartRxByte <= '8') {
      navStartY = uartRxByte - '1'; navFrame = 3; commandHandled = 1;
    } else if (navFrame == 3 && uartRxByte >= 'A' && uartRxByte <= 'D') {
      navColumn = uartRxByte - 'A'; navFrame = 4; commandHandled = 1;
    } else if (navFrame == 4 && uartRxByte >= '1' && uartRxByte <= '8') {
      navTargetX = navColumn; navTargetY = uartRxByte - '1'; navFrame = 5; commandHandled = 1;
    } else if (navFrame == 5 && uartRxByte >= '0' && uartRxByte <= '3') {
      navStartHeading = uartRxByte - '0'; navRequest = 1; navFrame = 0; commandHandled = 1;
    } else if (navFrame) { navFrame = 0; }

    if (!commandHandled && motorCommandTarget != 0) {
      if (uartRxByte >= '0' && uartRxByte <= '9') {
        motorCommandValue = (uint8_t)(motorCommandValue * 10U + (uartRxByte - '0'));
        motorCommandDigits++;
        if (motorCommandDigits == 3U) {
          if (motorCommandValue <= 100U) {
            if (motorCommandTarget == 'L') {
              manualLeftSpeed = motorCommandValue;
            } else {
              manualRightSpeed = motorCommandValue;
            }
            manualSpeedReportPending = 1;
          }
          motorCommandTarget = 0;
          motorCommandDigits = 0;
          motorCommandValue = 0;
        }
      } else {
        motorCommandTarget = 0;
        motorCommandDigits = 0;
        motorCommandValue = 0;
      }
      commandHandled = 1;
    }

    if (!commandHandled && (uartRxByte == 'L' || uartRxByte == 'T')) {
      motorCommandTarget = uartRxByte;
      motorCommandDigits = 0;
      motorCommandValue = 0;
      commandHandled = 1;
    }

    if (!commandHandled && (uartRxByte == 'm' || uartRxByte == 'f')) {
      manualMode = (uartRxByte == 'm');
      modeChanged = 1;
      modeReportPending = 1;
      commandHandled = 1;
    } else if (!commandHandled && uartRxByte == '?') {
      speedChanged = 1;
      modeReportPending = 1;
      manualSpeedReportPending = 1;
      commandHandled = 1;
    }

    if (!commandHandled && (uartRxByte == 'S' || uartRxByte == 's')) {
      startCommand = 1;
    } else if (!commandHandled && (uartRxByte == 'X' || uartRxByte == 'x')) {
      stopCommand = 1;
    } else if (!commandHandled && (uartRxByte == 'R' || uartRxByte == 'r' || uartRxByte == 'B' || uartRxByte == 'b')) {
      reverseCommand = 1;
    } else if (!commandHandled && (uartRxByte == '+' || uartRxByte == '=' || uartRxByte == 'u' || uartRxByte == 'U')) {
      if (baseSpeed + 5 <= MAX_BASE_SPEED) {
        baseSpeed += 5;
      } else {
        baseSpeed = MAX_BASE_SPEED;
      }
      speedChanged = 1;
    } else if (!commandHandled && (uartRxByte == '-' || uartRxByte == '_' || uartRxByte == 'd' || uartRxByte == 'D')) {
      if (baseSpeed - 5 >= MIN_BASE_SPEED) {
        baseSpeed -= 5;
      } else {
        baseSpeed = MIN_BASE_SPEED;
      }
      speedChanged = 1;
    } else if (!commandHandled && uartRxByte >= '1' && uartRxByte <= '9') {
      // Direct speed presets: 1=30%, 2=35%, 3=40%, 4=45%, 5=50%, 6=55%, 7=60%, 8=70%, 9=80%
      static const int presets[] = {30, 35, 40, 45, 50, 55, 60, 70, 80};
      baseSpeed = presets[uartRxByte - '1'];
      speedChanged = 1;

    // ── Live PID gain tuning ────────────────────────────────────────────────
    // No printf in the ISR: just set pidChanged; telemetry_task() reports
    // all three gains, so the web cockpit's PID panel updates on every change.
    // P gain: q=Kp+0.5  Q=Kp+1.0  a=Kp-0.5  A=Kp-1.0
    } else if (!commandHandled && uartRxByte == 'q') {
      Kp += 0.5f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'Q') {
      Kp += 1.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'a') {
      if (Kp > 0.5f) { Kp -= 0.5f; }
      pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'A') {
      if (Kp > 1.0f) { Kp -= 1.0f; }
      pidChanged = 1;
    // I gain: e=Ki+0.05  E=Ki+0.2  c=Ki-0.05  C=Ki reset
    } else if (!commandHandled && uartRxByte == 'e') {
      Ki += 0.05f; integralError = 0.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'E') {
      Ki += 0.2f; integralError = 0.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'c') {
      if (Ki > 0.05f) { Ki -= 0.05f; } else { Ki = 0.0f; }
      integralError = 0.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'C') {
      Ki = 0.0f; integralError = 0.0f; pidChanged = 1;
    // D gain: w=Kd+1.0  W=Kd+2.0  z=Kd-1.0  Z=Kd-2.0
    } else if (!commandHandled && uartRxByte == 'w') {
      Kd += 1.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'W') {
      Kd += 2.0f; pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'z') {
      if (Kd > 1.0f) { Kd -= 1.0f; }
      pidChanged = 1;
    } else if (!commandHandled && uartRxByte == 'Z') {
      if (Kd > 2.0f) { Kd -= 2.0f; } else { Kd = 0.0f; }
      pidChanged = 1;
    // Print all current gains: 'g'
    } else if (!commandHandled && (uartRxByte == 'g' || uartRxByte == 'G')) {
      pidChanged = 1;
    }

    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uartRxByte, 1);
  }
}

// Re-arm reception after a UART error (overrun / framing / noise on the BLE
// link). Without this, HAL aborts the IT receive and the robot silently
// ignores every command until the next power cycle.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                 UART_CLEAR_NEF | UART_CLEAR_PEF);
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uartRxByte, 1);
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  if (pin == GPIO_PIN_9) {
    leftEncoder.pulses++;
  } else if (pin == GPIO_PIN_8) {
    rightEncoder.pulses++;
  }
}

static void Sample_Encoder(WheelEncoder *encoder, uint32_t now, float dt) {
  uint32_t pulses = encoder->pulses;
  uint32_t delta = pulses - encoder->previousPulses;
  encoder->previousPulses = pulses;
  float pps = delta / dt;
  if (delta != 0U) {
    encoder->lastSampleWithPulses = now;
    encoder->pps = encoder->fresh ? 0.5f * (encoder->pps + pps) : pps;
    encoder->fresh = 1;
  } else if (now - encoder->lastSampleWithPulses >= ENCODER_TIMEOUT_MS) {
    encoder->fresh = 0;
    encoder->pps = 0.0f;
  } else {
    encoder->pps *= 0.5f;
  }
}

static void Nav_Stop(const char *reason) {
  navPhase = NAV_OFF;
  robotState = STOPPED;
  startCommand = 0;
  Set_Motor_PWM(0, 0);
  leftDuty = rightDuty = 0;
  navReport = reason;
}

/* Returns true while navigation owns the motors. */
static uint8_t Nav_Task(uint32_t now) {
  if (navPhase == NAV_OFF) return 0;
  if (now - navPhaseTick > (navPhase == NAV_TRACK ? 15000U : 3000U)) {
    Nav_Stop("TIMEOUT"); return 1;
  }
  if (navPhase == NAV_TRACK) {
    unsigned count = 0;
    for (unsigned i = 0; i < 8; i++) count += sensor[i] != 0;
    uint32_t left = leftEncoder.pulses - navLeftMark;
    uint32_t right = rightEncoder.pulses - navRightMark;
    if (count >= 5 && (navFirst || (left >= 25U && right >= 24U))) {
      if (!navFirst) {
        if (navHeading == 0) navY++;
        else if (navHeading == 1) navX++;
        else if (navHeading == 2) navY--;
        else navX--;
      }
      navFirst = 0;
      navLeftMark = leftEncoder.pulses; navRightMark = rightEncoder.pulses;
      navPhaseTick = now; navPhase = NAV_CENTER;
      linePidReady = 0;
      navReport = "INTERSECTION";
    } else {
      if (!lineValid) {
        if (++invalidCount >= LINE_SEARCH_TIMEOUT_TICKS) { Nav_Stop("LINE_LOST"); return 1; }
        PID_Controller(1.0f, 0, 0.0f);
        return 1;
      }
      invalidCount = 0;
      PID_Controller(1.0f, 0, 0.0f);
      return 1;
    }
  }
  if (navPhase == NAV_CENTER) {
    if (leftEncoder.pulses - navLeftMark >= 3U && rightEncoder.pulses - navRightMark >= 3U) {
      Set_Motor_PWM(0, 0); leftDuty = rightDuty = 0;
      if (navX == navTargetX && navY == navTargetY) { Nav_Stop("ARRIVED"); return 1; }
      navNextHeading = navY < navTargetY ? 0 : navY > navTargetY ? 2 : navX < navTargetX ? 1 : 3;
      if ((navNextHeading + 4 - navHeading) % 4 == 2) { Nav_Stop("REORIENT"); return 1; }
      navLeftMark = leftEncoder.pulses; navRightMark = rightEncoder.pulses;
      navPhaseTick = now;
      if (navNextHeading == navHeading) { navPhase = NAV_TRACK; linePidReady = 0; navReport = "TRACK"; }
      else { navPhase = NAV_TURN; navTurnClear = 0; navReport = "TURN"; }
      return 1;
    }
    Set_Motor_Directions(1, 1); Set_Motor_PWM((uint8_t)baseSpeed, (uint8_t)baseSpeed);
    leftDuty = rightDuty = baseSpeed;
    return 1;
  }
  if (navPhase == NAV_TURN) {
    if (!sensor[3] && !sensor[4]) navTurnClear = 1;
    if (navTurnClear && (sensor[3] || sensor[4])) {
      Set_Motor_PWM(0, 0); leftDuty = rightDuty = 0;
      navHeading = navNextHeading;
      navLeftMark = leftEncoder.pulses; navRightMark = rightEncoder.pulses;
      navPhaseTick = now; navPhase = NAV_TRACK; linePidReady = 0;
      navReport = "TRACK"; return 1;
    }
    int8_t rightTurn = ((navNextHeading + 4 - navHeading) % 4) == 1;
    Set_Motor_Directions(rightTurn ? 1 : -1, rightTurn ? -1 : 1);
    Set_Motor_PWM((uint8_t)baseSpeed, (uint8_t)baseSpeed);
    leftDuty = rightTurn ? baseSpeed : -baseSpeed; rightDuty = -leftDuty;
    return 1;
  }
  return 1;
}

void line_follow_task(uint32_t now) {
  if ((now - lastControlTick) >= CONTROL_INTERVAL_MS) {
    float elapsedTicks = (float)(now - lastControlTick) / CONTROL_INTERVAL_MS;
    lastControlTick = now;

    uint32_t sampleMs = now - encoderSampleTick;
    uint8_t encoderSampled = sampleMs >= ENCODER_SAMPLE_MS;
    float encoderDt = sampleMs * 0.001f;
    if (encoderSampled) {
      encoderSampleTick = now;
      Sample_Encoder(&leftEncoder, now, encoderDt);
      Sample_Encoder(&rightEncoder, now, encoderDt);
    }

    Read_Sensors();
    Calculate_Line_Position();

    if (navRequest) {
      navRequest = 0;
      if (robotState == STOPPED && !manualMode && lineValid && navPhase == NAV_OFF) {
        navX = navStartX; navY = navStartY; navHeading = navStartHeading; navFirst = 1;
        navLeftMark = leftEncoder.pulses; navRightMark = rightEncoder.pulses;
        navPhaseTick = now; navPhase = NAV_TRACK; navReport = "APPROACH";
        baseSpeed = GRID_BASE_SPEED; speedChanged = 1; robotState = FOLLOW; linePidReady = 0; invalidCount = 0;
      } else if (robotState != STOPPED || navPhase != NAV_OFF) navReport = "STOP_FIRST";
      else if (manualMode) navReport = "AUTO_REQUIRED";
      else navReport = "NO_LINE";
    }

    // STOP command has priority — always wins
    if (modeChanged) {
      navPhase = NAV_OFF;
      modeChanged = 0;
      startCommand = 0;
      reverseCommand = 0;
      Set_Motor_PWM(0, 0);
      Set_Motor_Directions(1, 1);
      leftDuty = 0;
      rightDuty = 0;
      robotState = STOPPED;
      invalidCount = 0;
      turnDir = 0;
      integralError = 0.0f;
      filteredDeriv = 0.0f;
    }

    if (stopCommand) {
      if (navPhase != NAV_OFF) navReport = "STOPPED";
      navPhase = NAV_OFF;
      stopCommand = 0;
      startCommand = 0;
      reverseCommand = 0;
      Set_Motor_PWM(0, 0);
      Set_Motor_Directions(1, 1);  // restore forward direction when stopping
      leftDuty = 0;
      rightDuty = 0;
      robotState = STOPPED;
    }

    // Reverse command — works from any state, no sensor needed
    if (reverseCommand) {
      navPhase = NAV_OFF;
      reverseCommand = 0;
      startCommand = 0;
      if (robotState != REVERSE) {
        // Coast 50 ms before reversing — non-blocking (was HAL_Delay(50),
        // which froze the control loop and telemetry).
        Set_Motor_PWM(0, 0);
        Set_Motor_Direction_Reverse();
        reverseHoldUntil = now + 50U;
        robotState = REVERSE;
      } else {
        // Press R again while already reversing → stop + restore forward
        Set_Motor_PWM(0, 0);
        Set_Motor_Direction_Forward();
        leftDuty = 0;
        rightDuty = 0;
        robotState = STOPPED;
      }
    }

    if (Nav_Task(now)) return;

    // Bound the forward search so the robot stops if the tape stays lost.
    if (robotState == FOLLOW) {
      if (!lineValid) {
        if (++invalidCount >= LINE_SEARCH_TIMEOUT_TICKS) {
          Set_Motor_PWM(0, 0);
          Set_Motor_Directions(1, 1);
          leftDuty = 0;
          rightDuty = 0;
          robotState = STOPPED;
          startCommand = 0;
          invalidCount = 0;
          turnDir = 0;
        }
      } else {
        invalidCount = 0;
      }
    }

    // Start only when explicitly requested and line is valid
    if (startCommand && (manualMode || lineValid)) {
      startCommand = 0;
      invalidCount = 0;
      turnDir = 0;
      linePidReady = 0;
      Set_Motor_Directions(1, 1);
      robotState = manualMode ? MANUAL : FOLLOW;
    }

    // Apply motor control according to current state
    if (robotState == FOLLOW) {
      PID_Controller(elapsedTicks, encoderSampled, encoderDt);
      return;
    }

    linePidReady = 0;
    if (robotState == MANUAL) {
      leftDuty = manualLeftSpeed;
      rightDuty = manualRightSpeed;
      Set_Motor_Directions(1, 1);
      Set_Motor_PWM((uint8_t)leftDuty, (uint8_t)rightDuty);
    } else if (robotState == REVERSE) {
      if ((int32_t)(now - reverseHoldUntil) < 0) {
        Set_Motor_PWM(0, 0);
      } else {
        Set_Motor_PWM((uint8_t)baseSpeed, (uint8_t)baseSpeed);
      }
    } else {
      Set_Motor_PWM(0, 0);
      leftDuty = 0;
      rightDuty = 0;
    }
  }
}
void telemetry_task(uint32_t now) {
  if ((now - lastTelemetryTick) >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTick = now;

    if (navReport) {
      const char *report = navReport;
      if (debug_uart_printf(">> NAV=%s,POINT=%c%u,HEADING=%u\r\n", report, 'A' + navX, navY + 1U, navHeading)) navReport = NULL;
      return;
    }

    // Priority 1: PID gain change notification
    if (pidChanged || pidReportOnStart) {
      pidChanged = 0;
      pidReportOnStart = 0;
      debug_uart_printf(">> PID Kp=%.1f Ki=%.2f Kd=%.1f\r\n", Kp, Ki, Kd);
      return;
    }

    if (modeReportPending) {
      modeReportPending = 0;
      debug_uart_printf(">> MODE=%s\r\n", manualMode ? "MANUAL" : "AUTO");
      return;
    }

    if (manualSpeedReportPending) {
      manualSpeedReportPending = 0;
      debug_uart_printf(">> MANUAL L=%d R=%d\r\n", manualLeftSpeed, manualRightSpeed);
      return;
    }

    // Priority 2: speed change notification
    if (speedChanged) {
      speedChanged = 0;
      debug_uart_printf(">> SPEED=%d%%\r\n", baseSpeed);
      return;
    }

    unsigned irMask = 0U;
    for (unsigned i = 0; i < 8; i++) {
      irMask |= (unsigned)sensor[i] << i;
    }
    const char *state = (robotState == FOLLOW)  ? "FOLLOW"  :
                        (robotState == REVERSE) ? "REVERSE" :
                        (robotState == MANUAL)  ? "MANUAL"  : "STOPPED";
    debug_uart_printf("%s,STATE=%s,P=%.2f,E=%.2f,C=%d,L=%d,R=%d,"
                      "LPPS=%lu,RPPS=%lu,LCNT=%lu,RCNT=%lu,IR=%02X,AKP=%.2f,ATRIM=%.2f,EL=%u,ER=%u\r\n",
                      lineValid ? "VALID" : "INVALID", state,
                      linePosition, lineError, robotState == FOLLOW ? correction : 0,
                      leftDuty, rightDuty,
                      (unsigned long)(leftEncoder.pps + 0.5f),
                      (unsigned long)(rightEncoder.pps + 0.5f),
                      (unsigned long)leftEncoder.pulses,
                      (unsigned long)rightEncoder.pulses, irMask, effectiveKp, encoderTrim,
                      (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9),
                      (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8));
  }
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uartRxByte, 1);
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

  // Set both motors to forward direction
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);   // Left IN1
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET); // Left IN2

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);   // Right IN3
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET); // Right IN4

  /* USER CODE END 2 */

  /* Initialize USER push-button, will be used to trigger an interrupt each time
   * it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {

    uint32_t now = HAL_GetTick();

    line_follow_task(now);
    telemetry_task(now);

    debug_uart_task();
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);
}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void) {

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);
}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void) {

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) !=
      HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) !=
      HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5 | GPIO_PIN_6,
                    GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Encoder digital outputs: left PB9, right PB8. One rising edge per slot. */
  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static float Clamp(float value, float minimum, float maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

static void Update_Encoder_Trim(float leftTarget, float rightTarget, float dt) {
  float error = 0.0f;
  uint8_t mode = 0;
  if (leftEncoder.fresh && rightEncoder.fresh) {
    float leftSpeed = leftEncoder.pps / LEFT_PULSES_PER_REV;
    float rightSpeed = rightEncoder.pps / RIGHT_PULSES_PER_REV;
    // Compare shares of total speed so the line PID retains steering authority.
    error = leftTarget / (leftTarget + rightTarget) -
            leftSpeed / (leftSpeed + rightSpeed);
    mode = 2;
  } else if (leftEncoder.fresh && LEFT_PPS_AT_70_PWM > 0.0f) {
    error = leftTarget / 70.0f - leftEncoder.pps / LEFT_PPS_AT_70_PWM;
    mode = 1;
  } else if (rightEncoder.fresh && RIGHT_PPS_AT_70_PWM > 0.0f) {
    error = rightTarget / 70.0f - rightEncoder.pps / RIGHT_PPS_AT_70_PWM;
    mode = 1;
  }

  if (mode != encoderFeedbackMode || mode == 0) {
    encoderIntegral = 0.0f;
  }
  encoderFeedbackMode = mode;

  // Limit trim to the headroom both outputs have in the requested direction.
  float lower = MIN_FOLLOW_PWM - leftTarget;
  float upper = MAX_PWM - leftTarget;
  float rightLower = mode == 2 ? rightTarget - MAX_PWM : MIN_FOLLOW_PWM - rightTarget;
  float rightUpper = mode == 2 ? rightTarget - MIN_FOLLOW_PWM : MAX_PWM - rightTarget;
  if (rightLower > lower) lower = rightLower;
  if (rightUpper < upper) upper = rightUpper;
  lower = Clamp(lower, -ENCODER_TRIM_LIMIT, 0.0f);
  upper = Clamp(upper, 0.0f, ENCODER_TRIM_LIMIT);

  float proportional = ENCODER_BALANCE_KP * error;
  float nextIntegral = Clamp(encoderIntegral + ENCODER_BALANCE_KI * error * dt,
                             -ENCODER_TRIM_LIMIT, ENCODER_TRIM_LIMIT);
  float nextTrim = proportional + nextIntegral;
  if ((nextTrim >= lower || error > 0.0f) && (nextTrim <= upper || error < 0.0f)) {
    encoderIntegral = nextIntegral;
  }
  encoderTrim = Clamp(proportional + encoderIntegral, lower, upper);
}

static int Slew(int current, int target) {
  if (target > current + MAX_DUTY_STEP) return current + MAX_DUTY_STEP;
  if (target < current - MAX_DUTY_STEP) return current - MAX_DUTY_STEP;
  return target;
}

void PID_Controller(float elapsedTicks, uint8_t encoderSampled, float encoderDt) {
  if (!lineValid) {
    straightTiming = 0;
    linePidReady = 0;
    adaptiveScale = 1.0f;
    effectiveKp = Kp;
    lastErrorSign = 0;
    errorCrossings = 0;
    if (invalidCount <= 2) return;

    if (turnDir == 1 || (turnDir == 0 && prevError > 0.0f)) {
      if (leftDuty < 0 || rightDuty > 0) Set_Motor_PWM(0, 0);
      Set_Motor_Directions(1, -1);
      Set_Motor_PWM((uint8_t)baseSpeed, (uint8_t)baseSpeed);
      leftDuty = baseSpeed;
      rightDuty = -baseSpeed;
    } else {
      if (leftDuty > 0 || rightDuty < 0) Set_Motor_PWM(0, 0);
      Set_Motor_Directions(-1, 1);
      Set_Motor_PWM((uint8_t)baseSpeed, (uint8_t)baseSpeed);
      leftDuty = -baseSpeed;
      rightDuty = baseSpeed;
    }
    return;
  }

  if (!linePidReady) {
    straightTiming = 0;
    adaptiveScale = 1.0f;
    effectiveKp = Kp;
    lastErrorSign = 0;
    errorCrossings = 0;
    adaptWindowTick = lastControlTick;
    prevError = lineError;
    integralError = 0.0f;
    filteredDeriv = 0.0f;
    encoderIntegral = 0.0f;
    encoderTrim = 0.0f;
    encoderFeedbackMode = 0;
    // Start a clean encoder window after stopping or searching.
    leftEncoder.previousPulses = leftEncoder.pulses;
    rightEncoder.previousPulses = rightEncoder.pulses;
    leftEncoder.fresh = 0;
    rightEncoder.fresh = 0;
    leftEncoder.pps = 0.0f;
    rightEncoder.pps = 0.0f;
    encoderSampleTick = lastControlTick;
    encoderSampled = 0;
    slewLeft = leftDuty > 0 ? leftDuty : 0;
    slewRight = rightDuty > 0 ? rightDuty : 0;
    if (leftDuty < 0 || rightDuty < 0) {
      Set_Motor_PWM(0, 0);
      slewLeft = 0;
      slewRight = 0;
    }
    linePidReady = 1;
  }
  Set_Motor_Directions(1, 1);

  float absError = lineError < 0.0f ? -lineError : lineError;
  float rawDeriv = (lineError - prevError) / elapsedTicks;
  prevError = lineError;
  filteredDeriv += DERIV_ALPHA * (rawDeriv - filteredDeriv);

  // Boost only after the two central sensors alone have held the line;
  // intersections and off-center readings immediately use the base speed.
  uint8_t centered = sensor[3] && sensor[4] && !sensor[0] && !sensor[1] &&
                     !sensor[2] && !sensor[5] && !sensor[6] && !sensor[7];
  if (!centered) straightTiming = 0;
  else if (!straightTiming) { straightSince = lastControlTick; straightTiming = 1; }
  int requestedSpeed = centered && lastControlTick - straightSince >= STRAIGHT_CONFIRM_MS
                         ? STRAIGHT_SPEED : baseSpeed;
  float correctionLimit = Clamp(requestedSpeed - MIN_FOLLOW_PWM, 0.0f, MAX_CORRECTION);
  // Count substantial crossings near the center over a fixed time window.
  // Frequent reversals gradually reduce proportional gain; quiet windows
  // restore it. Bounds keep live UART gains authoritative.
  int8_t errorSign = lineError >= 0.5f && lineError <= 1.5f ? 1 :
                     (lineError <= -0.5f && lineError >= -1.5f ? -1 : 0);
  if (errorSign != 0) {
    if (lastErrorSign != 0 && errorSign != lastErrorSign && errorCrossings < 255U) {
      errorCrossings++;
    }
    lastErrorSign = errorSign;
  }
  if (absError > 1.5f) {
    lastErrorSign = 0;
    errorCrossings = 0;
    adaptWindowTick = lastControlTick;
  } else if (lastControlTick - adaptWindowTick >= ADAPT_WINDOW_MS) {
    adaptiveScale = Clamp(adaptiveScale + (errorCrossings >= 2U ? -0.05f : 0.01f),
                          ADAPT_MIN_SCALE, 1.0f);
    errorCrossings = 0;
    adaptWindowTick = lastControlTick;
  }
  effectiveKp = Kp * adaptiveScale;
  float pd = effectiveKp * lineError + Kd * filteredDeriv;
  float ki = Ki;
  float iTerm = 0.0f;
  if (ki > 0.0f) {
    float nextIntegral = Clamp(ki * (integralError + lineError * elapsedTicks),
                               -MAX_INTEGRAL_PWM, MAX_INTEGRAL_PWM);
    float nextCorrection = pd + nextIntegral;
    if ((nextCorrection >= -correctionLimit || lineError > 0.0f) &&
        (nextCorrection <= correctionLimit || lineError < 0.0f)) {
      integralError = nextIntegral / ki;
    }
    iTerm = ki * integralError;
  }

  float corr = Clamp(pd + iTerm, -correctionLimit, correctionLimit);
  correction = (int)(corr + (corr >= 0.0f ? 0.5f : -0.5f));
  float cruise = Clamp(requestedSpeed - CURVE_SLOWDOWN * absError,
                       MIN_FOLLOW_PWM, MAX_PWM);
  // Shift cruise within the available PWM range to retain the steering split.
  float steering = corr < 0.0f ? -corr : corr;
  cruise = Clamp(cruise, MIN_FOLLOW_PWM + steering, MAX_PWM - steering);
  float lTarget = cruise + corr;
  float rTarget = cruise - corr;

  if (encoderSampled) {
    Update_Encoder_Trim(lTarget, rTarget, encoderDt);
  }
  lTarget = Clamp(lTarget + encoderTrim, MIN_FOLLOW_PWM, MAX_PWM);
  rTarget = Clamp(rTarget + (encoderFeedbackMode == 2 ? -encoderTrim : encoderTrim),
                  MIN_FOLLOW_PWM, MAX_PWM);

  // ── Slew-rate limit: no instant PWM jumps → no steering "kicks" ────────
  slewLeft  = Slew(slewLeft,  (int)(lTarget + 0.5f));
  slewRight = Slew(slewRight, (int)(rTarget + 0.5f));

  leftDuty  = slewLeft;
  rightDuty = slewRight;

  Set_Motor_PWM((uint8_t)leftDuty, (uint8_t)rightDuty);
}

void Set_Motor_PWM(uint8_t left, uint8_t right) {
  if (left > 100)
    left = 100;
  if (right > 100)
    right = 100;

  uint32_t leftARR = __HAL_TIM_GET_AUTORELOAD(&htim3);
  uint32_t rightARR = __HAL_TIM_GET_AUTORELOAD(&htim2);

  uint32_t leftCompare = (left * (leftARR + 1)) / 100;
  uint32_t rightCompare = (right * (rightARR + 1)) / 100;

  if (leftCompare > leftARR)
    leftCompare = leftARR;
  if (rightCompare > rightARR)
    rightCompare = rightARR;

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, leftCompare);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, rightCompare);
}

void Set_Motor_Directions(int8_t leftDir, int8_t rightDir) {
  // Left motor: IN1 (PA6), IN2 (PA5)
  if (leftDir > 0) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
  } else if (leftDir < 0) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
  }

  // Right motor: IN3 (PA0), IN4 (PA1)
  if (rightDir > 0) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  } else if (rightDir < 0) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  }
}

void Set_Motor_Direction_Forward(void) {
  Set_Motor_Directions(1, 1);
}

void Set_Motor_Direction_Reverse(void) {
  Set_Motor_Directions(-1, -1);
}

void Calculate_Line_Position(void) {
  int sum = 0;
  int count = 0;

  for (int i = 0; i < 8; i++) {
    if (sensor[i] == 1) {
      sum += i;
      count++;
    }
  }

  // ── Corner Recovery Fast Re-Acquisition ────────────────────────────────
  // During line recovery (invalidCount > 0), as soon as any center
  // sensor (3 or 4) sweeps across black tape, lock onto the new line.
  if (robotState == FOLLOW && invalidCount > 0 && count > 0) {
    if (sensor[3] == 1 || sensor[4] == 1) {
      lineValid = 1;
      invalidCount = 0;
      turnDir = 0;
      linePosition = (float)sum / count;
      lineError = linePosition - 3.5f;
      prevError = lineError;
      return;
    }
    lineValid = 0;
    return;
  }

  // No sensor detects black (lost line / overshoot)
  if (count == 0) {
    lineValid = 0;
    return;
  }

  // ── Grid Intersection / Cross-Line Detection ───────────────────────────
  // When crossing perpendicular grid lines, 5 or more sensors see black tape.
  // If center sensors see black, the forward track continues straight ahead!
  if (count >= 5) {
    if (sensor[3] == 1 || sensor[4] == 1 || (sensor[2] == 1 && sensor[5] == 1)) {
      lineValid = 1;
      linePosition = 3.5f;  // Lock dead-center forward across the cross-line
      lineError = 0.0f;
      // Maintain straight forward heading through grid intersection
      return;
    }
  }

  // ── Normal Line Tracking ───────────────────────────────────────────────
  lineValid = 1;
  linePosition = (float)sum / count;
  lineError = linePosition - 3.5f;

  // Latch turn direction on significant lateral deviation.
  if (lineError > 1.0f) {
    turnDir = +1;
  } else if (lineError < -1.0f) {
    turnDir = -1;
  }
}

void Read_Sensors(void) {
  sensor[0] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10);
  sensor[1] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
  sensor[2] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
  sensor[3] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);

  sensor[4] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
  sensor[5] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);
  sensor[6] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);
  sensor[7] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
