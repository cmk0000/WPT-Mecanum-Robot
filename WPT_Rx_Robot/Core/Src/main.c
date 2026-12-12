/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  **************************************************************************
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include "nrf24_rx_test.h"
#include "wheel.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define BQ25798_I2C_ADDR_7BIT 0x6BU
#define BQ25798_REG_PART_INFO 0x48U
#define DRIVE_WHEEL_DIAMETER_MM 48.0f
#define DRIVE_MM_PER_COUNT (3.14159265f * DRIVE_WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_REV)
#define ALIGN_BUTTON_DEBOUNCE_MS 30U
#define ALIGN_TEST_SETTLE_MS 500U
#define ALIGN_TEST_MOVE_TIMEOUT_MS 15000U
#define ALIGN_TEST_STOPPED_RPM 1.0f
#define ALIGN_SIM_STEP_DELAY_MS 500U
#define ALIGN_SIM_DISTANCE_MM 50.0f
#define ALIGN_SIM_RPM 10.0f
#define ALIGN_SIM_BASELINE_PCT 60.0f
#define ALIGN_SIM_IMPROVED_PCT 65.0f
#define ALIGN_SIM_DEGRADED_PCT 55.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;

/* USER CODE BEGIN PV */
/* Debugger: set to 1 to read the charger part information once. */
static volatile uint8_t bq_i2c_read_request = 0U;
static volatile uint8_t bq_i2c_hal_status = 0xFFU;
static volatile uint8_t bq_part_info = 0xFFU;

static const WheelConfig lf_config = {
  .pwm = &htim1,
  .channel_a = TIM_CHANNEL_1,
  .channel_b = TIM_CHANNEL_2,
  .encoder = &htim5,
  .encoder_sign = 1,
};

static Wheel lf = { .config = &lf_config };

static const WheelConfig lr_config = {
  .pwm = &htim1,
  .channel_a = TIM_CHANNEL_3,
  .channel_b = TIM_CHANNEL_4,
  .encoder = &htim3,
  .encoder_sign = 1,
};

static Wheel lr = { .config = &lr_config };

static const WheelConfig rf_config = {
  .pwm = &htim8,
  .channel_a = TIM_CHANNEL_1,
  .channel_b = TIM_CHANNEL_2,
  .encoder = &htim4,
  .encoder_sign = -1,
};

static Wheel rf = { .config = &rf_config };

static const WheelConfig rr_config = {
  .pwm = &htim8,
  .channel_a = TIM_CHANNEL_3,
  .channel_b = TIM_CHANNEL_4,
  .encoder = &htim2,
  .encoder_sign = -1,
};

static Wheel rr = { .config = &rr_config };

//static volatile int16_t lf_duty_cmd = 0;
static volatile float lf_target_rpm_cmd = 0.0f;
static volatile float lf_kp = 20.0f;
static volatile float lf_ki = 5.0f;
static volatile uint32_t lf_raw_count = 0;
static volatile int32_t lf_delta_count = 0;

static volatile float lr_target_rpm_cmd = 0.0f;
static volatile float lr_kp = 20.0f;
static volatile float lr_ki = 5.0f;
static volatile uint32_t lr_raw_count = 0;
static volatile int32_t lr_delta_count = 0;

static volatile float rf_target_rpm_cmd = 0.0f;
static volatile float rf_kp = 20.0f;
static volatile float rf_ki = 5.0f;
static volatile uint32_t rf_raw_count = 0;
static volatile int32_t rf_delta_count = 0;

static volatile float rr_target_rpm_cmd = 0.0f;
static volatile float rr_kp = 20.0f;
static volatile float rr_ki = 5.0f;
static volatile uint32_t rr_raw_count = 0;
static volatile int32_t rr_delta_count = 0;

typedef enum
{
  DRIVE_TEST_STRAIGHT = 0,
  DRIVE_TEST_STRAFE = 1,
  DRIVE_TEST_ROTATE = 2,
  DRIVE_TEST_FORWARD = 3,
  DRIVE_TEST_BACKWARD = 4,
  DRIVE_TEST_LEFT = 5,
  DRIVE_TEST_RIGHT = 6,
  DRIVE_TEST_FORWARD_DISTANCE = 7,
  DRIVE_TEST_BACKWARD_DISTANCE = 8,
  DRIVE_TEST_LEFT_DISTANCE = 9,
  DRIVE_TEST_RIGHT_DISTANCE = 10,
} DriveTestMotion;

/* Debugger: stage motion, RPM, and a distance for modes 7-10, then set apply to 1. */
static volatile DriveTestMotion drive_test_motion = DRIVE_TEST_STRAIGHT;
static volatile float drive_test_rpm = 0.0f;
static volatile float drive_test_distance_mm = 100.0f;
static volatile uint8_t drive_test_apply = 0U;
/* Debugger: set to 1 while stopped to reset the wheel travel reference. */
static volatile uint8_t drive_zero_travel = 0U;
static volatile float drive_forward_mm = 0.0f;
static volatile float drive_left_mm = 0.0f;
static float drive_distance_start_mm = 0.0f;
static float drive_distance_target_mm = 0.0f;
static uint8_t drive_distance_is_lateral = 0U;
static volatile uint8_t drive_distance_active = 0U;

typedef enum
{
  ALIGN_SESSION_IDLE = 0,
  ALIGN_SESSION_PREPARING = 1,
  ALIGN_SESSION_WAIT_BASELINE = 2,
  ALIGN_SESSION_PROBE_MOVE = 3,
  ALIGN_SESSION_DONE = 4,
  ALIGN_SESSION_ABORTED = 5,
} AlignSessionState;

typedef enum
{
  ALIGN_SIM_OFF = 0,
  ALIGN_SIM_IMPROVED = 1,
  ALIGN_SIM_DEGRADED = 2,
} AlignSimMode;

static volatile AlignSessionState align_session_state = ALIGN_SESSION_IDLE;
/* Debugger: select the simulated outcome, then press B1. */
static volatile AlignSimMode align_sim_mode = ALIGN_SIM_OFF;
static float align_sim_candidate_pct;
static uint32_t align_session_phase_started_ms;
static GPIO_PinState align_button_sample;
static GPIO_PinState align_button_stable;
static uint32_t align_button_changed_ms;

typedef enum
{
  ALIGN_TEST_IDLE = 0,
  ALIGN_TEST_MOVING_OUT = 1,
  ALIGN_TEST_SETTLING = 2,
  ALIGN_TEST_WAIT_SAMPLE = 3,
  ALIGN_TEST_RETURNING = 4,
  ALIGN_TEST_ACCEPTED = 5,
  ALIGN_TEST_RETURNED = 6,
  ALIGN_TEST_ABORTED = 7,
} AlignTestState;

/* Standalone test: set the baseline before start; submit a new value in WAIT_SAMPLE. */
static volatile float align_test_efficiency_pct = 0.0f;
static volatile uint8_t align_test_start = 0U;
static volatile uint8_t align_test_submit = 0U;
static volatile AlignTestState align_test_state = ALIGN_TEST_IDLE;
static float align_baseline_pct;
static float align_move_rpm;
static DriveTestMotion align_return_motion;
static uint32_t align_phase_started_ms;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
static void MX_SPI2_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void Drive_SetWheelTargets(float lf_rpm, float lr_rpm,
                                  float rf_rpm, float rr_rpm)
{
  lf_target_rpm_cmd = lf_rpm;
  lr_target_rpm_cmd = lr_rpm;
  rf_target_rpm_cmd = rf_rpm;
  rr_target_rpm_cmd = rr_rpm;
}

static void Drive_Stop(void)
{
  drive_distance_active = 0U;
  Drive_SetWheelTargets(0.0f, 0.0f, 0.0f, 0.0f);
}

static void Drive_ApplyTestMotion(DriveTestMotion motion, float rpm, float distance_mm)
{
  /* Each new command replaces the previous move. */
  drive_distance_active = 0U;

  /* Zero, invalid values, and speeds outside the test range request a stop. */
  if (!((rpm >= -10.0f) && (rpm <= 10.0f)) || (rpm == 0.0f))
  {
    Drive_Stop();
    return;
  }

  /* Named directions take a speed magnitude; the first three modes take signed RPM. */
  if ((motion >= DRIVE_TEST_FORWARD) && (rpm < 0.0f))
  {
    Drive_Stop();
    return;
  }

  /* X roller layout. Target order: LF, LR, RF, RR. */
  switch (motion)
  {
    case DRIVE_TEST_BACKWARD:
      Drive_SetWheelTargets(-rpm, -rpm, -rpm, -rpm);
      break;
    case DRIVE_TEST_STRAIGHT:
    case DRIVE_TEST_FORWARD:
      Drive_SetWheelTargets(rpm, rpm, rpm, rpm);
      break;
    case DRIVE_TEST_STRAFE:
    case DRIVE_TEST_LEFT:
      Drive_SetWheelTargets(-rpm, rpm, rpm, -rpm);
      break;
    case DRIVE_TEST_RIGHT:
      Drive_SetWheelTargets(rpm, -rpm, -rpm, rpm);
      break;
    case DRIVE_TEST_FORWARD_DISTANCE:
    case DRIVE_TEST_BACKWARD_DISTANCE:
    case DRIVE_TEST_LEFT_DISTANCE:
    case DRIVE_TEST_RIGHT_DISTANCE:
    {
      if (!isfinite(distance_mm) || (distance_mm <= 0.0f))
      {
        Drive_Stop();
        break;
      }

      float direction = ((motion == DRIVE_TEST_BACKWARD_DISTANCE) ||
                         (motion == DRIVE_TEST_RIGHT_DISTANCE)) ? -1.0f : 1.0f;
      float wheel_rpm = direction * rpm;
      drive_distance_is_lateral = (motion == DRIVE_TEST_LEFT_DISTANCE) ||
                                  (motion == DRIVE_TEST_RIGHT_DISTANCE);
      drive_distance_start_mm = drive_distance_is_lateral ? drive_left_mm : drive_forward_mm;
      drive_distance_target_mm = direction * distance_mm;
      drive_distance_active = 1U;
      if (drive_distance_is_lateral)
      {
        Drive_SetWheelTargets(-wheel_rpm, wheel_rpm, wheel_rpm, -wheel_rpm);
      }
      else
      {
        Drive_SetWheelTargets(wheel_rpm, wheel_rpm, wheel_rpm, wheel_rpm);
      }
      break;
    }
    case DRIVE_TEST_ROTATE:
      Drive_SetWheelTargets(-rpm, -rpm, rpm, rpm);
      break;
    default:
      Drive_Stop();
      break;
  }
}

static uint8_t Align_ReadStartButton(uint32_t now_ms)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
  if (sample != align_button_sample)
  {
    align_button_sample = sample;
    align_button_changed_ms = now_ms;
  }

  if (sample == align_button_stable ||
      (uint32_t)(now_ms - align_button_changed_ms) < ALIGN_BUTTON_DEBOUNCE_MS)
  {
    return 0U;
  }

  align_button_stable = sample;
  return sample == GPIO_PIN_SET;
}

static uint8_t Align_TestIsRunning(void)
{
  return (align_test_state >= ALIGN_TEST_MOVING_OUT) &&
         (align_test_state <= ALIGN_TEST_RETURNING);
}

static uint8_t Align_WheelsStopped(void)
{
  return (fabsf(lf.measured_rpm) <= ALIGN_TEST_STOPPED_RPM) &&
         (fabsf(lr.measured_rpm) <= ALIGN_TEST_STOPPED_RPM) &&
         (fabsf(rf.measured_rpm) <= ALIGN_TEST_STOPPED_RPM) &&
         (fabsf(rr.measured_rpm) <= ALIGN_TEST_STOPPED_RPM);
}

static void Align_StartProbe(uint32_t now_ms, DriveTestMotion motion,
                             float rpm, float distance_mm, float baseline_pct)
{
  if (!(baseline_pct >= 0.0f && baseline_pct <= 100.0f) ||
      lf_target_rpm_cmd != 0.0f || lr_target_rpm_cmd != 0.0f ||
      rf_target_rpm_cmd != 0.0f || rr_target_rpm_cmd != 0.0f ||
      !Align_WheelsStopped())
  {
    align_test_state = ALIGN_TEST_ABORTED;
    return;
  }

  switch (motion)
  {
    case DRIVE_TEST_FORWARD_DISTANCE:  align_return_motion = DRIVE_TEST_BACKWARD_DISTANCE; break;
    case DRIVE_TEST_BACKWARD_DISTANCE: align_return_motion = DRIVE_TEST_FORWARD_DISTANCE;  break;
    case DRIVE_TEST_LEFT_DISTANCE:     align_return_motion = DRIVE_TEST_RIGHT_DISTANCE;    break;
    case DRIVE_TEST_RIGHT_DISTANCE:    align_return_motion = DRIVE_TEST_LEFT_DISTANCE;     break;
    default:
      align_test_state = ALIGN_TEST_ABORTED;
      return;
  }

  align_baseline_pct = baseline_pct;
  align_move_rpm = rpm;
  Drive_ApplyTestMotion(motion, align_move_rpm, distance_mm);
  align_phase_started_ms = now_ms;
  align_test_state = drive_distance_active ? ALIGN_TEST_MOVING_OUT : ALIGN_TEST_ABORTED;
}

static void Align_UpdateProbe(uint32_t now_ms, uint8_t submit, float sample_pct)
{
  switch (align_test_state)
  {
    case ALIGN_TEST_MOVING_OUT:
    case ALIGN_TEST_RETURNING:
      if (drive_distance_active == 0U)
      {
        if (align_test_state == ALIGN_TEST_MOVING_OUT)
        {
          align_phase_started_ms = now_ms;
          align_test_state = ALIGN_TEST_SETTLING;
        }
        else if (Align_WheelsStopped())
        {
          align_test_state = ALIGN_TEST_RETURNED;
        }
      }
      else if (now_ms - align_phase_started_ms >= ALIGN_TEST_MOVE_TIMEOUT_MS)
      {
        Drive_Stop();
        align_test_state = ALIGN_TEST_ABORTED;
      }
      break;

    case ALIGN_TEST_SETTLING:
      if (!Align_WheelsStopped())
      {
        align_phase_started_ms = now_ms;
      }
      else if (now_ms - align_phase_started_ms >= ALIGN_TEST_SETTLE_MS)
      {
        align_test_state = ALIGN_TEST_WAIT_SAMPLE;
      }
      break;

    case ALIGN_TEST_WAIT_SAMPLE:
      if (submit)
      {
        if (!(sample_pct >= 0.0f && sample_pct <= 100.0f))
        {
          break;
        }
        if (sample_pct > align_baseline_pct)
        {
          align_test_state = ALIGN_TEST_ACCEPTED;
          break;
        }

        float position_mm = drive_distance_is_lateral ? drive_left_mm : drive_forward_mm;
        float traveled_mm = position_mm - drive_distance_start_mm;
        float return_mm = (drive_distance_target_mm > 0.0f) ? traveled_mm : -traveled_mm;
        Drive_ApplyTestMotion(align_return_motion, align_move_rpm, return_mm);
        align_phase_started_ms = now_ms;
        align_test_state = drive_distance_active ? ALIGN_TEST_RETURNING : ALIGN_TEST_ABORTED;
      }
      break;

    default:
      break;
  }
}

static void Align_UpdateSession(uint32_t now_ms, uint8_t start_pressed)
{
  AlignSimMode sim_mode = align_sim_mode;
  uint8_t sim_enabled = sim_mode == ALIGN_SIM_IMPROVED || sim_mode == ALIGN_SIM_DEGRADED;
  uint8_t test_start = align_test_start;
  uint8_t test_submit = align_test_submit;
  align_test_start = 0U;
  align_test_submit = 0U;

  if (start_pressed && !Align_TestIsRunning() &&
      (align_session_state == ALIGN_SESSION_IDLE ||
       align_session_state == ALIGN_SESSION_DONE ||
       align_session_state == ALIGN_SESSION_ABORTED))
  {
    Drive_Stop();
    align_test_state = ALIGN_TEST_IDLE;
    align_session_phase_started_ms = now_ms;
    align_session_state = ALIGN_SESSION_PREPARING;
    return;
  }

  switch (align_session_state)
  {
    case ALIGN_SESSION_IDLE:
      if (test_start && !Align_TestIsRunning())
      {
        Align_StartProbe(now_ms, drive_test_motion, drive_test_rpm,
                         drive_test_distance_mm, align_test_efficiency_pct);
      }
      else
      {
        Align_UpdateProbe(now_ms, test_submit, align_test_efficiency_pct);
      }
      break;

    case ALIGN_SESSION_PREPARING:
    case ALIGN_SESSION_WAIT_BASELINE:
      Drive_Stop();
      if (!sim_enabled)
      {
        align_session_phase_started_ms = now_ms;
        break;
      }
      if (now_ms - align_session_phase_started_ms < ALIGN_SIM_STEP_DELAY_MS)
      {
        break;
      }

      if (align_session_state == ALIGN_SESSION_PREPARING)
      {
        align_session_phase_started_ms = now_ms;
        align_session_state = ALIGN_SESSION_WAIT_BASELINE;
      }
      else
      {
        align_sim_candidate_pct = (sim_mode == ALIGN_SIM_IMPROVED)
                                   ? ALIGN_SIM_IMPROVED_PCT : ALIGN_SIM_DEGRADED_PCT;
        Align_StartProbe(now_ms, DRIVE_TEST_FORWARD_DISTANCE, ALIGN_SIM_RPM,
                         ALIGN_SIM_DISTANCE_MM, ALIGN_SIM_BASELINE_PCT);
        align_session_state = (align_test_state == ALIGN_TEST_MOVING_OUT)
                                ? ALIGN_SESSION_PROBE_MOVE : ALIGN_SESSION_ABORTED;
      }
      break;

    case ALIGN_SESSION_PROBE_MOVE:
      if (sim_enabled)
      {
        Align_UpdateProbe(now_ms, 1U, align_sim_candidate_pct);
      }
      else
      {
        Drive_Stop();
        align_test_state = ALIGN_TEST_ABORTED;
      }
      if (align_test_state == ALIGN_TEST_ACCEPTED || align_test_state == ALIGN_TEST_RETURNED)
      {
        align_session_state = ALIGN_SESSION_DONE;
      }
      else if (align_test_state == ALIGN_TEST_ABORTED)
      {
        align_session_state = ALIGN_SESSION_ABORTED;
      }
      break;

    case ALIGN_SESSION_DONE:
    case ALIGN_SESSION_ABORTED:
      Drive_Stop();
      break;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM5_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_SPI2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  Nrf24RxTest_Init(&hspi2);

  if (Wheel_Start(&lf) != HAL_OK)
  {
    Error_Handler();
  }

  if (Wheel_Start(&lr) != HAL_OK)
  {
    Error_Handler();
  }

  if (Wheel_Start(&rf) != HAL_OK)
  {
    Error_Handler();
  }

  if (Wheel_Start(&rr) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_control_ms = HAL_GetTick();
  /* A button held at startup must be released before it can start a session. */
  align_button_sample = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
  align_button_stable = align_button_sample;
  align_button_changed_ms = last_control_ms;

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Nrf24RxTest_HandleRequest();

    if (bq_i2c_read_request != 0U)
    {
      uint8_t part_info;
      HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
          &hi2c1, BQ25798_I2C_ADDR_7BIT << 1, BQ25798_REG_PART_INFO,
          I2C_MEMADD_SIZE_8BIT, &part_info, 1U, 5U);

      bq_part_info = (status == HAL_OK) ? part_info : 0xFFU;
      bq_i2c_hal_status = (uint8_t)status;
      bq_i2c_read_request = 0U;
    }

    uint32_t now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - last_control_ms) >= 20U)
    {
      last_control_ms = now_ms;
      uint8_t start_pressed = Align_ReadStartButton(now_ms);

      Wheel_ReadEncoder(&lf);
      lf_raw_count = lf.raw_count;
      lf_delta_count = lf.delta_count;

      Wheel_ReadEncoder(&lr);
      lr_raw_count = lr.raw_count;
      lr_delta_count = lr.delta_count;

      Wheel_ReadEncoder(&rf);
      rf_raw_count = rf.raw_count;
      rf_delta_count = rf.delta_count;

      Wheel_ReadEncoder(&rr);
      rr_raw_count = rr.raw_count;
      rr_delta_count = rr.delta_count;

      if (drive_zero_travel != 0U)
      {
        if (Align_TestIsRunning())
        {
          align_test_state = ALIGN_TEST_ABORTED;
          Drive_Stop();
        }
        if (drive_distance_active != 0U)
        {
          Drive_Stop();
        }

        lf.travel_count = 0;
        lr.travel_count = 0;
        rf.travel_count = 0;
        rr.travel_count = 0;
        drive_zero_travel = 0U;
      }

      /* Travel estimates for the X roller layout, positive forward and left. */
      float lf_rr_count = (float)lf.travel_count + (float)rr.travel_count;
      float lr_rf_count = (float)lr.travel_count + (float)rf.travel_count;
      drive_forward_mm = (lf_rr_count + lr_rf_count) * (0.25f * DRIVE_MM_PER_COUNT);
      drive_left_mm = (lr_rf_count - lf_rr_count) * (0.25f * DRIVE_MM_PER_COUNT);

      uint8_t manual_request = drive_test_apply;
      if (manual_request != 0U)
      {
        DriveTestMotion motion = drive_test_motion;
        float rpm = drive_test_rpm;
        if (Align_TestIsRunning())
        {
          align_test_state = ALIGN_TEST_ABORTED;
        }
        align_session_state = ALIGN_SESSION_IDLE;
        align_test_start = 0U;
        align_test_submit = 0U;
        Drive_ApplyTestMotion(motion, rpm, drive_test_distance_mm);
        drive_test_apply = 0U;
      }

      if (drive_distance_active != 0U)
      {
        float position_mm = drive_distance_is_lateral ? drive_left_mm : drive_forward_mm;
        float traveled_mm = position_mm - drive_distance_start_mm;
        if ((drive_distance_target_mm > 0.0f && traveled_mm >= drive_distance_target_mm) ||
            (drive_distance_target_mm < 0.0f && traveled_mm <= drive_distance_target_mm))
        {
          Drive_Stop();
        }
      }

      if (manual_request == 0U)
      {
        Align_UpdateSession(now_ms, start_pressed);
      }

      lf.target_rpm = lf_target_rpm_cmd;
      Wheel_ControlSpeed(&lf, lf_kp, lf_ki);
      lr.target_rpm = lr_target_rpm_cmd;
      Wheel_ControlSpeed(&lr, lr_kp, lr_ki);
      rf.target_rpm = rf_target_rpm_cmd;
      Wheel_ControlSpeed(&rf, rf_kp, rf_ki);
      rr.target_rpm = rr_target_rpm_cmd;
      Wheel_ControlSpeed(&rr, rr_kp, rr_ki);

      Nrf24RxTest_Poll();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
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
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x40B285C2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 17-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BQ_CE_N_GPIO_Port, BQ_CE_N_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF_IRQ_Pin */
  GPIO_InitStruct.Pin = NRF_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(NRF_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : NRF_CE_Pin NRF_CSN_Pin */
  GPIO_InitStruct.Pin = NRF_CE_Pin|NRF_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BQ_CE_N_Pin */
  GPIO_InitStruct.Pin = BQ_CE_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BQ_CE_N_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BQ_STAT_Pin */
  GPIO_InitStruct.Pin = BQ_STAT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BQ_STAT_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
