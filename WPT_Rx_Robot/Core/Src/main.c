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
#include "bq25798.h"
#include "nrf24_rx_test.h"
#include "wheel.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define DRIVE_WHEEL_DIAMETER_MM 48.0f
#define DRIVE_MM_PER_COUNT (3.14159265f * DRIVE_WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_REV)
#define ALIGN_BUTTON_DEBOUNCE_MS 30U
#define ALIGN_TEST_SETTLE_MS 500U
#define ALIGN_TEST_MOVE_TIMEOUT_MS 15000U
#define ALIGN_TEST_STOPPED_RPM 1.0f
#define ALIGN_SIM_STEP_DELAY_MS 500U
#define ALIGN_PROBE_DISTANCE_MM 50.0f
#define ALIGN_PROBE_RPM 10.0f
#define ALIGN_SEARCH_MIN_STEP_MM 12.5f
#define ALIGN_SEARCH_MAX_ROUNDS 8U
#define ALIGN_VBUS_SEARCH_INITIAL_STEP_MM 5.0f
#define ALIGN_VBUS_SEARCH_MIN_STEP_MM 2.5f
#define ALIGN_VBUS_SEARCH_MAX_ACCEPTED_MOVES 8U
#define ALIGN_VBUS_SEARCH_SAMPLE_COUNT 3U
#define ALIGN_VBUS_SEARCH_DEFAULT_IMPROVEMENT_MV 50U
#define ALIGN_VBUS_MOCK_PEAK_MV 15200.0f
#define ALIGN_VBUS_MOCK_CENTER_LEFT_MM 25.0f
#define ALIGN_VBUS_MOCK_PENALTY_MV_PER_MM2 12.0f
#define RX_VBUS_ADC_PREVIEW_PERIOD_MS 100U
#define BATTERY_ADC_PREVIEW_PERIOD_MS 100U
#define VOLTAGE_ADC_TIMEOUT_MS 1U
#define VOLTAGE_ADC_VREF_MV 3300U
#define VOLTAGE_ADC_MAX_COUNTS 4095U
#define RX_VBUS_DIVIDER_TOTAL_KOHM 115U
#define RX_VBUS_DIVIDER_LOWER_KOHM 15U
#define BATTERY_DIVIDER_GAIN 6U /* (100 kOhm + 20 kOhm) / 20 kOhm */
#define CHARGE_QUERY_PERIOD_MS 50U
#define CHARGE_RELAY_SETTLE_MS 100U
#define CHARGE_RX_TIMEOUT_MS 1500U
#define ALIGN_SIM_TX_MV 12000U
#define ALIGN_SIM_TX_MA 500U
#define ALIGN_SIM_RX_MV 12000U
#define ALIGN_SIM_BASELINE_MA 300
#define ALIGN_SIM_IMPROVED_MA 325
#define ALIGN_SIM_DEGRADED_MA 275

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;

/* USER CODE BEGIN PV */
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
  ALIGN_SESSION_WAIT_CANDIDATE = 6,
  ALIGN_SESSION_MOVE_TO_BEST = 7,
  ALIGN_SESSION_TARGET_NOT_REACHED = 8,
} AlignSessionState;

typedef enum
{
  ALIGN_METHOD_VBUS = 0,
  ALIGN_METHOD_EFFICIENCY = 1,
} AlignMethod;

typedef enum
{
  ALIGN_SIM_OFF = 0,
  ALIGN_SIM_IMPROVED = 1,
  ALIGN_SIM_DEGRADED = 2,
  ALIGN_SIM_WIRELESS = 3,
  ALIGN_SIM_WIRELESS_DEGRADED = 4,
  ALIGN_SIM_WIRELESS_SCAN = 5,
  ALIGN_MEASURE_BASELINE = 6,
  ALIGN_SIM_SEARCH = 7,
} AlignSimMode;

static const struct
{
  DriveTestMotion motion;
  int32_t rx_current_ma;
} align_scan_probes[] = {
  { DRIVE_TEST_FORWARD_DISTANCE, 290 },
  { DRIVE_TEST_BACKWARD_DISTANCE, ALIGN_SIM_DEGRADED_MA },
  { DRIVE_TEST_LEFT_DISTANCE, 340 },
  { DRIVE_TEST_RIGHT_DISTANCE, ALIGN_SIM_IMPROVED_MA },
};
enum { ALIGN_SCAN_DIRECTION_COUNT = sizeof(align_scan_probes) / sizeof(align_scan_probes[0]) };
static volatile uint8_t align_scan_completed_count;
/* STRAIGHT indicates that the baseline is still the best position. */
static volatile DriveTestMotion align_scan_best_motion;
static volatile float align_scan_best_pct;
static float align_scan_best_distance_mm;

/* Debugger settings for the next repeated search. Efficiencies are in percent. */
static volatile float align_target_pct = 80.0f;
static volatile float align_tolerance_pct = 2.0f;
static volatile float align_sim_peak_pct = 80.0f;
static volatile float align_search_step_mm;
static volatile uint8_t align_search_round;
static volatile uint8_t align_sim_charge_requested;
static float align_search_stop_pct;
static float align_search_peak_pct;
static float align_search_origin_forward_mm;
static float align_search_origin_left_mm;

static volatile AlignSessionState align_session_state = ALIGN_SESSION_IDLE;
/* Debugger: the selected method takes effect on the next B1 session. */
static volatile AlignMethod align_method = ALIGN_METHOD_VBUS;
static AlignMethod align_session_method = ALIGN_METHOD_VBUS;
static uint8_t align_wireless_session;
static AlignSimMode align_session_mode;
static volatile uint16_t align_baseline_vbus_mv;
static volatile uint16_t align_candidate_vbus_mv;
/* Set to 0 before B1 to use the BQ25798. Mock voltage takes precedence. */
static volatile uint8_t align_vbus_adc_enable = 1U;
static volatile bool align_vbus_adc_active;
static volatile uint16_t rx_vbus_adc_raw;
static volatile uint16_t rx_vbus_adc_mv;
static volatile uint8_t rx_vbus_adc_hal_status = 0xFFU;
static HAL_StatusTypeDef rx_vbus_adc_calibration_status;
static volatile uint16_t battery_adc_raw;
static volatile uint16_t battery_adc_mv;
static volatile uint8_t battery_adc_hal_status = 0xFFU;
static HAL_StatusTypeDef battery_adc_calibration_status;
typedef enum
{
  RX_CHARGE_IDLE,
  RX_CHARGE_WAITING,
  RX_CHARGE_RELAY_SETTLING,
  RX_CHARGE_RELAY_READY,
} RxChargeState;

static volatile RxChargeState rx_charge_state;
static uint16_t rx_charge_token;
static uint32_t rx_charge_last_allow_ms;
static uint32_t rx_charge_last_query_ms;
static uint32_t rx_charge_relay_started_ms;
/* Set to 1 before B1 to use encoder-based mock voltage with the charger PCB disconnected. */
static volatile uint8_t align_vbus_mock_enable;
static volatile bool align_vbus_mock_active;
static float align_vbus_mock_start_forward_mm;
static float align_vbus_mock_start_left_mm;
/* Select 0 for stationary, 1 for forward, 2 for a four-direction scan, or 3 for a repeated search. */
static volatile uint8_t align_vbus_probe_enable = 3U;
static volatile uint16_t align_vbus_min_improvement_mv;
/* Repeated search settings. A zero target disables early stopping by voltage. */
static volatile uint16_t align_vbus_search_target_mv = 13000U;
static volatile uint16_t align_vbus_search_min_improvement_mv = ALIGN_VBUS_SEARCH_DEFAULT_IMPROVEMENT_MV;
static volatile float align_vbus_search_step_mm;
static volatile uint8_t align_vbus_accepted_count;
static volatile uint16_t align_vbus_candidates_mv[ALIGN_SCAN_DIRECTION_COUNT];
static volatile uint8_t align_vbus_probe_count;
/* DRIVE_TEST_STRAIGHT indicates that the baseline was kept. */
static volatile DriveTestMotion align_vbus_best_motion;
static volatile uint16_t align_vbus_best_mv;
static uint8_t align_vbus_probe_limit;
static bool align_vbus_search_active;
static uint16_t align_vbus_session_target_mv;
static uint16_t align_vbus_session_min_improvement_mv;
static uint8_t align_vbus_preferred_direction;
static uint8_t align_vbus_direction;
static uint8_t align_vbus_rejected_directions;
static uint8_t align_vbus_sample_count;
static uint32_t align_vbus_sample_sum_mv;
static uint16_t align_vbus_sample_min_mv;
static bool align_vbus_report_pending;
static uint32_t align_vbus_finished_ms;
static Nrf24AlignmentOutcome align_vbus_outcome;
static float align_vbus_origin_forward_mm;
static float align_vbus_origin_left_mm;
static volatile uint32_t align_baseline_tx_mw;
static volatile int32_t align_baseline_rx_mw;
static volatile uint8_t align_baseline_rx_status = 0xFFU;
static volatile uint8_t align_candidate_rx_status = 0xFFU;
static Bq25798InputSample align_rx_sample;
static volatile uint8_t *align_pending_rx_status;
static volatile uint32_t align_candidate_tx_mw;
/* Debugger: select the test mode, then press B1. */
static volatile AlignSimMode align_sim_mode = ALIGN_SIM_OFF;
static int32_t align_sim_candidate_ma;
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
static volatile float align_baseline_pct;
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
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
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

static float Align_CalculateEfficiencyPct(uint32_t tx_mv, uint32_t tx_ma,
                                          uint32_t rx_mv, int32_t rx_ma)
{
  const float tx_power_uw = (float)tx_mv * (float)tx_ma;
  if (tx_power_uw == 0.0f || rx_ma < 0)
  {
    return NAN;
  }

  const float rx_power_uw = (float)rx_mv * (float)rx_ma;
  return (rx_power_uw / tx_power_uw) * 100.0f;
}

static void Align_BeginProbeMove(uint32_t now_ms, DriveTestMotion motion,
                                 float rpm, float distance_mm)
{
  if (lf_target_rpm_cmd != 0.0f || lr_target_rpm_cmd != 0.0f ||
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

  align_move_rpm = rpm;
  Drive_ApplyTestMotion(motion, align_move_rpm, distance_mm);
  align_phase_started_ms = now_ms;
  align_test_state = drive_distance_active ? ALIGN_TEST_MOVING_OUT : ALIGN_TEST_ABORTED;
}

static void Align_StartProbe(uint32_t now_ms, DriveTestMotion motion,
                             float rpm, float distance_mm, float baseline_pct)
{
  if (!(baseline_pct >= 0.0f && baseline_pct <= 100.0f))
  {
    align_test_state = ALIGN_TEST_ABORTED;
    return;
  }
  Align_BeginProbeMove(now_ms, motion, rpm, distance_mm);
  if (align_test_state == ALIGN_TEST_MOVING_OUT)
  {
    align_baseline_pct = baseline_pct;
  }
}

static float Align_ProbeTravelFromMm(float origin_mm)
{
  const float position_mm = drive_distance_is_lateral ? drive_left_mm : drive_forward_mm;
  const float traveled_mm = position_mm - origin_mm;
  return (drive_distance_target_mm > 0.0f) ? traveled_mm : -traveled_mm;
}

static void Align_StartReturn(uint32_t now_ms, float distance_mm)
{
  Drive_ApplyTestMotion(align_return_motion, align_move_rpm, distance_mm);
  align_phase_started_ms = now_ms;
  align_test_state = drive_distance_active ? ALIGN_TEST_RETURNING : ALIGN_TEST_ABORTED;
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

        Align_StartReturn(now_ms, Align_ProbeTravelFromMm(drive_distance_start_mm));
      }
      break;

    default:
      break;
  }
}

static void Align_StartSimProbe(uint32_t now_ms, DriveTestMotion motion, float baseline_pct)
{
  Align_StartProbe(now_ms, motion, ALIGN_PROBE_RPM, ALIGN_PROBE_DISTANCE_MM, baseline_pct);
  align_session_state = (align_test_state == ALIGN_TEST_MOVING_OUT)
                          ? ALIGN_SESSION_PROBE_MOVE : ALIGN_SESSION_ABORTED;
}

static void Align_RecordScanCandidate(uint32_t now_ms, float candidate_pct)
{
  const float travel_mm = Align_ProbeTravelFromMm(drive_distance_start_mm);
  Align_StartReturn(now_ms, travel_mm);
  if (align_test_state == ALIGN_TEST_RETURNING)
  {
    if (candidate_pct > align_scan_best_pct)
    {
      align_scan_best_pct = candidate_pct;
      align_scan_best_motion = align_scan_probes[align_scan_completed_count].motion;
      align_scan_best_distance_mm = travel_mm;
    }
    align_scan_completed_count++;
  }
}

static void Align_AdvanceScan(uint32_t now_ms, float distance_mm)
{
  if (align_scan_completed_count < ALIGN_SCAN_DIRECTION_COUNT)
  {
    Align_StartProbe(now_ms, align_scan_probes[align_scan_completed_count].motion,
                     ALIGN_PROBE_RPM, distance_mm, align_baseline_pct);
    align_session_state = (align_test_state == ALIGN_TEST_MOVING_OUT)
                            ? ALIGN_SESSION_PROBE_MOVE : ALIGN_SESSION_ABORTED;
  }
  else if (align_scan_best_distance_mm > 0.0f)
  {
    Align_StartProbe(now_ms, align_scan_best_motion, ALIGN_PROBE_RPM,
                     align_scan_best_distance_mm, align_baseline_pct);
    align_session_state = (align_test_state == ALIGN_TEST_MOVING_OUT)
                            ? ALIGN_SESSION_MOVE_TO_BEST : ALIGN_SESSION_ABORTED;
  }
  else
  {
    align_session_state = ALIGN_SESSION_DONE;
  }
}

static float Align_SimPositionEfficiency(void)
{
  /* The simulated coil center is 75 mm forward and 50 mm left of the start. */
  const float forward_error_mm = drive_forward_mm - align_search_origin_forward_mm - 75.0f;
  const float left_error_mm = drive_left_mm - align_search_origin_left_mm - 50.0f;
  const float penalty_pct = 0.004f * (forward_error_mm * forward_error_mm +
                                     left_error_mm * left_error_mm);
  return fmaxf(0.0f, align_search_peak_pct - penalty_pct);
}

static void Align_AcceptSimPosition(float efficiency_pct)
{
  Drive_Stop();
  align_baseline_pct = efficiency_pct;
  align_scan_best_pct = efficiency_pct;
  align_test_state = ALIGN_TEST_ACCEPTED;
  align_session_state = ALIGN_SESSION_DONE;
  align_sim_charge_requested = 1U;
}

static void Align_StartSearchRound(uint32_t now_ms)
{
  const float efficiency_pct = Align_SimPositionEfficiency();
  align_baseline_pct = efficiency_pct;
  if (efficiency_pct >= align_search_stop_pct)
  {
    Align_AcceptSimPosition(efficiency_pct);
    return;
  }
  if (align_search_round >= ALIGN_SEARCH_MAX_ROUNDS || align_search_step_mm < ALIGN_SEARCH_MIN_STEP_MM)
  {
    align_test_state = ALIGN_TEST_IDLE;
    align_session_state = ALIGN_SESSION_TARGET_NOT_REACHED;
    return;
  }

  align_search_round++;
  align_scan_completed_count = 0U;
  align_scan_best_motion = DRIVE_TEST_STRAIGHT;
  align_scan_best_pct = efficiency_pct;
  align_scan_best_distance_mm = 0.0f;
  Align_AdvanceScan(now_ms, align_search_step_mm);
}

static void Align_UpdateSearch(uint32_t now_ms, AlignSimMode sim_mode)
{
  if (sim_mode != ALIGN_SIM_SEARCH || align_test_state == ALIGN_TEST_ABORTED ||
      (align_sim_charge_requested && !Align_WheelsStopped()))
  {
    Drive_Stop();
    align_sim_charge_requested = 0U;
    align_test_state = ALIGN_TEST_ABORTED;
    align_session_state = ALIGN_SESSION_ABORTED;
    return;
  }

  if (align_session_state == ALIGN_SESSION_PREPARING)
  {
    Drive_Stop();
    if (!Align_WheelsStopped())
    {
      align_session_phase_started_ms = now_ms;
    }
    else if (now_ms - align_session_phase_started_ms >= ALIGN_TEST_SETTLE_MS)
    {
      Align_StartSearchRound(now_ms);
    }
    return;
  }

  if (align_session_state != ALIGN_SESSION_PROBE_MOVE &&
      align_session_state != ALIGN_SESSION_MOVE_TO_BEST)
  {
    Drive_Stop();
    return;
  }

  Align_UpdateProbe(now_ms, 0U, 0.0f);
  if (align_test_state == ALIGN_TEST_WAIT_SAMPLE)
  {
    if (!Align_WheelsStopped())
    {
      align_phase_started_ms = now_ms;
      align_test_state = ALIGN_TEST_SETTLING;
    }
    else if (align_session_state == ALIGN_SESSION_MOVE_TO_BEST)
    {
      Align_StartSearchRound(now_ms);
    }
    else
    {
      align_sim_candidate_pct = Align_SimPositionEfficiency();
      if (align_sim_candidate_pct >= align_search_stop_pct)
      {
        Align_AcceptSimPosition(align_sim_candidate_pct);
      }
      else
      {
        Align_RecordScanCandidate(now_ms, align_sim_candidate_pct);
      }
    }
  }
  else if (align_test_state == ALIGN_TEST_RETURNED)
  {
    Align_AdvanceScan(now_ms, align_search_step_mm);
    if (align_session_state == ALIGN_SESSION_DONE)
    {
      align_search_step_mm *= 0.5f;
      align_session_phase_started_ms = now_ms;
      align_session_state = ALIGN_SESSION_PREPARING;
    }
  }

  if (align_test_state == ALIGN_TEST_ABORTED)
  {
    align_session_state = ALIGN_SESSION_ABORTED;
  }
}

static bool Align_StartRxSample(volatile uint8_t *sample_status)
{
  const HAL_StatusTypeDef status = Bq25798_StartInputSample(&hi2c1);
  *sample_status = (status == HAL_OK) ? HAL_BUSY : (uint8_t)status;
  if (status == HAL_OK)
  {
    align_pending_rx_status = sample_status;
  }
  return status == HAL_OK;
}

static HAL_StatusTypeDef VoltageAdc_ReadRaw(ADC_HandleTypeDef *adc,
                                          HAL_StatusTypeDef calibration_status,
                                          uint32_t *raw)
{
  *raw = 0U;
  if (calibration_status != HAL_OK)
  {
    return calibration_status;
  }

  HAL_StatusTypeDef status = HAL_ADC_Start(adc);
  if (status != HAL_OK)
  {
    return status;
  }

  status = HAL_ADC_PollForConversion(adc, VOLTAGE_ADC_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    *raw = HAL_ADC_GetValue(adc);
  }
  const HAL_StatusTypeDef stop_status = HAL_ADC_Stop(adc);

  if (status != HAL_OK)
  {
    return status;
  }
  if (stop_status != HAL_OK)
  {
    return stop_status;
  }
  return (*raw < VOLTAGE_ADC_MAX_COUNTS) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef RxVbusAdc_Read(void)
{
  uint32_t raw;
  const HAL_StatusTypeDef status = VoltageAdc_ReadRaw(&hadc1, rx_vbus_adc_calibration_status, &raw);
  const uint32_t scale_denominator = VOLTAGE_ADC_MAX_COUNTS * RX_VBUS_DIVIDER_LOWER_KOHM;
  rx_vbus_adc_raw = (uint16_t)raw;
  rx_vbus_adc_mv = (status == HAL_OK)
                     ? (uint16_t)((raw * VOLTAGE_ADC_VREF_MV * RX_VBUS_DIVIDER_TOTAL_KOHM +
                                   scale_denominator / 2U) / scale_denominator)
                     : 0U;
  rx_vbus_adc_hal_status = (uint8_t)status;
  return status;
}

static void BatteryAdc_UpdatePreview(void)
{
  uint32_t raw;
  const HAL_StatusTypeDef status = VoltageAdc_ReadRaw(&hadc2, battery_adc_calibration_status, &raw);
  battery_adc_raw = (uint16_t)raw;
  battery_adc_mv = (status == HAL_OK)
                     ? (uint16_t)((raw * VOLTAGE_ADC_VREF_MV * BATTERY_DIVIDER_GAIN +
                                   VOLTAGE_ADC_MAX_COUNTS / 2U) / VOLTAGE_ADC_MAX_COUNTS)
                     : 0U;
  battery_adc_hal_status = (uint8_t)status;
}

static bool Align_StartVbusSample(volatile uint8_t *sample_status)
{
  if (align_vbus_adc_active)
  {
    const HAL_StatusTypeDef status = RxVbusAdc_Read();
    /* A zero ADC reading is visible in preview but cannot guide a move. */
    *sample_status = (status == HAL_OK && rx_vbus_adc_raw == 0U) ? HAL_ERROR : (uint8_t)status;
    if (*sample_status != HAL_OK)
    {
      return false;
    }
    align_rx_sample = (Bq25798InputSample){ .vbus_mv = rx_vbus_adc_mv };
    return true;
  }

  if (!align_vbus_mock_active)
  {
    return Align_StartRxSample(sample_status);
  }

  const float forward_error_mm = drive_forward_mm - align_vbus_mock_start_forward_mm;
  const float left_error_mm = drive_left_mm - align_vbus_mock_start_left_mm - ALIGN_VBUS_MOCK_CENTER_LEFT_MM;
  const float distance_squared_mm2 = forward_error_mm * forward_error_mm + left_error_mm * left_error_mm;
  const float mock_mv = ALIGN_VBUS_MOCK_PEAK_MV - ALIGN_VBUS_MOCK_PENALTY_MV_PER_MM2 * distance_squared_mm2;
  align_rx_sample = (Bq25798InputSample){ .vbus_mv = (uint16_t)fmaxf(0.0f, mock_mv) };
  *sample_status = HAL_OK;
  return true;
}

static void Align_PollRxSample(void)
{
  volatile uint8_t *sample_status = align_pending_rx_status;
  if (sample_status == NULL)
  {
    return;
  }

  Bq25798InputSample sample;
  const HAL_StatusTypeDef status = Bq25798_TakeInputSample(&sample);
  if (status == HAL_BUSY)
  {
    return;
  }
  align_pending_rx_status = NULL;

  /* Release the ADC result even if the session was interrupted. */
  const bool vbus_method = align_session_method == ALIGN_METHOD_VBUS;
  const bool use_sample = (sample_status == &align_baseline_rx_status &&
                           align_session_state == ALIGN_SESSION_WAIT_BASELINE &&
                           (vbus_method || align_session_mode == ALIGN_MEASURE_BASELINE)) ||
                          (sample_status == &align_candidate_rx_status && vbus_method &&
                           align_session_state == ALIGN_SESSION_WAIT_CANDIDATE);
  *sample_status = use_sample ? (uint8_t)status : 0xFFU;
  if (use_sample && status == HAL_OK)
  {
    align_rx_sample = sample;
    if (!vbus_method)
    {
      align_baseline_rx_mw = (int32_t)sample.vbus_mv * sample.ibus_ma / 1000;
    }
  }
}

static bool Align_VbusIsActive(void)
{
  return align_session_method == ALIGN_METHOD_VBUS &&
         (align_session_state == ALIGN_SESSION_PREPARING || align_session_state == ALIGN_SESSION_WAIT_BASELINE ||
          align_session_state == ALIGN_SESSION_PROBE_MOVE || align_session_state == ALIGN_SESSION_WAIT_CANDIDATE);
}

static void Align_AbortVbus(void)
{
  Drive_Stop();
  align_test_state = ALIGN_TEST_ABORTED;
  align_session_state = ALIGN_SESSION_ABORTED;
}

static void Align_FinishVbusScan(void)
{
  uint16_t best_mv = align_baseline_vbus_mv;
  DriveTestMotion best_motion = DRIVE_TEST_STRAIGHT;
  const uint32_t improvement_limit_mv = (uint32_t)best_mv + align_vbus_session_min_improvement_mv;

  for (uint8_t i = 0; i < align_vbus_probe_count; ++i)
  {
    const uint16_t candidate_mv = align_vbus_candidates_mv[i];
    if (candidate_mv > best_mv && candidate_mv > improvement_limit_mv)
    {
      best_mv = candidate_mv;
      best_motion = align_scan_probes[i].motion;
    }
  }

  align_vbus_best_mv = best_mv;
  align_vbus_best_motion = best_motion;
  align_session_state = ALIGN_SESSION_DONE;
}

static void Align_ResetVbusSamples(void)
{
  align_vbus_sample_count = 0U;
  align_vbus_sample_sum_mv = 0U;
  align_vbus_sample_min_mv = UINT16_MAX;
}

static void Align_FinishVbusSearch(uint32_t now_ms, bool target_reached)
{
  Drive_Stop();
  align_session_state = (target_reached || align_vbus_session_target_mv == 0U)
                          ? ALIGN_SESSION_DONE : ALIGN_SESSION_TARGET_NOT_REACHED;
  if (!align_vbus_adc_active)
    return;

  align_vbus_outcome = NRF24_ALIGNMENT_TARGET_NOT_REACHED;
  if (target_reached)
    align_vbus_outcome = NRF24_ALIGNMENT_TARGET_REACHED;
  else if (align_vbus_session_target_mv == 0U)
    align_vbus_outcome = NRF24_ALIGNMENT_TARGET_DISABLED;

  align_vbus_finished_ms = now_ms;
  Align_ResetVbusSamples();
  align_vbus_report_pending = true;
}

static void Align_UpdateVbusReport(uint32_t now_ms)
{
  if (!align_vbus_report_pending || now_ms - align_vbus_finished_ms < ALIGN_TEST_SETTLE_MS)
    return;

  /* Take new samples at the final pose after the motor has stopped. */
  if (RxVbusAdc_Read() != HAL_OK)
  {
    align_vbus_report_pending = false;
    Nrf24Rx_SendAlignmentReport(align_vbus_outcome, 0U, false);
    return;
  }

  align_vbus_sample_sum_mv += rx_vbus_adc_mv;
  if (++align_vbus_sample_count < ALIGN_VBUS_SEARCH_SAMPLE_COUNT)
    return;

  uint16_t final_mv = (uint16_t)(align_vbus_sample_sum_mv / ALIGN_VBUS_SEARCH_SAMPLE_COUNT);
  align_vbus_report_pending = false;
  Nrf24Rx_SendAlignmentReport(align_vbus_outcome, final_mv, true);
  rx_charge_token = 0U;
  rx_charge_last_allow_ms = now_ms;
  rx_charge_last_query_ms = now_ms;
  rx_charge_state = RX_CHARGE_WAITING;
}

static void Charge_UpdateRx(uint32_t now_ms)
{
  if (rx_charge_state == RX_CHARGE_IDLE)
    return;

  Nrf24ChargeMessage reply;
  const bool have_reply = Nrf24Rx_TakeChargeReply(&reply);
  if ((have_reply && reply.state == NRF24_CHARGE_STOP) ||
      now_ms - rx_charge_last_allow_ms >= CHARGE_RX_TIMEOUT_MS)
  {
    HAL_GPIO_WritePin(CHARGE_RELAY_EN_GPIO_Port, CHARGE_RELAY_EN_Pin, GPIO_PIN_SET);
    rx_charge_state = RX_CHARGE_IDLE;
    return;
  }

  if (have_reply && reply.state == NRF24_CHARGE_ALLOW && Align_WheelsStopped())
  {
    const uint16_t difference = (uint16_t)(reply.token - rx_charge_token);
    if (rx_charge_token == 0U || (difference != 0U && difference < 0x8000U))
    {
      rx_charge_token = reply.token;
      rx_charge_last_allow_ms = now_ms;
      if (rx_charge_state == RX_CHARGE_WAITING)
      {
        HAL_GPIO_WritePin(CHARGE_RELAY_EN_GPIO_Port, CHARGE_RELAY_EN_Pin, GPIO_PIN_RESET);
        rx_charge_relay_started_ms = now_ms;
        rx_charge_state = RX_CHARGE_RELAY_SETTLING;
      }
    }
  }

  if (now_ms - rx_charge_last_query_ms < CHARGE_QUERY_PERIOD_MS)
    return;
  rx_charge_last_query_ms = now_ms;

  if (rx_charge_state == RX_CHARGE_WAITING ||
      now_ms - rx_charge_relay_started_ms < CHARGE_RELAY_SETTLE_MS)
  {
    Nrf24Rx_SendChargeRequest(NRF24_CHARGE_QUERY, 0U);
    return;
  }

  if (Align_WheelsStopped() &&
      HAL_GPIO_ReadPin(CHARGE_RELAY_EN_GPIO_Port, CHARGE_RELAY_EN_Pin) == GPIO_PIN_RESET)
  {
    if (rx_charge_state == RX_CHARGE_RELAY_SETTLING &&
        (RxVbusAdc_Read() != HAL_OK || rx_vbus_adc_raw == 0U))
      return;

    /* This confirms the GPIO level and settling time. There is no contact feedback. */
    rx_charge_state = RX_CHARGE_RELAY_READY;
    Nrf24Rx_SendChargeRequest(NRF24_CHARGE_RELAY_READY, rx_charge_token);
  }
}

static void Align_BeginNextVbusProbe(uint32_t now_ms)
{
  float step_mm = ALIGN_PROBE_DISTANCE_MM;
  if (align_vbus_search_active)
  {
    if (align_vbus_rejected_directions == ALIGN_SCAN_DIRECTION_COUNT)
    {
      if (align_vbus_search_step_mm <= ALIGN_VBUS_SEARCH_MIN_STEP_MM)
      {
        Align_FinishVbusSearch(now_ms, false);
        return;
      }
      align_vbus_search_step_mm *= 0.5f;
      align_vbus_rejected_directions = 0U;
    }
    align_vbus_direction = (align_vbus_preferred_direction + align_vbus_rejected_directions) %
                          ALIGN_SCAN_DIRECTION_COUNT;
    step_mm = align_vbus_search_step_mm;
  }
  else if (align_vbus_probe_count >= align_vbus_probe_limit)
  {
    Align_FinishVbusScan();
    return;
  }
  else
  {
    align_vbus_direction = align_vbus_probe_count;
  }

  Align_ResetVbusSamples();
  Align_BeginProbeMove(now_ms, align_scan_probes[align_vbus_direction].motion,
                       ALIGN_PROBE_RPM, step_mm);
  if (align_test_state == ALIGN_TEST_MOVING_OUT)
  {
    align_session_state = ALIGN_SESSION_PROBE_MOVE;
  }
  else
  {
    Align_AbortVbus();
  }
}

static void Align_UpdateVbus(uint32_t now_ms, uint8_t start_pressed)
{
  /* Standalone PB0 sensing does not use the BQ board or its CE_N pull-up. */
  if (start_pressed || (!align_vbus_adc_active &&
                        HAL_GPIO_ReadPin(BQ_CE_N_GPIO_Port, BQ_CE_N_Pin) != GPIO_PIN_SET))
  {
    Align_AbortVbus();
    return;
  }

  if (align_session_state == ALIGN_SESSION_PREPARING)
  {
    Drive_Stop();
    if (!Align_WheelsStopped())
    {
      align_session_phase_started_ms = now_ms;
    }
    else if (now_ms - align_session_phase_started_ms >= ALIGN_TEST_SETTLE_MS)
    {
      if (align_vbus_mock_active)
      {
        align_vbus_mock_start_forward_mm = drive_forward_mm;
        align_vbus_mock_start_left_mm = drive_left_mm;
      }
      if (Align_StartVbusSample(&align_baseline_rx_status))
      {
        align_session_state = ALIGN_SESSION_WAIT_BASELINE;
      }
      else
      {
        Align_AbortVbus();
      }
    }
    return;
  }

  if (align_session_state == ALIGN_SESSION_PROBE_MOVE)
  {
    Align_UpdateProbe(now_ms, 0U, 0.0f);
    if (align_test_state == ALIGN_TEST_WAIT_SAMPLE)
    {
      if (Align_StartVbusSample(&align_candidate_rx_status))
      {
        align_session_state = ALIGN_SESSION_WAIT_CANDIDATE;
      }
      else
      {
        Align_AbortVbus();
      }
    }
    else if (align_test_state == ALIGN_TEST_RETURNED)
    {
      ++align_vbus_probe_count;
      if (align_vbus_search_active)
      {
        ++align_vbus_rejected_directions;
      }
      Align_BeginNextVbusProbe(now_ms);
    }
    else if (align_test_state == ALIGN_TEST_ABORTED)
    {
      Align_AbortVbus();
    }
    return;
  }

  Drive_Stop();
  if (!Align_WheelsStopped())
  {
    Align_AbortVbus();
    return;
  }
  if (align_pending_rx_status != NULL)
  {
    return;
  }

  const bool baseline = align_session_state == ALIGN_SESSION_WAIT_BASELINE;
  volatile uint8_t *status = baseline ? &align_baseline_rx_status : &align_candidate_rx_status;
  if (*status != HAL_OK)
  {
    Align_AbortVbus();
    return;
  }

  uint16_t sample_mv = align_rx_sample.vbus_mv;
  bool target_reached = false;
  if (align_vbus_search_active)
  {
    align_vbus_sample_sum_mv += sample_mv;
    if (sample_mv < align_vbus_sample_min_mv)
    {
      align_vbus_sample_min_mv = sample_mv;
    }
    if (++align_vbus_sample_count < ALIGN_VBUS_SEARCH_SAMPLE_COUNT)
    {
      if (!Align_StartVbusSample(status))
      {
        Align_AbortVbus();
      }
      return;
    }
    sample_mv = (uint16_t)(align_vbus_sample_sum_mv / ALIGN_VBUS_SEARCH_SAMPLE_COUNT);
    target_reached = align_vbus_session_target_mv != 0U &&
                     align_vbus_sample_min_mv >= align_vbus_session_target_mv;
  }

  if (baseline)
  {
    align_baseline_vbus_mv = sample_mv;
    align_vbus_origin_forward_mm = drive_forward_mm;
    align_vbus_origin_left_mm = drive_left_mm;
    if (align_vbus_search_active)
    {
      align_vbus_best_mv = sample_mv;
    }
    if (target_reached)
    {
      Align_FinishVbusSearch(now_ms, true);
    }
    else
    {
      Align_BeginNextVbusProbe(now_ms);
    }
    return;
  }

  align_candidate_vbus_mv = sample_mv;
  align_vbus_candidates_mv[align_vbus_direction] = sample_mv;
  const uint32_t improvement_limit_mv = (uint32_t)align_vbus_best_mv + align_vbus_session_min_improvement_mv;
  if (align_vbus_search_active && (target_reached || sample_mv > improvement_limit_mv))
  {
    align_vbus_best_mv = sample_mv;
    align_vbus_best_motion = align_scan_probes[align_vbus_direction].motion;
    align_vbus_origin_forward_mm = drive_forward_mm;
    align_vbus_origin_left_mm = drive_left_mm;
    align_vbus_preferred_direction = align_vbus_direction;
    align_vbus_rejected_directions = 0U;
    align_test_state = ALIGN_TEST_ACCEPTED;
    ++align_vbus_accepted_count;
    if (target_reached || align_vbus_accepted_count >= ALIGN_VBUS_SEARCH_MAX_ACCEPTED_MOVES)
    {
      Align_FinishVbusSearch(now_ms, target_reached);
    }
    else
    {
      Align_BeginNextVbusProbe(now_ms);
    }
    return;
  }

  const float origin_mm = drive_distance_is_lateral ? align_vbus_origin_left_mm : align_vbus_origin_forward_mm;
  Align_StartReturn(now_ms, Align_ProbeTravelFromMm(origin_mm));
  if (align_test_state == ALIGN_TEST_ABORTED)
  {
    Align_AbortVbus();
  }
  else
  {
    align_session_state = ALIGN_SESSION_PROBE_MOVE;
  }
}

static void Align_UpdateSession(uint32_t now_ms, uint8_t start_pressed)
{
  Align_PollRxSample();

  AlignSimMode sim_mode = align_sim_mode;
  uint8_t sim_enabled = sim_mode == ALIGN_SIM_IMPROVED || sim_mode == ALIGN_SIM_DEGRADED;
  const bool wireless_scan = align_session_mode == ALIGN_SIM_WIRELESS_SCAN;
  const bool wireless_probe = wireless_scan || align_session_mode == ALIGN_SIM_WIRELESS ||
                              align_session_mode == ALIGN_SIM_WIRELESS_DEGRADED;
  const bool measure_baseline = align_session_mode == ALIGN_MEASURE_BASELINE;
  uint8_t test_start = align_test_start;
  uint8_t test_submit = align_test_submit;
  align_test_start = 0U;
  align_test_submit = 0U;

  if (start_pressed && !Align_TestIsRunning() &&
      (align_session_state == ALIGN_SESSION_IDLE ||
       align_session_state == ALIGN_SESSION_DONE ||
       align_session_state == ALIGN_SESSION_ABORTED ||
       align_session_state == ALIGN_SESSION_TARGET_NOT_REACHED))
  {
    align_vbus_report_pending = false;
    Drive_Stop();
    align_test_state = ALIGN_TEST_IDLE;
    align_session_phase_started_ms = now_ms;
    align_session_state = ALIGN_SESSION_PREPARING;
    align_session_method = align_method;
    align_vbus_mock_active = align_session_method == ALIGN_METHOD_VBUS && align_vbus_mock_enable != 0U;
    align_vbus_adc_active = align_session_method == ALIGN_METHOD_VBUS &&
                            !align_vbus_mock_active && align_vbus_adc_enable != 0U;
    align_sim_charge_requested = 0U;
    align_baseline_vbus_mv = 0U;
    align_candidate_vbus_mv = 0U;
    align_baseline_rx_status = 0xFFU;
    align_candidate_rx_status = 0xFFU;
    if (align_session_method == ALIGN_METHOD_VBUS)
    {
      const uint8_t probe_mode = align_vbus_probe_enable;
      align_vbus_search_active = probe_mode == 3U;
      align_vbus_probe_limit = (probe_mode == 2U) ? ALIGN_SCAN_DIRECTION_COUNT : (probe_mode != 0U);
      align_vbus_probe_count = 0U;
      align_vbus_session_min_improvement_mv = align_vbus_search_active ? align_vbus_search_min_improvement_mv
                                                                     : align_vbus_min_improvement_mv;
      align_vbus_session_target_mv = align_vbus_search_active ? align_vbus_search_target_mv : 0U;
      align_vbus_search_step_mm = align_vbus_search_active ? ALIGN_VBUS_SEARCH_INITIAL_STEP_MM : 0.0f;
      align_vbus_accepted_count = 0U;
      align_vbus_preferred_direction = 0U;
      align_vbus_rejected_directions = 0U;
      Align_ResetVbusSamples();
      align_vbus_best_mv = 0U;
      align_vbus_best_motion = DRIVE_TEST_STRAIGHT;
      for (uint8_t i = 0; i < ALIGN_SCAN_DIRECTION_COUNT; ++i)
      {
        align_vbus_candidates_mv[i] = 0U;
      }
      HAL_GPIO_WritePin(BQ_CE_N_GPIO_Port, BQ_CE_N_Pin, GPIO_PIN_SET);
      return;
    }
    if (align_session_method != ALIGN_METHOD_EFFICIENCY)
    {
      align_session_state = ALIGN_SESSION_ABORTED;
      return;
    }

    align_wireless_session = !sim_enabled && sim_mode != ALIGN_SIM_SEARCH;
    align_session_mode = sim_mode;
    align_baseline_tx_mw = 0U;
    align_baseline_rx_mw = 0;
    if (sim_mode == ALIGN_MEASURE_BASELINE)
    {
      align_baseline_pct = NAN;
    }
    align_candidate_tx_mw = 0U;
    align_sim_candidate_pct = 0.0f;
    align_scan_completed_count = 0U;
    align_scan_best_motion = DRIVE_TEST_STRAIGHT;
    align_scan_best_pct = 0.0f;
    align_scan_best_distance_mm = 0.0f;
    if (sim_mode == ALIGN_SIM_SEARCH)
    {
      const float target_pct = align_target_pct;
      const float tolerance_pct = align_tolerance_pct;
      align_search_peak_pct = align_sim_peak_pct;
      align_search_stop_pct = target_pct - tolerance_pct;
      align_search_round = 0U;
      align_search_step_mm = ALIGN_PROBE_DISTANCE_MM;
      align_search_origin_forward_mm = drive_forward_mm;
      align_search_origin_left_mm = drive_left_mm;
      align_baseline_pct = NAN;
      if (!(target_pct > 0.0f && target_pct <= 100.0f &&
            tolerance_pct >= 0.0f && tolerance_pct < target_pct &&
            align_search_peak_pct > 0.0f && align_search_peak_pct <= 100.0f))
      {
        align_session_state = ALIGN_SESSION_ABORTED;
      }
    }
    if (align_wireless_session)
    {
      Nrf24Rx_SendStart();
    }
    return;
  }

  if (Align_VbusIsActive())
  {
    Align_UpdateVbus(now_ms, start_pressed);
    return;
  }

  if (align_session_method == ALIGN_METHOD_EFFICIENCY && align_session_mode == ALIGN_SIM_SEARCH &&
      align_session_state != ALIGN_SESSION_IDLE)
  {
    Align_UpdateSearch(now_ms, sim_mode);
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
      if (align_wireless_session)
      {
        const bool wait_until_stopped = wireless_probe || measure_baseline;
        if (Nrf24Rx_StartFailed() ||
            (wait_until_stopped && sim_mode != align_session_mode) ||
            (measure_baseline && align_session_state == ALIGN_SESSION_WAIT_BASELINE &&
             !Align_WheelsStopped()))
        {
          align_session_state = ALIGN_SESSION_ABORTED;
          break;
        }

        if (align_session_state == ALIGN_SESSION_PREPARING)
        {
          if (wait_until_stopped && !Align_WheelsStopped())
            align_session_phase_started_ms = now_ms;

          if (Nrf24Rx_StartReady() &&
              (!wait_until_stopped ||
               now_ms - align_session_phase_started_ms >= ALIGN_TEST_SETTLE_MS))
          {
            if (measure_baseline && !Align_StartRxSample(&align_baseline_rx_status))
            {
              align_session_state = ALIGN_SESSION_ABORTED;
              break;
            }
            Nrf24Rx_RequestSample();
            align_session_state = ALIGN_SESSION_WAIT_BASELINE;
          }
        }
        else
        {
          if (measure_baseline && align_baseline_rx_status != HAL_OK &&
              align_pending_rx_status == NULL)
          {
            align_session_state = ALIGN_SESSION_ABORTED;
            break;
          }
          Nrf24PowerSample sample;
          if (Nrf24Rx_GetSessionSample(&sample))
          {
            align_baseline_tx_mw = sample.pin_mw;
            if (measure_baseline && align_baseline_rx_status == HAL_OK)
            {
              align_baseline_pct = Align_CalculateEfficiencyPct(
                  sample.vin_mv, sample.iin_ma,
                  align_rx_sample.vbus_mv, align_rx_sample.ibus_ma);
              align_session_state = isfinite(align_baseline_pct)
                                      ? ALIGN_SESSION_DONE : ALIGN_SESSION_ABORTED;
            }
            else if (wireless_probe)
            {
              const float baseline_pct = Align_CalculateEfficiencyPct(
                  sample.vin_mv, sample.iin_ma, ALIGN_SIM_RX_MV, ALIGN_SIM_BASELINE_MA);
              if (wireless_scan)
              {
                align_scan_best_pct = baseline_pct;
                Align_StartSimProbe(now_ms, align_scan_probes[0].motion, baseline_pct);
              }
              else
              {
                Align_StartSimProbe(now_ms, DRIVE_TEST_FORWARD_DISTANCE, baseline_pct);
              }
            }
          }
        }
        break;
      }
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
        align_sim_candidate_ma = (sim_mode == ALIGN_SIM_IMPROVED)
                                   ? ALIGN_SIM_IMPROVED_MA : ALIGN_SIM_DEGRADED_MA;
        const float baseline_pct = Align_CalculateEfficiencyPct(
            ALIGN_SIM_TX_MV, ALIGN_SIM_TX_MA, ALIGN_SIM_RX_MV, ALIGN_SIM_BASELINE_MA);
        Align_StartSimProbe(now_ms, DRIVE_TEST_FORWARD_DISTANCE, baseline_pct);
      }
      break;

    case ALIGN_SESSION_PROBE_MOVE:
    case ALIGN_SESSION_WAIT_CANDIDATE:
      if (wireless_probe && sim_mode == align_session_mode)
      {
        if (align_test_state != ALIGN_TEST_WAIT_SAMPLE)
        {
          Align_UpdateProbe(now_ms, 0U, 0.0f);
        }
        else if (!Align_WheelsStopped() || Nrf24Rx_StartFailed())
        {
          Drive_Stop();
          align_test_state = ALIGN_TEST_ABORTED;
        }
        else if (align_session_state == ALIGN_SESSION_PROBE_MOVE)
        {
          Nrf24Rx_RequestSample();
          align_session_state = ALIGN_SESSION_WAIT_CANDIDATE;
        }
        else
        {
          Nrf24PowerSample sample;
          if (Nrf24Rx_GetSessionSample(&sample))
          {
            align_candidate_tx_mw = sample.pin_mw;
            int32_t candidate_ma = (sim_mode == ALIGN_SIM_WIRELESS_DEGRADED)
                                     ? ALIGN_SIM_DEGRADED_MA : ALIGN_SIM_IMPROVED_MA;
            if (wireless_scan)
            {
              candidate_ma = align_scan_probes[align_scan_completed_count].rx_current_ma;
            }
            align_sim_candidate_pct = Align_CalculateEfficiencyPct(
                sample.vin_mv, sample.iin_ma, ALIGN_SIM_RX_MV, candidate_ma);
            if (!(align_sim_candidate_pct >= 0.0f && align_sim_candidate_pct <= 100.0f))
            {
              Drive_Stop();
              align_test_state = ALIGN_TEST_ABORTED;
            }
            else
            {
              if (wireless_scan)
              {
                Align_RecordScanCandidate(now_ms, align_sim_candidate_pct);
              }
              else
              {
                Align_UpdateProbe(now_ms, 1U, align_sim_candidate_pct);
              }
              align_session_state = ALIGN_SESSION_PROBE_MOVE;
            }
          }
        }
      }
      else if (!wireless_probe && sim_enabled)
      {
        uint8_t sample_ready = (align_test_state == ALIGN_TEST_WAIT_SAMPLE);
        if (sample_ready)
        {
          align_sim_candidate_pct = Align_CalculateEfficiencyPct(
              ALIGN_SIM_TX_MV, ALIGN_SIM_TX_MA, ALIGN_SIM_RX_MV, align_sim_candidate_ma);
        }
        Align_UpdateProbe(now_ms, sample_ready, align_sim_candidate_pct);
      }
      else
      {
        Drive_Stop();
        align_test_state = ALIGN_TEST_ABORTED;
      }
      if (wireless_scan && align_test_state == ALIGN_TEST_RETURNED)
      {
        Align_AdvanceScan(now_ms, ALIGN_PROBE_DISTANCE_MM);
      }
      else if (align_test_state == ALIGN_TEST_ACCEPTED || align_test_state == ALIGN_TEST_RETURNED)
      {
        align_session_state = ALIGN_SESSION_DONE;
      }
      else if (align_test_state == ALIGN_TEST_ABORTED)
      {
        align_session_state = ALIGN_SESSION_ABORTED;
      }
      break;

    case ALIGN_SESSION_MOVE_TO_BEST:
      if (sim_mode != align_session_mode)
      {
        Drive_Stop();
        align_test_state = ALIGN_TEST_ABORTED;
      }
      Align_UpdateProbe(now_ms, 0U, 0.0f);
      if (align_test_state == ALIGN_TEST_WAIT_SAMPLE)
      {
        align_test_state = ALIGN_TEST_ACCEPTED;
        align_session_state = ALIGN_SESSION_DONE;
      }
      else if (align_test_state == ALIGN_TEST_ABORTED)
      {
        align_session_state = ALIGN_SESSION_ABORTED;
      }
      break;

    case ALIGN_SESSION_DONE:
    case ALIGN_SESSION_ABORTED:
    case ALIGN_SESSION_TARGET_NOT_REACHED:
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
  MX_ADC1_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
  rx_vbus_adc_calibration_status = HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  battery_adc_calibration_status = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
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
  uint32_t last_vbus_preview_ms = last_control_ms;
  uint32_t last_battery_preview_ms = last_control_ms;
  /* A button held at startup must be released before it can start a session. */
  align_button_sample = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
  align_button_stable = align_button_sample;
  align_button_changed_ms = last_control_ms;

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (!Align_VbusIsActive())
    {
      Nrf24RxTest_HandleRequest();
    }
    /* Finish an outstanding BQ25798 sample even if B1 selected another source next. */
    if ((!align_vbus_mock_active && !align_vbus_adc_active) ||
        !Align_VbusIsActive() || align_pending_rx_status != NULL)
    {
      Bq25798_HandleReadRequest(&hi2c1);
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

      const bool charge_locks_drive = rx_charge_state != RX_CHARGE_IDLE;
      if (charge_locks_drive)
      {
        Drive_Stop();
        drive_test_apply = 0U;
      }
      uint8_t manual_request = drive_test_apply;
      if (manual_request != 0U)
      {
        align_vbus_report_pending = false;
        align_sim_charge_requested = 0U;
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

      if (!charge_locks_drive && manual_request == 0U)
      {
        Align_UpdateSession(now_ms, start_pressed);
        Align_UpdateVbusReport(now_ms);
      }

      Charge_UpdateRx(now_ms);

      lf.target_rpm = lf_target_rpm_cmd;
      Wheel_ControlSpeed(&lf, lf_kp, lf_ki);
      lr.target_rpm = lr_target_rpm_cmd;
      Wheel_ControlSpeed(&lr, lr_kp, lr_ki);
      rf.target_rpm = rf_target_rpm_cmd;
      Wheel_ControlSpeed(&rf, rf_kp, rf_ki);
      rr.target_rpm = rr_target_rpm_cmd;
      Wheel_ControlSpeed(&rr, rr_kp, rr_ki);

      if (!Align_VbusIsActive())
      {
        Nrf24RxTest_Poll();
        if (align_session_state == ALIGN_SESSION_IDLE && !Align_TestIsRunning() &&
            align_method == ALIGN_METHOD_VBUS && align_vbus_adc_enable != 0U &&
            align_vbus_mock_enable == 0U &&
            now_ms - last_vbus_preview_ms >= RX_VBUS_ADC_PREVIEW_PERIOD_MS)
        {
          last_vbus_preview_ms = now_ms;
          (void)RxVbusAdc_Read();
        }
      }

      if (now_ms - last_battery_preview_ms >= BATTERY_ADC_PREVIEW_PERIOD_MS)
      {
        last_battery_preview_ms = now_ms;
        BatteryAdc_UpdatePreview();
      }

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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_17;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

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
  HAL_GPIO_WritePin(GPIOC, BQ_CE_N_Pin|CHARGE_RELAY_EN_Pin, GPIO_PIN_SET);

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

  /*Configure GPIO pins : BQ_CE_N_Pin CHARGE_RELAY_EN_Pin */
  GPIO_InitStruct.Pin = BQ_CE_N_Pin|CHARGE_RELAY_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
