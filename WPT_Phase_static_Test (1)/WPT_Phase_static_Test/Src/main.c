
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
#include "hrtim.h"
#include "gpio.h"
#include "spi.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "wpt_start_receiver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define PWM_PERIOD          54400U
#define PWM_HALF_PERIOD     27200U

#define PHI_START           15.0f
#define PHI_TARGET          140.0f
#define PHI_STEP            0.1f

#define PHI_INTERVAL_MS     10U
#define BUTTON_DEBOUNCE_MS  200U
#define CHARGE_MIN_RX_VBUS_MV 9000U
#define CHARGE_REPORT_TIMEOUT_MS 1500U
/* The Rx keeps the relay closed longer than this on loss of communication. */
#define CHARGE_TX_TIMEOUT_MS 500U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */

static Nrf24Link nrf_link;
static volatile bool tx_charge_voltage_ok;
static volatile bool tx_charge_relay_ready;
static uint32_t tx_charge_sequence;
static uint32_t tx_charge_report_ms;
static uint32_t tx_charge_permit_ms;
static uint16_t tx_charge_token;

float phi = PHI_START;

uint32_t cmp1;
uint32_t cmp2;

uint32_t last_update_tick = 0;

// Interrupt request flags
volatile uint8_t stop_request = 0;

// Button control
volatile uint8_t button_count = 0;
volatile uint8_t button_ready = 0;

uint32_t last_button_tick = 0;

// Soft-start status
uint8_t softstart_active = 0;
uint8_t softstart_done = 0;

// Charging termination status
uint8_t charge_stopped = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);

/* USER CODE BEGIN PFP */

static void Set_Phase(float phase);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static bool NRF_SpiTransfer(void *context, uint8_t *tx, uint8_t *rx, size_t size)
{
    HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(context, tx, rx, (uint16_t)size, 5U);
    HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

static void NRF_SetCe(void *context, bool high)
{
    (void)context;
    HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void NRF_DelayUs(void *context, uint32_t us)
{
    (void)context;
    const uint32_t cycles = (SystemCoreClock / 1000000U) * us;
    const uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

static uint32_t NRF_NowMs(void *context)
{
    (void)context;
    return HAL_GetTick();
}

static const Nrf24Bus nrf_bus = {
    .context = &hspi2,
    .transfer = NRF_SpiTransfer,
    .set_ce = NRF_SetCe,
    .delay_us = NRF_DelayUs,
    .now_ms = NRF_NowMs,
};

static void Set_Phase(float phase)
{
    // Limit phase angle
    if (phase < PHI_START)
    {
        phase = PHI_START;
    }

    if (phase > PHI_TARGET)
    {
        phase = PHI_TARGET;
    }

    // Calculate Timer B compare values
    cmp1 = (uint32_t)(
        (float)PWM_PERIOD * phase / 360.0f + 0.5f
    );

    cmp2 = cmp1 + PWM_HALF_PERIOD;

    // Temporarily disable Timer B register updates
    SET_BIT(
        hhrtim1.Instance->sCommonRegs.CR1,
        HRTIM_CR1_TBUDIS
    );

    // Update Timer B CMP1
    __HAL_HRTIM_SETCOMPARE(
        &hhrtim1,
        HRTIM_TIMERINDEX_TIMER_B,
        HRTIM_COMPAREUNIT_1,
        cmp1
    );

    // Update Timer B CMP2
    __HAL_HRTIM_SETCOMPARE(
        &hhrtim1,
        HRTIM_TIMERINDEX_TIMER_B,
        HRTIM_COMPAREUNIT_2,
        cmp2
    );

    // Re-enable Timer B register updates
    CLEAR_BIT(
        hhrtim1.Instance->sCommonRegs.CR1,
        HRTIM_CR1_TBUDIS
    );
}

static void Charge_StopTx(void)
{
    HAL_GPIO_WritePin(Inv_SD_GPIO_Port, Inv_SD_Pin, GPIO_PIN_RESET);
    softstart_active = 0;
    softstart_done = 1;
    charge_stopped = 1;
    button_count = 2;
    stop_request = 0;
    tx_charge_voltage_ok = false;
    tx_charge_relay_ready = false;
    tx_charge_token = 0U;

    phi = PHI_START;
    Set_Phase(phi);
    BSP_LED_Off(LED_GREEN);
    if (nrf_link.ready && Nrf24_SetAckPayload(&nrf_link, NULL) != NRF24_OK)
    {
        nrf_link.ready = false;
    }
}

static void Charge_UpdateTx(uint32_t now_ms)
{
    if (stop_request ||
        (tx_charge_token != 0U &&
         (!nrf_link.ready || now_ms - tx_charge_permit_ms >= CHARGE_TX_TIMEOUT_MS)))
    {
        Charge_StopTx();
    }

    Nrf24AlignmentReport report;
    if (WptStartReceiver_TakeAlignmentReport(&report))
    {
        if (tx_charge_token != 0U)
        {
            Charge_StopTx();
        }
        tx_charge_sequence = report.sequence;
        tx_charge_report_ms = now_ms;
        tx_charge_voltage_ok = !charge_stopped && nrf_link.ready &&
                               report.vbus_valid && report.vbus_mv >= CHARGE_MIN_RX_VBUS_MV;
    }
    else if (!nrf_link.ready ||
             (tx_charge_token == 0U && now_ms - tx_charge_report_ms >= CHARGE_REPORT_TIMEOUT_MS))
    {
        tx_charge_voltage_ok = false;
    }

    Nrf24ChargeMessage request;
    if (!WptStartReceiver_TakeChargeRequest(&request))
    {
        return;
    }

    Nrf24ChargeMessage reply = { .sequence = request.sequence, .state = NRF24_CHARGE_STOP };
    if (!stop_request && tx_charge_voltage_ok && request.sequence == tx_charge_sequence)
    {
        if (tx_charge_token == 0U && request.state == NRF24_CHARGE_QUERY)
        {
            tx_charge_token = 1U;
            tx_charge_permit_ms = now_ms;
            button_count = 1;
        }
        else if (tx_charge_token != 0U && request.state == NRF24_CHARGE_RELAY_READY &&
                 request.token == tx_charge_token)
        {
            /* A new echo proves the Rx received this permit. Replays cannot refresh it. */
            tx_charge_permit_ms = now_ms;
            if (++tx_charge_token == 0U)
            {
                tx_charge_token = 1U;
            }
            if (!tx_charge_relay_ready)
            {
                tx_charge_relay_ready = true;
                softstart_active = 1;
                last_update_tick = now_ms;
            }
        }

        if (tx_charge_token != 0U)
        {
            reply.token = tx_charge_token;
            reply.state = NRF24_CHARGE_ALLOW;
        }
    }

    uint8_t payload[NRF24_PAYLOAD_SIZE];
    Nrf24_EncodeCharge(&reply, payload);
    if (Nrf24_SetAckPayload(&nrf_link, payload) != NRF24_OK)
    {
        nrf_link.ready = false;
        if (tx_charge_token != 0U)
        {
            Charge_StopTx();
        }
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

    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    MX_GPIO_Init();
    MX_HRTIM1_Init();
    MX_SPI2_Init();

    /* USER CODE BEGIN 2 */

    // 1. Keep inverter disabled
    HAL_GPIO_WritePin(
        Inv_SD_GPIO_Port,
        Inv_SD_Pin,
        GPIO_PIN_RESET
    );

    // 2. Set initial alignment phase angle
    phi = PHI_START;

    Set_Phase(phi);

    // 3. Apply initial preload values
    if (HAL_HRTIM_SoftwareUpdate(
            &hhrtim1,
            HRTIM_TIMERUPDATE_MASTER |
            HRTIM_TIMERUPDATE_A |
            HRTIM_TIMERUPDATE_B
        ) != HAL_OK)
    {
        Error_Handler();
    }

    // 4. Enable PWM outputs
    if (HAL_HRTIM_WaveformOutputStart(
            &hhrtim1,
            HRTIM_OUTPUT_TA1 |
            HRTIM_OUTPUT_TB1
        ) != HAL_OK)
    {
        Error_Handler();
    }

    // 5. Start Master, Timer A and Timer B
    if (HAL_HRTIM_WaveformCounterStart(
            &hhrtim1,
            HRTIM_TIMERID_MASTER |
            HRTIM_TIMERID_TIMER_A |
            HRTIM_TIMERID_TIMER_B
        ) != HAL_OK)
    {
        Error_Handler();
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* USER CODE END 2 */

    /* Initialize LED */

    BSP_LED_Init(LED_GREEN);

    /* Initialize USER push-button */

    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

    /* Initialize COM1 port */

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

    // 6. Initialize control variables
    BSP_LED_Off(LED_GREEN);

    stop_request = 0;

    button_count = 0;

    softstart_active = 0;
    softstart_done = 0;
    charge_stopped = 0;

    // 7. Enable IR2104 gate drivers
    HAL_GPIO_WritePin(
        Inv_SD_GPIO_Port,
        Inv_SD_Pin,
        GPIO_PIN_SET
    );

    // Enable button processing after initialization
    button_ready = 1;

    // Hold the alignment phase until the Rx confirms the relay output is ready.

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */

        WptStartReceiver_Poll(&nrf_link, &nrf_bus, NULL);
        Charge_UpdateTx(HAL_GetTick());

        // 9. Maintain shutdown state
        // Restart is prohibited until MCU reset

        if (charge_stopped == 1)
        {
            continue;
        }

        // 11. Execute soft-start

        if ((softstart_active == 1) &&
            (stop_request == 0))
        {
            if ((HAL_GetTick() - last_update_tick)
                >= PHI_INTERVAL_MS)
            {
                last_update_tick = HAL_GetTick();

                // Increase phase angle
                phi += PHI_STEP;

                // Prevent target overshoot
                if (phi >= PHI_TARGET - 0.0001f)
                {
                    phi = PHI_TARGET;
                }

                // Apply new phase angle
                Set_Phase(phi);

                // 12. Check soft-start completion
                if (phi >= PHI_TARGET)
                {
                    softstart_active = 0;
                    softstart_done = 1;

                    // Charging mode
                    BSP_LED_On(LED_GREEN);
                }
            }
        }

        // Maintain final phase angle after soft-start
        // Continue polling the charge link and the stop button.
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

    HAL_PWREx_ControlVoltageScaling(
        PWR_REGULATOR_VOLTAGE_SCALE1_BOOST
    );

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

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

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_4
        ) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

// USER push-button interrupt callback

void BSP_PB_Callback(Button_TypeDef Button)
{
    if (Button != BUTTON_USER || button_ready == 0 || button_count != 1)
    {
        return;
    }

    uint32_t current_tick = HAL_GetTick();

    // Button debounce
    if (current_tick - last_button_tick < BUTTON_DEBOUNCE_MS)
    {
        return;
    }

    last_button_tick = current_tick;

    button_count = 2;
    HAL_GPIO_WritePin(Inv_SD_GPIO_Port, Inv_SD_Pin, GPIO_PIN_RESET);
    stop_request = 1;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */

void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */

    // Immediately disable inverter
    HAL_GPIO_WritePin(
        Inv_SD_GPIO_Port,
        Inv_SD_Pin,
        GPIO_PIN_RESET
    );

    __disable_irq();

    while (1)
    {

    }

    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */

    /* USER CODE END 6 */
}

#endif /* USE_FULL_ASSERT */
