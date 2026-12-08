#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include "queue.h"
#include "task.h"
#include "FreeRTOS.h"
#include "semphr.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Timing Task */
#define MIN_GREEN_TIME_MS        2000
#define GREEN_TIME_MS            15000
#define YELLOW_TIME_MS           4000
#define ALL_RED_TIME_MS          3000
#define PED_WALK_DURATION_MS     10000
#define AMB_FLASH_DURATION_MS    10000
#define FLASH_HALF_PERIOD_MS     500
#define BUZZER_ON_MS             2000
#define BUZZER_OFF_MS            1000

/* North traffic light */
#define N_RED_PORT       GPIOC
#define N_RED_PIN        GPIO_PIN_7
#define N_YELLOW_PORT    GPIOA
#define N_YELLOW_PIN     GPIO_PIN_9
#define N_GREEN_PORT     GPIOA
#define N_GREEN_PIN      GPIO_PIN_8

/* South traffic light */
#define S_RED_PORT       GPIOB
#define S_RED_PIN        GPIO_PIN_5
#define S_YELLOW_PORT    GPIOB
#define S_YELLOW_PIN     GPIO_PIN_6
#define S_GREEN_PORT     GPIOA
#define S_GREEN_PIN      GPIO_PIN_10

/* East traffic light */
#define E_RED_PORT       GPIOA
#define E_RED_PIN        GPIO_PIN_0
#define E_YELLOW_PORT    GPIOA
#define E_YELLOW_PIN     GPIO_PIN_1
#define E_GREEN_PORT     GPIOA
#define E_GREEN_PIN      GPIO_PIN_4

/* West traffic light */
#define W_RED_PORT       GPIOB
#define W_RED_PIN        GPIO_PIN_0
#define W_YELLOW_PORT    GPIOC
#define W_YELLOW_PIN     GPIO_PIN_1
#define W_GREEN_PORT     GPIOC
#define W_GREEN_PIN      GPIO_PIN_0

/* Pedestrian Light */
#define NE_WHITE_PORT     GPIOB
#define NE_WHITE_PIN      GPIO_PIN_8
#define SE_WHITE_PORT     GPIOB
#define SE_WHITE_PIN      GPIO_PIN_9

#define SW_WHITE_PORT     GPIOA
#define SW_WHITE_PIN      GPIO_PIN_6
#define NW_WHITE_PORT     GPIOB
#define NW_WHITE_PIN      GPIO_PIN_4

/* Buzzer Port (D3 / PB3) */
#define BUZZER_PORT       GPIOB
#define BUZZER_PIN        GPIO_PIN_3

/* Button Port (PB10 / Arduino D6) */
#define PED_BUTTON_PORT   GPIOB
#define PED_BUTTON_PIN    GPIO_PIN_10
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
typedef enum {
	STATE_NS_GREEN = 0,
	STATE_NS_YELLOW,
	STATE_EW_GREEN,
	STATE_EW_YELLOW
} TrafficState;

SemaphoreHandle_t pedMutex;
SemaphoreHandle_t ambulanceMutex;
TrafficState currentState = STATE_NS_GREEN;
volatile uint32_t stateElapsedMs = 0;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart2;

osThreadId trafficLightHandle;
osThreadId PedestrainTaskHandle;
osThreadId AmbulanceTaskHandle;
/* USER CODE BEGIN PV */
volatile uint8_t pedestrian_request = 0;
volatile uint8_t emergency_active = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
void Traffic_Light_Task(void const * argument);
void Ped_Task(void const * argument);
void Emergency_Task(void const * argument);

/* USER CODE BEGIN PFP */
static void AllPedWhiteOff(void);
static void AllRedLightsSet(GPIO_PinState state);
static void BuzzerSet(GPIO_PinState state);
static uint8_t DelayWithEmergencyCheck(uint32_t total_ms);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void AllPedWhiteOff(void) {
	HAL_GPIO_WritePin(NE_WHITE_PORT, NE_WHITE_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(SE_WHITE_PORT, SE_WHITE_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(SW_WHITE_PORT, SW_WHITE_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(NW_WHITE_PORT, NW_WHITE_PIN, GPIO_PIN_RESET);
}

static void AllRedLightsSet(GPIO_PinState state) {
	HAL_GPIO_WritePin(N_RED_PORT, N_RED_PIN, state);
	HAL_GPIO_WritePin(S_RED_PORT, S_RED_PIN, state);
	HAL_GPIO_WritePin(E_RED_PORT, E_RED_PIN, state);
	HAL_GPIO_WritePin(W_RED_PORT, W_RED_PIN, state);
}

static void BuzzerSet(GPIO_PinState state) {
	HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, state);
}

void AllLightsRed(void) {
	AllRedLightsSet(GPIO_PIN_SET);

	HAL_GPIO_WritePin(N_YELLOW_PORT, N_YELLOW_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(S_YELLOW_PORT, S_YELLOW_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(E_YELLOW_PORT, E_YELLOW_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(W_YELLOW_PORT, W_YELLOW_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(N_GREEN_PORT, N_GREEN_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(S_GREEN_PORT, S_GREEN_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(E_GREEN_PORT, E_GREEN_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(W_GREEN_PORT, W_GREEN_PIN, GPIO_PIN_RESET);
}

void SetNSGreen(void) {
	AllLightsRed();

	HAL_GPIO_WritePin(N_RED_PORT, N_RED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(S_RED_PORT, S_RED_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(N_GREEN_PORT, N_GREEN_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(S_GREEN_PORT, S_GREEN_PIN, GPIO_PIN_SET);
}

void SetNSYellow(void) {
	AllLightsRed();

	HAL_GPIO_WritePin(N_RED_PORT, N_RED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(S_RED_PORT, S_RED_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(N_YELLOW_PORT, N_YELLOW_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(S_YELLOW_PORT, S_YELLOW_PIN, GPIO_PIN_SET);
}

void SetEWGreen(void) {
	AllLightsRed();

	HAL_GPIO_WritePin(E_RED_PORT, E_RED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(W_RED_PORT, W_RED_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(E_GREEN_PORT, E_GREEN_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(W_GREEN_PORT, W_GREEN_PIN, GPIO_PIN_SET);
}

void SetEWYellow(void) {
	AllLightsRed();

	HAL_GPIO_WritePin(E_RED_PORT, E_RED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(W_RED_PORT, W_RED_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(E_YELLOW_PORT, E_YELLOW_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(W_YELLOW_PORT, W_YELLOW_PIN, GPIO_PIN_SET);
}

/* Delays in 50ms slices so an emergency override can interrupt promptly.
 * Returns 1 if completed normally, 0 if aborted due to emergency. */
static uint8_t DelayWithEmergencyCheck(uint32_t total_ms) {
	const uint32_t step_ms = 50;
	uint32_t elapsed = 0;

	while (elapsed < total_ms) {
		if (emergency_active) {
			return 0;
		}
		uint32_t slice = ((total_ms - elapsed) < step_ms) ? (total_ms - elapsed) : step_ms;
		osDelay(slice);
		elapsed += slice;
		stateElapsedMs += slice;
	}
	return 1;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();

  /* USER CODE BEGIN RTOS_MUTEX */
  pedMutex = xSemaphoreCreateMutex();
  ambulanceMutex = xSemaphoreCreateMutex();
  /* USER CODE END RTOS_MUTEX */

  /* Create the thread(s) */
  /* Traffic light task (normal priority) */
  osThreadDef(trafficLight, Traffic_Light_Task, osPriorityNormal, 0, 256);
  trafficLightHandle = osThreadCreate(osThread(trafficLight), NULL);

  /* Pedestrian task (above normal priority) */
  osThreadDef(PedestrainTask, Ped_Task, osPriorityAboveNormal, 0, 256);
  PedestrainTaskHandle = osThreadCreate(osThread(PedestrainTask), NULL);

  /* Ambulance task (highest priority) */
  osThreadDef(AmbulanceTask, Emergency_Task, osPriorityHigh, 0, 256);
  AmbulanceTaskHandle = osThreadCreate(osThread(AmbulanceTask), NULL);

  /* Start scheduler */
  osKernelStart();

  while (1)
  {
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 9;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_OC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim2);
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_4|LD2_Pin
                          |GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|BUZZER_PIN|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /* Configure GPIO pin : PC13 (Nucleo onboard user button B1, active-low) */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Configure GPIO pins : PC0 PC1 PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Configure GPIO pins : PA0 PA1 PA4 LD2_Pin PA6 PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_4|LD2_Pin
                          |GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Configure GPIO pins : PB0 PB3(D3) PB4 PB5 PB6 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|BUZZER_PIN|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Configure GPIO pin : PB10 (Pedestrian Button / D6) */
  GPIO_InitStruct.Pin = PED_BUTTON_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP; /* Use GPIO_PULLUP for active-low button to GND */
  HAL_GPIO_Init(PED_BUTTON_PORT, &GPIO_InitStruct);
}

/* USER CODE BEGIN Header_Traffic_Light_Task */
void Traffic_Light_Task(void const * argument)
{
  /* USER CODE BEGIN 5 */
  for(;;)
  {
    /* Wait until no emergency is active */
    if (xSemaphoreTake(ambulanceMutex, portMAX_DELAY) == pdTRUE)
    {
      xSemaphoreGive(ambulanceMutex);

      /* ----- NS GREEN (15s) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        currentState = STATE_NS_GREEN;
        stateElapsedMs = 0;
        SetNSGreen();
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(GREEN_TIME_MS)) continue;

      /* ----- NS YELLOW (4s) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        currentState = STATE_NS_YELLOW;
        stateElapsedMs = 0;
        SetNSYellow();
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(YELLOW_TIME_MS)) continue;

      /* ----- ALL RED CLEARANCE BEFORE SWITCHING FROM NS TO EW (3s) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        stateElapsedMs = 0;
        AllLightsRed();
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(ALL_RED_TIME_MS)) continue;

      /* ----- EW GREEN (15s) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        currentState = STATE_EW_GREEN;
        stateElapsedMs = 0;
        SetEWGreen(); /* NS stays RED while EW is GREEN */
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(GREEN_TIME_MS)) continue;

      /* ----- EW YELLOW (4s, same logic as NS YELLOW) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        currentState = STATE_EW_YELLOW;
        stateElapsedMs = 0;
        SetEWYellow(); /* NS stays RED while EW is YELLOW */
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(YELLOW_TIME_MS)) continue;

      /* ----- ALL RED CLEARANCE BEFORE NS GREEN (3s) ----- */
      if (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE)
      {
        stateElapsedMs = 0;
        AllLightsRed();
        xSemaphoreGive(pedMutex);
      }
      if (!DelayWithEmergencyCheck(ALL_RED_TIME_MS)) continue;
    }
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_Ped_Task */
void Ped_Task(void const * argument)
{
  /* USER CODE BEGIN Ped_Task */
  for(;;)
  {
    if (!emergency_active && (HAL_GPIO_ReadPin(PED_BUTTON_PORT, PED_BUTTON_PIN) == GPIO_PIN_RESET))
    {
      /* Brief debounce */
      osDelay(50);
      if (!emergency_active && (HAL_GPIO_ReadPin(PED_BUTTON_PORT, PED_BUTTON_PIN) == GPIO_PIN_RESET))
      {
        /* Slight response delay before starting pedestrian crossing (aborts if emergency starts) */
        uint32_t waited_ms = 0;
        uint8_t aborted = 0;
        while (waited_ms < 5000)
        {
          if (emergency_active)
          {
            aborted = 1;
            break;
          }
          uint32_t step = ((5000 - waited_ms) < 50) ? (5000 - waited_ms) : 50;
          osDelay(step);
          waited_ms += step;
        }

        if (!aborted && !emergency_active && (xSemaphoreTake(pedMutex, portMAX_DELAY) == pdTRUE))
        {
          pedestrian_request = 1;

          /* Turn all vehicle lights red for the 10-second walk window */
          AllLightsRed();
          AllPedWhiteOff();

          /* Flash white pedestrian LEDs every 1 second (500ms ON, 500ms OFF) for 10 seconds */
          const uint32_t cycles = PED_WALK_DURATION_MS / (FLASH_HALF_PERIOD_MS * 2);
          for (uint32_t i = 0; i < cycles; i++)
          {
            if (emergency_active)
            {
              break;
            }
            HAL_GPIO_WritePin(NE_WHITE_PORT, NE_WHITE_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(SE_WHITE_PORT, SE_WHITE_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(SW_WHITE_PORT, SW_WHITE_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(NW_WHITE_PORT, NW_WHITE_PIN, GPIO_PIN_SET);
            osDelay(FLASH_HALF_PERIOD_MS);

            if (emergency_active)
            {
              break;
            }
            AllPedWhiteOff();
            osDelay(FLASH_HALF_PERIOD_MS);
          }

          AllPedWhiteOff();
          pedestrian_request = 0;
          xSemaphoreGive(pedMutex);

          /* Wait for button release so a held button doesn't immediately re-trigger */
          while (HAL_GPIO_ReadPin(PED_BUTTON_PORT, PED_BUTTON_PIN) == GPIO_PIN_RESET)
          {
            osDelay(50);
          }
        }
      }
    }

    osDelay(50);
  }
  /* USER CODE END Ped_Task */
}

/* USER CODE BEGIN Header_Emergency_Task */
void Emergency_Task(void const * argument)
{
  /* USER CODE BEGIN Emergency_Task */
  for(;;)
  {
    /* Nucleo onboard B1 button on PC13 is active-low (RESET when pressed) */
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
    {
      osDelay(50); /* Debounce */
      if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
      {
        if (xSemaphoreTake(ambulanceMutex, portMAX_DELAY) == pdTRUE)
        {
          emergency_active = 1;

          /* Clear green/yellow and turn off pedestrian white lights immediately */
          osDelay(3000);
          AllLightsRed();
          AllPedWhiteOff();

          /* Loop buzzer (2s ON, 1s OFF) and flash red lights for AMB_FLASH_DURATION_MS (10s) */
          uint32_t elapsed_ms = 0;
          GPIO_PinState red_state = GPIO_PIN_SET;
          uint32_t flash_accum_ms = 0;

          while (elapsed_ms < AMB_FLASH_DURATION_MS)
          {
            uint32_t remaining_total = AMB_FLASH_DURATION_MS - elapsed_ms;
            uint32_t on_slice = (BUZZER_ON_MS < remaining_total) ? BUZZER_ON_MS : remaining_total;
            BuzzerSet(GPIO_PIN_SET);

            uint32_t phase_elapsed = 0;
            while (phase_elapsed < on_slice)
            {
              uint32_t step = ((on_slice - phase_elapsed) < FLASH_HALF_PERIOD_MS)
                              ? (on_slice - phase_elapsed) : FLASH_HALF_PERIOD_MS;
              AllRedLightsSet(red_state);
              flash_accum_ms += step;
              if (flash_accum_ms >= FLASH_HALF_PERIOD_MS)
              {
                red_state = (red_state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
                flash_accum_ms -= FLASH_HALF_PERIOD_MS;
              }
              osDelay(step);
              phase_elapsed += step;
              elapsed_ms += step;
            }

            BuzzerSet(GPIO_PIN_RESET);
            remaining_total = AMB_FLASH_DURATION_MS - elapsed_ms;
            if (remaining_total == 0)
            {
              break;
            }

            uint32_t off_slice = (BUZZER_OFF_MS < remaining_total) ? BUZZER_OFF_MS : remaining_total;
            phase_elapsed = 0;
            while (phase_elapsed < off_slice)
            {
              uint32_t step = ((off_slice - phase_elapsed) < FLASH_HALF_PERIOD_MS)
                              ? (off_slice - phase_elapsed) : FLASH_HALF_PERIOD_MS;
              AllRedLightsSet(red_state);
              flash_accum_ms += step;
              if (flash_accum_ms >= FLASH_HALF_PERIOD_MS)
              {
                red_state = (red_state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
                flash_accum_ms -= FLASH_HALF_PERIOD_MS;
              }
              osDelay(step);
              phase_elapsed += step;
              elapsed_ms += step;
            }
          }

          /* Ensure buzzer is OFF and leave all red lights ON on exit */
          BuzzerSet(GPIO_PIN_RESET);
          AllLightsRed();
          AllPedWhiteOff();

          emergency_active = 0;
          xSemaphoreGive(ambulanceMutex);

          while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
          {
            osDelay(50);
          }
        }
      }
    }

    osDelay(50);
  }
  /* USER CODE END Emergency_Task */
}
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
