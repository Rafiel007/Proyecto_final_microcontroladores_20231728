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


/*link de github: https://github.com/Rafiel007/Proyecto_final_microcontroladores_20231728.git*/


/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */


#define UMBRAL_MIN_CM   5.0f
#define UMBRAL_MAX_CM   400.0f

#define HISTERESIS_UMBRAL_CM      3.0f
#define INTERVALO_PARPADEO_MS     400U

#define NTC_R_FIJA_OHM            10000.0f
#define NTC_R0_OHM                10000.0f
#define NTC_T0_K                  298.15f
#define NTC_BETA_K                3950.0f
#define TEMP_FALLBACK_C           20.0f

#define INTERVALO_TEMP_MS         1000U
#define INTERVALO_ULTRASONIDO_MS  150U
#define TIMEOUT_ECHO_US           25000U
#define MAX_FALLOS_ULTRASONIDO    5U

#define DAC_DIST_MIN_CM   2.0f
#define DAC_DIST_MAX_CM   200.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DAC_HandleTypeDef hdac;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

static volatile uint32_t ic_t_subida = 0U;
static volatile uint8_t ic_esperando_bajada = 0U;
static volatile uint32_t ancho_pulso_us = 0U;
static volatile uint8_t eco_capturado_listo = 0U;

static uint8_t eco_esperando_respuesta = 0U;
static uint32_t tick_disparo_eco_ms = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

volatile uint16_t adc_buffer[2] =  {0U};
volatile uint8_t adc_listo = 0U;
uint32_t ultimo_envio_uart = 0;
uint32_t valor_crudo_umbral = 0;
uint32_t valor_crudo_temperatura = 0;

uint32_t tiempo_actual = 0;

extern TIM_HandleTypeDef htim6;

static float ultima_temp_c = TEMP_FALLBACK_C;
static uint32_t ultimo_tick_temp = 0U;

static float ultima_distancia_cm = -1.0f;
static uint8_t distancia_valida = 0U;
static uint32_t ultimo_tick_ultrasonido = 0U;
static uint8_t fallos_ultrasonico = 0U;
static uint8_t alerta_sensor_activa = 0U;

static float umbral_distancia_cm = 50.0f;

static float umbral_porcentaje = 0.0f;




//tiempo en microsegundo de sensor ultrasonico
static uint16_t TIM6_LeerMicros(void)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(&htim6);
}

static uint16_t TIM6_DeltaMicros(uint16_t inicio, uint16_t fin)
{
  /* Resta segura en contador ascendente de 16 bits (ARR = 65535) */
  return (uint16_t)(fin - inicio);
}

static uint8_t Ultrasonido_MedirCm(float *dist_out_cm)
{
  // Pulso de disparo de 10µs
  HAL_GPIO_WritePin(TRIGG_GPIO_Port, TRIGG_Pin, GPIO_PIN_RESET);
  uint16_t t0 = TIM6_LeerMicros();
  while (TIM6_DeltaMicros(t0, TIM6_LeerMicros()) < 2U) {}

  HAL_GPIO_WritePin(TRIGG_GPIO_Port, TRIGG_Pin, GPIO_PIN_SET);
  t0 = TIM6_LeerMicros();
  while (TIM6_DeltaMicros(t0, TIM6_LeerMicros()) < 10U) {}
  HAL_GPIO_WritePin(TRIGG_GPIO_Port, TRIGG_Pin, GPIO_PIN_RESET);

 
  uint16_t inicio_espera = TIM6_LeerMicros();
  while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET)
  {
    if (TIM6_DeltaMicros(inicio_espera, TIM6_LeerMicros()) > TIMEOUT_ECHO_US)
    {
      return 0U;
    }
  }

  // se mide ancho de pulso ECHO 
  uint16_t inicio_pulso = TIM6_LeerMicros();
  while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET)
  {
    if (TIM6_DeltaMicros(inicio_pulso, TIM6_LeerMicros()) > TIMEOUT_ECHO_US)
    {
      return 0U;
    }
  }

  uint16_t ancho_us = TIM6_DeltaMicros(inicio_pulso, TIM6_LeerMicros());
  float tiempo_s = (float)ancho_us * 1e-6f;

  // Velocidad del sonido compensada por temperatura: v = 331.3 + 0.606 * T(°C) 
  float vel_cm_por_s = (331.3f + (0.606f * ultima_temp_c)) * 100.0f;
  float distancia = (tiempo_s * vel_cm_por_s) * 0.5f;

  if (distancia < 2.0f || distancia > 400.0f)
  {
    return 0U;
  }

  *dist_out_cm = distancia;
  return 1U;
}

//temperatura NTC
static void Ultrasonido_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  if ((ahora_ms - ultimo_tick_ultrasonido) < INTERVALO_ULTRASONIDO_MS)
  {
    return;
  }
  ultimo_tick_ultrasonido = ahora_ms;

  float lectura_cm = 0.0f;
  if (Ultrasonido_MedirCm(&lectura_cm) != 0U)
  {
    ultima_distancia_cm = lectura_cm;
    distancia_valida = 1U;
    fallos_ultrasonico = 0U;
    alerta_sensor_activa = 0U;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  }
  else
  {
    distancia_valida = 0U;
    if (fallos_ultrasonico < 255U)
    {
      fallos_ultrasonico++;
    }

    if (fallos_ultrasonico >= MAX_FALLOS_ULTRASONIDO)
    {
      alerta_sensor_activa = 1U;
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    }
  }
}

static float NTC_RawACelsius(uint32_t raw_adc)
{
  if (raw_adc == 0U)
  {
    raw_adc = 1U;
  }
  else if (raw_adc >= 4095U)
  {
    raw_adc = 4094U;
  }

  float frac = (float)raw_adc / 4095.0f;

  
  float r_ntc = NTC_R_FIJA_OHM * (frac / (1.0f - frac));
  float inv_t = (1.0f / NTC_T0_K) + ((1.0f / NTC_BETA_K) * logf(r_ntc / NTC_R0_OHM));
  float temp_c = (1.0f / inv_t) - 273.15f;

  if (temp_c < -40.0f || temp_c > 125.0f)
  {
    return TEMP_FALLBACK_C;
  }
  return temp_c;
}

static void Temp_NTC_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  if (adc_listo != 0U)
  {
    adc_listo = 0U;
    ultima_temp_c = NTC_RawACelsius(valor_crudo_temperatura);
  }

  if ((ahora_ms - ultimo_tick_temp) >= INTERVALO_TEMP_MS)
  {
    ultimo_tick_temp = ahora_ms;
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, 2);
  }
}


static float Potenciometro_AUmbralCm(uint32_t raw_adc)
{
  if (raw_adc > 4095U)
  {
    raw_adc = 4095U;
  }
  float norm = (float)raw_adc / 4095.0f;
  return UMBRAL_MIN_CM + (norm * (UMBRAL_MAX_CM - UMBRAL_MIN_CM));
}


static uint8_t alarma_activa = 0U;
static uint32_t ultimo_tick_alarma = 0U;
static uint8_t estado_pin_alarma = 0U;

static void Alarma_EscribirPin(uint8_t encendida)
{
  estado_pin_alarma = (encendida != 0U) ? 1U : 0U;
  HAL_GPIO_WritePin(ALARM_GPIO_Port, ALARM_Pin, (estado_pin_alarma != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Alarma_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  if (alerta_sensor_activa != 0U)
  {
    alarma_activa = 1U;
    Alarma_EscribirPin(1U);
    return;
  }

  if (distancia_valida != 0U)
  {
    if (alarma_activa == 0U)
    {
      if (ultima_distancia_cm <= umbral_distancia_cm)
      {
        alarma_activa = 1U;
        ultimo_tick_alarma = ahora_ms;
        Alarma_EscribirPin(1U);
      }
    }
    else
    {
      if (ultima_distancia_cm > (umbral_distancia_cm + HISTERESIS_UMBRAL_CM))
      {
        alarma_activa = 0U;
        Alarma_EscribirPin(0U);
      }
    }
  }
  else
  {
    alarma_activa = 0U;
    Alarma_EscribirPin(0U);
  }

  if ((alarma_activa != 0U) && (alerta_sensor_activa == 0U))
  {
    if ((ahora_ms - ultimo_tick_alarma) >= INTERVALO_PARPADEO_MS)
    {
      ultimo_tick_alarma = ahora_ms;
      Alarma_EscribirPin((uint8_t)(estado_pin_alarma ^ 1U));
    }
  }
}

static float UmbralCm_APorcentaje(float umbral_cm)
{
  float rango = UMBRAL_MAX_CM - UMBRAL_MIN_CM;
  if (rango <= 0.0f)
  {
    return 0.0f;
  }

  float pct = ((umbral_cm - UMBRAL_MIN_CM) / rango) * 100.0f;

  if (pct < 0.0f)
  {
    pct = 0.0f;
  }
  else if (pct > 100.0f)
  {
    pct = 100.0f;
  }
  return pct;
}
static void Umbral_Actualizar(void)
{
  umbral_distancia_cm = Potenciometro_AUmbralCm(valor_crudo_umbral);
  umbral_porcentaje = UmbralCm_APorcentaje(umbral_distancia_cm);
}



static uint16_t Distancia_ADac12Bits(float dist_cm)
{
  if (dist_cm <= DAC_DIST_MIN_CM)
  {
    return 0U;
  }
  if (dist_cm >= DAC_DIST_MAX_CM)
  {
    return 4095U;
  }

  float norm = (dist_cm - DAC_DIST_MIN_CM) / (DAC_DIST_MAX_CM - DAC_DIST_MIN_CM);
  return (uint16_t)(norm * 4095.0f);
}

static void DAC_ActualizarDistancia(void)
{
  uint16_t valor_dac = 0U;

  if (distancia_valida != 0U)
  {
    valor_dac = Distancia_ADac12Bits(ultima_distancia_cm);
  }

  HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, valor_dac);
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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM6_Init();
  MX_DAC_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start(&htim6);
 HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

 HAL_DAC_Start(&hdac, DAC_CHANNEL_1);
 
  const char *msg_inicio = "\r\n********* placa en funcionamiento *********\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)msg_inicio, strlen(msg_inicio), 100);

  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2);
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
     
    uint32_t ahora = HAL_GetTick();

    Temp_NTC_ActualizarNoBloqueante(ahora);
    Ultrasonido_ActualizarNoBloqueante(ahora);
    Umbral_Actualizar();
    Alarma_ActualizarNoBloqueante(ahora);
    DAC_ActualizarDistancia();

   if ((ahora - ultimo_envio_uart) >= 1000U)
    {
      ultimo_envio_uart = ahora;
      char msg[112];

      int temp_entera = (int)ultima_temp_c;
      int temp_dec = (int)((ultima_temp_c - (float)temp_entera) * 10.0f);
      if (temp_dec < 0) temp_dec = -temp_dec;

      int pot_entero = (int)umbral_porcentaje;
      int pot_dec = (int)((umbral_porcentaje - (float)pot_entero) * 10.0f);
      if (pot_dec < 0) pot_dec = -pot_dec;

      int umb_entera = (int)umbral_distancia_cm;
      int umb_dec = (int)((umbral_distancia_cm - (float)umb_entera) * 10.0f);
      if (umb_dec < 0) umb_dec = -umb_dec;

      if (distancia_valida != 0U)
      {
        int dist_entera = (int)ultima_distancia_cm;
        int dist_dec = (int)((ultima_distancia_cm - (float)dist_entera) * 10.0f);
        if (dist_dec < 0) dist_dec = -dist_dec;

        snprintf(msg, sizeof(msg), "T:%d.%dC | Dist:%d.%dcm | Umb:%d.%dcm | Pot:%d.%d%%\r\n",
                 temp_entera, temp_dec,
                 dist_entera, dist_dec,
                 umb_entera, umb_dec,
                 pot_entero, pot_dec);
      }
      else
      {
        snprintf(msg, sizeof(msg), "T:%d.%dC | Dist:SIN_ECO | Umb:%d.%dcm | Pot:%d.%d%%\r\n",
                 temp_entera, temp_dec,
                 umb_entera, umb_dec,
                 pot_entero, pot_dec);
      }

      HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100);
    }
        

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_TIM1|RCC_PERIPHCLK_ADC1;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  PeriphClkInit.Adc1ClockSelection = RCC_ADC1PLLCLK_DIV1;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_61CYCLES_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 64-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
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
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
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
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 64-1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  HAL_GPIO_WritePin(GPIOC, TRIGG_Pin|ALARM_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TRIGG_Pin ALARM_Pin */
  GPIO_InitStruct.Pin = TRIGG_Pin|ALARM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  /* USER CODE BEGIN ADC_Callback */
  if (hadc->Instance == ADC1)
  {
    valor_crudo_umbral = adc_buffer[0];
    valor_crudo_temperatura = adc_buffer[1];
    adc_listo = 1U;
  }
  /* USER CODE END ADC_Callback */
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM1) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2))
  {
    uint32_t captura = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
    TIM_IC_InitTypeDef sConfigIC = {0};

    if (ic_esperando_bajada == 0U)
    {
      ic_t_subida = captura;
      ic_esperando_bajada = 1U;

      sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
      sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
      sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
      sConfigIC.ICFilter = 4U;
      (void)HAL_TIM_IC_ConfigChannel(htim, &sConfigIC, TIM_CHANNEL_2);
      (void)HAL_TIM_IC_Start_IT(htim, TIM_CHANNEL_2);
    }
    else
    {
      ancho_pulso_us = (uint16_t)(captura - ic_t_subida);
      eco_capturado_listo = 1U;
      ic_esperando_bajada = 0U;

      sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
      sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
      sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
      sConfigIC.ICFilter = 4U;
      (void)HAL_TIM_IC_ConfigChannel(htim, &sConfigIC, TIM_CHANNEL_2);
      (void)HAL_TIM_IC_Start_IT(htim, TIM_CHANNEL_2);
    }
  }
}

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
