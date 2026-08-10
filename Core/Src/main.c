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
#include "math.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
uint32_t offset_Ia = 0;
uint32_t offset_Ib = 0;
/* USER CODE BEGIN PV */
// Límite de modulación y voltajes
#define V_BUS 24.0f
#define MAX_MODULATION 0.95f // 95% para dejar margen al Bootstrap
#define PWM_PERIOD 4250.0f

// Estructura del Controlador PI
typedef struct {
    float Kp;
    float Ki;
    float integral;
    float outMax;
    float outMin;
} PI_Controller;

// Instancias de los controladores para el Eje D (Flujo) y Eje Q (Torque)
// Subimos el límite a 45% (o hasta 0.85f si quieres que use casi todo el voltaje de la fuente)
PI_Controller PI_Id = {0.073f, 0.008f, 0.0f, 0.45f, -0.45f};
PI_Controller PI_Iq = {0.073f, 0.008f, 0.0f, 0.45f, -0.45f};

// NUEVA VARIABLE: Para guardar el desfase físico de tu motor
float hall_offset = 0.0f;

// Referencias de corriente (Lo que queremos lograr)
volatile float Id_ref = 0.0f;
volatile float Iq_ref = 0.0f; // Empieza en 0, lo subiremos para girar
// Salidas de voltaje
float V_d = 0.0f;
float V_q = 0.0f;
float V_alpha = 0.0f;
float V_beta = 0.0f;
float V_a = 0.0f, V_b = 0.0f, V_c = 0.0f;
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define SIXTH_TAU (M_PI / 3.0f) // 60 grados en radianes (PI / 3)

// Estado actual y previo de los Sensores Hall (PB6-PB7-PB8)
volatile uint8_t hall_current_state = 0;
volatile uint8_t hall_previous_state = 0;
volatile int8_t motor_direction = 1; // +1 = Sentido Horario, -1 = Antihorario

// Variables para la interpolación de posición angular
volatile float hall_base_angle = 0.0f;       // Ángulo base del sector actual
volatile uint32_t hall_sector_ticks = 100;    // Cantidad de ciclos a 10kHz en el último sector de 60°
volatile uint32_t foc_sub_ticks = 0;          // Contador de ciclos a 10kHz transcurridos en el sector actual
volatile float theta_e = 0.0f;                // Ángulo eléctrico continuo interpolado (0 a 2*PI)


const float hall_angle_lut[8] = {
    0.0f,               // 0: Inválido
    SIXTH_TAU * 0.0f,   // 1: Estado 1 -> 0°
    SIXTH_TAU * 4.0f,   // 2: Estado 2 -> 240°
    SIXTH_TAU * 5.0f,   // 3: Estado 3 -> 300°
    SIXTH_TAU * 2.0f,   // 4: Estado 4 -> 120°
    SIXTH_TAU * 1.0f,   // 5: Estado 5 -> 60°
    SIXTH_TAU * 3.0f,   // 6: Estado 6 -> 180°
    0.0f                // 7: Inválido
};
// 2. Nueva Matriz de Transición de Estados Estricta adaptada a tu secuencia y dirección
// [estado_previo][estado_nuevo] -> Invertimos los signos para alinear el sentido correcto
// [estado_previo][estado_nuevo] adaptado a: 1 -> 5 -> 4 -> 6 -> 2 -> 3
const int8_t hall_transition_table[8][8] = {
    // 0   1   2   3   4   5   6   7  (Nuevo Estado)
    {  0,  0,  0,  0,  0,  0,  0,  0 }, // Prev = 0
    {  0,  0,  0, -1,  0,  1,  0,  0 }, // Prev = 1: 1->5 (+1), 1->3 (-1)
    {  0,  0,  0,  1,  0,  0, -1,  0 }, // Prev = 2: 2->3 (+1), 2->6 (-1)
    {  0,  1, -1,  0,  0,  0,  0,  0 }, // Prev = 3: 3->1 (+1), 3->2 (-1)
    {  0,  0,  0,  0,  0, -1,  1,  0 }, // Prev = 4: 4->6 (+1), 4->5 (-1)
    {  0, -1,  0,  0,  1,  0,  0,  0 }, // Prev = 5: 5->4 (+1), 5->1 (-1)
    {  0,  0,  1,  0, -1,  0,  0,  0 }  // Prev = 6: 6->2 (+1), 6->4 (-1)
};
volatile uint32_t foc_tick = 0;
// --- NUEVAS VARIABLES PARA EL LAZO DE VELOCIDAD ---
volatile uint32_t last_hall_tick = 0; // Marca de tiempo del último cambio Hall
volatile float rpm_real = 0.0f;       // Velocidad actual del motor
volatile float speed_ref = 0.0f;      // Referencia de velocidad (Target RPM)

// Controlador PI de Velocidad
// Kp = 0.01 y Ki = 0.0005 (Valores conservadores para arrancar)
// Límite de salida: +- 2.0 Amperios de Iq_ref
PI_Controller PI_Speed = {0.001f, 0.00005f, 0.0f, 2.0f, -2.0f};
volatile float rpm_filtered = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);

/* USER CODE BEGIN PFP */
float PI_Update(PI_Controller *pi, float setpoint, float measure);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

    // 1. Iniciar los Amplificadores Operacionales (OPAMPs)
    HAL_OPAMP_Start(&hopamp1);
    HAL_OPAMP_Start(&hopamp2);
    HAL_Delay(10); // Estabilización analógica

    // 2. Calibración interna de los ADCs
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    HAL_Delay(1);

    // 3. Iniciar PWM en Duty 0 ANTES de calibrar
    // Esto mantiene el motor quieto pero carga los Bootstraps
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);


    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_MOE_ENABLE(&htim1);
    // Iniciar la base de tiempo (Comienzan a salir los disparos CC4 a 10kHz)
    HAL_TIM_Base_Start(&htim1);

    // 4. Rutina de Calibración de Offsets de Corriente
      uint32_t sum_Ia = 0;
      uint32_t sum_Ib = 0;
      const int num_samples = 1000;

      // Limpiar cualquier bandera atascada antes de arrancar
      __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
      __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);

      // Armar los ADCs UNA SOLA VEZ (se quedarán escuchando al Timer)
      HAL_ADCEx_InjectedStart(&hadc2);
      HAL_ADCEx_InjectedStart(&hadc1);

      for(int i = 0; i < num_samples; i++) {
          // El microcontrolador se detiene aquí hasta que el Timer manda el pulso de 10kHz
          while(__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOC) == RESET) {}

          // Leer los valores reales
          sum_Ia += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
          sum_Ib += HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);

          // Limpiar bandera obligatoriamente para la siguiente vuelta
          __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
          __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);
      }

      // Promediar para obtener el offset exacto
      offset_Ia = sum_Ia / num_samples;
      offset_Ib = sum_Ib / num_samples;

      // 2. Inyectamos corriente para bloquear el rotor en la Fase A (Vector de Voltaje a 0°)
            // Usamos el 54% en la fase A y 46% en las demás (esto genera el voltaje continuo)
            TIM1->CCR1 = (uint16_t)(PWM_PERIOD * 0.54f);
            TIM1->CCR2 = (uint16_t)(PWM_PERIOD * 0.46f);
            TIM1->CCR3 = (uint16_t)(PWM_PERIOD * 0.46f);

            // Esperamos 2 segundos para que el rotor se bloquee físicamente de forma estable
            HAL_Delay(2000);

            // 3. ¡EL TRUCO! Leer el estado Hall físico para guardar el offset
            uint8_t h1 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
            uint8_t h2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
            uint8_t h3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
            uint8_t locked_state = (h1 << 2) | (h2 << 1) | h3;

            if(locked_state > 0 && locked_state < 7) {
                hall_offset = hall_angle_lut[locked_state];
                hall_current_state = locked_state; // <-- ¡ESTO EVITA QUE NAZCA BLOQUEADO!
            }

            // Inicializamos las variables del FOC partiendo de este offset real
            hall_base_angle = hall_offset;
            foc_sub_ticks = 0;
            theta_e = 0.0f;

            // 4. Apagamos la inyección para liberar el motor (50% = 0V)
            TIM1->CCR1 = (uint16_t)(PWM_PERIOD * 0.50f);
            TIM1->CCR2 = (uint16_t)(PWM_PERIOD * 0.50f);
            TIM1->CCR3 = (uint16_t)(PWM_PERIOD * 0.50f);

            // Aseguramos que los PI empiezan en cero
            PI_Id.integral = 0.0f;
            PI_Iq.integral = 0.0f;
            Id_ref = 0.0f;
            Iq_ref = 0.0f;

          // 5. Detener el ADC temporalmente para limpiar el estado del HAL
          HAL_ADCEx_InjectedStop(&hadc1);
          HAL_ADCEx_InjectedStop(&hadc2);

          // 6. Iniciar la Interrupción del ADC Inyectado para el FOC
          HAL_ADCEx_InjectedStart(&hadc2);
          HAL_ADCEx_InjectedStart_IT(&hadc1); // AQUÍ ARRANCA EL LAZO CERRADO

          // 7. Iniciar temporizador de Sensores Hall
          HAL_TIMEx_HallSensor_Start_IT(&htim4);

  /* USER CODE END 2 */

          /* Infinite loop */
            /* USER CODE BEGIN WHILE */
            while (1)
            {
                // --- LAZO DE VELOCIDAD a 500 Hz ---
                static uint32_t last_speed_tick = 0;

                if ((foc_tick - last_speed_tick) >= 40) {
                    last_speed_tick = foc_tick;

                    // --- ESTIMADOR DE DECAIMIENTO (Advanced Hall Observer) ---
                    uint32_t ticks_since_last = foc_tick - last_hall_tick;

                    // Si han pasado más de 20 ticks (1 ms), empezamos a sospechar que el motor se frena
                    if (ticks_since_last > 20) {
                        // Calculamos la velocidad máxima posible matemáticamente por el tiempo transcurrido
                        float max_possible_rpm = 50000.0f / (float)ticks_since_last;

                        // Si la velocidad guardada es mayor a la físicamente posible, la degradamos en tiempo real
                        if (rpm_real > 0.0f && rpm_real > max_possible_rpm) {
                            rpm_real = max_possible_rpm;
                        } else if (rpm_real < 0.0f && rpm_real < -max_possible_rpm) {
                            rpm_real = -max_possible_rpm;
                        }
                    }

                    // PI_Update(&controlador, setpoint, medida_real)
                    Iq_ref = PI_Update(&PI_Speed, speed_ref, rpm_real);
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
  ADC_InjectionConfTypeDef sConfigInjected = {0};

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
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_DUALMODE_INJECSIMULT;
  multimode.DMAAccessMode = ADC_DMAACCESSMODE_DISABLED;
  multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_CC4;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_FALLING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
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

  ADC_InjectionConfTypeDef sConfigInjected = {0};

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
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief OPAMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP1_Init(void)
{

  /* USER CODE BEGIN OPAMP1_Init 0 */

  /* USER CODE END OPAMP1_Init 0 */

  /* USER CODE BEGIN OPAMP1_Init 1 */

  /* USER CODE END OPAMP1_Init 1 */
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp1.Init.Mode = OPAMP_PGA_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.InternalOutput = DISABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp1.Init.PgaGain = OPAMP_PGA_GAIN_16_OR_MINUS_15;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP1_Init 2 */

  /* USER CODE END OPAMP1_Init 2 */

}

/**
  * @brief OPAMP2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP2_Init(void)
{

  /* USER CODE BEGIN OPAMP2_Init 0 */

  /* USER CODE END OPAMP2_Init 0 */

  /* USER CODE BEGIN OPAMP2_Init 1 */

  /* USER CODE END OPAMP2_Init 1 */
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp2.Init.Mode = OPAMP_PGA_MODE;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp2.Init.InternalOutput = DISABLE;
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp2.Init.PgaGain = OPAMP_PGA_GAIN_16_OR_MINUS_15;
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP2_Init 2 */

  /* USER CODE END OPAMP2_Init 2 */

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 4250;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.Pulse = 4245;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 75;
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_HallSensor_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.Commutation_Delay = 0;
  if (HAL_TIMEx_HallSensor_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC2REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
float PI_Update(PI_Controller *pi, float setpoint, float measure) {
    float error = setpoint - measure;

    // Término Proporcional
    float outP = pi->Kp * error;

    // Término Integral con protección de cambio de signo (Anti-Windup avanzado)
    pi->integral += pi->Ki * error;

    // Clamping de saturación
    if (pi->integral > pi->outMax) pi->integral = pi->outMax;
    else if (pi->integral < pi->outMin) pi->integral = pi->outMin;

    float output = outP + pi->integral;

    // Saturación final
    if (output > pi->outMax) output = pi->outMax;
    else if (output < pi->outMin) output = pi->outMin;

    return output;
}
// Callback de los Sensores Hall (TIM4)
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        uint8_t h1 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
        uint8_t h2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
        uint8_t h3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
        uint8_t new_state = (h1 << 2) | (h2 << 1) | h3;

        int8_t dir = hall_transition_table[hall_current_state][new_state];

        if (dir != 0) {
                        hall_current_state = new_state;

                        uint32_t current_tick = foc_tick;
                        uint32_t delta_ticks = current_tick - last_hall_tick;

                        // Filtro de hardware: Si delta_ticks es muy pequeño (ej. < 20 ticks),
                        // significa un brinco falso o ruido equivalente a > 2500 RPM. Lo ignoramos.
                        if (delta_ticks > 20) {
                            last_hall_tick = current_tick; // Solo actualiza si fue un paso válido

                            float rpm_inst = (50000.0f / (float)delta_ticks) * (float)dir;

                            // Filtro estable (80% historia, 20% nuevo)
                            rpm_real = (rpm_real * 0.8f) + (rpm_inst * 0.2f);
                        }
                    }
    }

}
// Constante para la transformada de Clarke
#define ONE_BY_SQRT3 0.577350269f

// Función de Clarke
void FOC_Clarke_Transform(float I_a, float I_b, float *I_alpha, float *I_beta) {
    *I_alpha = I_a;
    *I_beta  = ONE_BY_SQRT3 * (I_a + 2.0f * I_b);
}

// Variables globales para monitorear en el Debugger
float I_a_real = 0.0f;
float I_b_real = 0.0f;
float I_alpha = 0.0f;
float I_beta = 0.0f;



// Variables globales para Park
float I_d = 0.0f;
float I_q = 0.0f;

// Función de Park
void FOC_Park_Transform(float I_alpha, float I_beta, float theta, float *I_d, float *I_q) {
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);

    *I_d =  I_alpha * cos_theta + I_beta * sin_theta;
    *I_q = -I_alpha * sin_theta + I_beta * cos_theta;
}

// Transformada Inversa de Park
void FOC_Inv_Park_Transform(float Vd, float Vq, float theta, float *Valpha, float *Vbeta) {
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);

    *Valpha = Vd * cos_theta - Vq * sin_theta;
    *Vbeta  = Vd * sin_theta + Vq * cos_theta;
}

// Generación de SVPWM (Modulación Min-Max) y actualización de Timers
void FOC_SVPWM_Update(float Valpha, float Vbeta) {
    // Transformada Inversa de Clarke
    float Va = Valpha;
    float Vb = -0.5f * Valpha + 0.866025403f * Vbeta;
    float Vc = -0.5f * Valpha - 0.866025403f * Vbeta;

    // Técnica SVPWM por Inyección de Secuencia Cero (Min-Max)
    float Vmin = fminf(Va, fminf(Vb, Vc));
    float Vmax = fmaxf(Va, fmaxf(Vb, Vc));
    float Vcom = -0.5f * (Vmax + Vmin);

    Va += Vcom;
    Vb += Vcom;
    Vc += Vcom;

    // Convertir de ratio (-0.5 a 0.5) a Ticks de PWM (0 a 8500)
    // El 0.5 representa el 50% del Duty Cycle (Voltaje Cero en línea-línea)
    uint16_t dutyA = (uint16_t)((Va + 0.5f) * PWM_PERIOD);
    uint16_t dutyB = (uint16_t)((Vb + 0.5f) * PWM_PERIOD);
    uint16_t dutyC = (uint16_t)((Vc + 0.5f) * PWM_PERIOD);

    // Escribir en los registros del Timer 1
    TIM1->CCR1 = dutyA;
    TIM1->CCR2 = dutyB;
    TIM1->CCR3 = dutyC;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	if (hadc == &hadc1)
	    {
	        foc_tick++; // El latido a 20 kHz

	        // --- TIMEOUT AGRESIVO (30 ms = 600 ticks) ---
	        // Si pasan 600 ticks sin leer un sensor Hall, forzamos RPM a 0
	        if ((foc_tick - last_hall_tick) > 4000) {
	                    rpm_real = 0.0f;
	                }
        // 1. Lectura y corrección de signo
        uint32_t raw_Ia = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        uint32_t raw_Ib = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);

        int32_t ADC_Ia = (int32_t)offset_Ia - (int32_t)raw_Ia;
        int32_t ADC_Ib = (int32_t)offset_Ib - (int32_t)raw_Ib;

        I_a_real = (float)ADC_Ia * 0.0168f;
        I_b_real = (float)ADC_Ib * 0.0168f;

        // 2. Transformada de Clarke
        FOC_Clarke_Transform(I_a_real, I_b_real, &I_alpha, &I_beta);

        // 3. Ángulo Eléctrico "Pure 6-Step"
        // Forzamos SIEMPRE al centro del imán. Esto destruye por completo
        // cualquier lag de aceleración o bug de reversa.
        float sector_start = hall_angle_lut[hall_current_state];
        float raw_theta = sector_start + (SIXTH_TAU / 2.0f);

        theta_e = raw_theta - hall_offset;

        // Normalizar
        while (theta_e < 0.0f) theta_e += (2.0f * M_PI);
        while (theta_e >= (2.0f * M_PI)) theta_e -= (2.0f * M_PI);

        // 4. Transformada de Park
        FOC_Park_Transform(I_alpha, I_beta, theta_e, &I_d, &I_q);

        // Protección de PIs en reposo
        if (Iq_ref == 0.0f && Id_ref == 0.0f) {
            PI_Id.integral = 0.0f;
            PI_Iq.integral = 0.0f;
        }

        // 5. Control PI y modulación...
        V_d = PI_Update(&PI_Id, Id_ref, I_d);
        V_q = PI_Update(&PI_Iq, Iq_ref, I_q);

        FOC_Inv_Park_Transform(V_d, V_q, theta_e, &V_alpha, &V_beta);
        FOC_SVPWM_Update(V_alpha, V_beta);

        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);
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
