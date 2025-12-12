/* USER CODE BEGIN Header */
/**
  **************************
  * @file           : main.c
  * @brief          : Main program body
  **************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  **************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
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

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;  // PWM para LED verde (PB0)

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */
// ==================== DEFINIÇÕES DE CARACTERES PARA MATRIZ 8x8 ====================
const uint8_t LETTER_T[8] = {
  0x7F, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x00
};

const uint8_t LETTER_V[8] = {
  0x41, 0x41, 0x22, 0x22, 0x14, 0x14, 0x08, 0x00
};

const uint8_t LETTER_L[8] = {
  0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x7F, 0x00
};

const uint8_t SYMBOL_PLUS[8] = {
  0x00, 0x08, 0x08, 0x3E, 0x08, 0x08, 0x00, 0x00
};

const uint8_t SYMBOL_MINUS[8] = {
  0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0x00, 0x00
};

const uint8_t LETTER_A[8] = {
  0x18, 0x24, 0x42, 0x7E, 0x42, 0x42, 0x42, 0x00
};

const uint8_t NUMBER_1[8] = {
  0x08, 0x18, 0x08, 0x08, 0x08, 0x08, 0x1C, 0x00
};

const uint8_t NUMBER_2[8] = {
  0x3C, 0x42, 0x02, 0x1C, 0x20, 0x40, 0x7E, 0x00
};

const uint8_t NUMBER_3[8] = {
  0x3C, 0x42, 0x02, 0x1C, 0x02, 0x42, 0x3C, 0x00
};

// ==================== DEFINIÇÕES ====================
#define PCF8591_ADDRESS (0x48 << 1)
#define RX_BUFFER_SIZE 32
#define DISPLAY_INTERVAL 500

// ==================== MODO DE APLICAÇÃO (PROJETO INTEGRADO) ====================
volatile app_mode_t g_mode = MODE_RGB;           // Modo atual (começa no RGB)
volatile uint8_t g_mode_changed = 0;             // Flag para indicar mudança de modo

// ==================== PCF8591 - LEITURAS DO ADC EXTERNO ====================
volatile uint8_t pcf_pot_raw = 0;                // Potenciômetro (AIN0): 0-255
volatile uint8_t pcf_ldr_raw = 0;                // LDR (AIN1): 0-255

// ==================== DAC PCF8591 - GERAÇÃO DE SENO ====================
#define SINE_LUT_SIZE 256
uint8_t sine_lut[SINE_LUT_SIZE];                 // Tabela de lookup do seno (8-bit para PCF8591)
volatile uint8_t sine_index = 0;                 // Índice atual na LUT
volatile uint8_t sine_active = 0;                // Flag se seno está ativo
volatile uint8_t dac_running = 0;                // Flag se DAC está gerando seno

// ==================== PWM RGB ====================
volatile uint16_t pwm_duty_r = 0;
volatile uint16_t pwm_duty_g = 0;
volatile uint16_t pwm_duty_b = 0;

// ==================== BUFFERS UART ====================
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t rx_byte;
uint8_t rx_index = 0;

// FLAGS para comandos UART
volatile uint8_t comando_pendente = 0;
volatile int valor_dac = 0;

// Variáveis para display matriz
volatile uint8_t modo_display = 0;
volatile uint8_t ultimo_valor_sensor = 0;
volatile uint8_t display_toggle = 0;
volatile uint32_t ultimo_toggle_time = 0;

// Variáveis para I2C não-bloqueante (legacy)
volatile uint8_t i2c_busy = 0;
volatile uint8_t i2c_read_channel = 0;
volatile uint8_t i2c_rx_buffer[2];
volatile uint8_t i2c_tx_buffer[2];
volatile uint8_t i2c_read_complete = 0;
volatile uint8_t i2c_last_value = 0;

// Variáveis para SPI não-bloqueante
volatile uint8_t spi_busy = 0;
volatile uint16_t spi_tx_data = 0;

volatile uint8_t modo = 1;

// Timer para leitura periódica do PCF8591
volatile uint32_t last_pcf_read_time = 0;
#define PCF_READ_INTERVAL_MS 20  // Leitura a cada 20ms

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);  // PWM LED verde PB0
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
/* USER CODE BEGIN PFP */

// Funções legadas da matriz MAX7219
void matrixInit(void);
void max7219_write(uint8_t addr, uint8_t data);
void MAX7219_Clear(void);
void MAX7219_ShowLetter(const uint8_t* letter);

// Funções PCF8591 (legadas)
uint8_t PCF8591_ReadAnalog(uint8_t channel);
void PCF8591_WriteDAC(uint8_t value);

// ==================== NOVAS FUNÇÕES DO PROJETO INTEGRADO ====================

// PWM RGB
void PWM_Init(void);
void PWM_Start(void);
void PWM_Stop(void);
void UpdatePwmFromPot(uint8_t pot);

// DAC Seno (via PCF8591)
void BuildSineLut_8bit(uint8_t *lut, uint16_t size, uint8_t amp, uint8_t offset);
void UpdateSineOutput(void);
void StartDacSine(void);
void StopDacSine(void);
void UpdateDacAmplitudeFromLdr(uint8_t ldr);

// Modo de operação
void ApplyModeChange(void);
void ShowModeOnMatrix(app_mode_t mode);

// UART
void processa_comando(char *comando);
void UART_SendString(char* str);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define MAX7219_CS_PORT   GPIOB
#define MAX7219_CS_PIN    GPIO_PIN_6

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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
  MX_SPI1_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();  // PWM para LED verde (LD1 - PB0)
  /* USER CODE BEGIN 2 */
  
  // Declaração externa da variável de status I2C (definida em PCF8591_ReadAnalog)
  extern volatile HAL_StatusTypeDef last_i2c_status;
  
  // Debug: confirma que TIM3 foi inicializado
  char tim3_msg[] = "[INIT] TIM3 configurado para PWM em PB0 (LED verde)\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)tim3_msg, strlen(tim3_msg), 100);
  
  // Teste do PWM: fade-in e fade-out no LED verde para confirmar funcionamento
  char test_msg[] = "[TEST] Testando PWM no LED verde (fade)...\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)test_msg, strlen(test_msg), 100);
  
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);  // Inicia PWM
  
  // Fade-in (0 a 100%)
  for (int i = 0; i <= 999; i += 50) {
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, i);
      HAL_Delay(20);
  }
  // Fade-out (100% a 0)
  for (int i = 999; i >= 0; i -= 50) {
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, i);
      HAL_Delay(20);
  }
  
  char test_done[] = "[TEST] Teste PWM concluido!\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)test_done, strlen(test_done), 100);
  
  // Inicializa matriz LED MAX7219
  matrixInit();
  MAX7219_Clear();
  
  // Mensagem de inicialização
  char msg[] = "\r\n========================================\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 1000);
  char msg2[] = "  NUCLEO-H753ZI - Projeto Integrado\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg2, strlen(msg2), 1000);
  char msg3[] = "  PCF8591 (ADC+DAC) + PWM RGB\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg3, strlen(msg3), 1000);
  char msg4[] = "========================================\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg4, strlen(msg4), 1000);
  
  // Teste de conexão I2C com PCF8591
  char i2c_msg[100];
  HAL_StatusTypeDef i2c_test;
  
  sprintf(i2c_msg, "[I2C] Testando endereco 0x%02X...\r\n", PCF8591_ADDRESS >> 1);
  HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
  
  i2c_test = HAL_I2C_IsDeviceReady(&hi2c1, PCF8591_ADDRESS, 3, 1000);
  sprintf(i2c_msg, "[I2C] IsDeviceReady retornou: %d (0=OK, 1=ERR, 2=BUSY, 3=TIMEOUT)\r\n", (int)i2c_test);
  HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
  
  if (i2c_test == HAL_OK)
  {
      sprintf(i2c_msg, "[OK] PCF8591 encontrado!\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
      
      // Teste de leitura real do canal 0
      uint8_t test_val = PCF8591_ReadAnalog(0);
      sprintf(i2c_msg, "[TEST] Leitura AIN0 = %d (0x%02X) status=%d\r\n", test_val, test_val, (int)last_i2c_status);
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
      
      // Segunda leitura para confirmar
      HAL_Delay(50);
      test_val = PCF8591_ReadAnalog(0);
      sprintf(i2c_msg, "[TEST] Leitura AIN0 (2) = %d (0x%02X) status=%d\r\n", test_val, test_val, (int)last_i2c_status);
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
  }
  else
  {
      sprintf(i2c_msg, "[ERRO] PCF8591 NAO encontrado! Verifique conexoes.\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
      sprintf(i2c_msg, "       SDA=PB9, SCL=PB8, VCC=3.3V, GND=GND\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
      
      // Tenta escanear outros endereços comuns
      sprintf(i2c_msg, "[SCAN] Procurando dispositivos I2C...\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
      
      for (uint8_t addr = 0x48; addr <= 0x4F; addr++)
      {
          if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 100) == HAL_OK)
          {
              sprintf(i2c_msg, "  -> Encontrado dispositivo em 0x%02X\r\n", addr);
              HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 100);
          }
      }
  }
  
  // Informações sobre os modos
  char mode_info[] = "\r\nModos de operacao (Botao Azul para alternar):\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)mode_info, strlen(mode_info), 1000);
  char mode1[] = "  MODO 1 (RGB): PWM RGB controlado pelo potenciometro\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)mode1, strlen(mode1), 1000);
  char mode2[] = "  MODO 2 (DAC): Seno no PCF8591 DAC, amplitude pelo LDR\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)mode2, strlen(mode2), 1000);
  char mode3[] = "  MODO 3 (BOTH): PWM + DAC simultaneos\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)mode3, strlen(mode3), 1000);
  char msg_end[] = "========================================\r\n\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg_end, strlen(msg_end), 1000);
  
  // Constrói LUT do seno com amplitude inicial (8-bit para PCF8591)
  BuildSineLut_8bit(sine_lut, SINE_LUT_SIZE, 127, 128);
  
  // Inicializa PWM (todos os canais)
  PWM_Init();
  
  // Inicia no MODO 1 (RGB)
  g_mode = MODE_RGB;
  PWM_Start();
  ShowModeOnMatrix(g_mode);
  
  // Inicia geração de seno (desabilitado até entrar no modo DAC)
  sine_active = 0;
  
  // Inicia recepção UART por interrupção
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  
  // Inicializa tempo
  ultimo_toggle_time = HAL_GetTick();
  last_pcf_read_time = HAL_GetTick();
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    
    // ==================== LEITURA PERIÓDICA DO PCF8591 ====================
    uint32_t current_time = HAL_GetTick();
    if ((current_time - last_pcf_read_time) >= PCF_READ_INTERVAL_MS)
    {
        last_pcf_read_time = current_time;
        
        // Lê potenciômetro (AIN0) e LDR (AIN1)
        pcf_pot_raw = PCF8591_ReadAnalog(0);  // Potenciômetro
        pcf_ldr_raw = PCF8591_ReadAnalog(1);  // LDR
        
        // Atualiza PWM baseado no potenciômetro (se modo permite)
        if (g_mode == MODE_RGB || g_mode == MODE_BOTH)
        {
            UpdatePwmFromPot(pcf_pot_raw);
        }
        
        // Atualiza amplitude do DAC baseado no LDR (se modo permite)
        if (g_mode == MODE_DAC || g_mode == MODE_BOTH)
        {
            UpdateDacAmplitudeFromLdr(pcf_ldr_raw);
        }
    }
    
    // ==================== VERIFICA MUDANÇA DE MODO ====================
    if (g_mode_changed)
    {
        g_mode_changed = 0;
        ApplyModeChange();
        
        // Mostra modo na matriz e UART
        char mode_msg[60];
        switch(g_mode)
        {
            case MODE_RGB:
                sprintf(mode_msg, "[MODO] RGB - PWM ativo, DAC desativado\r\n");
                break;
            case MODE_DAC:
                sprintf(mode_msg, "[MODO] DAC - Seno ativo, PWM desativado\r\n");
                break;
            case MODE_BOTH:
                sprintf(mode_msg, "[MODO] BOTH - PWM + DAC ativos\r\n");
                break;
        }
        HAL_UART_Transmit(&huart3, (uint8_t*)mode_msg, strlen(mode_msg), 100);
        ShowModeOnMatrix(g_mode);
    }
    
    // ==================== ATUALIZA SENO NO PCF8591 DAC ====================
    if (sine_active)
    {
        UpdateSineOutput();
    }
    
    // ==================== PROCESSA COMANDOS UART PENDENTES ====================
    if (comando_pendente != 0)
    {
        char buffer[80];
        uint8_t valor;
        
        switch(comando_pendente)
        {
            case 1: // Read_AIN0 (Potenciômetro)
                valor = PCF8591_ReadAnalog(0);
                // Calcula percentual como inteiro: (valor * 100) / 255
                sprintf(buffer, "[AIN0] Potenciometro = %d (%d%%)\r\n", valor, (valor * 100) / 255);
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                break;
                
            case 2: // Read_AIN1 (LDR)
                valor = PCF8591_ReadAnalog(1);
                sprintf(buffer, "[AIN1] LDR = %d (%d%%)\r\n", valor, (valor * 100) / 255);
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                break;
                
            case 3: // Read_AIN3
                valor = PCF8591_ReadAnalog(3);
                // Calcula mV: (valor * 3300) / 255, exibe como X.XXV
                {
                    uint32_t mV = (valor * 3300UL) / 255;
                    sprintf(buffer, "[AIN3] Valor = %d (%lu.%02luV)\r\n", valor, mV/1000, (mV%1000)/10);
                }
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                break;
                
            case 4: // Set_DAC PCF8591
                if (valor_dac >= 0 && valor_dac <= 255)
                {
                    PCF8591_WriteDAC((uint8_t)valor_dac);
                    uint32_t mV_dac = (valor_dac * 3300UL) / 255;
                    sprintf(buffer, "[DAC PCF] Valor = %d (%lu.%02luV)\r\n", valor_dac, mV_dac/1000, (mV_dac%1000)/10);
                }
                else
                {
                    sprintf(buffer, "[ERRO] Valor DAC invalido! Use 0-255\r\n");
                }
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                break;
                
            case 5: // Status - mostra valores atuais
                sprintf(buffer, "[STATUS] POT=%d LDR=%d MODE=%d SINE=%d\r\n", 
                        pcf_pot_raw, pcf_ldr_raw, g_mode, sine_active);
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                break;
                
            case 6: // Temp (legado)
                valor = PCF8591_ReadAnalog(1);
                ultimo_valor_sensor = valor;
                modo_display = 1;
                display_toggle = 0;
                sprintf(buffer, "[TEMP] Valor = %d\r\n", valor);
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                MAX7219_ShowLetter(LETTER_T);
                break;
                
            case 7: // Volt (legado)
                valor = PCF8591_ReadAnalog(3);
                ultimo_valor_sensor = valor;
                modo_display = 2;
                display_toggle = 0;
                {
                    uint32_t mV_volt = (valor * 3300UL) / 255;
                    sprintf(buffer, "[VOLT] Valor = %d (%lu.%02luV)\r\n", valor, mV_volt/1000, (mV_volt%1000)/10);
                }
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                MAX7219_ShowLetter(LETTER_V);
                break;
                
            case 8: // LDR (legado)
                valor = PCF8591_ReadAnalog(0);
                ultimo_valor_sensor = valor;
                modo_display = 3;
                display_toggle = 0;
                sprintf(buffer, "[LDR] Luminosidade = %d\r\n", valor);
                HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
                MAX7219_ShowLetter(LETTER_L);
                break;
        }
        comando_pendente = 0;
    }
    
    // ==================== ALTERNA EXIBIÇÃO NA MATRIZ (legado) ====================
    if (modo_display != 0)
    {
        if ((current_time - ultimo_toggle_time) >= DISPLAY_INTERVAL)
        {
            ultimo_toggle_time = current_time;
            display_toggle = !display_toggle;
            
            if (display_toggle)
            {
                if (ultimo_valor_sensor >= 128)
                    MAX7219_ShowLetter(SYMBOL_PLUS);
                else
                    MAX7219_ShowLetter(SYMBOL_MINUS);
            }
            else
            {
                switch(modo_display)
                {
                    case 1: MAX7219_ShowLetter(LETTER_T); break;
                    case 2: MAX7219_ShowLetter(LETTER_V); break;
                    case 3: MAX7219_ShowLetter(LETTER_L); break;
                }
            }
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Macro to configure the PLL clock source
  */
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSI);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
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
  hi2c1.Init.Timing = 0x10707DBC;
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_1LINE;
  hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */
  // Habilita interrupção USART3
  HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function - PWM para RGB
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63;           // 64MHz / 64 = 1MHz
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;             // 1MHz / 1000 = 1kHz PWM
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  
  // Canal 1 - R (PE9)
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  // Canal 2 - G (PE11)
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  // Canal 3 - B (PE13)
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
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
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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
  * @brief TIM3 Initialization Function - PWM para LED verde (PB0 = LD1)
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* TIM3 clock enable */
  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 63;           // 64MHz / 64 = 1MHz
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;             // 1MHz / 1000 = 1kHz PWM
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  
  // Canal 3 - LED verde (PB0)
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configurar GPIO PB0 como TIM3_CH3 */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();  // Para PWM TIM1

  /*Configure GPIO pin Output Level (LD1/PB0 é controlado por PWM) */
  HAL_GPIO_WritePin(GPIOB, LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin (Blue Button) com EXTI */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;  // Interrupção na borda de descida
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD3_Pin CS_Pin LD2_Pin (LD1/PB0 é PWM via TIM3) */
  GPIO_InitStruct.Pin = LD3_Pin|CS_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  // Habilita interrupção EXTI para botão azul (PC13 = EXTI13)
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  
  // Configuração dos pinos PA4 (DAC_OUT1) e PA3 (ADC_IN15) - Analog
  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  
  // Configuração dos pinos PWM TIM1: PE9 (CH1), PE11 (CH2), PE13 (CH3)
  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// ==================== FUNÇÕES MAX7219 (MATRIZ LED) ====================

void max7219_write(uint8_t Addr, uint8_t data)
{
    uint16_t txData = ((uint16_t)Addr << 8) | data;
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, (uint8_t*)&txData, 1, 100);
    while (HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
    HAL_Delay(1);
}

void matrixInit(void)
{
    HAL_Delay(100);
    max7219_write(0x0F, 0x00);  // display test OFF
    max7219_write(0x0C, 0x00);  // shutdown
    max7219_write(0x09, 0x00);  // no decode
    max7219_write(0x0A, 0x08);  // intensidade média
    max7219_write(0x0B, 0x07);  // scan limit: 8 linhas
    for (uint8_t i = 1; i <= 8; i++)
        max7219_write(i, 0x00);
    HAL_Delay(10);
    max7219_write(0x0C, 0x01);  // normal operation
    HAL_Delay(10);
}

void MAX7219_Clear(void)
{
    for (uint8_t row = 1; row <= 8; row++)
        max7219_write(row, 0x00);
}

void MAX7219_ShowLetter(const uint8_t* letter)
{
    for (uint8_t row = 0; row < 8; row++)
        max7219_write(row + 1, letter[row]);
}

void ShowModeOnMatrix(app_mode_t mode)
{
    modo_display = 0;  // Desabilita alternância automática
    switch(mode)
    {
        case MODE_RGB:
            MAX7219_ShowLetter(NUMBER_1);
            break;
        case MODE_DAC:
            MAX7219_ShowLetter(NUMBER_2);
            break;
        case MODE_BOTH:
            MAX7219_ShowLetter(NUMBER_3);
            break;
    }
}

// ==================== FUNÇÕES UART ====================

void UART_SendString(char* str)
{
    HAL_UART_Transmit(&huart3, (uint8_t*)str, strlen(str), 100);
}

// ==================== FUNÇÕES PCF8591 (ADC EXTERNO I2C) ====================

// Variável global para debug I2C
volatile HAL_StatusTypeDef last_i2c_status = HAL_OK;
volatile uint8_t last_i2c_error = 0;  // 0=OK, 1=TX error, 2=RX error

uint8_t PCF8591_ReadAnalog(uint8_t channel)
{
    // Control byte para PCF8591:
    // Bit 6: 1 = Analog output enable (para usar DAC)
    // Bit 1-0: Channel number (0-3)
    uint8_t control_byte = 0x40 | (channel & 0x03);
    uint8_t rx_data[3] = {0, 0, 0};
    
    // Envia o byte de controle para selecionar canal
    last_i2c_status = HAL_I2C_Master_Transmit(&hi2c1, PCF8591_ADDRESS, &control_byte, 1, 100);
    if (last_i2c_status != HAL_OK)
    {
        last_i2c_error = 1;  // TX error
        return 0;
    }
    
    // Lê 3 bytes consecutivos
    last_i2c_status = HAL_I2C_Master_Receive(&hi2c1, PCF8591_ADDRESS, rx_data, 3, 100);
    if (last_i2c_status != HAL_OK)
    {
        last_i2c_error = 2;  // RX error
        return 0;
    }
    
    // Sucesso!
    last_i2c_error = 0;
    
    // Retorna o terceiro byte (valor mais estável)
    return rx_data[2];
}

void PCF8591_WriteDAC(uint8_t value)
{
    uint8_t tx_data[2] = {0x40, value};
    HAL_I2C_Master_Transmit(&hi2c1, PCF8591_ADDRESS, tx_data, 2, 100);
}

// ==================== FUNÇÕES PWM LED ====================

void PWM_Init(void)
{
    // PWM TIM3_CH3 para LED verde (PB0) - já inicializado em MX_TIM3_Init()
    // Garante que CCR começa em 0
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    
    // TIM1 para pinos externos PE9/PE11/PE13 (opcional RGB externo)
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
}

void PWM_Start(void)
{
    // Inicia PWM no LED verde da placa (PB0 = TIM3_CH3)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    
    // Inicia PWM nos pinos externos (PE9/PE11/PE13 = TIM1) para RGB externo
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}

void PWM_Stop(void)
{
    // Para PWM no LED verde
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    
    // Para PWM nos pinos externos
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
}

/**
  * @brief  Atualiza PWM baseado no potenciômetro
  * @param  pot: valor do potenciômetro (0-255)
  * @note   Controla intensidade do LED verde (PB0) via PWM
  *         pot=0 -> 0% duty (apagado), pot=255 -> 100% duty (máximo)
  */
void UpdatePwmFromPot(uint8_t pot)
{
    // Verifica se houve erro I2C na última leitura
    extern volatile uint8_t last_i2c_error;
    
    // Normaliza 0-255 para 0-999 (período do PWM)
    uint16_t duty = (uint16_t)((pot * 999UL) / 255);
    
    // Debug: mostra valores a cada segundo
    static uint32_t last_debug_time = 0;
    uint32_t now = HAL_GetTick();
    if ((now - last_debug_time) >= 1000)
    {
        last_debug_time = now;
        char dbg[80];
        
        // Verifica se houve erro I2C
        if (last_i2c_error == 1) {
            sprintf(dbg, "[ERRO I2C] TX falhou! Status=%d\r\n", (int)last_i2c_status);
        } else if (last_i2c_error == 2) {
            sprintf(dbg, "[ERRO I2C] RX falhou! Status=%d\r\n", (int)last_i2c_status);
        } else {
            sprintf(dbg, "[PWM] POT=%d -> Duty=%d/999 (%d%%)\r\n", pot, duty, (duty * 100) / 999);
        }
        HAL_UART_Transmit(&huart3, (uint8_t*)dbg, strlen(dbg), 50);
    }
    
    // Se houve erro I2C, não atualiza PWM
    if (last_i2c_error != 0) return;
    
    // *** PRINCIPAL: Aplica PWM no LED verde da placa (PB0 = TIM3_CH3) ***
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty);
    
    // Também aplica nos pinos externos TIM1 para LED RGB externo (se conectado)
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);  // PE9
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);  // PE11
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);  // PE13
    
    // Feedback visual nos outros LEDs da placa (ON/OFF via GPIO)
    if (duty > 500)
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);    // Amarelo
    else
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    
    if (duty > 800)
        HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);    // Vermelho
    else
        HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
}

// ==================== FUNÇÕES DAC SENO (via PCF8591) ====================

/**
  * @brief  Constrói tabela de lookup (LUT) do seno para 8-bit DAC
  * @param  lut: ponteiro para o array de destino
  * @param  size: tamanho da LUT (tipicamente 256)
  * @param  amp: amplitude do seno (0 a 127 para DAC 8-bit)
  * @param  offset: offset DC (tipicamente 128 para centralizar)
  */
void BuildSineLut_8bit(uint8_t *lut, uint16_t size, uint8_t amp, uint8_t offset)
{
    for (uint16_t i = 0; i < size; i++)
    {
        // Calcula seno: sin(2*pi*i/size) varia de -1 a +1
        // Multiplica por amplitude e adiciona offset
        double angle = (2.0 * M_PI * i) / size;
        double sine_val = sin(angle);
        int32_t value = (int32_t)(offset + (int32_t)(amp * sine_val));
        
        // Limita ao range do DAC 8-bit (0-255)
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        
        lut[i] = (uint8_t)value;
    }
}

/**
  * @brief  Atualiza saída do seno no PCF8591 DAC (chamada no loop principal)
  * @note   Incrementa o índice da LUT e envia o valor ao PCF8591
  */
void UpdateSineOutput(void)
{
    static uint32_t last_sine_time = 0;
    uint32_t current_time = HAL_GetTick();
    
    // Atualiza a cada ~1ms para ~100Hz com 256 pontos (1000/256 ≈ 4ms por amostra)
    // Usando 1ms dá ~4Hz, usando cada loop dá mais rápido
    // Para ~50Hz: 1000ms / 50Hz / 256 amostras ≈ 0.08ms (muito rápido para polling)
    // Vamos usar ~10ms para 256 pontos = ~0.4Hz (demonstração)
    // Para teste, usando 2ms = ~2Hz senoidal
    if ((current_time - last_sine_time) >= 2)
    {
        last_sine_time = current_time;
        
        // Envia valor atual para o DAC do PCF8591
        PCF8591_WriteDAC(sine_lut[sine_index]);
        
        // Incrementa índice circular
        sine_index++;
        if (sine_index >= SINE_LUT_SIZE)
        {
            sine_index = 0;
        }
    }
}

/**
  * @brief  Inicia geração de seno via PCF8591 DAC
  */
void StartDacSine(void)
{
    sine_index = 0;
    sine_active = 1;
}

/**
  * @brief  Para geração de seno
  */
void StopDacSine(void)
{
    sine_active = 0;
    // Coloca DAC em ~0V
    PCF8591_WriteDAC(0);
}

/**
  * @brief  Atualiza amplitude do seno baseado no LDR
  * @param  ldr: valor do LDR (0-255)
  * @note   ldr=0 -> amplitude mínima, ldr=255 -> amplitude máxima
  *         A LUT é reconstruída com a nova amplitude
  */
void UpdateDacAmplitudeFromLdr(uint8_t ldr)
{
    // Calcula nova amplitude: ldr 0-255 -> amp 0-127
    uint8_t new_amp = (uint8_t)((ldr * 127UL) / 255);
    
    // Reconstrói a LUT com nova amplitude (8-bit)
    BuildSineLut_8bit(sine_lut, SINE_LUT_SIZE, new_amp, 128);
}

// ==================== FUNÇÃO DE MUDANÇA DE MODO ====================

/**
  * @brief  Aplica mudança de modo (chamada do loop principal)
  */
void ApplyModeChange(void)
{
    switch(g_mode)
    {
        case MODE_RGB:
            // PWM ativo, DAC desativado
            StopDacSine();
            PWM_Start();
            break;
            
        case MODE_DAC:
            // DAC ativo, PWM desativado
            PWM_Stop();
            // Apaga LEDs da placa (LD1/PB0 é controlado via PWM_Stop, não GPIO)
            HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
            StartDacSine();
            break;
            
        case MODE_BOTH:
            // Ambos ativos
            PWM_Start();
            StartDacSine();
            break;
    }
}

// ==================== CALLBACKS ====================

// Callback de conclusão da transmissão SPI
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi->Instance == SPI1)
    {
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
        spi_busy = 0;
    }
}

// Callback de conclusão da transmissão I2C
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance == I2C1)
    {
        if(i2c_read_channel != 0xFF)
        {
            HAL_I2C_Master_Receive_IT(&hi2c1, PCF8591_ADDRESS, (uint8_t*)i2c_rx_buffer, 2);
        }
        else
        {
            i2c_busy = 0;
        }
    }
}

// Callback de conclusão da recepção I2C
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance == I2C1)
    {
        i2c_last_value = i2c_rx_buffer[1];
        i2c_read_complete = 1;
        i2c_read_channel = 0xFF;
        i2c_busy = 0;
    }
}

// Callback UART - recepção de byte
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (rx_byte != '\n' && rx_byte != '\r' && rx_index < RX_BUFFER_SIZE - 1)
    {
        rx_buffer[rx_index++] = rx_byte;
    }
    else if (rx_index > 0)
    {
        rx_buffer[rx_index] = '\0';
        processa_comando((char*)rx_buffer);
        rx_index = 0;
    }
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

// Callback EXTI - Botão Azul
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == B1_Pin)
    {
        // Debounce simples via flag
        static uint32_t last_press = 0;
        uint32_t now = HAL_GetTick();
        
        if ((now - last_press) > 200)  // 200ms debounce
        {
            last_press = now;
            
            // Alterna modo: RGB -> DAC -> BOTH -> RGB
            g_mode = (app_mode_t)((g_mode + 1) % 3);
            g_mode_changed = 1;  // Sinaliza para o loop principal
        }
    }
}

// ==================== PROCESSAMENTO DE COMANDOS UART ====================

void processa_comando(char* comando)
{
    if(strcmp(comando, "Read_AIN0") == 0 || strcmp(comando, "pot") == 0 || strcmp(comando, "POT") == 0) {
        comando_pendente = 1;
    }
    else if(strcmp(comando, "Read_AIN1") == 0 || strcmp(comando, "ldr") == 0 || strcmp(comando, "LDR") == 0) {
        comando_pendente = 2;
    }
    else if(strcmp(comando, "Read_AIN3") == 0) {
        comando_pendente = 3;
    }
    else if(strncmp(comando, "Set_DAC_", 8) == 0) {
        valor_dac = atoi(&comando[8]);
        comando_pendente = 4;
    }
    else if(strcmp(comando, "status") == 0 || strcmp(comando, "Status") == 0 || strcmp(comando, "STATUS") == 0) {
        comando_pendente = 5;
    }
    else if(strcmp(comando, "Temp") == 0 || strcmp(comando, "temp") == 0 || strcmp(comando, "TEMP") == 0) {
        comando_pendente = 6;
    }
    else if(strcmp(comando, "Volt") == 0 || strcmp(comando, "volt") == 0 || strcmp(comando, "VOLT") == 0) {
        comando_pendente = 7;
    }
    else if(strcmp(comando, "help") == 0 || strcmp(comando, "Help") == 0 || strcmp(comando, "HELP") == 0) {
        char help[] = "\r\n========= COMANDOS =========\r\n"
                      "  pot/Read_AIN0 - Potenciometro\r\n"
                      "  ldr/Read_AIN1 - LDR\r\n"
                      "  status        - Valores atuais\r\n"
                      "  Set_DAC_XXX   - DAC PCF8591\r\n"
                      "  Temp/Volt     - Legado\r\n"
                      "============================\r\n"
                      "Botao Azul: alterna modos\r\n\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t*)help, strlen(help), 500);
    }
    else {
        char buffer[60];
        sprintf(buffer, "[ERRO] Comando invalido: '%s'\r\n", comando);
        HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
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
