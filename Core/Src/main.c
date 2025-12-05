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
#include <stdio.h>    // sprintf
#include <stdlib.h>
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

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */
// ==================== DEFINIÇÕES DE CARACTERES PARA MATRIZ 8x8 ====================
const uint8_t LETTER_T[8] = {
  0x7F, // XXXXXXX
  0x08, //    X
  0x08, //    X
  0x08, //    X
  0x08, //    X
  0x08, //    X
  0x08, //    X
  0x00
};

const uint8_t LETTER_V[8] = {
  0x41, // X     X
  0x41, // X     X
  0x22, //  X   X
  0x22, //  X   X
  0x14, //   X X
  0x14, //   X X
  0x08, //    X
  0x00
};

const uint8_t LETTER_L[8] = {
  0x40, // X
  0x40, // X
  0x40, // X
  0x40, // X
  0x40, // X
  0x40, // X
  0x7F, // XXXXXXX
  0x00
};

const uint8_t SYMBOL_PLUS[8] = {
  0x00, //
  0x08, //    X
  0x08, //    X
  0x3E, //  XXXXX
  0x08, //    X
  0x08, //    X
  0x00, //
  0x00
};

const uint8_t SYMBOL_MINUS[8] = {
  0x00, //
  0x00, //
  0x00, //
  0x3E, //  XXXXX
  0x00, //
  0x00, //
  0x00, //
  0x00
};

const uint8_t LETTER_A[8] = {
  0x18, //   XX
  0x24, //  X  X
  0x42, // X    X
  0x7E, // XXXXXX
  0x42, // X    X
  0x42, // X    X
  0x42, // X    X
  0x00
};

// ==================== DEFINIÇÕES ====================
#define PCF8591_ADDRESS (0x48 << 1)   // se A0–A2 = GND
#define RX_BUFFER_SIZE 32
#define DISPLAY_INTERVAL 500  // Intervalo de alternância em ms

// ==================== BUFFERS E VARIÁVEIS ====================
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t rx_byte;
uint8_t rx_index = 0;

// FLAGS para comandos UART (Read_AIN0, Read_AIN1, Read_AIN3, Set_DAC)
volatile uint8_t comando_pendente = 0; // 0 = nenhum, 1 = AIN0, 2 = AIN1, 3 = AIN3, 4 = DAC
volatile int valor_dac = 0;

// ==================== MODO DE EXIBIÇÃO NA MATRIZ ====================
// modo_display: 0 = idle, 1 = Temp, 2 = Volt, 3 = LDR
volatile uint8_t modo_display = 0;
volatile uint8_t ultimo_valor_sensor = 0;
volatile uint8_t display_toggle = 0;  // 0 = mostra letra, 1 = mostra sinal
volatile uint32_t ultimo_toggle_time = 0;

// Variáveis para I2C não-bloqueante
volatile uint8_t i2c_busy = 0;
volatile uint8_t i2c_read_channel = 0;
volatile uint8_t i2c_rx_buffer[2];
volatile uint8_t i2c_tx_buffer[2];
volatile uint8_t i2c_read_complete = 0;
volatile uint8_t i2c_last_value = 0;

// Variáveis para SPI não-bloqueante
volatile uint8_t spi_busy = 0;
volatile uint16_t spi_tx_data = 0;

volatile uint8_t modo = 1; // Começa em Modo 1
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
uint8_t PCF8591_ReadAnalog(uint8_t channel);
void processa_comando(char *comando);
void matrixInit(void);
void max7219_write(uint8_t addr, uint8_t data);
void max7219_write_IT(uint8_t addr, uint8_t data);
void MAX7219_TestPattern(void);
void MAX7219_Clear(void);
void MAX7219_ShowA(void);
void MAX7219_ShowLetter(const uint8_t* letter);
void PCF8591_WriteDAC(uint8_t value);
void PCF8591_WriteDAC_IT(uint8_t value);
void PCF8591_StartRead_IT(uint8_t channel);
void Process_Display_Mode(void);
void UART_SendString(char* str);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define MAX7219_CS_PORT   GPIOA      // ajuste se seu CS não for PA6
#define MAX7219_CS_PIN    GPIO_PIN_6
#define PCF8591_ADDRESS   0x90       // Endereço I2C do PCF8591 (0x48 << 1)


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
  /* USER CODE BEGIN 2 */
  matrixInit();
  MAX7219_Clear();
  
  // Mensagem de inicialização
  char msg[] = "\r\n========================================\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 1000);
  char msg2[] = "  NUCLEO-H753ZI - Sistema de Sensores\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg2, strlen(msg2), 1000);
  char msg3[] = "========================================\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)msg3, strlen(msg3), 1000);
  
  // Teste de conexão I2C com PCF8591
  char i2c_msg[80];
  if (HAL_I2C_IsDeviceReady(&hi2c1, PCF8591_ADDRESS, 3, 1000) == HAL_OK)
  {
      sprintf(i2c_msg, "[OK] PCF8591 encontrado no endereco 0x%02X\r\n", PCF8591_ADDRESS >> 1);
  }
  else
  {
      sprintf(i2c_msg, "[ERRO] PCF8591 NAO encontrado! Verifique SDA(PB9) e SCL(PB8)\r\n");
  }
  HAL_UART_Transmit(&huart3, (uint8_t*)i2c_msg, strlen(i2c_msg), 1000);
  
  // Lista de comandos disponíveis
  char help_msg[] = "\r\nComandos disponiveis:\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help_msg, strlen(help_msg), 1000);
  char help1[] = "  Temp        - Ler temperatura (AIN1)\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help1, strlen(help1), 1000);
  char help2[] = "  Volt        - Ler tensao/potenciometro (AIN3)\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help2, strlen(help2), 1000);
  char help3[] = "  LDR         - Ler luminosidade (AIN0)\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help3, strlen(help3), 1000);
  char help4[] = "  Read_AIN0   - Ler canal analogico 0\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help4, strlen(help4), 1000);
  char help5[] = "  Read_AIN1   - Ler canal analogico 1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help5, strlen(help5), 1000);
  char help6[] = "  Read_AIN3   - Ler canal analogico 3\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help6, strlen(help6), 1000);
  char help7[] = "  Set_DAC_XXX - Definir DAC (0-255)\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help7, strlen(help7), 1000);
  char help8[] = "========================================\r\n\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)help8, strlen(help8), 1000);
  
  // Inicia recepção por interrupção (1 byte por vez)
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  
  // Inicializa tempo de toggle
  ultimo_toggle_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  // ==================== PROCESSA COMANDOS PENDENTES ====================
	  if (comando_pendente != 0)
	  {
		  char buffer[80];
		  uint8_t valor;
		  
		  switch(comando_pendente)
		  {
			  case 1: // Read_AIN0 (LDR)
				  valor = PCF8591_ReadAnalog(0);
				  sprintf(buffer, "[AIN0] LDR/Luminosidade = %d (%.1f%%)\r\n", valor, (valor/255.0)*100);
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  break;
				  
			  case 2: // Read_AIN1 (Temperatura)
				  valor = PCF8591_ReadAnalog(1);
				  sprintf(buffer, "[AIN1] Temperatura = %d (%.1f%%)\r\n", valor, (valor/255.0)*100);
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  break;
				  
			  case 3: // Read_AIN3 (Potenciômetro/Tensão)
				  valor = PCF8591_ReadAnalog(3);
				  sprintf(buffer, "[AIN3] Potenciometro/Tensao = %d (%.2fV)\r\n", valor, (valor/255.0)*3.3);
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  break;
				  
			  case 4: // Set_DAC
				  if (valor_dac >= 0 && valor_dac <= 255)
				  {
					  PCF8591_WriteDAC((uint8_t)valor_dac);
					  sprintf(buffer, "[DAC] Valor definido = %d (%.2fV)\r\n", valor_dac, (valor_dac/255.0)*3.3);
				  }
				  else
				  {
					  sprintf(buffer, "[ERRO] Valor DAC invalido! Use 0-255\r\n");
				  }
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  break;
				  
			  case 5: // Temp - Leitura de temperatura com exibição na matriz
				  valor = PCF8591_ReadAnalog(1);
				  ultimo_valor_sensor = valor;
				  modo_display = 1;
				  display_toggle = 0;
				  ultimo_toggle_time = HAL_GetTick();
				  sprintf(buffer, "[TEMP] Temperatura = %d -> Matriz: T%c\r\n", valor, (valor >= 128) ? '+' : '-');
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  MAX7219_ShowLetter(LETTER_T);
				  break;
				  
			  case 6: // Volt - Leitura de tensão com exibição na matriz
				  valor = PCF8591_ReadAnalog(3);
				  ultimo_valor_sensor = valor;
				  modo_display = 2;
				  display_toggle = 0;
				  ultimo_toggle_time = HAL_GetTick();
				  sprintf(buffer, "[VOLT] Tensao = %d (%.2fV) -> Matriz: V%c\r\n", valor, (valor/255.0)*3.3, (valor >= 128) ? '+' : '-');
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  MAX7219_ShowLetter(LETTER_V);
				  break;
				  
			  case 7: // LDR - Leitura de luminosidade com exibição na matriz
				  valor = PCF8591_ReadAnalog(0);
				  ultimo_valor_sensor = valor;
				  modo_display = 3;
				  display_toggle = 0;
				  ultimo_toggle_time = HAL_GetTick();
				  sprintf(buffer, "[LDR] Luminosidade = %d -> Matriz: L%c\r\n", valor, (valor >= 128) ? '+' : '-');
				  HAL_UART_Transmit(&huart3, (uint8_t*)buffer, strlen(buffer), 100);
				  MAX7219_ShowLetter(LETTER_L);
				  break;
		  }
		  comando_pendente = 0;
	  }
	  
	  // ==================== ALTERNA EXIBIÇÃO NA MATRIZ (500ms) ====================
	  if (modo_display != 0)
	  {
		  uint32_t current_time = HAL_GetTick();
		  if ((current_time - ultimo_toggle_time) >= DISPLAY_INTERVAL)
		  {
			  ultimo_toggle_time = current_time;
			  display_toggle = !display_toggle;
			  
			  if (display_toggle)
			  {
				  // Mostra o sinal (+ ou -)
				  if (ultimo_valor_sensor >= 128)
				  {
					  MAX7219_ShowLetter(SYMBOL_PLUS);
				  }
				  else
				  {
					  MAX7219_ShowLetter(SYMBOL_MINUS);
				  }
			  }
			  else
			  {
				  // Mostra a letra correspondente ao modo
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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin CS_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|CS_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void loop_spi_test(void)
{
    while (1)
    {
        max7219_write(0x0F, 0x01); // tenta forçar display test ON
        HAL_Delay(200);
    }
}


void max7219_write(uint8_t Addr, uint8_t data)
{
    // Combina endereço e dados em um único valor de 16 bits
    uint16_t txData = ((uint16_t)Addr << 8) | data;

    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);  // CS LOW
    HAL_SPI_Transmit(&hspi1, (uint8_t*)&txData, 1, 100);      // 1 palavra de 16 bits
    while (HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY);  // aguarda SPI terminar
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);    // CS HIGH
    HAL_Delay(1);  // pequeno delay para MAX7219 processar
}


void matrixInit(void)
{
    HAL_Delay(100);             // aguarda power-on do MAX7219
    max7219_write(0x0F, 0x00);  // display test OFF
    max7219_write(0x0C, 0x00);  // shutdown
    max7219_write(0x09, 0x00);  // no decode
    max7219_write(0x0A, 0x08);  // intensidade média (0–15)
    max7219_write(0x0B, 0x07);  // scan limit: 8 linhas (0–7)

    // limpa todas as linhas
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

void MAX7219_TestPattern(void)
{
    MAX7219_Clear();
    for (uint8_t i = 0; i < 8; i++)
        max7219_write(i + 1, (1 << i));
}


void MAX7219_ShowA(void)
{
    MAX7219_Clear();
    HAL_Delay(5);
    for (uint8_t row = 0; row < 8; row++)
        max7219_write(row + 1, LETTER_A[row]);
}

// Função genérica para mostrar qualquer caractere na matriz
void MAX7219_ShowLetter(const uint8_t* letter)
{
    for (uint8_t row = 0; row < 8; row++)
        max7219_write(row + 1, letter[row]);
}

// Função para enviar string pela UART
void UART_SendString(char* str)
{
    HAL_UART_Transmit(&huart3, (uint8_t*)str, strlen(str), 100);
}



uint8_t PCF8591_ReadAnalog(uint8_t channel){
    uint8_t config_byte = 0x40 | (channel & 0x03);  // 0x40 habilita DAC + seleciona canal
    uint8_t analog_data[2];
    HAL_StatusTypeDef status;

    // Envia o byte de controle para selecionar o canal
    status = HAL_I2C_Master_Transmit(&hi2c1, PCF8591_ADDRESS, &config_byte, 1, 1000);
    if (status != HAL_OK)
    {
        return 0xFF;  // Erro na transmissão - retorna 255 para indicar erro
    }
    HAL_Delay(10);

    // Lê 2 bytes: o primeiro é o valor anterior, o segundo é o valor atual
    status = HAL_I2C_Master_Receive(&hi2c1, PCF8591_ADDRESS, analog_data, 2, 1000);
    if (status != HAL_OK)
    {
        return 0xFE;  // Erro na recepção - retorna 254 para indicar erro
    }
    
    return analog_data[1];  // Retorna o segundo byte (valor atual)
}

void PCF8591_WriteDAC(uint8_t value) {
    uint8_t config_byte = 0x40; // Modo DAC
    uint8_t tx_data[2] = {config_byte, value};
    HAL_I2C_Master_Transmit(&hi2c1, PCF8591_ADDRESS, tx_data, 2, 1000);
    HAL_Delay(10);
}

// ==================== FUNÇÕES COM INTERRUPÇÃO (NÃO-BLOQUEANTE) ====================

// Função para escrita SPI por interrupção (não-bloqueante)
void max7219_write_IT(uint8_t Addr, uint8_t data)
{
    // Aguarda se há transmissão em andamento
    while(spi_busy);
    
    spi_busy = 1;
    spi_tx_data = ((uint16_t)Addr << 8) | data;
    
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit_IT(&hspi1, (uint8_t*)&spi_tx_data, 1);
}

// Callback de conclusão da transmissão SPI
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi->Instance == SPI1)
    {
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
        spi_busy = 0;
    }
}

// Função para iniciar leitura I2C por interrupção
void PCF8591_StartRead_IT(uint8_t channel)
{
    if(i2c_busy) return;
    
    i2c_busy = 1;
    i2c_read_channel = channel;
    i2c_tx_buffer[0] = 0x40 | (channel & 0x03);
    
    HAL_I2C_Master_Transmit_IT(&hi2c1, PCF8591_ADDRESS, (uint8_t*)i2c_tx_buffer, 1);
}

// Função para escrita DAC por interrupção
void PCF8591_WriteDAC_IT(uint8_t value)
{
    if(i2c_busy) return;
    
    i2c_busy = 1;
    i2c_tx_buffer[0] = 0x40;
    i2c_tx_buffer[1] = value;
    
    HAL_I2C_Master_Transmit_IT(&hi2c1, PCF8591_ADDRESS, (uint8_t*)i2c_tx_buffer, 2);
}

// Callback de conclusão da transmissão I2C
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance == I2C1)
    {
        // Se era uma operação de leitura, inicia a recepção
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

// Callback chamado quando um byte é recebido pela UART
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (rx_byte != '\n' && rx_byte != '\r' && rx_index < RX_BUFFER_SIZE - 1) {
		rx_buffer[rx_index++] = rx_byte;
	} else if (rx_index > 0) {
		rx_buffer[rx_index] = '\0';
		processa_comando((char*)rx_buffer);
		rx_index = 0;
	}
	HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

void processa_comando(char* comando) {
    // Comandos para leitura direta dos canais analógicos
    if(strcmp(comando, "Read_AIN0") == 0) {
        comando_pendente = 1;
    } else if(strcmp(comando, "Read_AIN1") == 0) {
        comando_pendente = 2;
    } else if(strcmp(comando, "Read_AIN3") == 0) {
        comando_pendente = 3;
    } else if(strncmp(comando, "Set_DAC_", 8) == 0) {
        valor_dac = atoi(&comando[8]);
        comando_pendente = 4;
    }
    // Comandos para exibição na matriz de LEDs
    else if(strcmp(comando, "Temp") == 0 || strcmp(comando, "temp") == 0 || strcmp(comando, "TEMP") == 0) {
        comando_pendente = 5;  // Temperatura - AIN1
    } else if(strcmp(comando, "Volt") == 0 || strcmp(comando, "volt") == 0 || strcmp(comando, "VOLT") == 0) {
        comando_pendente = 6;  // Tensão - AIN3 (potenciômetro)
    } else if(strcmp(comando, "LDR") == 0 || strcmp(comando, "ldr") == 0 || strcmp(comando, "Ldr") == 0) {
        comando_pendente = 7;  // Luminosidade - AIN0
    }
    // Comando de ajuda
    else if(strcmp(comando, "help") == 0 || strcmp(comando, "Help") == 0 || strcmp(comando, "HELP") == 0) {
        char help[] = "\r\nComandos disponiveis:\r\n"
                      "  Temp        - Temperatura (matriz: T+/-)\r\n"
                      "  Volt        - Tensao (matriz: V+/-)\r\n"
                      "  LDR         - Luminosidade (matriz: L+/-)\r\n"
                      "  Read_AIN0   - Ler canal 0\r\n"
                      "  Read_AIN1   - Ler canal 1\r\n"
                      "  Read_AIN3   - Ler canal 3\r\n"
                      "  Set_DAC_XXX - Definir DAC (0-255)\r\n\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t*)help, strlen(help), 500);
    }
    // Comando inválido
    else {
        char buffer[60];
        sprintf(buffer, "[ERRO] Comando invalido: '%s'. Digite 'help'\r\n", comando);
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
