# Projeto Integrado - NUCLEO-H753ZI

## PCF8591 (ADC+DAC) + PWM RGB

## Descrição do Projeto

Sistema embarcado utilizando a placa **NUCLEO-H753ZI** que implementa:

- Interface **I2C** para comunicação com módulo **PCF8591** (ADC 8-bit com 4 canais + DAC 8-bit)
- **PWM RGB** para controle de intensidade de LED RGB (3 canais via TIM1)
- **DAC do PCF8591** gerando sinal senoidal contínuo
- **Botão Azul** para alternar entre modos de operação
- Interface **SPI** para matriz de LEDs 8x8 (MAX7219)
- Interface **USART3** para comunicação com PC via terminal serial

## Modos de Operação

O sistema possui 3 modos de operação, alternados pelo **Botão Azul (PC13)**:

| Modo  | Nome      | Descrição                                                      |
| ----- | --------- | -------------------------------------------------------------- |
| **1** | MODE_RGB  | PWM RGB ativo (controlado pelo potenciômetro), DAC desativado  |
| **2** | MODE_DAC  | DAC seno ativo no PCF8591 (amplitude pelo LDR), PWM desativado |
| **3** | MODE_BOTH | PWM + DAC ativos simultaneamente                               |

## Hardware Utilizado

- **NUCLEO-H753ZI** - Placa de desenvolvimento STM32H753
- **PCF8591** - Conversor ADC/DAC I2C com 4 canais analógicos + 1 saída DAC
- **MAX7219** - Controlador de matriz de LEDs 8x8 via SPI
- **Potenciômetro** - Conectado ao AIN0 do PCF8591
- **LDR** - Conectado ao AIN1 do PCF8591
- **LED RGB** (opcional) - Conectado aos pinos PWM PE9/PE11/PE13

## Conexões

### I2C1 (PCF8591)

| NUCLEO-H753ZI | PCF8591 |
| ------------- | ------- |
| PB8 (SCL)     | SCL     |
| PB9 (SDA)     | SDA     |
| 3.3V          | VCC     |
| GND           | GND     |

### SPI1 (MAX7219)

| NUCLEO-H753ZI | MAX7219 |
| ------------- | ------- |
| PA5 (SCK)     | CLK     |
| PA7 (MOSI)    | DIN     |
| PB6 (CS)      | CS      |
| 5V            | VCC     |
| GND           | GND     |

### PWM RGB (TIM1)

| NUCLEO-H753ZI   | LED RGB      |
| --------------- | ------------ |
| PE9 (TIM1_CH1)  | R (Vermelho) |
| PE11 (TIM1_CH2) | G (Verde)    |
| PE13 (TIM1_CH3) | B (Azul)     |

### DAC do PCF8591

A saída DAC (AOUT) do PCF8591 está disponível no módulo. Conecte a um osciloscópio ou
LED para visualizar o sinal senoidal gerado.

### USART3 (PC via USB)

- Conecte o cabo USB na porta ST-LINK da NUCLEO
- Baudrate: 115200 bps
- 8 bits, sem paridade, 1 stop bit

### Botão Azul (EXTI)

| Pino | Função                     |
| ---- | -------------------------- |
| PC13 | Botão azul (alterna modos) |

## Funcionalidades Implementadas

### 1. Leitura PCF8591 (I2C)

- Leitura periódica (20ms) dos canais AIN0 (potenciômetro) e AIN1 (LDR)
- Tratamento da primeira amostra inválida do PCF8591
- Variáveis globais: `pcf_pot_raw` e `pcf_ldr_raw` (0-255)

### 2. PWM RGB (TIM1)

- 3 canais PWM a 1kHz (TIM1_CH1/CH2/CH3)
- Duty-cycle proporcional ao potenciômetro (0-100%)
- Política: mesmo duty para R, G, B (branco com intensidade variável)
- Função: `UpdatePwmFromPot(uint8_t pot)`

### 3. DAC Seno (via PCF8591)

- Geração de seno contínuo usando LUT de 256 pontos (8-bit)
- Atualização por polling no loop principal (~2ms por amostra)
- Amplitude controlada pelo LDR (0-255 → 0-127)
- Funções: `BuildSineLut_8bit()`, `StartDacSine()`, `UpdateDacAmplitudeFromLdr()`

### 4. Botão Azul (EXTI PC13)

- Interrupção na borda de descida
- Debounce de 200ms
- Alterna entre os 3 modos de operação

## Comandos UART Disponíveis

| Comando             | Descrição                              |
| ------------------- | -------------------------------------- |
| `pot` / `Read_AIN0` | Lê potenciômetro (AIN0)                |
| `ldr` / `Read_AIN1` | Lê LDR (AIN1)                          |
| `Read_AIN3`         | Lê canal analógico 3                   |
| `status`            | Mostra valores atuais (POT, LDR, MODE) |
| `Set_DAC_XXX`       | Define DAC do PCF8591 (0-255)          |
| `Temp` / `Volt`     | Comandos legados para matriz           |
| `help`              | Lista de comandos                      |

## Variáveis para Debug

Para validar o funcionamento, observe estas variáveis no debugger:

```c
volatile uint8_t pcf_pot_raw;      // Potenciômetro (0-255)
volatile uint8_t pcf_ldr_raw;      // LDR (0-255)
volatile app_mode_t g_mode;        // Modo atual (0, 1 ou 2)
volatile uint8_t sine_active;      // 1 se seno ativo, 0 se parado
```

## Estrutura de Arquivos Modificados

```
Core/
├── Inc/
│   ├── main.h              # Defines, enum app_mode_t, variáveis externas
│   └── stm32h7xx_hal_conf.h # Módulos HAL habilitados (TIM)
└── Src/
    ├── main.c              # Lógica principal, init periféricos
    ├── stm32h7xx_hal_msp.c # MSP init para TIM
    └── stm32h7xx_it.c      # Handlers de interrupção (EXTI)
```

## Exemplo de Sessão

```
========================================
  NUCLEO-H753ZI - Projeto Integrado
  PCF8591 (ADC+DAC) + PWM RGB
========================================
[OK] PCF8591 encontrado no endereco 0x48

Modos de operacao (Botao Azul para alternar):
  MODO 1 (RGB): PWM RGB controlado pelo potenciometro
  MODO 2 (DAC): Seno no PCF8591 DAC, amplitude pelo LDR
  MODO 3 (BOTH): PWM + DAC simultaneos
========================================

> status
[STATUS] POT=127 LDR=200 MODE=0 SINE=0

> (pressiona botão azul)
[MODO] DAC - Seno ativo, PWM desativado

> status
[STATUS] POT=127 LDR=200 MODE=1 SINE=1
```

## Autor

Projeto desenvolvido para a disciplina de Sistemas Embarcados 2024.2
UPE Ecomp-PPGEC
