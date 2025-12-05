# Comunicação SPI com Matriz de LEDs 8x8 & Sensores PCF8591

## Descrição do Projeto

Sistema embarcado utilizando a placa **NUCLEO-H753ZI** que implementa:

- Interface **SPI** para controlar uma matriz de LEDs 8x8 (MAX7219)
- Interface **I2C** para leitura de sensores do módulo **PCF8591**
- Interface **USART3** para comunicação com PC via terminal serial

## Hardware Utilizado

- **NUCLEO-H753ZI** - Placa de desenvolvimento STM32
- **PCF8591** - Conversor ADC/DAC I2C com 4 canais analógicos
- **MAX7219** - Controlador de matriz de LEDs 8x8 via SPI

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
| PB14 (CS)     | CS      |
| 5V            | VCC     |
| GND           | GND     |

### USART3 (PC via USB)

- Conecte o cabo USB na porta ST-LINK da NUCLEO
- Baudrate: 115200 bps
- 8 bits, sem paridade, 1 stop bit

## Comandos Disponíveis

### Comandos para Matriz de LEDs

| Comando | Descrição                  | Canal ADC | Exibição na Matriz         |
| ------- | -------------------------- | --------- | -------------------------- |
| `Temp`  | Ler temperatura            | AIN1      | T e +/- alternando (500ms) |
| `Volt`  | Ler tensão (potenciômetro) | AIN3      | V e +/- alternando (500ms) |
| `LDR`   | Ler luminosidade           | AIN0      | L e +/- alternando (500ms) |

**Lógica de exibição:**

- Se valor < 128: exibe letra e `-` alternadamente
- Se valor >= 128: exibe letra e `+` alternadamente

### Comandos de Leitura Direta

| Comando     | Descrição                             |
| ----------- | ------------------------------------- |
| `Read_AIN0` | Ler canal analógico 0 (LDR)           |
| `Read_AIN1` | Ler canal analógico 1 (Temperatura)   |
| `Read_AIN3` | Ler canal analógico 3 (Potenciômetro) |

### Comando de Escrita DAC

| Comando       | Descrição                    |
| ------------- | ---------------------------- |
| `Set_DAC_XXX` | Definir valor do DAC (0-255) |

**Exemplo:** `Set_DAC_128` define a saída DAC para ~1.65V

### Outros Comandos

| Comando | Descrição                           |
| ------- | ----------------------------------- |
| `help`  | Exibe lista de comandos disponíveis |

## Canais do PCF8591

| Canal | Sensor | Descrição                         |
| ----- | ------ | --------------------------------- |
| AIN0  | LDR    | Sensor de luminosidade            |
| AIN1  | NTC    | Sensor de temperatura             |
| AIN2  | -      | Não utilizado                     |
| AIN3  | POT    | Potenciômetro (divisor de tensão) |
| AOUT  | DAC    | Saída analógica (0-3.3V)          |

## Caracteres Exibidos na Matriz 8x8

```
Letra T:        Letra V:        Letra L:
XXXXXXX         X     X         X
   X            X     X         X
   X             X   X          X
   X             X   X          X
   X              X X           X
   X              X X           X
   X               X            XXXXXXX

Símbolo +:      Símbolo -:

   X
   X
 XXXXX           XXXXX
   X
   X
```

## Características Técnicas

- **Comunicação I2C:** Modo interrupção (não-bloqueante)
- **Comunicação SPI:** Modo interrupção (não-bloqueante)
- **Comunicação UART:** Recepção por interrupção
- **Frequência de alternância:** 500ms para exibição na matriz

## Como Usar

1. Compile e grave o firmware na NUCLEO-H753ZI
2. Conecte o hardware conforme as tabelas de conexão
3. Abra um terminal serial (PuTTY, Tera Term, etc.)
4. Configure: 115200 bps, 8N1
5. Digite os comandos e pressione Enter

## Exemplo de Sessão

```
========================================
  NUCLEO-H753ZI - Sistema de Sensores
========================================
[OK] PCF8591 encontrado no endereco 0x48

Comandos disponiveis:
  Temp        - Ler temperatura (AIN1)
  Volt        - Ler tensao/potenciometro (AIN3)
  LDR         - Ler luminosidade (AIN0)
  Read_AIN0   - Ler canal analogico 0
  Read_AIN1   - Ler canal analogico 1
  Read_AIN3   - Ler canal analogico 3
  Set_DAC_XXX - Definir DAC (0-255)
========================================

> Temp
[TEMP] Temperatura = 145 -> Matriz: T+

> Volt
[VOLT] Tensao = 64 (0.83V) -> Matriz: V-

> LDR
[LDR] Luminosidade = 200 -> Matriz: L+

> Set_DAC_128
[DAC] Valor definido = 128 (1.65V)
```

## Autor

Projeto desenvolvido para a disciplina de Sistemas Embarcados 2024.2
UPE Ecomp-PPGEC
