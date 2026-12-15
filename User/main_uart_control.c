/**
 * STM32F103VET6 (Fire "Guide" board) - serial command control of RGB LED and buzzer.
 *
 * Single-file program: SysTick time base + USART1 receive + command decoding.
 *
 * Commands sent through the USB-serial port (USART1, 115200-8-N-1):
 *   '1' -> RGB LED on      (all three colors = white)
 *   '2' -> RGB LED off
 *   '3' -> buzzer on
 *   '4' -> buzzer off
 *
 * Hardware (schematic):
 *   Page 2 - RGB LED D3, common anode to 3V3, active LOW:
 *       LED_R = PB0, LED_G = PB1, LED_B = PB5
 *   Page 3 - buzzer driven by Q4 (S8050), active HIGH:
 *       BEEP  = PA8
 *   Page 3 - CH340G USB-serial: USART1_TX = PA9, USART1_RX = PA10
 *
 * Timing: SysTick is the ONLY time base (polling COUNTFLAG, 1 ms per tick).
 *         No TIM peripheral is used.
 */
#include "stm32f10x.h"

#define ECHO_BAUD_RATE      115200U
#define RX_IDLE_MS          50U

/* RGB LED pins */
#define RGB_R_PIN           GPIO_Pin_0
#define RGB_G_PIN           GPIO_Pin_1
#define RGB_B_PIN           GPIO_Pin_5
#define RGB_PINS            (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

/* Buzzer pin */
#define BEEP_PIN            GPIO_Pin_8

/* Received command byte and flag (set by USART1_IRQHandler) */
static volatile char RxData = 0;
static volatile char RxFlag = 0;

/* ------------------------------------------------------------------ */
/* SysTick time base                                                   */
/* ------------------------------------------------------------------ */

/**
 * Blocking delay in milliseconds, based on SysTick.
 * SysTick clock source = CPU clock (72 MHz), reload = 72000-1 => 1 ms.
 */
static void Delay_ms(uint32_t ms)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms > 0U)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
            /* wait for 1 ms period */
        }
        ms--;
    }

    SysTick->CTRL = 0U;
    SysTick->VAL  = 0U;
}

/* ------------------------------------------------------------------ */
/* USART1 (PA9 = TX, PA10 = RX)                                        */
/* ------------------------------------------------------------------ */

/** Initialize USART1 on PA9/PA10 with RX interrupt enabled */
static void USART1_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX, alternate push-pull */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA10 = USART1_RX, floating input (driven by CH340G TXD) */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* 115200-8-N-1, no hardware flow control, RX + TX */
    USART_StructInit(&usart);
    usart.USART_BaudRate            = ECHO_BAUD_RATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority        = 1U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

/** Send one byte (polling) */
static void USART1_SendByte(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)(uint8_t)ch);

    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
    }
}

/** Send a null-terminated string */
static void USART1_SendString(const char *s)
{
    while (*s != '\0')
    {
        USART1_SendByte(*s++);
    }
}

/** USART1 receive interrupt: store the latest byte */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        RxData = (char)USART_ReceiveData(USART1);
        RxFlag = 1;
    }

    /* Clear overrun error by reading SR then DR */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

/* ------------------------------------------------------------------ */
/* LED and buzzer output                                               */
/* ------------------------------------------------------------------ */

/** Initialize PB0/PB1/PB5 (LED) and PA8 (buzzer), both off at start */
static void Output_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOA, ENABLE);

    /* RGB LED: push-pull, idle high = off (common anode) */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = RGB_PINS;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    GPIO_SetBits(GPIOB, RGB_PINS);

    /* Buzzer: push-pull, idle low = off (NPN driver) */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, BEEP_PIN);
}

/** Turn the RGB LED on (white) or off */
static void LED_Set(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_ResetBits(GPIOB, RGB_PINS);   /* low level = on */
    }
    else
    {
        GPIO_SetBits(GPIOB, RGB_PINS);     /* high level = off */
    }
}

/** Turn the buzzer on or off */
static void BEEP_Set(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_SetBits(GPIOA, BEEP_PIN);     /* high level = on */
    }
    else
    {
        GPIO_ResetBits(GPIOA, BEEP_PIN);   /* low level = off */
    }
}

/* ------------------------------------------------------------------ */
/* Main program                                                        */
/* ------------------------------------------------------------------ */

int main(void)
{
    Output_Init();
    USART1_Init();

    USART1_SendString("\r\nReady. Commands: 1=LED ON, 2=LED OFF, 3=BEEP ON, 4=BEEP OFF\r\n");

    while (1)
    {
        if (RxFlag != 0)
        {
            char cmd;

            RxFlag = 0;

            /* Wait until the serial frame is complete (SysTick based) */
            Delay_ms(RX_IDLE_MS);
            while (RxFlag != 0)
            {
                RxFlag = 0;
                Delay_ms(RX_IDLE_MS);
            }

            cmd = RxData;

            switch (cmd)
            {
                case '1':
                    LED_Set(1U);
                    USART1_SendString("\r\nLED ON\r\n");
                    break;

                case '2':
                    LED_Set(0U);
                    USART1_SendString("\r\nLED OFF\r\n");
                    break;

                case '3':
                    BEEP_Set(1U);
                    USART1_SendString("\r\nBEEP ON\r\n");
                    break;

                case '4':
                    BEEP_Set(0U);
                    USART1_SendString("\r\nBEEP OFF\r\n");
                    break;

                default:
                    USART1_SendString("\r\nUnknown command\r\n");
                    break;
            }
        }
    }
}
