/**
 * ??"???"??? (STM32F103VET6) —— ??(??)??????
 *
 * ??:
 *   K1 (KEY1, PA0) ???:RGB ???/???(???? EXTI0)
 *   K2 (KEY2, PC13) ???:????/???(???? EXTI15_10 ? line13)
 *
 * ?????(??_??????_2020-05-06.pdf ?2?3?):
 *   KEY1 -> PA0,KEY2 -> PC13,?????? 3V3,?? 4.7K ??,
 *   ????????,????????????
 *   LED_R -> PB5(??? RGB LED,?????),BEEP -> PA8(????)?
 *
 * ???????:
 *   - EXTI ?????????????????,????????;
 *   - SysTick ?? 1ms ??,20ms ?????????????????;
 *   - ????(????? 20ms)????? EXTI ????
 *   ?????????????????,??????????
 *
 * ??:SystemInit() ???? 8MHz ??,PLL ? 72MHz?
 */
#include "stm32f10x.h"

/* ---------------- ?????? ---------------- */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY1_CLK            RCC_APB2Periph_GPIOA
#define KEY1_LINE           EXTI_Line0
#define KEY1_PORT_SOURCE    GPIO_PortSourceGPIOA
#define KEY1_PIN_SOURCE     GPIO_PinSource0
#define KEY1_IRQN           EXTI0_IRQn

#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY2_CLK            RCC_APB2Periph_GPIOC
#define KEY2_LINE           EXTI_Line13
#define KEY2_PORT_SOURCE    GPIO_PortSourceGPIOC
#define KEY2_PIN_SOURCE     GPIO_PinSource13
#define KEY2_IRQN           EXTI15_10_IRQn

#define LED_PORT            GPIOB
#define LED_PIN             GPIO_Pin_5          /* ???:????? */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8          /* ??????? */

#define DEBOUNCE_MS         20U

#define KEY_PHASE_IDLE      0U                  /* ??,?? EXTI ?? */
#define KEY_PHASE_PRESS     1U                  /* ????? */
#define KEY_PHASE_RELEASE   2U                  /* ???? */

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint32_t      line;
    volatile uint8_t  phase;
    volatile uint16_t ticks;
} Key_Exti_TypeDef;

static Key_Exti_TypeDef key1 = { KEY1_PORT, KEY1_PIN, KEY1_LINE, KEY_PHASE_IDLE, 0U };
static Key_Exti_TypeDef key2 = { KEY2_PORT, KEY2_PIN, KEY2_LINE, KEY_PHASE_IDLE, 0U };

/* ---------------- 1ms ??(SysTick ??) ---------------- */
static void SysTick_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    NVIC_SetPriority(SysTick_IRQn, 0x0FU);      /* ?????,?????????? */
    SysTick->CTRL = SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

/* ---------------- ??/???? EXTI ??? ---------------- */
static void EXTI_LineCmd(uint32_t line, FunctionalState cmd)
{
    EXTI_InitTypeDef exti;

    EXTI_StructInit(&exti);
    exti.EXTI_Line    = line;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = cmd;
    EXTI_Init(&exti);
}

/* ---------------- ????? 1ms ????? ----------------
 * ?? 1 ???????????;0 ??????
 */
static uint8_t Key_Tick(Key_Exti_TypeDef *key)
{
    uint8_t pressed = (GPIO_ReadInputDataBit(key->port, key->pin) == Bit_SET) ? 1U : 0U;
    uint8_t event = 0U;

    if (key->phase == KEY_PHASE_PRESS)
    {
        if (pressed == 0U)
        {
            /* ??:??????? */
            EXTI_ClearITPendingBit(key->line);
            EXTI_LineCmd(key->line, ENABLE);
            key->phase = KEY_PHASE_IDLE;
        }
        else if (++key->ticks >= DEBOUNCE_MS)
        {
            event = 1U;                         /* ???? */
            key->phase = KEY_PHASE_RELEASE;
            key->ticks = 0U;
        }
    }
    else if (key->phase == KEY_PHASE_RELEASE)
    {
        if (pressed == 0U)
        {
            if (++key->ticks >= DEBOUNCE_MS)
            {
                EXTI_ClearITPendingBit(key->line);
                EXTI_LineCmd(key->line, ENABLE);
                key->phase = KEY_PHASE_IDLE;
            }
        }
        else
        {
            key->ticks = 0U;
        }
    }

    return event;
}

/* ---------------- GPIO / EXTI / NVIC ??? ---------------- */
static void Hardware_Init(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* ????:???? 4.7K ??,?????????? */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    gpio.GPIO_Pin  = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);
    gpio.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* LED:????,???(???,??????) */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = LED_PIN;
    GPIO_Init(LED_PORT, &gpio);
    GPIO_SetBits(LED_PORT, LED_PIN);

    /* ???:????,????(???) */
    gpio.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gpio);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);

    /* KEY1 -> EXTI0,????? */
    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE);
    EXTI_StructInit(&exti);
    exti.EXTI_Line    = KEY1_LINE;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    /* KEY2 -> EXTI13,????? */
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE);
    EXTI_StructInit(&exti);
    exti.EXTI_Line    = KEY2_LINE;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    /* NVIC:?????????? */
    nvic.NVIC_IRQChannel                   = KEY1_IRQN;
    nvic.NVIC_IRQChannelPreemptionPriority = 0x01U;
    nvic.NVIC_IRQChannelSubPriority        = 0x01U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = KEY2_IRQN;
    NVIC_Init(&nvic);
}

/* ---------------- ?????? ---------------- */
void SysTick_Handler(void)
{
    if (Key_Tick(&key1) != 0U)
    {
        /* ????:?????????? */
        if (GPIO_ReadOutputDataBit(LED_PORT, LED_PIN) == Bit_SET)
        {
            GPIO_ResetBits(LED_PORT, LED_PIN);  /* ? */
        }
        else
        {
            GPIO_SetBits(LED_PORT, LED_PIN);    /* ? */
        }
    }

    if (Key_Tick(&key2) != 0U)
    {
        if (GPIO_ReadOutputDataBit(BEEP_PORT, BEEP_PIN) == Bit_SET)
        {
            GPIO_ResetBits(BEEP_PORT, BEEP_PIN); /* ? */
        }
        else
        {
            GPIO_SetBits(BEEP_PORT, BEEP_PIN);   /* ? */
        }
    }
}

void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY1_LINE);
        if (key1.phase == KEY_PHASE_IDLE)
        {
            EXTI_LineCmd(KEY1_LINE, DISABLE);   /* ???????? */
            key1.phase = KEY_PHASE_PRESS;
            key1.ticks = 0U;
        }
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY2_LINE);
        if (key2.phase == KEY_PHASE_IDLE)
        {
            EXTI_LineCmd(KEY2_LINE, DISABLE);
            key2.phase = KEY_PHASE_PRESS;
            key2.ticks = 0U;
        }
    }
}

/* ---------------- ??? ---------------- */
int main(void)
{
    Hardware_Init();
    SysTick_Init();

    /* ????????????????,????? */
    while (1)
    {
    }
}
