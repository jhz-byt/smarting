/**
 * ??“???”??? (STM32F103VET6)
 *
 * ??:
 *   K1 (KEY1, PA0)  ??????,???????
 *   K2 (KEY2, PC13) ???????,?????????
 *
 * ?????(??_??????_2020-05-06.pdf):
 *   ?2?“??”:KEY1 -> PA0,KEY2 -> PC13,?????? 3V3,
 *                 4.7K ??,?????????
 *   ?2?“LED”:D3 ???? RGB LED(???? 3V3),?????;
 *                 LED_R -> PB5 (R26 470R),LED_G -> PB0,LED_B -> PB1?
 *                 ??????? LED_R(PB5)?
 *   ?3?“???”:BEEP -> PA8,? R19 ?? NPN ??? Q4,
 *                 PA8 ???????????
 *
 * ??:SystemInit() ???? 8MHz ??,PLL ? 72MHz?
 * ??:?????,? 1ms ????,??/?????? 20ms ???
 */
#include "stm32f10x.h"

/* ---------------- ?????? ---------------- */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define LED_PORT            GPIOB
#define LED_PIN             GPIO_Pin_5          /* LED_R,???,????? */
#define LED_ON()            GPIO_ResetBits(LED_PORT, LED_PIN)
#define LED_OFF()           GPIO_SetBits(LED_PORT, LED_PIN)

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8          /* ??????? */
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define DEBOUNCE_MS         20U

/* ---------------- 1ms ??(SysTick ??) ---------------- */
static void Delay_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void Delay_ms(uint32_t ms)
{
    while (ms > 0U)
    {
        SysTick->VAL = 0U;
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
            /* ?? 1ms ???? */
        }
        ms--;
    }
}

/* ---------------- ????? ----------------
 * state: 0 = ????, 1 = ?????, 2 = ????????
 * ? 1ms ????;?????????“??”????? 1?
 */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       state;
    uint16_t      stable_cnt;
} Key_TypeDef;

static uint8_t Key_Scan(Key_TypeDef *key)
{
    uint8_t pressed = (GPIO_ReadInputDataBit(key->port, key->pin) == Bit_SET) ? 1U : 0U;

    switch (key->state)
    {
        case 0U:
            if (pressed != 0U)
            {
                key->state      = 1U;
                key->stable_cnt = 0U;
            }
            break;

        case 1U:
            if (pressed == 0U)
            {
                key->state = 0U;             /* ??,???? */
            }
            else if (++key->stable_cnt >= DEBOUNCE_MS)
            {
                key->state      = 2U;
                key->stable_cnt = 0U;
                return 1U;                   /* ?????? */
            }
            break;

        case 2U:
            if (pressed == 0U)
            {
                if (++key->stable_cnt >= DEBOUNCE_MS)
                {
                    key->state      = 0U;
                    key->stable_cnt = 0U;
                }
            }
            else
            {
                key->stable_cnt = 0U;
            }
            break;

        default:
            key->state = 0U;
            break;
    }

    return 0U;
}

/* ---------------- GPIO ??? ---------------- */
static void Hardware_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* ??:???? 4.7K ??,?????????? */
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
    LED_OFF();

    /* ???:????,????(???) */
    gpio.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gpio);
    BEEP_OFF();
}

/* ---------------- ??? ---------------- */
int main(void)
{
    Key_TypeDef key1 = { KEY1_PORT, KEY1_PIN, 0U, 0U };
    Key_TypeDef key2 = { KEY2_PORT, KEY2_PIN, 0U, 0U };
    uint8_t led_on  = 0U;
    uint8_t beep_on = 0U;

    Delay_Init();
    Hardware_Init();

    while (1)
    {
        if (Key_Scan(&key1) != 0U)
        {
            led_on = (led_on == 0U) ? 1U : 0U;
            if (led_on != 0U)
            {
                LED_ON();
            }
            else
            {
                LED_OFF();
            }
        }

        if (Key_Scan(&key2) != 0U)
        {
            beep_on = (beep_on == 0U) ? 1U : 0U;
            if (beep_on != 0U)
            {
                BEEP_ON();
            }
            else
            {
                BEEP_OFF();
            }
        }

        Delay_ms(1U);
    }
}
