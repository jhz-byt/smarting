/**
 * Fire "Guide" (STM32F103VET6) - seven-color flowing RGB LED, back and forth.
 *
 * Schematic: "YeHuo_ZhiNanZhe_schematic_2020-05-06.pdf", page 2, LED section
 *   D3 = RGBLED_5MM, common anode to +3V3 (active LOW):
 *     LED_R -> PB0 (TIM3_CH2) via 330R R24
 *     LED_G -> PB1 (TIM3_CH3) via 100R R44
 *     LED_B -> PB5 (TIM3_CH4) via 470R R26
 *   GPIO low level lights the corresponding color; high level turns it off.
 *
 * Colors (7): Red, Yellow, Green, Cyan, Blue, Magenta, White.
 * The sequence runs 0->6 and then 6->0 continuously (ping-pong).
 *
 * Clock: SystemInit() configures HSE 8MHz -> PLL 72MHz.
 * Delay: SysTick polling, no SysTick_Handler needed in stm32f10x_it.c.
 */
#include "stm32f10x.h"

/* RGB LED pins */
#define RGB_R_PORT      GPIOB
#define RGB_R_PIN       GPIO_Pin_0
#define RGB_G_PORT      GPIOB
#define RGB_G_PIN       GPIO_Pin_1
#define RGB_B_PORT      GPIOB
#define RGB_B_PIN       GPIO_Pin_5

/* Common-anode LED: 0 = on, 1 = off */
#define RGB_R_SET(on)   do { if (on) GPIO_ResetBits(RGB_R_PORT, RGB_R_PIN); \
                             else GPIO_SetBits(RGB_R_PORT, RGB_R_PIN); } while (0)
#define RGB_G_SET(on)   do { if (on) GPIO_ResetBits(RGB_G_PORT, RGB_G_PIN); \
                             else GPIO_SetBits(RGB_G_PORT, RGB_G_PIN); } while (0)
#define RGB_B_SET(on)   do { if (on) GPIO_ResetBits(RGB_B_PORT, RGB_B_PIN); \
                             else GPIO_SetBits(RGB_B_PORT, RGB_B_PIN); } while (0)

/* Color bits: bit0=R, bit1=G, bit2=B */
#define COLOR_RED       (0x01U)
#define COLOR_YELLOW    (0x03U)  /* R + G */
#define COLOR_GREEN     (0x02U)
#define COLOR_CYAN      (0x06U)  /* G + B */
#define COLOR_BLUE      (0x04U)
#define COLOR_MAGENTA   (0x05U)  /* R + B */
#define COLOR_WHITE     (0x07U)  /* R + G + B */

#define COLOR_COUNT     7U
#define COLOR_DELAY_MS  400U

static const uint8_t color_table[COLOR_COUNT] = {
    COLOR_RED,
    COLOR_YELLOW,
    COLOR_GREEN,
    COLOR_CYAN,
    COLOR_BLUE,
    COLOR_MAGENTA,
    COLOR_WHITE
};

/** 1 ms SysTick time base (polling mode) */
static void Delay_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/** Blocking delay in milliseconds */
static void Delay_ms(uint32_t ms)
{
    while (ms > 0U)
    {
        SysTick->VAL = 0U;
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
            /* wait for 1 ms period */
        }
        ms--;
    }
}

/** Configure PB0, PB1, PB5 as push-pull outputs; all LEDs off at start */
static void RGB_LED_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* Common-anode: high level = off */
    GPIO_SetBits(RGB_R_PORT, RGB_R_PIN);
    GPIO_SetBits(RGB_G_PORT, RGB_G_PIN);
    GPIO_SetBits(RGB_B_PORT, RGB_B_PIN);
}

/** Display one of the seven colors */
static void RGB_LED_ShowColor(uint8_t color)
{
    RGB_R_SET((color & 0x01U) != 0U);
    RGB_G_SET((color & 0x02U) != 0U);
    RGB_B_SET((color & 0x04U) != 0U);
}

int main(void)
{
    uint8_t index  = 0U;
    uint8_t step   = 1U;   /* 1 = forward, 0 = backward */

    Delay_Init();
    RGB_LED_Init();

    Delay_ms(500U);

    while (1)
    {
        RGB_LED_ShowColor(color_table[index]);
        Delay_ms(COLOR_DELAY_MS);

        if (index == (COLOR_COUNT - 1U))
        {
            step = 0U;     /* reached white, change direction */
        }
        else if (index == 0U)
        {
            step = 1U;     /* reached red, change direction */
        }

        if (step != 0U)
        {
            index++;
        }
        else
        {
            index--;
        }
    }
}

