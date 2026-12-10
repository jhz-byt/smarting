/**
 * 野火“指南者”开发板 (STM32F103VET6)
 *
 * 功能：
 *   K1 (KEY1, PA0)  按一下红灯亮，再按一下红灯灭
 *   K2 (KEY2, PC13) 按一下蜂鸣器响，再按一下蜂鸣器停止
 *
 * 原理图依据（野火_指南者原理图_2020-05-06.pdf）：
 *   第2页“按键”：KEY1 -> PA0，KEY2 -> PC13，按键另一端接 3V3，
 *                 4.7K 下拉，所以按下为高电平。
 *   第2页“LED”：D3 为共阳极 RGB LED（公共端接 3V3），低电平点亮；
 *                 LED_R -> PB5 (R26 470R)，LED_G -> PB0，LED_B -> PB1。
 *                 本程序使用红灯 LED_R(PB5)。
 *   第3页“蜂鸣器”：BEEP -> PA8，经 R19 驱动 NPN 三极管 Q4，
 *                 PA8 输出高电平时蜂鸣器响。
 *
 * 时钟：SystemInit() 使用外部 8MHz 晶振，PLL 到 72MHz。
 * 消抖：软件状态机，每 1ms 扫描一次，按下/释放均需连续 20ms 稳定。
 */
#include "stm32f10x.h"

/* ---------------- 硬件引脚定义 ---------------- */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define LED_PORT            GPIOB
#define LED_PIN             GPIO_Pin_5          /* LED_R，共阳极，低电平点亮 */
#define LED_ON()            GPIO_ResetBits(LED_PORT, LED_PIN)
#define LED_OFF()           GPIO_SetBits(LED_PORT, LED_PIN)

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8          /* 高电平蜂鸣器响 */
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define DEBOUNCE_MS         20U

/* ---------------- 1ms 时基（SysTick 轮询） ---------------- */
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
            /* 等待 1ms 计时到达 */
        }
        ms--;
    }
}

/* ---------------- 按键状态机 ----------------
 * state: 0 = 等待按下, 1 = 按下消抖中, 2 = 已按下并等待释放
 * 每 1ms 调用一次；检测到一次新的完整“按下”动作时返回 1。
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
                key->state = 0U;             /* 抖动，重新等待 */
            }
            else if (++key->stable_cnt >= DEBOUNCE_MS)
            {
                key->state      = 2U;
                key->stable_cnt = 0U;
                return 1U;                   /* 一次有效按下 */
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

/* ---------------- GPIO 初始化 ---------------- */
static void Hardware_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* 按键：外部已有 4.7K 下拉，内部再使能下拉更稳妥 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    gpio.GPIO_Pin  = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);
    gpio.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* LED：推挽输出，初始灭（共阳极，输出高电平灭） */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = LED_PIN;
    GPIO_Init(LED_PORT, &gpio);
    LED_OFF();

    /* 蜂鸣器：推挽输出，初始不响（低电平） */
    gpio.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gpio);
    BEEP_OFF();
}

/* ---------------- 主程序 ---------------- */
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
