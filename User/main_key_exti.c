/**
 * 野火"指南者"开发板 (STM32F103VET6) —— 按键(开关)外部中断控制
 *
 * 功能：
 *   K1 (KEY1, PA0) 按一次：RGB 红灯亮/灭切换（外部中断 EXTI0）
 *   K2 (KEY2, PC13) 按一次：蜂鸣器响/停切换（外部中断 EXTI15_10 的 line13）
 *
 * 原理图依据（野火_指南者原理图_2020-05-06.pdf 第2、3页）：
 *   KEY1 -> PA0，KEY2 -> PC13，按键另一端接 3V3，并接 4.7K 下拉，
 *   因此按下为高电平，外部中断采用上升沿触发。
 *   LED_R -> PB5（共阳极 RGB LED，低电平点亮），BEEP -> PA8（高电平响）。
 *
 * 中断与消抖设计：
 *   - EXTI 中断触发后立即禁止该中断线并清标志，避免抖动重复进入；
 *   - SysTick 提供 1ms 时基，20ms 后再次确认按键仍按下才执行控制动作；
 *   - 确认释放（低电平稳定 20ms）后重新使能 EXTI 中断线。
 *   所有控制动作均在中断服务程序中完成，主循环无需轮询按键。
 *
 * 时钟：SystemInit() 使用外部 8MHz 晶振，PLL 到 72MHz。
 */
#include "stm32f10x.h"

/* ---------------- 硬件引脚定义 ---------------- */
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
#define LED_PIN             GPIO_Pin_5          /* 共阳极：低电平点亮 */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8          /* 高电平蜂鸣器响 */

#define DEBOUNCE_MS         20U

#define KEY_PHASE_IDLE      0U                  /* 空闲，等待 EXTI 中断 */
#define KEY_PHASE_PRESS     1U                  /* 按下消抖中 */
#define KEY_PHASE_RELEASE   2U                  /* 等待释放 */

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

/* ---------------- 1ms 时基（SysTick 中断） ---------------- */
static void SysTick_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    NVIC_SetPriority(SysTick_IRQn, 0x0FU);      /* 最低优先级，保证按键中断优先响应 */
    SysTick->CTRL = SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

/* ---------------- 使能/禁止某条 EXTI 中断线 ---------------- */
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

/* ---------------- 单个按键的 1ms 消抖状态机 ----------------
 * 返回 1 表示确认了一次有效按下；0 表示无事件。
 */
static uint8_t Key_Tick(Key_Exti_TypeDef *key)
{
    uint8_t pressed = (GPIO_ReadInputDataBit(key->port, key->pin) == Bit_SET) ? 1U : 0U;
    uint8_t event = 0U;

    if (key->phase == KEY_PHASE_PRESS)
    {
        if (pressed == 0U)
        {
            /* 抖动：重新放开中断线 */
            EXTI_ClearITPendingBit(key->line);
            EXTI_LineCmd(key->line, ENABLE);
            key->phase = KEY_PHASE_IDLE;
        }
        else if (++key->ticks >= DEBOUNCE_MS)
        {
            event = 1U;                         /* 有效按下 */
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

/* ---------------- GPIO / EXTI / NVIC 初始化 ---------------- */
static void Hardware_Init(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* 按键引脚：外部已有 4.7K 下拉，内部再使能下拉更稳妥 */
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
    GPIO_SetBits(LED_PORT, LED_PIN);

    /* 蜂鸣器：推挽输出，初始不响（低电平） */
    gpio.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gpio);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);

    /* KEY1 -> EXTI0，上升沿触发 */
    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE);
    EXTI_StructInit(&exti);
    exti.EXTI_Line    = KEY1_LINE;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    /* KEY2 -> EXTI13，上升沿触发 */
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE);
    EXTI_StructInit(&exti);
    exti.EXTI_Line    = KEY2_LINE;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    /* NVIC：使能两个外部中断通道 */
    nvic.NVIC_IRQChannel                   = KEY1_IRQN;
    nvic.NVIC_IRQChannelPreemptionPriority = 0x01U;
    nvic.NVIC_IRQChannelSubPriority        = 0x01U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = KEY2_IRQN;
    NVIC_Init(&nvic);
}

/* ---------------- 中断服务程序 ---------------- */
void SysTick_Handler(void)
{
    if (Key_Tick(&key1) != 0U)
    {
        /* 翻转红灯：读当前输出电平后取反 */
        if (GPIO_ReadOutputDataBit(LED_PORT, LED_PIN) == Bit_SET)
        {
            GPIO_ResetBits(LED_PORT, LED_PIN);  /* 亮 */
        }
        else
        {
            GPIO_SetBits(LED_PORT, LED_PIN);    /* 灭 */
        }
    }

    if (Key_Tick(&key2) != 0U)
    {
        if (GPIO_ReadOutputDataBit(BEEP_PORT, BEEP_PIN) == Bit_SET)
        {
            GPIO_ResetBits(BEEP_PORT, BEEP_PIN); /* 停 */
        }
        else
        {
            GPIO_SetBits(BEEP_PORT, BEEP_PIN);   /* 响 */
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
            EXTI_LineCmd(KEY1_LINE, DISABLE);   /* 消抖期间禁止中断 */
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

/* ---------------- 主程序 ---------------- */
int main(void)
{
    Hardware_Init();
    SysTick_Init();

    /* 所有按键检测与控制均在中断中完成，主循环空转 */
    while (1)
    {
    }
}
