/**
  ******************************************************************
  * @file    main_freertos.c —— ??? FreeRTOS ?????
  * @brief   ?????????,?? FreeRTOS V9.0.0 ?:
  *            1) DHT11 ???(?? wendu.c / main_fix.c)
  *            2) ?????(RGB ????,??)
  *            3) ????(?? led and beep.c / zhongduankongzhi.c)
  *            4) ???(?? led and beep.c)
  * @board   ????? STM32F103VET6, 72MHz (HSE 8MHz x9)
  *
  * @link    DHT11 ??? = PE6
  *          RGB LED:LED_R=PB5,LED_G=PB0,LED_B=PB1(??,????)
  *          ??? BEEP = PA8(????)
  *          ?? K1 = PA0,K2 = PC13(????,?? 4.7K ??)
  *          ?? USART1:TX=PA9,RX=PA10,115200-8-N-1
  *
  * ---------------------- FreeRTOS ???? ----------------------
  *   ???        ???   ??     ??
  *   vTaskDHT11      3      2s     ? DHT11 ????????
  *   vTaskKeyScan    2     10ms     ?? K1/K2(20ms ?????)
  *   vTaskLedFlow    1     500ms    ???????
  *   (??/????????????)
  *
  *   ????(?????????????):
  *     K1:??/???????(?? vTaskSuspend / vTaskResume)
  *     K2:????/?
  *
  * ---------------------- ??????? ----------------------
  *   ???(1 ???):main_freertos.c(???)
  *   FreeRTOS ??(6 ? .c,?? FreeRTOSv9.0.0.zip):
  *     FreeRTOS/src/tasks.c      FreeRTOS/src/queue.c
  *     FreeRTOS/src/list.c       FreeRTOS/src/timers.c
  *     FreeRTOS/port/port.c       (portable/RVDS/ARM_CM3)
  *     FreeRTOS/mem/heap_4.c     (portable/MemMang)
  *   ??(1 ????):User/FreeRTOSConfig.h(?? 72MHz ??)
  *   ???:misc.c / stm32f10x_gpio.c / stm32f10x_rcc.c /
  *           stm32f10x_usart.c + CMSIS + startup_stm32f10x_hd.s
  *
  *   ??????????? stm32f10x_it.c —— SysTick /
  *   PendSV / SVC ?? FreeRTOSConfig.h ??????,it.c ??
  *   ? SysTick_Handler ????????
  *
  * ---------------------- DHT11 ???? ----------------------
  *   SysTick ?? FreeRTOS ??,??????? DWT->CYCCNT
  *   (Cortex-M3 ????? CPU ?????,72 ??/??),
  *   ????????,?????????
  *   ?? 40bit ???????(taskENTER_CRITICAL)????,
  *   ??????('0'?23~27us / '1'?68~74us)????;
  *   ????? 20ms ????? vTaskDelay ?? CPU?
  ******************************************************************
  */

#include "stm32f10x.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* ====================== 1. ?????? ====================== */

#define BAUDRATE                115200UL

/* RGB LED(???,?????):R=PB5,G=PB0,B=PB1 */
#define RGB_R_PIN              GPIO_Pin_5          /* PB5 */
#define RGB_G_PIN              GPIO_Pin_0          /* PB0 */
#define RGB_B_PIN              GPIO_Pin_1          /* PB1 */
#define RGB_ALL_PINS           (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

/* ???(NPN ??,????):PA8 */
#define BEEP_PIN               GPIO_Pin_8

/* ??:K1=PA0,K2=PC13(??????,?? 4.7K ??) */
#define KEY1_PIN               GPIO_Pin_0
#define KEY2_PIN               GPIO_Pin_13

/* DHT11:PE6(???????,???????) */
#define DHT11_PORT             GPIOE
#define DHT11_PIN              6U

/* ???? */
#define DHT11_TASK_PRIORITY    ( 3 )
#define KEY_TASK_PRIORITY      ( 2 )
#define LED_TASK_PRIORITY      ( 1 )

#define DHT11_STACK_SIZE       ( 512 )              /* ?(word) */
#define KEY_STACK_SIZE         ( 256 )
#define LED_STACK_SIZE         ( 256 )

/* ???????????????? */
#define LED_STEP_MS            ( 500 )
#define KEY_SCAN_MS            ( 10 )
#define DEBOUNCE_MS            ( 20 )

/* DHT11 ??(? main_fix.c) */
#define BIT_THRESHOLD_US       45UL                 /* ?? >45us ? "1" */
#define TIMEOUT_US             200UL                /* ??????? */
#define RETRY_MAX              2                    /* ???????? */

/* ====================== 2. ???? ====================== */

static TaskHandle_t   xLedFlowTask = NULL;           /* ?????(K1 ??) */
static SemaphoreHandle_t xUartMutex = NULL;         /* ?????? */

/* ====================== 3. DWT ???? ======================
 * SysTick ? FreeRTOS,?????? DWT ?????(72MHz)?
 * ?? CMSIS(1.30) ?? DWT ????,?????????:
 *   DWT->CTRL  = 0xE0001000(bit0 CYCCNTENA)
 *   DWT->CYCCNT= 0xE0001004
 *   DEMCR      = 0xE000EDFC(bit24 TRCENA,??????)
 */
#define DWT_CTRL_REG     (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG   (*(volatile uint32_t *)0xE0001004UL)
#define DEMCR_REG        (*(volatile uint32_t *)0xE000EDFCUL)
#define DEMCR_TRCENA     (1UL << 24)
#define DWT_CYCCNTENA    (1UL << 0)

static uint32_t s_cyc_per_us = 72;                  /* ? us ? CPU ??? */

static void DWT_Init(void)
{
    DEMCR_REG      |= DEMCR_TRCENA;                 /* ?????? */
    DWT_CYCCNT_REG  = 0;                            /* ?????? */
    DWT_CTRL_REG   |= DWT_CYCCNTENA;                /* ???? */

    s_cyc_per_us = SystemCoreClock / 1000000UL;
    if (s_cyc_per_us == 0) s_cyc_per_us = 1;
}

/* ??????(32 ?????????????,? 59.6s ??) */
#define DWT_NOW()              (DWT_CYCCNT_REG)

static void DWT_DelayUs(uint32_t us)
{
    uint32_t start = DWT_NOW();
    uint32_t need  = us * s_cyc_per_us;

    while ((DWT_NOW() - start) < need)
    {
        /* ?? */
    }
}

/* ====================== 4. USART1(????,115200) ====================== */

static void USART1_Init(void)
{
    uint32_t pclk2 = SystemCoreClock;              /* APB2 ???,= 72MHz */

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN
                  |  RCC_APB2ENR_AFIOEN
                  |  RCC_APB2ENR_USART1EN;

    /* PA9:?????? 50MHz -> MODE=11, CNF=10 -> 0xB */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFUL << 4))  | (0xBUL << 4);
    /* PA10:???? -> MODE=00, CNF=01 -> 0x4 */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFUL << 8))  | (0x4UL << 8);

    /* ??? = PCLK2 / (16 * USARTDIV),115200 @72MHz -> BRR = 625 */
    USART1->BRR = (pclk2 + (BAUDRATE / 2UL)) / BAUDRATE;

    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void USART1_PutChar(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0)
    {
    }
    USART1->DR = (uint8_t)c;
}

static void USART1_PutString(const char *s)
{
    while (*s != '\0')
    {
        USART1_PutChar(*s++);
    }
}

static void USART1_PutUInt(uint32_t v)
{
    char     buf[10];
    uint8_t  i = 0;

    if (v == 0)
    {
        USART1_PutChar('0');
        return;
    }

    while (v > 0 && i < sizeof(buf))
    {
        buf[i++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }

    while (i > 0)
    {
        USART1_PutChar(buf[--i]);
    }
}

static void USART1_PutHex(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";

    USART1_PutChar(hex[(v >> 4) & 0x0FU]);
    USART1_PutChar(hex[v & 0x0FU]);
}

/* ??????????:???????? */
static void Print_Lock(void)
{
    if (xUartMutex != NULL)
    {
        xSemaphoreTake(xUartMutex, portMAX_DELAY);
    }
}

static void Print_Unlock(void)
{
    if (xUartMutex != NULL)
    {
        xSemaphoreGive(xUartMutex);
    }
}

/* ====================== 5. RGB ????? ====================== */

/* ????(???????),?? {R,G,B},1 = ? */
static const uint8_t s_colors[7][3] =
{
    { 1, 0, 0 },   /* ? */
    { 0, 1, 0 },   /* ? */
    { 0, 0, 1 },   /* ? */
    { 1, 1, 0 },   /* ? */
    { 0, 1, 1 },   /* ? */
    { 1, 0, 1 },   /* ? */
    { 1, 1, 1 },   /* ? */
};

static void RGB_SetColor(const uint8_t rgb[3])
{
    /* ???:????? = ??? */
    if (rgb[0] != 0) GPIO_ResetBits(GPIOB, RGB_R_PIN);
    else              GPIO_SetBits(GPIOB, RGB_R_PIN);

    if (rgb[1] != 0) GPIO_ResetBits(GPIOB, RGB_G_PIN);
    else              GPIO_SetBits(GPIOB, RGB_G_PIN);

    if (rgb[2] != 0) GPIO_ResetBits(GPIOB, RGB_B_PIN);
    else              GPIO_SetBits(GPIOB, RGB_B_PIN);
}

static void RGB_Off(void)
{
    GPIO_SetBits(GPIOB, RGB_ALL_PINS);              /* ?? = ?? */
}

static void RGB_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = RGB_ALL_PINS;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    RGB_Off();
}

/* ====================== 6. ??? ====================== */

static void BEEP_Set(uint8_t on)
{
    if (on != 0) GPIO_SetBits(GPIOA, BEEP_PIN);     /* ? = ? */
    else         GPIO_ResetBits(GPIOA, BEEP_PIN);   /* ? = ? */
}

static void BEEP_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    BEEP_Set(0);
}

/* ====================== 7. ??(?? + ??,?????) ====================== */

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       state;                            /* 0 ??? 1 ??? 2 ??? */
    uint16_t      stable_cnt;
} Key_TypeDef;

static Key_TypeDef s_key1 = { GPIOA, KEY1_PIN, 0U, 0U };
static Key_TypeDef s_key2 = { GPIOC, KEY2_PIN, 0U, 0U };

static void Key_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                            RCC_APB2Periph_GPIOC, ENABLE);

    /* ???? 4.7K ??,??????????(????) */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IPD;

    gpio.GPIO_Pin = KEY1_PIN;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(GPIOC, &gpio);
}

/* ? KEY_SCAN_MS ???;???????“??”?? 1 */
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
                key->state = 0U;                    /* ??,?? */
            }
            else if (++key->stable_cnt >= DEBOUNCE_MS / KEY_SCAN_MS)
            {
                key->state      = 2U;
                key->stable_cnt = 0U;
                return 1U;                         /* ?????? */
            }
            break;

        case 2U:
            if (pressed == 0U)
            {
                if (++key->stable_cnt >= DEBOUNCE_MS / KEY_SCAN_MS)
                {
                    key->state      = 0U;           /* ???,???? */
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

/* ====================== 8. DHT11 ??(DWT ?? + ???) ====================== */

/*
 * ????(?? DHT11 ??? 2022-12,? 7):
 *   ??:???? 18~30ms;??:? 78~88us + ? 80~92us;
 *   ???:? 50~58us + ? 23~27us => "0";? 68~74us => "1";
 *   40bit MSB ??;???? >= 2s?
 */

static void DHT11_PinOut(void)
{
    /* PE6 ???? 50MHz -> MODE=11, CNF=00 -> 0x3 */
    DHT11_PORT->CRL = (DHT11_PORT->CRL & ~(0xFUL << (DHT11_PIN * 4U)))
                    | (0x3UL << (DHT11_PIN * 4U));
}

static void DHT11_PinIn(void)
{
    /* PE6 ???? -> MODE=00, CNF=10 -> 0x8 */
    DHT11_PORT->CRL = (DHT11_PORT->CRL & ~(0xFUL << (DHT11_PIN * 4U)))
                    | (0x8UL << (DHT11_PIN * 4U));
    DHT11_PORT->BSRR = (1UL << DHT11_PIN);          /* ???? */
}

#define DHT11_LOW()    (DHT11_PORT->BSRR = (1UL << (DHT11_PIN + 16U)))
#define DHT11_HIGH()   (DHT11_PORT->BSRR = (1UL << DHT11_PIN))
#define DHT11_READ()   ((uint8_t)((DHT11_PORT->IDR >> DHT11_PIN) & 0x01U))

static void DHT11_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPEEN;
    DHT11_PinOut();
    DHT11_HIGH();
}

/* ?????????(DWT ??,us ??);?? 0=?? 1=?? */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us)
{
    uint32_t start = DWT_NOW();
    uint32_t limit = timeout_us * s_cyc_per_us;

    while (DHT11_READ() != level)
    {
        if ((DWT_NOW() - start) > limit)
        {
            return 1;
        }
    }
    return 0;
}

/* ?????(MSB ??,????? 0/1);?? 0=?? 1=?? */
static uint8_t DHT11_ReadByte(uint8_t *byte)
{
    uint8_t  i;
    uint32_t start;
    uint32_t width;
    uint8_t  data = 0;

    for (i = 0; i < 8; i++)
    {
        /* 1) ? ~54us ?????(???) */
        if (DHT11_WaitLevel(1, TIMEOUT_US) != 0) return 1;

        /* 2) ???????????? */
        start = DWT_NOW();
        if (DHT11_WaitLevel(0, TIMEOUT_US) != 0) return 1;
        width = DWT_NOW() - start;

        /* 3) >45us ? "1" */
        data <<= 1;
        if (width > (BIT_THRESHOLD_US * s_cyc_per_us))
        {
            data |= 1;
        }
    }

    *byte = data;
    return 0;
}

/*
 * ????:?? 20ms(vTaskDelay ?? CPU)????
 * ?? + 40bit ?????????(????????)?
 * ?? 0=?? 1=??? 3=????
 */
static uint8_t DHT11_ReadFrame(uint8_t buf[5])
{
    uint8_t i;
    uint8_t status = 1;

    /* --- 1. ????:?? >=18ms(? 20ms) --- */
    DHT11_PinOut();
    DHT11_LOW();
    vTaskDelay(pdMS_TO_TICKS(20));                  /* 20ms ?? CPU */
    DHT11_HIGH();
    DWT_DelayUs(20);                                /* ?? 20us */

    /* --- 2. ????,??????? + 40bit --- */
    DHT11_PinIn();

    taskENTER_CRITICAL();                           /* ?????,???? */
    {
        if (DHT11_WaitLevel(0, TIMEOUT_US) != 0)  { status = 1; }   /* ????? */
        else if (DHT11_WaitLevel(1, TIMEOUT_US) != 0) { status = 1; } /* ????? */
        else if (DHT11_WaitLevel(0, TIMEOUT_US) != 0) { status = 1; } /* ????? -> ??? */
        else
        {
            status = 0;
            for (i = 0; i < 5; i++)
            {
                if (DHT11_ReadByte(&buf[i]) != 0)
                {
                    status = 3;                     /* ???? */
                    break;
                }
            }
        }
    }
    taskEXIT_CRITICAL();

    /* --- 3. ???? --- */
    DHT11_PinOut();
    DHT11_HIGH();

    return status;
}

/* ???????????;?? 0=?? 1=??? 2=??? 3=?? */
typedef struct
{
    uint8_t humidity_int;
    uint8_t humidity_dec;
    uint8_t temp_int;
    uint8_t temp_dec;
} DHT11_Data_TypeDef;

static uint8_t DHT11_ReadData(DHT11_Data_TypeDef *data, uint8_t raw[5])
{
    uint8_t buf[5] = { 0, 0, 0, 0, 0 };
    uint8_t status = 1;
    uint8_t attempt;

    for (attempt = 0; attempt <= RETRY_MAX; attempt++)
    {
        status = DHT11_ReadFrame(buf);

        if (status == 0)
        {
            if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) == buf[4])
            {
                data->humidity_int = buf[0];
                data->humidity_dec = buf[1];
                data->temp_int     = buf[2];
                data->temp_dec     = buf[3];

                raw[0] = buf[0]; raw[1] = buf[1]; raw[2] = buf[2];
                raw[3] = buf[3]; raw[4] = buf[4];
                return 0;
            }
            status = 2;                             /* ???,?? */
        }

        if (attempt < RETRY_MAX)
        {
            vTaskDelay(pdMS_TO_TICKS(150));        /* ???? */
        }
    }

    raw[0] = buf[0]; raw[1] = buf[1]; raw[2] = buf[2];
    raw[3] = buf[3]; raw[4] = buf[4];
    return status;
}

/* ====================== 9. ???? ====================== */

/* ---- ?? 1:?????(500ms ??,??) ---- */
static void vTaskLedFlow(void *pvParameters)
{
    uint8_t idx = 0;

    (void)pvParameters;

    for (;;)
    {
        RGB_SetColor(s_colors[idx]);
        vTaskDelay(pdMS_TO_TICKS(LED_STEP_MS));

        idx++;
        if (idx >= 7) idx = 0;
    }
}

/* ---- ?? 2:????(10ms ?? + 20ms ??) ---- */
static void vTaskKeyScan(void *pvParameters)
{
    uint8_t led_flow_on = 1;                       /* ??????? */
    uint8_t beep_on     = 0;

    (void)pvParameters;

    for (;;)
    {
        /* K1:??????? */
        if (Key_Scan(&s_key1) != 0U)
        {
            led_flow_on = (led_flow_on == 0U) ? 1U : 0U;

            if (led_flow_on != 0U)
            {
                if (xLedFlowTask != NULL) vTaskResume(xLedFlowTask);
                Print_Lock();
                USART1_PutString("\r\n[K1] RGB flow resumed\r\n");
                Print_Unlock();
            }
            else
            {
                if (xLedFlowTask != NULL) vTaskSuspend(xLedFlowTask);
                RGB_Off();                         /* ????? */
                Print_Lock();
                USART1_PutString("\r\n[K1] RGB flow paused (LED off)\r\n");
                Print_Unlock();
            }
        }

        /* K2:????? */
        if (Key_Scan(&s_key2) != 0U)
        {
            beep_on = (beep_on == 0U) ? 1U : 0U;
            BEEP_Set(beep_on);

            Print_Lock();
            USART1_PutString(beep_on != 0U ? "\r\n[K2] BEEP ON\r\n"
                                            : "\r\n[K2] BEEP OFF\r\n");
            Print_Unlock();
        }

        vTaskDelay(pdMS_TO_TICKS(KEY_SCAN_MS));
    }
}

/* ---- ?? 3:DHT11 ???(? 2s ??????) ---- */
static void vTaskDHT11(void *pvParameters)
{
    DHT11_Data_TypeDef dht;
    uint8_t raw[5] = { 0, 0, 0, 0, 0 };
    uint8_t status;
    uint8_t i;

    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(2000));               /* ?? 2s ???(?????) */

    Print_Lock();
    USART1_PutString("\r\n==================================================\r\n");
    USART1_PutString(" FreeRTOS V9.0.0  STM32F103VET6 @ 72MHz\r\n");
    USART1_PutString(" DHT11(PE6) + RGB7(PB5/PB0/PB1) + KEY(PA0/PC13) + BEEP(PA8)\r\n");
    USART1_PutString(" K1:flow on/off  K2:buzzer  USART1 115200\r\n");
    USART1_PutString("==================================================\r\n");
    Print_Unlock();

    for (;;)
    {
        status = DHT11_ReadData(&dht, raw);

        Print_Lock();
        if (status == 0)
        {
            USART1_PutString("Humidity: ");
            USART1_PutUInt(dht.humidity_int);
            USART1_PutChar('.');
            USART1_PutUInt(dht.humidity_dec);
            USART1_PutString(" %RH   Temperature: ");
            USART1_PutUInt(dht.temp_int);
            USART1_PutChar('.');
            USART1_PutUInt(dht.temp_dec);
            USART1_PutString(" C");
        }
        else if (status == 1)
        {
            USART1_PutString("DHT11: no response, check wiring!");
        }
        else if (status == 2)
        {
            USART1_PutString("DHT11: checksum error");
        }
        else
        {
            USART1_PutString("DHT11: bit read timeout");
        }

        USART1_PutString("   [RAW:");
        for (i = 0; i < 5; i++)
        {
            USART1_PutChar(' ');
            USART1_PutHex(raw[i]);
        }
        USART1_PutString("]\r\n");
        Print_Unlock();

        vTaskDelay(pdMS_TO_TICKS(2000));           /* ?????? >= 2s */
    }
}

/* ====================== 10. ??? ====================== */

int main(void)
{
    BaseType_t ret;

    DWT_Init();            /* DWT ????(DHT11 ?) */
    USART1_Init();         /* ?? 115200-8-N-1 */
    RGB_Init();            /* RGB ?? */
    BEEP_Init();           /* ???? */
    Key_Init();            /* K1/K2 ???? */
    DHT11_Init();          /* PE6 ???? */

    /* ??????? */
    xUartMutex = xSemaphoreCreateMutex();
    if (xUartMutex == NULL)
    {
        for (;;) { }                               /* ???,?? */
    }

    /* ?????? */
    ret = xTaskCreate(vTaskLedFlow,  "LED7",  LED_STACK_SIZE,  NULL, LED_TASK_PRIORITY,  &xLedFlowTask);
    if (ret != pdPASS) { for (;;) { } }

    ret = xTaskCreate(vTaskKeyScan, "KEY",   KEY_STACK_SIZE,  NULL, KEY_TASK_PRIORITY,  NULL);
    if (ret != pdPASS) { for (;;) { } }

    ret = xTaskCreate(vTaskDHT11,   "DHT11", DHT11_STACK_SIZE, NULL, DHT11_TASK_PRIORITY, NULL);
    if (ret != pdPASS) { for (;;) { } }

    /* ?????(????) */
    vTaskStartScheduler();

    /* ???????? */
    for (;;)
    {
    }
}

/*********************************************END OF FILE**********************/
