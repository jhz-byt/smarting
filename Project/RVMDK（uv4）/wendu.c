/**
  ******************************************************************
  * @file    main_fix.c  —— DHT11 ??? -> USART1 ??(???)
  * @brief   ??? main_single.c ????? bug,???????? 0/1
  * @board   ????? STM32F103VET6, 72MHz (HSE 8MHz x9)
  * @link    DHT11 SDA = PE6 ; USART1 TX=PA9 / RX=PA10 ; ??? 115200
  *
  * @note    ???????? 3 ????
  *            1) main_fix.c               (???)
  *            2) startup_stm32f10x_hd.s   (????)
  *            3) system_stm32f10x.c       (?? SystemInit / SystemCoreClock)
  *          ????? FWlib ??,???? stm32f10x_conf.h?
  *
  *          ???????: STM32F10X_HD
  *          ???? USE_STDPERIPH_DRIVER
  *
  *          ??????????? CMSIS ??
  *
  * @note    ??????,???????? main.c?main_single.c ??
  *          bsp ?????? .c ?????,????????
  *
  * ------------------------------------------------------------------
  * ????? —— ? main_single.c ? bug?
  *
  *   DHT11 ??????:
  *       ?????? -> ? 83us -> ? 87us -> ?????(?54us+?24/71us)
  *
  *   ??????????????????????,?????????
  *   ????????????????? 87us ??????,?????
  *   ??,?????????????????? —— 40 ??????????
  *   ????????,?????????
  *
  *   ????:
  *     1) ??????????????????,????????????
  *     2) ? 0/1 ???????????:?? > 45us ? 1,??? 0
  *        (???:'0' ? 23~27us,'1' ? 68~74us),??????????
  *     3) SysTick ?? 24 ???????,???? 1/9 us,?????
  *     4) ????????,????;????????
  *     5) ?????? 5 ??,??????????????/??????
  ******************************************************************
  */

#include "stm32f10x.h"

/* ====================== 1. ???? ====================== */

#define BAUDRATE            115200UL

/* DHT11 ???:PE6(??? DHT11/DS18B20 ??,??????) */
#define DHT11_PORT          GPIOE
#define DHT11_PIN           6U

/* SysTick 24 ??? */
#define SYSTICK_MASK        0x00FFFFFFUL

/* ? 0/1 ?????(us):'0' ? 23~27us,'1' ? 68~74us,??? 45us */
#define BIT_THRESHOLD_US    45UL

/* ???????(us) */
#define TIMEOUT_US          200UL

/* ???????? */
#define RETRY_MAX           2

/* DHT11 ???? */
typedef struct
{
    uint8_t humidity_int;   /* ?????? (%RH) */
    uint8_t humidity_dec;   /* ?????? (%RH) */
    uint8_t temp_int;       /* ?????? (C)  */
    uint8_t temp_dec;       /* ?????? */
} DHT11_Data_TypeDef;

/* ???? */
static void     Delay_Init(void);
static uint32_t Tick_Now(void);
static uint32_t Tick_Elapsed(uint32_t start);
static void     Delay_us(uint32_t us);
static void     Delay_ms(uint32_t ms);

static void     USART1_Init(void);
static void     USART1_PutChar(char c);
static void     USART1_PutString(const char *s);
static void     USART1_PutUInt(uint32_t v);
static void     USART1_PutHex(uint8_t v);

static void     DHT11_Init(void);
static void     DHT11_PinOut(void);
static void     DHT11_PinIn(void);
static uint8_t  DHT11_WaitLevel(uint8_t level, uint32_t timeout_us);
static uint8_t  DHT11_ReadByte(uint8_t *byte);
static uint8_t  DHT11_ReadRaw(uint8_t buf[5]);
static uint8_t  DHT11_ReadData(DHT11_Data_TypeDef *data, uint8_t raw[5]);

/* ====================== 2. SysTick ?????? ====================== */

static uint32_t s_ticks_per_us = 9;     /* HCLK/8 = 9MHz ?,??? 9 ??? */

/**
  * @brief  ??? SysTick:24 ?????,??? HCLK/8,?????
  * @note   ???? 0x00FFFFFF ??? 0 ?????,???????? 1.86s
  */
static void Delay_Init(void)
{
    SysTick->CTRL = 0;                              /* ??? */
    SysTick->LOAD = SYSTICK_MASK;                   /* ????? */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;        /* ??,HCLK/8 */

    s_ticks_per_us = SystemCoreClock / 8000000UL;
    if (s_ticks_per_us == 0) s_ticks_per_us = 1;
}

/**
  * @brief  ???????
  */
static uint32_t Tick_Now(void)
{
    return SysTick->VAL;
}

/**
  * @brief  ??? start ???????(??? 24 ???)
  */
static uint32_t Tick_Elapsed(uint32_t start)
{
    return (start - SysTick->VAL) & SYSTICK_MASK;
}

/**
  * @brief  ????(?????????)
  */
static void Delay_us(uint32_t us)
{
    uint32_t start = Tick_Now();
    uint32_t need  = us * s_ticks_per_us;

    while (Tick_Elapsed(start) < need)
    {
        /* ?? */
    }
}

/**
  * @brief  ????(?????,???? 24 ???)
  */
static void Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        Delay_us(1000UL);
    }
}

/* ====================== 3. USART1 ??(????) ====================== */

/**
  * @brief  ?? USART1:115200 8-N-1,TX=PA9 ????,RX=PA10 ????
  */
static void USART1_Init(void)
{
    uint32_t pclk2 = SystemCoreClock;        /* APB2 ???,= 72MHz */

    /* ?? GPIOA?GPIOE?AFIO?USART1 ?? */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN
                  |  RCC_APB2ENR_IOPEEN
                  |  RCC_APB2ENR_AFIOEN
                  |  RCC_APB2ENR_USART1EN;

    /* PA9:?????? 50MHz -> MODE=11, CNF=10 -> 0xB */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFUL << 4))  | (0xBUL << 4);
    /* PA10:???? -> MODE=00, CNF=01 -> 0x4 */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFUL << 8))  | (0x4UL << 8);

    /* ??? = PCLK2 / (16 * USARTDIV),115200 @72MHz -> BRR = 625 */
    USART1->BRR = (pclk2 + (BAUDRATE / 2UL)) / BAUDRATE;

    /* ?? USART?????? */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

/**
  * @brief  ??????(??)
  */
static void USART1_PutChar(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0)
    {
        /* ?????????? */
    }
    USART1->DR = (uint8_t)c;
}

/**
  * @brief  ?????
  */
static void USART1_PutString(const char *s)
{
    while (*s != '\0')
    {
        USART1_PutChar(*s++);
    }
}

/**
  * @brief  ?????????(??? printf)
  */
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

/**
  * @brief  ?????????(????????)
  */
static void USART1_PutHex(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";

    USART1_PutChar(hex[(v >> 4) & 0x0FU]);
    USART1_PutChar(hex[v & 0x0FU]);
}

/* ====================== 4. DHT11 ?????(????) ====================== */

/*
 * ????(?? DHT11 ??? 2022-12,? 7):
 *   ????:???? 18~30ms,??? 10~35us
 *   ????:????? 78~88us,??? 80~92us
 *   ???  :? 50~58us + ? 23~27us  => "0"
 *             ? 50~58us + ? 68~74us  => "1"
 *   ?? 40bit,MSB ??:???????????????????????
 *   ?????? >= 2s;?????? 2s ??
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
    /* ODR ? 1 ??????(????????) */
    DHT11_PORT->BSRR = (1UL << DHT11_PIN);
}

#define DHT11_LOW()    (DHT11_PORT->BSRR = (1UL << (DHT11_PIN + 16U)))  /* ?? */
#define DHT11_HIGH()   (DHT11_PORT->BSRR = (1UL << DHT11_PIN))          /* ?? */
#define DHT11_READ()   ((uint8_t)((DHT11_PORT->IDR >> DHT11_PIN) & 0x01U))

/**
  * @brief  ??? DHT11 ??,????????
  */
static void DHT11_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPEEN;
    DHT11_PinOut();
    DHT11_HIGH();
}

/**
  * @brief  ??????????
  * @param  level       : ???? 0 ? 1
  * @param  timeout_us  : ????(us)
  * @retval 0 = ????,1 = ??
  */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us)
{
    uint32_t start = Tick_Now();
    uint32_t limit = timeout_us * s_ticks_per_us;

    while (DHT11_READ() != level)
    {
        if (Tick_Elapsed(start) > limit)
        {
            return 1;                       /* ?? */
        }
    }
    return 0;
}

/**
  * @brief  ??????(MSB ??,????? 0/1)
  * @param  byte : ????
  * @retval 0 = ??,1 = ????
  */
static uint8_t DHT11_ReadByte(uint8_t *byte)
{
    uint8_t  i;
    uint32_t start;
    uint32_t width;
    uint8_t  data = 0;

    for (i = 0; i < 8; i++)
    {
        /* 1) ????? 54us ??????(???) */
        if (DHT11_WaitLevel(1, TIMEOUT_US) != 0)
        {
            return 1;
        }

        /* 2) ???????,????? */
        start = Tick_Now();
        if (DHT11_WaitLevel(0, TIMEOUT_US) != 0)
        {
            return 1;
        }
        width = Tick_Elapsed(start);

        /* 3) ?? > 45us ?? "1",???? "0" */
        data <<= 1;
        if (width > (BIT_THRESHOLD_US * s_ticks_per_us))
        {
            data |= 1;
        }
    }

    *byte = data;
    return 0;
}

/**
  * @brief  ?????? 5 ????
  * @param  buf : ?? 5 ??
  * @retval 0 = ??,1 = ??????,3 = ????
  */
static uint8_t DHT11_ReadRaw(uint8_t buf[5])
{
    uint8_t i;

    /* --- 1. ????:?? >=18ms(? 20ms),??? --- */
    DHT11_PinOut();
    DHT11_LOW();
    Delay_ms(20);
    DHT11_HIGH();
    Delay_us(20);

    /* --- 2. ????,???? --- */
    DHT11_PinIn();

    if (DHT11_WaitLevel(0, TIMEOUT_US) != 0) return 1;   /* ??????? */
    if (DHT11_WaitLevel(1, TIMEOUT_US) != 0) return 1;   /* ??????? */
    if (DHT11_WaitLevel(0, TIMEOUT_US) != 0) return 1;   /* ??????? -> ?????? */

    /* --- 3. ?? 40bit(5 ??) --- */
    for (i = 0; i < 5; i++)
    {
        if (DHT11_ReadByte(&buf[i]) != 0)
        {
            return 3;                                      /* ???? */
        }
    }

    /* --- 4. ???????? --- */
    DHT11_PinOut();
    DHT11_HIGH();

    return 0;
}

/**
  * @brief  ?????(??????)
  * @param  data : ??????
  * @param  raw  : ???? 5 ??(?? NULL)
  * @retval 0 = ??,1 = ???,2 = ?????,3 = ????
  */
static uint8_t DHT11_ReadData(DHT11_Data_TypeDef *data, uint8_t raw[5])
{
    uint8_t buf[5];
    uint8_t status = 1;
    uint8_t attempt;

    for (attempt = 0; attempt <= RETRY_MAX; attempt++)
    {
        status = DHT11_ReadRaw(buf);

        if (status == 0)
        {
            /* ??:????????????? */
            if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) == buf[4])
            {
                data->humidity_int = buf[0];
                data->humidity_dec = buf[1];
                data->temp_int     = buf[2];
                data->temp_dec     = buf[3];

                if (raw != 0)
                {
                    raw[0] = buf[0]; raw[1] = buf[1];
                    raw[2] = buf[2]; raw[3] = buf[3];
                    raw[4] = buf[4];
                }
                return 0;
            }
            status = 2;                   /* ?????,???? */
        }

        /* ????????(DHT11 ???????,??? 150ms) */
        if (attempt < RETRY_MAX)
        {
            DHT11_PinOut();
            DHT11_HIGH();
            Delay_ms(150);
        }
    }

    /* ??????,?????????????? */
    if (raw != 0)
    {
        raw[0] = buf[0]; raw[1] = buf[1];
        raw[2] = buf[2]; raw[3] = buf[3];
        raw[4] = buf[4];
    }

    return status;
}

/* ====================== 5. ??? ====================== */

int main(void)
{
    DHT11_Data_TypeDef dht;
    uint8_t raw[5] = {0, 0, 0, 0, 0};
    uint8_t status;
    uint8_t i;

    Delay_Init();        /* ????? */
    USART1_Init();       /* ?? 115200 8N1 */
    DHT11_Init();        /* PE6 ???? */

    /* ?????:????? >=2s ????? */
    Delay_ms(2000);

    USART1_PutString("\r\n==================================================\r\n");
    USART1_PutString(" DHT11 Temperature/Humidity via USART1 (fixed)\r\n");
    USART1_PutString(" SDA=PE6  Baud=115200  Interval=2s\r\n");
    USART1_PutString("==================================================\r\n");

    while (1)
    {
        status = DHT11_ReadData(&dht, raw);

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

        /* ???? 5 ??:????/????/????/????/??? */
        USART1_PutString("   [RAW:");
        for (i = 0; i < 5; i++)
        {
            USART1_PutChar(' ');
            USART1_PutHex(raw[i]);
        }
        USART1_PutString("]\r\n");

        /* ?????:?????? >=2s */
        Delay_ms(2000);
    }
}

/*********************************************END OF FILE**********************/
