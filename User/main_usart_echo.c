/**
 * 野火"指南者"开发板 (STM32F103VET6) —— USART1 串口 Echo（回显）
 *
 * 功能：
 *   串口助手发送什么，STM32 就原样发回什么。例如发送 "abc"，接收区回显 "abc"。
 *
 * 原理图依据（野火_指南者原理图_2020-05-06.pdf 第 3 页"USB转串口"）：
 *   CH340G 板载 USB 转串口，USART1_TX -> PA9，USART1_RX -> PA10。
 *   USB 口插入电脑后，在设备管理器中识别到 CH340 串口即可通信。
 *
 * 串口参数：115200 baud，8 数据位，1 停止位，无校验，无硬件流控（115200-8-N-1）。
 *
 * 实现方式：
 *   - PA9 复用推挽输出（TX），PA10 浮空输入（RX）；
 *   - 开启 USART1 接收中断，收到 1 字节后在中断里立即发回，主循环空转；
 *   - 读到 DR 会自动清除 RXNE 标志；额外处理 ORE（溢出）错误，避免高速连续发送时卡死。
 *
 * 时钟：SystemInit() 使用外部 8MHz 晶振，PLL 到 72MHz（启动文件自动调用）。
 */
#include "stm32f10x.h"

#define ECHO_BAUD_RATE      115200U

/* 串口接收、发送字符：都使用 char 型 */
char RxData;
char TxData;

/* ---------------- USART1 初始化 ---------------- */
static void USART1_Echo_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    /* USART1 和 GPIOA 都挂在 APB2 总线上 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX：复用推挽输出 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA10 = USART1_RX：浮空输入（由 CH340G TXD 驱动） */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* USART1 参数：115200-8-N-1，收发都使能 */
    USART_StructInit(&usart);
    usart.USART_BaudRate            = ECHO_BAUD_RATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    /* 2 位抢占优先级 + 2 位子优先级（本工程只用了一个中断，仅作规范配置） */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority        = 1U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* 先开接收中断，再使能 USART，避免漏掉首字节 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

/* ---------------- USART1 中断服务程序：收到即发回 ---------------- */
void USART1_IRQHandler(void)
{
    /* 接收寄存器非空：读走数据即清除 RXNE 标志 */
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        RxData = USART_ReceiveData(USART1);   /* 接收为 char 型 */
        TxData = RxData;                       /* 发送也用 char 型 */

        /* 等待发送寄存器为空后再写，避免覆盖上一字节 */
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART1, TxData);
    }

    /* 接收溢出错误：按 SR -> DR 顺序读取可清除 ORE 等错误标志 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

/* ---------------- 主程序 ---------------- */
int main(void)
{
    USART1_Echo_Init();

    /* 所有工作都在 USART1 接收中断中完成 */
    while (1)
    {
    }
}
