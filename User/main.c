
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

