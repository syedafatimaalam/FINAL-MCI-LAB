#include "qtr.h"

/* ==========================================
   QTR DEBUG VARIABLES
   ========================================== */

volatile uint16_t qtr_raw[QTR_COUNT] = {0};
volatile uint8_t qtr_black[QTR_COUNT] = {0};

/* Retained for compatibility */
volatile uint16_t qtr_black_threshold = 4010U;

/* Individual calibrated sensor thresholds */
volatile uint16_t qtr_threshold[QTR_COUNT] = {
    3897,  // D1
    3874,  // D2
    3819,  // D3
    3813,  // D4
    3747,  // D5
    3722,  // D6
    3671,  // D7
    3678   // D8
};

volatile uint8_t line_detected = 0;
volatile uint8_t qtr_black_count = 0;
volatile uint8_t qtr_fault = 0;

/* ADC channel configuration */

static const uint8_t channels[QTR_COUNT] = {
    6, 7, 8, 9,
    7, 8, 9, 10
};

/* ==========================================
   ADC INITIALIZATION
   ========================================== */

static HAL_StatusTypeDef ADC_Setup(ADC_TypeDef *adc)
{
    adc->CR &= ~ADC_CR_ADVREGEN;
    adc->CR |= ADC_CR_ADVREGEN_0;

    HAL_Delay(1);

    adc->CR &= ~ADC_CR_ADCALDIF;
    adc->CR |= ADC_CR_ADCAL;

    uint32_t start = HAL_GetTick();

    while (adc->CR & ADC_CR_ADCAL)
    {
        if (HAL_GetTick() - start >= 10U)
            return HAL_TIMEOUT;
    }

    HAL_Delay(1);

    adc->CFGR = ADC_CFGR_OVRMOD;

    adc->SMPR1 = 0;
    adc->SMPR2 = 0;

    /* 61.5 ADC clock cycles sampling time */

    for (uint32_t i = 6; i <= 10; ++i)
    {
        if (i <= 9)
        {
            adc->SMPR1 |= 5UL << (3U * i);
        }
        else
        {
            adc->SMPR2 |= 5UL << (3U * (i - 10U));
        }
    }

    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;

    start = HAL_GetTick();

    while (!(adc->ISR & ADC_ISR_ADRDY))
    {
        if (HAL_GetTick() - start >= 10U)
            return HAL_TIMEOUT;
    }

    return HAL_OK;
}

/* ==========================================
   QTR INITIALIZATION
   ========================================== */

HAL_StatusTypeDef QTR_Init(void)
{
    /* Enable GPIO and ADC clocks */

    RCC->AHBENR |=
        RCC_AHBENR_GPIOCEN |
        RCC_AHBENR_GPIODEN |
        RCC_AHBENR_ADC12EN |
        RCC_AHBENR_ADC34EN;

    (void)RCC->AHBENR;

    GPIO_InitTypeDef gpio = {0};

    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;

    /* D1-D4: PC0-PC3 */

    gpio.Pin =
        GPIO_PIN_0 |
        GPIO_PIN_1 |
        GPIO_PIN_2 |
        GPIO_PIN_3;

    HAL_GPIO_Init(GPIOC, &gpio);

    /* D5-D8: PD10-PD13 */

    gpio.Pin =
        GPIO_PIN_10 |
        GPIO_PIN_11 |
        GPIO_PIN_12 |
        GPIO_PIN_13;

    HAL_GPIO_Init(GPIOD, &gpio);

    /* ADC synchronous clock: HCLK / 2 */

    ADC12_COMMON->CCR =
        (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE)
        | ADC_CCR_CKMODE_1;

    ADC34_COMMON->CCR =
        (ADC34_COMMON->CCR & ~ADC_CCR_CKMODE)
        | ADC_CCR_CKMODE_1;

    /* Initialize ADC1 and ADC3 */

    if (ADC_Setup(ADC1) != HAL_OK ||
        ADC_Setup(ADC3) != HAL_OK)
    {
        qtr_fault = 1;

        return HAL_ERROR;
    }

    qtr_fault = 0;

    return HAL_OK;
}

/* ==========================================
   READ ALL EIGHT QTR SENSORS
   ========================================== */

float QTR_ReadError(void)
{
    float sum = 0.0f;
    uint8_t n = 0;

    line_detected = 0;
    qtr_black_count = 0;

    if (qtr_fault)
        return 0.0f;

    for (unsigned i = 0; i < QTR_COUNT; ++i)
    {
        /* Select appropriate ADC */

        ADC_TypeDef *adc =
            i < 4 ? ADC1 : ADC3;

        /* Select ADC channel */

        adc->SQR1 =
            (uint32_t)channels[i]
            << ADC_SQR1_SQ1_Pos;

        /* Clear previous conversion flags */

        adc->ISR =
            ADC_ISR_EOC |
            ADC_ISR_EOS |
            ADC_ISR_OVR;

        /* Start ADC conversion */

        adc->CR |= ADC_CR_ADSTART;

        /* Bounded conversion wait */

        uint32_t guard = 0;

        while (!(adc->ISR & ADC_ISR_EOC))
        {
            if (++guard >= 2000U)
            {
                qtr_fault = 1;

                return 0.0f;
            }
        }

        /* Read 12-bit ADC value */

        qtr_raw[i] =
            (uint16_t)(adc->DR & 0xFFFU);

        /* Individual sensor threshold */

        qtr_black[i] =
            qtr_raw[i] >= qtr_threshold[i];

        /* Weighted line position */

        if (qtr_black[i])
        {
            sum += (float)i - 3.5f;
            ++n;
        }
    }

    qtr_black_count = n;

    /* Reject all-white and all-black conditions */

    line_detected =
        n > 0U && n < QTR_COUNT;

    /* Normalize line error between -1 and +1 */

    return line_detected
        ? sum / (3.5f * n)
        : 0.0f;
}