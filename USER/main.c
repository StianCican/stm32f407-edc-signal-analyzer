#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "key.h"
#include "timer.h"
#include "math.h"
#include "arm_math.h"
#include "dac.h"

// 2023H: Dual Timer - TIM4 DDS + TIM2 ADC DMA
// TIM4 ISR (100kHz) → DAC正弦波  (background, always running)
// TIM2 TRGO (200kHz) → ADC + DMA (KEY0 triggers capture)

#define FFT_LENGTH  1024

float fft_input[FFT_LENGTH * 2];
float fft_output[FFT_LENGTH];
u8 timeout;

u16 adc_dma_buf[FFT_LENGTH];
volatile u8 dma_done = 0;

// DDS debug
volatile u32 isr_cnt = 0;

// DDS globals
u16 sine_tbl[256];
u32 dds_phase = 0;
u32 dds_step = 0;
float target_freq = 0;
u32 dds_fs = 0;

void apply_hanning(float *data, int N)
{
    int i;
    for (i = 0; i < N; i++)
    {
        float w = 0.5f * (1.0f - cos(2.0f * PI * i / (N - 1)));
        data[2 * i] *= w;
    }
}

void gen_sine_table(u16 *table, int len)
{
    int i;
    for (i = 0; i < len; i++)
        table[i] = (u16)(2047.0f + 1800.0f * sin(2.0f * PI * i / len));
}

// TIM4 for DDS interrupt (bare register, no library)
void TIM4_DDS_Init(u16 arr, u16 psc)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM4->PSC = psc;        // prescaler
    TIM4->ARR = arr;        // auto-reload
    TIM4->EGR = TIM_EGR_UG; // load shadow registers
    TIM4->SR  = 0;          // clear update flag from UG
    TIM4->DIER |= TIM_IT_Update;  // enable update interrupt
    TIM4->CR1 |= TIM_CR1_CEN;     // enable counter

    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
    {
        dds_phase += dds_step;
        u16 val = sine_tbl[(dds_phase >> 24) & 255];
        DAC_SetChannel1Data(DAC_Align_12b_R, val);
        LED1 = !LED1;
        isr_cnt++;
    }
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
}

// DMA2 Stream0 → ADC1
void ADC_DMA_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
    DMA_DeInit(DMA2_Stream0);
    DMA_InitStructure.DMA_Channel = DMA_Channel_0;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&ADC1->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr = (u32)adc_dma_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
    DMA_InitStructure.DMA_BufferSize = FFT_LENGTH;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
    DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(DMA2_Stream0, &DMA_InitStructure);
}

void TIM2_ADCtrig_Init(u16 arr, u16 psc)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseStructure.TIM_Period = arr;
    TIM_TimeBaseStructure.TIM_Prescaler = psc;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
}

void DMA2_Stream0_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA2_Stream0, DMA_IT_TCIF0))
    {
        DMA_ClearITPendingBit(DMA2_Stream0, DMA_IT_TCIF0);
        dma_done = 1;
    }
}

int main(void)
{
    arm_cfft_radix4_instance_f32 scfft;
    ADC_InitTypeDef ADC_InitStructure;
    ADC_CommonInitTypeDef ADC_CommonInitStructure;
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    u8 key, t = 0;
    u16 i;
    float time;

    // Config
    u16 adc_arr = 83, adc_psc = 4;       // ADC: 200kHz
    u32 adc_fs = 84000000 / ((adc_arr + 1) * (adc_psc + 1));

    u16 dds_arr = 83, dds_psc = 9;       // DDS: 100kHz
    dds_fs = 84000000 / ((dds_arr + 1) * (dds_psc + 1));
    target_freq = 1000.0f;
    dds_step = (u32)(target_freq * 4294967296.0f / dds_fs);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init(168);
    uart_init(115200);
    LED_Init();
    KEY_Init();
    Dac1_Init();
    TIM3_Int_Init(65535, 84 - 1);

    gen_sine_table(sine_tbl, 256);
    TIM4_DDS_Init(dds_arr, dds_psc);    // Start DDS

    // ADC1 + TIM2
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_ADC1, ENABLE);
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_ADC1, DISABLE);

    ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
    ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;
    ADC_CommonInit(&ADC_CommonInitStructure);

    ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_Rising;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T2_TRGO;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfConversion = 1;
    ADC_Init(ADC1, &ADC_InitStructure);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_5, 1, ADC_SampleTime_15Cycles);

    ADC_DMA_Init();
    TIM2_ADCtrig_Init(adc_arr, adc_psc);
    TIM_Cmd(TIM2, ENABLE);              // TIM2 runs continuously
    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);             // ADC runs continuously

    NVIC_InitStructure.NVIC_IRQChannel = DMA2_Stream0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    DMA_ITConfig(DMA2_Stream0, DMA_IT_TC, ENABLE);

    arm_cfft_radix4_init_f32(&scfft, FFT_LENGTH, 0, 1);

    printf("\r\n=== SWEEP: TIM4(DDS) + TIM2(ADC DMA) ===\r\n");
    printf("DDS: %lu Hz | ADC: %lu Hz, resol %.1f Hz\r\n", dds_fs, adc_fs, (float)adc_fs / FFT_LENGTH);
    printf("KEY1:+2kHz  WK_UP:+10kHz  KEY0:capture+FFT\r\n");
    printf("Start: %.0f Hz\r\n\r\n", target_freq);

    while (1)
    {
        key = KEY_Scan(0);
        if (key == KEY1_PRES)
        {
            target_freq += 2000;
            if (target_freq > 50000) target_freq = 50000;
            dds_step = (u32)(target_freq * 4294967296.0f / dds_fs);
            printf(">> Freq: %.0f Hz\r\n", target_freq);
        }
        else if (key == WKUP_PRES)
        {
            target_freq += 10000;
            if (target_freq > 50000) target_freq = 50000;
            dds_step = (u32)(target_freq * 4294967296.0f / dds_fs);
            printf(">> Freq: %.0f Hz\r\n", target_freq);
        }
        else if (key == KEY0_PRES)
        {
            printf("Capturing %d pts...\r\n", FFT_LENGTH);

            // DMA is the only thing we restart. TIM2 and ADC keep running.
            DMA_Cmd(DMA2_Stream0, DISABLE);
            while (DMA_GetCmdStatus(DMA2_Stream0) != DISABLE);
            DMA_DeInit(DMA2_Stream0);
            ADC_DMA_Init();
            DMA_ITConfig(DMA2_Stream0, DMA_IT_TC, ENABLE);
            TIM_SetCounter(TIM3, 0); timeout = 0; dma_done = 0;
            DMA_Cmd(DMA2_Stream0, ENABLE);

            while (!dma_done);

            float sample_time_us = (float)(TIM_GetCounter(TIM3) + (u32)timeout * 65536);
            float actual_fs = FFT_LENGTH / (sample_time_us / 1000000.0f);

            printf("RAW[0..15]: ");
            for (i = 0; i < 16; i++) printf("%d ", adc_dma_buf[i]);
            printf("\r\n");

            for (i = 0; i < FFT_LENGTH; i++)
            {
                fft_input[2 * i] = (float)adc_dma_buf[i];
                fft_input[2 * i + 1] = 0;
            }

            apply_hanning(fft_input, FFT_LENGTH);
            TIM_SetCounter(TIM3, 0); timeout = 0;
            arm_cfft_radix4_f32(&scfft, fft_input);
            time = TIM_GetCounter(TIM3) + (u32)timeout * 65536;
            arm_cmplx_mag_f32(fft_input, fft_output, FFT_LENGTH);

            float max_mag = 0; u16 max_bin = 0;
            for (i = 5; i < FFT_LENGTH / 2; i++)
            { if (fft_output[i] > max_mag) { max_mag = fft_output[i]; max_bin = i; } }

            float fres = actual_fs / FFT_LENGTH;
            printf("Set=%.0f Hz -> ", target_freq);
            printf("%.0f us (%.1f kHz) | FFT %.3f ms | bin[%d] Freq=%.0f Hz | DC=%.3fV Amp=%.3fV\r\n\r\n",
                   sample_time_us, actual_fs / 1000, time / 1000, max_bin, max_bin * fres,
                   fft_output[0] / FFT_LENGTH * 3.3f / 4096, max_mag * 2 / FFT_LENGTH * 3.3f / 4096);
        }
        else { delay_ms(10); }
        t++; if ((t % 50) == 0) LED0 = !LED0;
        if ((t % 100) == 0)
        {
            printf("ISR: %lu Hz | phase: %lu\r\n", isr_cnt, dds_phase);
            isr_cnt = 0;
        }
    }
}
