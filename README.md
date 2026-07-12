# STM32F407 电赛信号分析系统

> 版本：V0.2  |  板子：正点原子探索者 STM32F407VET6  |  目标：2023H 题信号分析

---

## 项目简介

基于 STM32F407 的全数字闭环信号分析系统。TIM4 驱动 DAC 通过 DDS 输出正弦波，TIM2 触发 ADC 以 200kHz 采样，DMA 搬运 1024 点数据，CMSIS-DSP 做汉宁窗 FFT 分析频率和幅值。

**核心架构**：

```
TIM4(100kHz ISR) → DDS相位累加 → DAC(PA4) → 正弦波输出
                                                 │ 杜邦线闭环
TIM2(200kHz TRGO) → ADC(PA5) → DMA2 → 1024点 → 汉宁窗FFT → 串口输出
```

## 实测性能

| 指标 | 值 |
|------|-----|
| DDS 更新率 | 100 kHz |
| ADC 采样率 | 200 kHz |
| FFT 点数 | 1024 |
| 频率分辨率 | 195.3 Hz |
| FFT 耗时 | 0.67 ms |
| 全链路耗时 | ~5.1 ms |
| DDS 输出范围 | 1k ~ 50k Hz（扫频可调） |

## 开发环境

| 组件 | 版本 |
|------|------|
| IDE | Keil MDK5 V5.43a |
| 编译器 | ARM Compiler 5.06 (AC5) |
| 芯片包 | Keil.STM32F4xx_DFP |
| 调试器 | J-Link OB |
| 串口 | SSCOM, 115200bps |

## 引脚连接

| 功能 | 引脚 | 说明 |
|------|------|------|
| DAC 输出 | PA4 | 正弦波输出 |
| ADC 输入 | PA5 | ADC1 CH5，杜邦线接 PA4 |
| 串口 TX | PA9 | USART1 |
| 串口 RX | PA10 | USART1 |
| LED0 | PA6 | D2 红色，500ms 闪烁 |
| LED1 | PA7 | D3 黄色，50kHz 翻转（常亮=ISR正常） |
| KEY0 | PE4 | 触发采样+FFT |
| KEY1 | PE3 | 目标频率 +2kHz |
| WK_UP | PA0 | 目标频率 +10kHz |
| 调试 | SWCLK/SWDIO | J-Link SWD 接口 |

## 操作说明

1. 上电后串口打印系统信息，TIM4 开始输出 1kHz 正弦波（D3 常亮）
2. 按 **KEY1**：目标频率 +2kHz；按 **WK_UP**：+10kHz（上限 50kHz）
3. 按 **KEY0**：触发 ADC 采样 1024 点 + FFT 分析，串口输出频率和幅值
4. 串口输出格式：
   ```
   Set=5000 Hz -> 5123 us (199.9 kHz) | FFT 0.666 ms | bin[26] Freq=5075 Hz | DC=0.825V Amp=0.652V
   ```

## 目录结构

```
├── USER/           # 主程序（main.c, stm32f4xx_it.c, 启动文件等）
├── HARDWARE/       # 外设驱动（DAC, ADC, DMA, LED, KEY, TIMER等）
├── SYSTEM/         # 系统文件（delay, sys, usart）
├── FWLIB/          # STM32F4xx 标准外设库
├── CORE/           # CMSIS Core 文件
├── DSP_LIB/        # CMSIS-DSP 库（FFT）
└── OBJ/            # 编译输出
```

## 版本历史

| 版本 | 日期 | 内容 |
|------|------|------|
| V0.2 | 2026-07-12 | **关键修复**: RCC硬件复位DMA2/ADC1/TIM2解决重复捕获卡死；完整扫频FFT功能；代码清理 |
| V0.1 | 2026-07-12 | 双定时器闭环验证通过；DDS扫频框架 |

## 相关文档

- `STM32F407_电赛工作日志.md` — 完整工作记录
- `STM32F407_技术笔记_4个关键Bug分析.md` — 调试中遇到的 4 个关键问题深度分析
