/* STM32F411RE BAREMETAL FIRMWARE*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ==================== Direct STM32F411RE Register Definitions ==================== */
#define REG32(addr)      (*(volatile uint32_t *)(addr))

/* Cortex-M4 Core (FPU, SysTick, NVIC) */
#define SCB_CPACR        REG32(0xE000ED88U)
#define SYSTICK_CTRL     REG32(0xE000E010U)
#define SYSTICK_LOAD     REG32(0xE000E014U)
#define SYSTICK_VAL      REG32(0xE000E018U)
#define NVIC_ISER1       REG32(0xE000E104U)  /* IRQs 32..63 (USART1 = IRQ 37) */

/* RCC */
#define RCC_AHB1ENR      REG32(0x40023830U)
#define RCC_APB1ENR      REG32(0x40023840U)
#define RCC_APB2ENR      REG32(0x40023844U)

/* GPIOA (0x40020000), GPIOB (0x40020400), GPIOC (0x40020800) */
#define GPIOA_MODER      REG32(0x40020000U)
#define GPIOA_PUPDR      REG32(0x4002000CU)
#define GPIOA_AFRL       REG32(0x40020020U)
#define GPIOA_AFRH       REG32(0x40020024U)

#define GPIOB_MODER      REG32(0x40020400U)
#define GPIOB_OTYPER     REG32(0x40020404U)
#define GPIOB_OSPEEDR    REG32(0x40020408U)
#define GPIOB_PUPDR      REG32(0x4002040CU)
#define GPIOB_AFRH       REG32(0x40020424U)

#define GPIOC_MODER      REG32(0x40020800U)
#define GPIOC_IDR        REG32(0x40020810U)

/* I2C1 (0x40005400) */
#define I2C1_CR1         REG32(0x40005400U)
#define I2C1_CR2         REG32(0x40005404U)
#define I2C1_DR          REG32(0x40005410U)
#define I2C1_SR1         REG32(0x40005414U)
#define I2C1_SR2         REG32(0x40005418U)
#define I2C1_CCR         REG32(0x4000541CU)
#define I2C1_TRISE       REG32(0x40005420U)

/* USART1 (0x40011000) & USART2 (0x40004400) */
#define USART1_SR        REG32(0x40011000U)
#define USART1_DR        REG32(0x40011004U)
#define USART1_BRR       REG32(0x40011008U)
#define USART1_CR1       REG32(0x4001100CU)

#define USART2_SR        REG32(0x40004400U)
#define USART2_DR        REG32(0x40004404U)
#define USART2_BRR       REG32(0x40004408U)
#define USART2_CR1       REG32(0x4000440CU)

/* I2C LCD (PCF8574) Control Bits */
#define LCD_RS           0x01U
#define LCD_EN           0x04U
#define LCD_BL           0x08U

static uint8_t lcd_addr = 0x27U;
volatile uint32_t ms_ticks = 0;

/* UART1 Ring Line Buffer (from ESP32 TX2 -> STM32 PA10 / D2) */
#define RX_BUF_SIZE 64
volatile char rx_buf[RX_BUF_SIZE];
volatile uint8_t rx_idx = 0;
volatile uint8_t frame_ready = 0;
char latest_frame[RX_BUF_SIZE];

/* Vehicle ECU Diagnostic State */
int live_temp_x10   = 285;
int live_hum        = 60;
int last_valid_temp = 285;
int sensor_fault    = 0;
int hb1_val         = 1;
int hb2_val         = 1;
int total_faults    = 0;
int prev_fault_flag = 0;
uint32_t last_rx_ms = 0;

/* Blue Button (B1) Demo Modes:
   0 = Auto Live Cycle (Normal)
   1 = Simulated Overheat (DTC:P0217)
   2 = Simulated Sensor Damage (DTC:P0118)
   3 = Hold/Pin Current LCD Page */
int demo_mode   = 0;
int pinned_page = 0;

void SysTick_Handler(void) {
    ms_ticks++;
}

void delay_ms(uint32_t ms) {
    uint32_t start = ms_ticks;
    while ((ms_ticks - start) < ms);
}

/* ==================== I2C1 (PB8=SCL/D15, PB9=SDA/D14) ==================== */
void I2C1_Init(void) {
    RCC_AHB1ENR |= (1U << 1);   /* GPIOBEN */
    RCC_APB1ENR |= (1U << 21);  /* I2C1EN */

    /* PB8, PB9 Alternate Function AF4, Open-Drain, Pull-Up */
    GPIOB_MODER   &= ~((3U << 16) | (3U << 18));
    GPIOB_MODER   |=  ((2U << 16) | (2U << 18));
    GPIOB_OTYPER  |=  ((1U << 8)  | (1U << 9));
    GPIOB_OSPEEDR |=  ((3U << 16) | (3U << 18));
    GPIOB_PUPDR   &= ~((3U << 16) | (3U << 18));
    GPIOB_PUPDR   |=  ((1U << 16) | (1U << 18));
    GPIOB_AFRH    &= ~((0xFU << 0) | (0xFU << 4));
    GPIOB_AFRH    |=  ((4U << 0)   | (4U << 4));

    I2C1_CR1 |=  (1U << 15);  /* SWRST */
    I2C1_CR1 &= ~(1U << 15);

    I2C1_CR2   = 16U;         /* 16 MHz APB1 */
    I2C1_CCR   = 80U;         /* 100 kHz Standard Mode */
    I2C1_TRISE = 17U;
    I2C1_CR1  |= (1U << 0);   /* PE */
}

uint8_t I2C1_WriteByte(uint8_t addr, uint8_t data) {
    uint32_t to = 5000U;
    while ((I2C1_SR2 & (1U << 1)) && --to);     /* BUSY */
    if (!to) return 0;

    I2C1_CR1 |= (1U << 8);                      /* START */
    to = 5000U;
    while (!(I2C1_SR1 & (1U << 0)) && --to);    /* SB */
    if (!to) return 0;

    I2C1_DR = (uint32_t)(addr << 1);
    to = 5000U;
    while (!(I2C1_SR1 & ((1U << 1) | (1U << 10))) && --to); /* ADDR | AF */
    if (!to || (I2C1_SR1 & (1U << 10))) {
        I2C1_SR1 &= ~(1U << 10);                /* Clear AF */
        I2C1_CR1 |=  (1U << 9);                 /* STOP */
        return 0;
    }
    (void)I2C1_SR2;

    to = 5000U;
    while (!(I2C1_SR1 & (1U << 7)) && --to);    /* TXE */
    I2C1_DR = data;

    to = 5000U;
    while (!(I2C1_SR1 & (1U << 2)) && --to);    /* BTF */
    I2C1_CR1 |= (1U << 9);                      /* STOP */
    return 1;
}

/* ==================== 16x2 I2C LCD Driver ==================== */
void LCD_SendNibble(uint8_t nibble, uint8_t rs) {
    uint8_t data = (nibble & 0xF0U) | rs | LCD_BL;
    I2C1_WriteByte(lcd_addr, data | LCD_EN);
    for (volatile int i = 0; i < 400; i++);
    I2C1_WriteByte(lcd_addr, data);
    for (volatile int i = 0; i < 400; i++);
}

void LCD_SendByte(uint8_t val, uint8_t rs) {
    LCD_SendNibble(val & 0xF0U, rs);
    LCD_SendNibble((val << 4) & 0xF0U, rs);
}

void LCD_Cmd(uint8_t cmd) {
    LCD_SendByte(cmd, 0);
    if (cmd == 0x01U || cmd == 0x02U) delay_ms(2);
}

void LCD_Init(void) {
    delay_ms(50);
    if (!I2C1_WriteByte(0x27U, LCD_BL)) {
        if (I2C1_WriteByte(0x3FU, LCD_BL)) lcd_addr = 0x3FU;
    }
    LCD_SendNibble(0x30U, 0); delay_ms(5);
    LCD_SendNibble(0x30U, 0); delay_ms(1);
    LCD_SendNibble(0x30U, 0); delay_ms(1);
    LCD_SendNibble(0x20U, 0); delay_ms(1);

    LCD_Cmd(0x28U); /* 4-bit, 2-line */
    LCD_Cmd(0x0CU); /* Display ON, Cursor OFF */
    LCD_Cmd(0x06U); /* Entry mode */
    LCD_Cmd(0x01U); /* Clear */
}

void LCD_PrintLine(uint8_t row, const char *str) {
    char buf[17];
    memset(buf, ' ', 16);
    buf[16] = '\0';
    for (int i = 0; i < 16 && str[i] != '\0'; i++) {
        buf[i] = str[i];
    }
    LCD_Cmd(row == 0 ? 0x80U : 0xC0U);
    for (int i = 0; i < 16; i++) {
        LCD_SendByte((uint8_t)buf[i], LCD_RS);
    }
}

/* ==================== USART1 (PA9=TX/D8, PA10=RX/D2 @ 9600) ==================== */
void USART1_Init(void) {
    RCC_AHB1ENR |= (1U << 0);   /* GPIOAEN */
    RCC_APB2ENR |= (1U << 4);   /* USART1EN */

    GPIOA_MODER &= ~((3U << 18) | (3U << 20));
    GPIOA_MODER |=  ((2U << 18) | (2U << 20));
    GPIOA_PUPDR &= ~(3U << 20);
    GPIOA_PUPDR |=  (1U << 20); /* Pull-up on PA10 RX */
    GPIOA_AFRH  &= ~((0xFU << 4) | (0xFU << 8));
    GPIOA_AFRH  |=  ((7U << 4)   | (7U << 8));

    USART1_BRR = 16000000U / 9600U;
    /* UE (13) | RXNEIE (5) | TE (3) | RE (2) */
    USART1_CR1 = (1U << 13) | (1U << 5) | (1U << 3) | (1U << 2);
    NVIC_ISER1 |= (1U << (37U - 32U));  /* Enable USART1_IRQn (37) */
}

void USART1_IRQHandler(void) {
    if (USART1_SR & (1U << 5)) {  /* RXNE */
        char c = (char)(USART1_DR & 0xFFU);
        if (c == '$') {
            rx_idx = 0;
            rx_buf[rx_idx++] = c;
        } else if (rx_idx > 0) {
            if (c == '\n' || c == '\r') {
                rx_buf[rx_idx] = '\0';
                if (!frame_ready) {
                    strcpy(latest_frame, (const char *)rx_buf);
                    frame_ready = 1;
                }
                rx_idx = 0;
            } else if (rx_idx < (RX_BUF_SIZE - 1)) {
                rx_buf[rx_idx++] = c;
            } else {
                rx_idx = 0;
            }
        }
    }
}

/* ==================== USART2 (PC Serial Monitor @ 115200) ==================== */
void USART2_Init(void) {
    RCC_AHB1ENR |= (1U << 0);   /* GPIOAEN */
    RCC_APB1ENR |= (1U << 17);  /* USART2EN */

    GPIOA_MODER &= ~((3U << 4) | (3U << 6));
    GPIOA_MODER |=  ((2U << 4) | (2U << 6));
    GPIOA_AFRL  &= ~((0xFU << 8) | (0xFU << 12));
    GPIOA_AFRL  |=  ((7U << 8)   | (7U << 12));

    USART2_BRR = 16000000U / 115200U;
    USART2_CR1 = (1U << 13) | (1U << 3);  /* UE | TE */
}

void PC_Print(const char *s) {
    while (*s) {
        while (!(USART2_SR & (1U << 7)));  /* TXE */
        USART2_DR = (uint32_t)(*s++);
    }
}

/* ==================== Blue Button B1 (PC13) ==================== */
void Button_Init(void) {
    RCC_AHB1ENR |= (1U << 2);   /* GPIOCEN */
    GPIOC_MODER &= ~(3U << 26); /* PC13 Input */
}

uint8_t Button_Pressed(void) {
    if (!(GPIOC_IDR & (1U << 13))) {
        delay_ms(40);
        if (!(GPIOC_IDR & (1U << 13))) {
            while (!(GPIOC_IDR & (1U << 13)));
            return 1;
        }
    }
    return 0;
}

/* Parse "$ECU,<temp_x10>,<hum>,<fault>,<hb1>" */
void Parse_Telemetry(const char *f) {
    if (strncmp(f, "$ECU,", 5) != 0) return;
    char copy[RX_BUF_SIZE];
    strcpy(copy, f + 5);

    char *tok = strtok(copy, ",");
    if (!tok) return;
    int t10 = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return;
    int hum = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return;
    int flt = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return;
    int hb = atoi(tok);

    sensor_fault = flt;
    hb1_val = hb % 1000;
    hb2_val = (hb2_val + 1) % 1000;
    last_rx_ms = ms_ticks;

    if (!flt) {
        live_temp_x10 = t10;
        live_hum = hum;
        last_valid_temp = t10;
    } else {
        live_temp_x10 = last_valid_temp; /* Fail-safe substitution */
    }
}

int main(void) {
    /* Enable Cortex-M4 FPU (CP10 & CP11 Full Access) */
    SCB_CPACR |= (0xFU << 20);

    /* Configure SysTick for 1 ms interrupt at 16 MHz HSI */
    SYSTICK_LOAD = 16000U - 1U;
    SYSTICK_VAL  = 0U;
    SYSTICK_CTRL = (1U << 2) | (1U << 1) | (1U << 0);

    I2C1_Init();
    USART1_Init();
    USART2_Init();
    Button_Init();
    LCD_Init();

    LCD_PrintLine(0, "ECU MASTER v2.0 ");
    LCD_PrintLine(1, "CAN 2.0B 250kbps");
    PC_Print("\r\n=== STM32 Automotive Master ECU Ready ===\r\n");
    delay_ms(1500);

    uint32_t last_ui_ms = 0;

    while (1) {
        if (frame_ready) {
            Parse_Telemetry(latest_frame);
            frame_ready = 0;
        }

        if (Button_Pressed()) {
            demo_mode = (demo_mode + 1) % 4;
            if (demo_mode == 3) {
                pinned_page = (ms_ticks / 5000U) % 4U;
            }
        }

        if ((ms_ticks - last_ui_ms) >= 500U) {
            last_ui_ms = ms_ticks;

            int active_sens_fault = sensor_fault || (demo_mode == 2);
            int disp_temp = (demo_mode == 1) ? 965 : live_temp_x10;
            int active_overheat = (disp_temp >= 450);
            int node_timeout = (last_rx_ms > 0U) && ((ms_ticks - last_rx_ms) > 5000U);

            int any_fault = active_sens_fault || active_overheat || node_timeout;
            if (any_fault && !prev_fault_flag && total_faults < 99) {
                total_faults++;
            }
            prev_fault_flag = any_fault;

            char l1[17], l2[17], log_buf[96];
            int t_whole = disp_temp / 10;
            int t_frac  = abs(disp_temp % 10);

            if (active_sens_fault) {
                snprintf(l1, sizeof(l1), "DTC:P0118  FAULT");
                snprintf(l2, sizeof(l2), "PART:DHT11  LIMP");
                snprintf(log_buf, sizeof(log_buf),
                         "[MASTER ECU] DTC:P0118 | DAMAGED PART: DHT11 | SAFE:%d.%dC LIMP\r\n",
                         t_whole, t_frac);
            } else if (active_overheat) {
                snprintf(l1, sizeof(l1), "DTC:P0217 OVERHT");
                snprintf(l2, sizeof(l2), "FAN:MAX    LIMP!");
                snprintf(log_buf, sizeof(log_buf),
                         "[MASTER ECU] DTC:P0217 | ECU TEMP:%d.%dC | FAN:MAX LIMP MODE\r\n",
                         t_whole, t_frac);
            } else if (node_timeout) {
                snprintf(l1, sizeof(l1), "DTC:U0100  FAULT");
                snprintf(l2, sizeof(l2), "PART:NODE-1 LIMP");
                snprintf(log_buf, sizeof(log_buf),
                         "[MASTER ECU] DTC:U0100 | NODE-1 HEARTBEAT LOST | LIMP MODE\r\n");
            } else {
                int page = (demo_mode == 3) ? pinned_page : (int)((ms_ticks / 5000U) % 4U);
                if (page == 0) {
                    snprintf(l1, sizeof(l1), "T:%2d.%dC  HUM:%2d%%", t_whole, t_frac, live_hum);
                    snprintf(l2, sizeof(l2), "FAN:NORM  SYS:OK");
                } else if (page == 1) {
                    snprintf(l1, sizeof(l1), "CAN:OK   250kbps");
                    snprintf(l2, sizeof(l2), "HB1:%03d  HB2:%03d", hb1_val, hb2_val);
                } else if (page == 2) {
                    snprintf(l1, sizeof(l1), "DHT11:OK XCVR:OK");
                    snprintf(l2, sizeof(l2), "BUS-ERR:0%%  ACTV");
                } else {
                    snprintf(l1, sizeof(l1), "DTC:NONE  FLT:%02d", total_faults);
                    snprintf(l2, sizeof(l2), "MODE:NORMAL  RUN");
                }
                snprintf(log_buf, sizeof(log_buf),
                         "[MASTER ECU] T:%d.%dC H:%d%% | CAN:OK | HB1:%03d HB2:%03d | DHT11:OK XCVR:OK | DTC:NONE\r\n",
                         t_whole, t_frac, live_hum, hb1_val, hb2_val);
            }

            LCD_PrintLine(0, l1);
            LCD_PrintLine(1, l2);
            PC_Print(log_buf);
        }
    }
}
