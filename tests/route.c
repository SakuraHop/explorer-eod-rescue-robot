/* Run production firmware with a host model of the registers it reads/writes. */
#include <limits.h>
#include <stdio.h>
#include "board.h"
#include "oled.h"
volatile uint32_t robot_ms;
void board_Init(void) {}
void NVIC_Configuration(void) {}
void delay_ms(uint32_t ms) { (void)ms; }
void delay_us(uint32_t us) { (void)us; }
#include "../firmware/stm32f407/bsp/oled/oled.c"
#define fputc debug_putc
#include "../firmware/stm32f407/bsp/uart/bsp_uart.c"
#undef fputc
#include "../firmware/stm32f407/bsp/hwt101/hwt101.c"
#include "../firmware/stm32f407/bsp/Robotarm/Robotarm.c"
#include "../firmware/stm32f407/bsp/encoder/encoder.c"
#include "../firmware/stm32f407/bsp/adc/adc.c"
#include "../firmware/stm32f407/bsp/laser/laser.c"
#include "../firmware/stm32f407/bsp/buzzer/buzzer.c"
#include "../firmware/stm32f407/bsp/moto/moto.c"
#include "../firmware/stm32f407/bsp/key/key.c"
#include "../firmware/stm32f407/bsp/timer/timer.c"
#define main firmware_main
#include "../firmware/stm32f407/app/main.c"
#undef main

static void receive(unsigned port, const uint8_t *bytes, unsigned count)
{
    void (*const irq[])(void) = {NULL, USART1_IRQHandler, USART2_IRQHandler,
                                 USART3_IRQHandler, UART4_IRQHandler, NULL, USART6_IRQHandler};
    for (unsigned i = 0; i < count; ++i) {
        ports[port].SR = USART_SR_RXNE;
        ports[port].DR = bytes[i];
        irq[port]();
    }
    ports[port].SR = 0;
}

static void heading(int degrees)
{
    int16_t raw = (int16_t)(degrees * 32768 / 180);
    uint8_t frame[11] = {0x55, 0x53, 0, 0, 0, 0, (uint8_t)raw, (uint16_t)raw >> 8};
    for (int i = 0; i < 10; ++i) frame[10] += frame[i];
    receive(4, frame, 11);
    const uint8_t rate[11] = {0x55, 0x52, 0, 0, 0, 0, 0, 0, 0, 0, 0xA7};
    receive(4, rate, 11);
}

static void test_inputs(void)
{
    OLED_DrawPoint(127, 63, 1);
    assert(OLED_GRAM[127][7] == 0x80);
    OLED_ClearPoint(127, 63);
    assert(OLED_GRAM[127][7] == 0);
    OLED_ShowChar6x8(0, 0, 'A', 1);
    assert(memcmp(asc2_0806['A' - ' '], (uint8_t[]){
        OLED_GRAM[0][0], OLED_GRAM[1][0], OLED_GRAM[2][0],
        OLED_GRAM[3][0], OLED_GRAM[4][0], OLED_GRAM[5][0]}, 6) == 0);
    OLED_ShowFloat(0, 16, NAN, 3, 2, 8, 1);
    OLED_ShowString(127, 63, NULL, 12, 1);
    assert(!OLED_GRAM[0][2]);
    adc_Init();
    adc_poll(); /* No EOC, so the next sample must still be channel 10. */
    for (int i = 0; i < 2 * SAMPLES; ++i) {
        assert(selected_channel == ((i & 1) ? 12 : 10));
        conversion_ready = 1;
        adc_value = ((i & 1) ? 2000 : 1000) + i / 2;
        adc_poll();
    }
    assert(average[0] == 1014 && average[1] == 2014);
    assert(Get_V_value2() > Get_V_value0());
    TIM4->count = 65535;
    TIM5->count = 1;
    assert(Read_Speed(4) == -1 && Read_Speed(5) == 1);
    TIM4->count = TIM5->count = 0;
    assert(Read_Speed(4) == 1 && Read_Speed(5) == -1);
    odometry_dt = ENCODER_SAMPLE_S;
    Get_Velocity(-560, -560);
    assert(fabsf(Total_Distance_LU - (85.0f * PI / 100.0f)) < 0.001f);
    reset_odometry();
    odometry_dt = 0;
    Load(INT_MIN, 701, 7, INT_MAX);
    assert(TIM1->CCR1 == 700 && TIM1->CCR2 == 700 && TIM1->CCR3 == 7 && TIM1->CCR4 == 700);
    keys &= ~GPIO_Pin_4;
    key_add();
    robot_ms += 20;
    key_add();
    keys |= GPIO_Pin_4;
    key_add();
    robot_ms += 20;
    key_add();
    assert(key_count == 1);
    keys &= ~GPIO_Pin_2;
    key_subtract();
    robot_ms += 20;
    key_subtract();
    keys |= GPIO_Pin_2;
    key_subtract();
    robot_ms += 20;
    key_subtract();
    assert(key_count == 0);
    laser_pulse();
    for (unsigned i = 0; i < 799; ++i) TIM3_IRQHandler();
    assert(!(outputs & GPIO_Pin_0));
    TIM3_IRQHandler();
    assert(outputs & GPIO_Pin_0);
}

static void test_serial(void)
{
    const uint8_t noise[] = {0x55, 0x53, 0, 0};
    assert(!heading_fresh(robot_ms));
    receive(4, noise, sizeof(noise));
    heading(90);
    assert(heading_fresh(robot_ms) && global_angle == 90);
    robot_ms += HEADING_MAX_AGE_MS;
    const uint8_t bad[11] = {0x55, 0x53};
    receive(4, bad, sizeof(bad));
    assert(!heading_fresh(robot_ms));
    UART4->tx_busy = true;
    assert(!Uart4_SendByte(0x55));
    UART4->tx_busy = false;
    assert(Uart4_SendArray(reset_z_axis, sizeof(reset_z_axis)) && UART4->count == 7);
    assert(!usart3_SendCmd(NULL, 1));
    assert(!usart3_SendCmd(reset_z_axis, 0));
    assert(!usart3_SendCmd(reset_z_axis, 17));
    assert(Emm_V5_Pos_Control(1, 1, 20, 20, 610, 0, 0));
    assert(!Emm_V5_Pos_Control(1, 1, 20, 20, 610, 0, 0));
    for (int i = 0; i < 13; ++i) USART3_IRQHandler();
    assert(!USART3->tx_enabled && USART3->count == 13);
    assert(USART3->sent[8] == 2 && USART3->sent[9] == 98 && USART3->sent[12] == 0x6B);
    const uint8_t qr[] = {0xA3, 0xB3, 1, 1, 2, 0xC3};
    receive(2, qr, 3);
    USART2->SR = USART_SR_ORE;
    USART2_IRQHandler();
    receive(2, qr + 3, 3);
    assert(!camera[FRONT].ready);
    receive(2, qr, 3);
    clear_camera(FRONT);
    receive(2, qr + 3, 3);
    assert(!camera[FRONT].ready);
    heading_configured = true;
}

/* One foreground iteration, draining the stepper's actual interrupt-driven TX. */
static void step(void)
{
    robot_step();
    assert(!mask_value);
    for (unsigned i = 0; i < 13 && USART3->tx_enabled; ++i) USART3_IRQHandler();
    assert(!USART3->tx_enabled);
    USART3->count = 0;
    if (USART2->tx_enabled) USART2_IRQHandler();
    if (USART1->tx_enabled) USART1_IRQHandler();
}

static void distance(int left, int right)
{
    Total_Distance_LU = (float)left;
    Total_Distance_RU = (float)right;
    step();
}

static void advance(int stage)
{
    assert(stage_tick == stage - 1);
    assert(TIM2->enabled && interval_ticks > 0 && interval_ticks <= 24);
    const int count = interval_ticks;
    for (int i = 0; i < count; ++i) {
        assert(stage_tick == stage - 1);
        TIM2_IRQHandler();
    }
    assert(stage_tick == stage && !TIM2->enabled);
    step();
}

static void bump(void)
{
    assert(stage_tick == 4);
    distance(107, 99);
    assert(MOTOLU == 210);
    distance(131, 127);
    assert(MOTOLU == 150);
    encoder_LU_speed = 1;
    distance(180, 174);
    assert(MOTOLU == 100);
    encoder_LU_speed = 0;
    distance(750, 757);
    advance(5);
    distance(-21, -19);
    assert(MOTOLU == -210);
    distance(-62, -61);
    advance(6);
    distance(136, 135);
    advance(7);
}

static void test_recovery(void)
{
    key_count = 2;
    sure = 1;
    step();
    assert(!route.running); /* No fresh heading after the invalid frame. */
    heading(0);
    sure = 1;
    step();
    assert(route.running);
    TIM6_DAC_IRQHandler();
    assert(TIM1->CCR1 == 210);
    robot_ms += HEADING_MAX_AGE_MS;
    TIM6_DAC_IRQHandler();
    assert(!TIM1->CCR1 && !TIM1->CCR4);
    heading(0);
    TIM6_DAC_IRQHandler();
    assert(!TIM1->CCR1 && !TIM1->CCR4);
    step();
    TIM6_DAC_IRQHandler();
    assert(TIM1->CCR1 == 210);
    robot_ms += 500;
    heading(0);
    TIM6_DAC_IRQHandler();
    assert(!TIM1->CCR1);
    step();
    bump();
    assert(!route.running && !drive.permitted && !MOTOLU);
}

static void detected(unsigned id, int index, int x)
{
    uint8_t packet[] = {0xA3, 0xB3, 0, 0, 0, 0, 0, 0, 0xC3};
    if (id == RESCUE) {
        packet[2 + index * 2] = x & 255;
        packet[3 + index * 2] = (unsigned)x >> 8;
        receive(6, packet, 9);
    } else if (id == FRONT) {
        packet[2 + index] = x;
        packet[5] = 0xC3;
        receive(2, packet, 6);
    } else {
        packet[2 + index] = x;
        packet[5 + index] = x ? 73 : 0;
        receive(1, packet, 9);
    }
}

static void test_route(int ball, int marker, int shape)
{
    uint8_t task[] = {0xA3, 0xB3, 0, 0, 0, 0xC3};
    heading(0);
    USART2->count = 0;
    key_count = 0;
    sure = 1;
    step();
    assert(route.running && !mission_ready && stage_tick == 0);
    assert(USART2->count == 1 && USART2->sent[0] == 0);
    distance(515, 470); /* split between bands */
    assert(MOTOLU == 240);
    distance(545, 501);
    assert(MOTOLU == 210);
    distance(565, 570);
    advance(1);
    receive(2, task, 6);
    step();
    assert(scanning_qr && !mission_ready && !TIM2->enabled);
    task[2] = ball;
    task[3] = marker;
    task[4] = shape;
    receive(2, task, 6);
    step();
    assert(mission_ready && ball_color == ball && marker_color == marker && rescue_shape == shape);
    heading(90);
    step();
    advance(2);
    distance(501, 500);
    advance(3);
    heading(0);
    step();
    advance(4);
    bump();
    assert(route.running);
    heading(90);
    step();
    advance(8);
    distance(680, 680);
    advance(9);
    heading(0);
    step();
    advance(10);
    distance(830, 831);
    advance(11);
    heading(-90);
    step();
    advance(12);
    distance(200, 202);
    distance(407, 403);
    distance(423, 425);
    assert(!drive.permitted);
    detected(ARM_CAMERA, ball - 1, 0);
    step();
    TIM6_DAC_IRQHandler();
    assert(TIM1->CCR1 == 120);
    robot_ms += VISION_MAX_AGE_MS;
    heading(-90);
    detected(ARM_CAMERA, ball - 1, 90); /* New camera data, old drive command. */
    TIM6_DAC_IRQHandler();
    assert(TIM1->CCR1 == 0);
    step();
    TIM6_DAC_IRQHandler();
    assert(TIM1->CCR1 == 60);
    for (int i = 0; i < ball - 1; ++i) {
        detected(ARM_CAMERA, i, 171);
        step();
    }
    detected(ARM_CAMERA, ball - 1, 171);
    step();
    assert(qiu_y == 73 && ball_slot == ball && qiu_sl == 423 + 2370 - 150 * (ball - 1));
    for (int i = 13; i <= 23; ++i) advance(i);
    distance(qiu_sl - 901, qiu_sr - 901);
    distance(qiu_sl - 870, qiu_sr - 870);
    assert(USART2->count == 2 && USART2->sent[1] == 1 && !drive.permitted);
    detected(FRONT, marker - 1, 159);
    step();
    assert(TIM2->enabled);
    detected(FRONT, marker - 1, 0);
    step();
    assert(MOTOLU == 0 && MOTORU == 0);
    advance(24);
    assert(!(outputs & GPIO_Pin_0));
    advance(25);
    assert(outputs & GPIO_Pin_0);
    distance(qiu_sl, qiu_sr);
    advance(26);
    heading(-180);
    step();
    advance(27);
    distance(590, 587);
    distance(715, 716);
    distance(750, 749);
    assert(!drive.permitted);
    for (int i = 0; i < shape - 1; ++i) {
        detected(RESCUE, i, 1140);
        step();
    }
    /* A target can jump over the 1100..1200 observation band in one frame. */
    detected(RESCUE, shape - 1, 1050);
    step();
    assert(renzhi_sl == 750 + 1725 - 150 * (shape - 1));
    for (int i = 28; i <= 34; ++i) advance(i);
    distance(renzhi_sl, renzhi_sr);
    advance(35);
    assert(!route.running && !drive.permitted && !timing_enabled && !odometry_dt);
    TIM6_DAC_IRQHandler();
    assert(!TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3 && !TIM1->CCR4);
}

int main(void)
{
    TIM3_Init(999, 83);
    TIM6_Init(999, 83);
    test_inputs();
    test_serial();
    test_recovery();
    show_status();
    for (int i = 1; i <= 3; ++i)
        for (int j = 1; j <= 3; ++j)
            for (int k = 1; k <= 3; ++k) test_route(i, j, k);
    return 0;
}
