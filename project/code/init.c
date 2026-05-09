#include "zf_common_headfile.h"

void Init(void)
{
    pwm_init(MOTOR1_PWM,40000,0);
    pwm_init(MOTOR2_PWM,40000,0);
    pwm_init(MOTOR3_PWM,40000,0);
    pwm_init(MOTOR4_PWM,40000,0);

    gpio_init(MOTOR1_DIR, GPO, 0, GPO_PUSH_PULL);//1反
    gpio_init(MOTOR2_DIR, GPO, 1, GPO_PUSH_PULL);//1正
    gpio_init(MOTOR3_DIR, GPO, 1, GPO_PUSH_PULL);//1正
    gpio_init(MOTOR4_DIR, GPO, 0, GPO_PUSH_PULL);//1反

    gpio_init(B9, GPO, 0, GPO_PUSH_PULL);
    // gpio_init(C5, GPI, 0, GPI_FLOATING_IN);
    // gpio_init(C6, GPO, 0, GPI_FLOATING_IN);
    // gpio_init(C2, GPO, 0, GPI_FLOATING_IN);
    // gpio_init(D27, GPO, 0, GPI_FLOATING_IN);

    imu660ra_init();// 初始化 IMU 660RA
    gyroOffsetInit();//陀螺仪零偏校准

    ips200_init(IPS200_TYPE_SPI); // 初始化两寸屏 这里选择 SPI 驱动方式

    encoder_dir_init(encode_1, QTIMER2_ENCODER1_CH1_C3, QTIMER2_ENCODER1_CH2_C4);    
    encoder_dir_init(encode_2, QTIMER1_ENCODER1_CH1_C0, QTIMER1_ENCODER1_CH2_C1);
    encoder_dir_init(encode_3, QTIMER3_ENCODER1_CH1_B16, QTIMER3_ENCODER1_CH2_B17);
    encoder_dir_init(encode_4, QTIMER3_ENCODER2_CH1_B18, QTIMER3_ENCODER2_CH2_B19);


    uart_init(UART_3, 115200, UART3_TX_C8, UART3_RX_C9);
    uart_rx_interrupt(UART_3, 1);
    interrupt_set_priority(LPUART3_IRQn, 1);

    menu_init();
    display_menu();
    timer_init(GPT_TIM_1, TIMER_US);

    pit_ms_init(PIT_CH0, 5);   // CH0: IMU + 四元数解算（5ms）
    pit_ms_init(PIT_CH1, 4);   // CH1: 编码器采值与控制（4ms）
    pit_ms_init(PIT_CH2, 10);  // CH2: 10ms 软件定时基准
    // pit_ms_init(PIT_CH3, 1); // 1ms中断周期 

}