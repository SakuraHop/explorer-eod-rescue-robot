#include "board.h"
#include "key.h"//PE2/PE3/PE4
#include "buzzer.h"//PE15
#include "adc.h"//PC0/PC2
#include "hwt101.h"//PC10/PC11 (UART4)
#include "encoder.h"//PD12/PD13 (TIM4), PA0/PA1 (TIM5)
#include "bsp_uart.h"//PB6/PB7(串口1),PD5/PD6(串口2),PD8/PD9(串口3),PD2/PC12(串口5),PC6/PC7(串口6)
#include "oled.h"//PB11/PB12
#include "timer.h"//TIM7、TIM6、TIM2、TIM3
#include "moto.h"//PE9/PE11/PE13/PE14(PWM),PD10/PD11/PD14/PD15/PE7/PE8/PE10/PE12(方向)
#include "laser.h"//PE0, PA6 (TIM13)
#include "Robotarm.h"//PE5/PE6 (TIM9), PB9 (TIM11), PB8 (TIM10)

#include <stdio.h>
#include <math.h>

static int indicator_pending;
static volatile int scan_phase;
static bool reset_arm_camera, reset_front_camera, reset_rescue_camera;
static int qiu_sl, qiu_sr, renzhi_sl, renzhi_sr;
static int rescue_shape, ball_color, ball_slot;
static bool seen_ball[3], seen_shape[3];
static float left_mm, right_mm, heading_deg;
static bool heading_ready;
static volatile bool heading_configured;
volatile int qiu_y;
float Servo_y1_PWM=0,Servo_y2_PWM=0,Servo_y3_PWM=0,Servo_j1_PWM=0,Servo_m1_PWM=0;
volatile float target_yaw_deg=0;
int timer_pending=0;
volatile int stage_tick=0, interval_ticks=0; // TIM2 one-shot intervals, 100 ms per tick
static volatile int interval_count;
int reset_distance=0;
/* Adjacent stages overlap while waiting for the one-shot timer. */
static struct {
    bool running, firstStraight, firstStop, turnLeft1;
    bool secondStraight, secondStop, turnRight1;
    bool approachBump, preBumpStop, crossBump, postBumpStop, leaveBump;
    bool thirdStop, turnLeft2, fourthStraight, fourthStop, turnRight2;
    bool fifthStraight, fifthStop, turnRight3;
    bool findBall, ballStop, handleBall, findMarker, sixthStop, turnRight4;
    bool findRescue, rescueStop, handleRescue, finishStraight, finishStop, done;
} route;
static VisionSample latest[CAMERA_COUNT];
volatile float V0=0,V2=0;
volatile int encoder_LU_speed=0,encoder_RU_speed=0;
int MOTOLU=0,MOTOLD=0,MOTORU=0,MOTORD=0;
static int Moto_zitai;
static volatile int yaw_correction;

typedef struct {
    int lu, ld, ru, rd;
    uint32_t published_ms;
    uint32_t measurement_ms;
    bool permitted;
    bool uses_camera;
} WheelCommand;
static volatile WheelCommand drive;
static CameraId required_camera;

static void sample_inputs(void)
{
    uint32_t mask = __get_PRIMASK();
    unsigned i;
    __disable_irq();
    for (i = 0; i < CAMERA_COUNT; ++i) latest[i] = camera[i];
    Moto_zitai = yaw_correction;
    left_mm = Total_Distance_LU;
    right_mm = Total_Distance_RU;
    heading_deg = global_angle;
    heading_ready = heading_configured && heading_fresh(robot_ms);
    __set_PRIMASK(mask);
    for (i = 0; i < CAMERA_COUNT; ++i) {
        if (!vision_fresh(&latest[i], robot_ms)) {
            memset(latest[i].value, 0, sizeof(latest[i].value));
            latest[i].ready = false;
        }
    }
    required_camera = CAMERA_COUNT;
}

static void clear_camera(CameraId id)
{
    camera_reset(id);
    memset(&latest[id], 0, sizeof(latest[id]));
}

static void publish_drive(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    drive.lu = MOTOLU;
    drive.ld = MOTOLD;
    drive.ru = MOTORU;
    drive.rd = MOTORD;
    drive.permitted = route.running && heading_ready;
    drive.uses_camera = required_camera < CAMERA_COUNT;
    if (drive.uses_camera) {
        const VisionSample *used = &latest[required_camera];
        drive.measurement_ms = used->received_ms;
        if (!used->ready) drive.permitted = false;
    }
    drive.published_ms = robot_ms;
    __set_PRIMASK(mask);
}
int stepper_move=0,arm_flag=0;
volatile int arm_pose=0;
int scanning_qr=0,mv_flag=0,marker_color=0;
int clear=0,stage_action=0,bump_test_only=0;
volatile int timing_enabled=0;
static volatile uint32_t elapsed_ms;
static bool mission_ready;
static const uint8_t reset_z_axis[] = {0xFF, 0xAA, 0x76, 0x00, 0x00};
static const uint8_t save_settings[] = {0xFF, 0xAA, 0x00, 0x00, 0x00};
static const uint8_t unlock_register[] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};

static void drive_straight(int pwm)
{
    MOTOLU = MOTOLD = -Moto_zitai + pwm;
    MOTORU = MOTORD = -Moto_zitai - pwm;
}

/* Both encoders must cross a boundary. A wheel in the next band must not
   prevent the other wheel from updating the current steering command. */
static bool reached(float left, float right)
{
    return left_mm >= left && right_mm >= right;
}

static void reset_odometry(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Total_Distance_LU = Total_Distance_RU = 0;
    left_mm = right_mm = 0;
    __set_PRIMASK(mask);
}

static void clear_heading(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    reset_heading_pid();
    yaw_correction = Moto_zitai = 0;
    __set_PRIMASK(mask);
}

static void begin_scan(void)
{
    mission_ready = false;
    clear_camera(FRONT);
    USART2_SendByte(0x00);
    scan_phase = 0;
    scanning_qr = 1;
    arm_pose = 13;
}

static void begin_route(bool bump_only)
{
    if (!heading_ready) return;
    TIM_Cmd(TIM2, DISABLE);
    TIM_SetCounter(TIM2, 0);
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    interval_count = interval_ticks = 0;
    stage_tick = bump_only ? 4 : 0;
    memset(&route, 0, sizeof(route));
    memset(seen_ball, 0, sizeof(seen_ball));
    memset(seen_shape, 0, sizeof(seen_shape));
    route.running = true;
    route.firstStraight = !bump_only;
    route.approachBump = bump_only;
    bump_test_only = bump_only;
    scanning_qr = mission_ready = false;
    arm_flag = stepper_move = indicator_pending = mv_flag = 0;
    stage_action = timer_pending = reset_distance = 0;
    ball_color = marker_color = rescue_shape = ball_slot = 0;
    qiu_sl = qiu_sr = renzhi_sl = renzhi_sr = 0;
    reset_arm_camera = reset_front_camera = reset_rescue_camera = true;
    odometry_dt = 0;
    reset_odometry();
    clear_heading();
    clear = 0;
    elapsed_ms = 0;
    timing_enabled = !bump_only;
    if (!bump_only) begin_scan();
}

static void finish_route(void)
{
    TIM_Cmd(TIM2, DISABLE);
    timing_enabled = 0;
    odometry_dt = 0;
    MOTOLU = MOTOLD = MOTORU = MOTORD = 0;
    memset(&route, 0, sizeof(route));
    laser_off();
    GPIO_SetBits(GPIOE, GPIO_Pin_15);
}

/* Count distinct earlier objects. A skipped detection window must never
   leave the slot at zero or reuse the previous run's travel distance. */
static int object_slot(const uint16_t *x, bool seen[3], unsigned selected,
                       uint16_t low, uint16_t high)
{
    int slot = 1;
    for (unsigned i = 0; i < 3; ++i) {
        if (i != selected && seen[i]) ++slot;
        if (x[i] >= low && x[i] <= high) seen[i] = true;
    }
    return slot;
}

static void search_ball(void)
{
    const uint16_t *values = latest[ARM_CAMERA].value;
    unsigned index = (unsigned)(ball_color - 1);
    int slot;
    required_camera = ARM_CAMERA;
    if (!latest[ARM_CAMERA].ready || index >= 3) {
        drive_straight(0);
        return;
    }
    slot = object_slot(values, seen_ball, index, 162, 193);
    if (values[index] < 162 || values[index] > 193) {
        drive_straight(values[index] ? 60 : 120);
        return;
    }
    drive_straight(0);
    qiu_y = values[3 + index];
    ball_slot = slot;
    qiu_sl = (int)left_mm + 2370 - (slot - 1) * 150;
    qiu_sr = (int)right_mm + 2370 - (slot - 1) * 150;
    timer_pending = reset_distance = stage_action = 1;
    interval_ticks = 1;
    odometry_dt = 0;
    arm_flag = 2;
    route.ballStop = true;
}

static void search_marker(void)
{
    unsigned index = (unsigned)(marker_color - 1);
    uint16_t x;
    required_camera = FRONT;
    /* Once aligned, keep the stop command throughout the dwell interval. */
    if (!timer_pending || !latest[FRONT].ready || index >= 3) {
        drive_straight(0);
        return;
    }
    x = latest[FRONT].value[index];
    if (x >= 154 && x <= 168) {
        drive_straight(0);
        clear = 1;
        TIM_Cmd(TIM2, ENABLE);
        timer_pending = 0;
    } else {
        drive_straight(x ? 60 : 120);
    }
}

static void search_rescue(void)
{
    const uint16_t *values = latest[RESCUE].value;
    unsigned index = (unsigned)(rescue_shape - 1);
    int slot;
    required_camera = RESCUE;
    if (!latest[RESCUE].ready || index >= 3) {
        drive_straight(0);
        return;
    }
    slot = object_slot(values, seen_shape, index, 1100, 1200);
    if (values[index] < 1000 || values[index] > 1100) {
        drive_straight(values[index] ? 60 : 120);
        return;
    }
    drive_straight(0);
    renzhi_sl = (int)left_mm + 1725 - (slot - 1) * 150;
    renzhi_sr = (int)right_mm + 1725 - (slot - 1) * 150;
    timer_pending = reset_distance = 1;
    odometry_dt = 0;
    arm_flag = 9;
    route.rescueStop = true;
}

static void robot_step(void);
static void show_status(void);

int main(void)
{
	NVIC_Configuration();			//优先级设置
	board_Init();					//延时初始化
	adc_Init();						//电量
	moto_Init(1000-1,168-1);		//小车直流电机
	Robotarm1_Init(10000-1,168-1);	//机械臂舵机(大臂中臂)
	Robotarm2_Init(10000-1,168-1);	//机械臂舵机(小臂)
	Robotarm3_Init(10000-1,168-1);	//机械臂舵机(夹爪)
	laser_servo_Init(10000-1,84-1); //瞄准器舵机
	OLED_Init();					//OLED
	OLED_Clear();					//清屏
	encoder_TIM4_Init();			//左上编码器
	encoder_TIM5_Init();			//右上编码器
	laser_Init();					//红激光
	buzzer_Init();					//蜂鸣器
	key_Init();						//按键
	usart3_Init(115200U);			//串口步进电机
	usart2_Init(115200U);			//前端 OpenMV
	usart1_Init(115200U);			//机械臂 OpenMV
	usart6_Init(115200U);			//K230
	delay_ms(1000);
	uart4_Init(115200U);			//HWT101
	TIM7_Init(1000-1,84-1);			//定时器7(数据读取)
	TIM6_Init(1000-1,84-1);			//定时器6(小车控制)
	TIM2_Init(1000-1,8400-1);
	TIM3_Init(1000-1,84-1);
	delay_ms(1000);
    Emm_V5_Pos_Control(1, 0, 20, 20, 90, 0, 0);
    delay_ms(2000);
    heading_configured = Uart4_SendArray(unlock_register, sizeof(unlock_register)) &&
                         Uart4_SendArray(reset_z_axis, sizeof(reset_z_axis)) &&
                         Uart4_SendArray(save_settings, sizeof(save_settings));
    while (1) {
        robot_step();
        show_status();
    }
}

static void robot_step(void)
{
		sample_inputs();
		key_add();
		key_subtract();				//按键减
		key_sure();					//按键确定
        if (route.running) sure = 0;
        else erro_check();
		if(key_count==0)//启动机器人
		{
			if(sure==1)
			{
                begin_route(false);
                sure = 0;
			}
		}
		else if(key_count==1)//二维码识别测试
		{
			if(sure==1)
			{
                begin_scan();
				sure=0;
			}
		}
		else if(key_count==2)//减速带
		{
			if(sure==1)
			{
                begin_route(true);
                sure = 0;
			}
		}
		else if(key_count==3)//排爆物识别测试
		{
			if(sure==1)
			{
				stepper_move=2;
				arm_pose=1;
				sure=0;
			}
		}
		else if(key_count==4)//反恐靶识别测试
		{
			if(sure==1)
			{
				laser_pulse();
				sure=0;
			}
		}
		else if(key_count==5)//人质识别测试
		{
			if(sure==1)
			{
				USART1_SendByte(0x01);
				stepper_move=2;
				arm_pose=11;
				sure=0;
			}
		}
        if (scanning_qr) {
            const uint16_t *digits = latest[FRONT].value;
            arm_pose = 13;
            if (latest[FRONT].ready &&
                decode_mission(digits, &ball_color, &marker_color, &rescue_shape)) {
                scanning_qr = 0;
                clear = 1;
                arm_pose = 14;
                mission_ready = true;
            }
        }
        if (stepper_move) {
            static const uint16_t pulses[] = {0, 0, 610, 1294, 1904, 1616, 1928, 2226, 2538};
            uint16_t count = 0;
            uint8_t direction = (stepper_move == 2 || stepper_move == 3 || stepper_move == 5 || stepper_move == 6);
            if (stepper_move == 100) count = 610;
            else if ((unsigned)stepper_move < sizeof(pulses) / sizeof(pulses[0])) count = pulses[stepper_move];
            if (count && Emm_V5_Pos_Control(1, direction, 20, 20, count, 0, 0)) stepper_move = 0;
        }
        if (route.running && heading_ready)
		{
			if(route.firstStraight)//第一段直线580mm
			{
				odometry_dt=ENCODER_SAMPLE_S;
				target_yaw_deg=0;//目标角度0°
				if(clear==1)
				{
					clear_heading();
					clear=0;
				}
				if (!reached(475, 475))
				{
					drive_straight(240);
				}
				else if (!reached(505, 505))
				{
					drive_straight(210);
				}
				else if (!reached(535, 535))
				{
					drive_straight(150);
				}
				else if (!reached(565, 565))
				{
					drive_straight(60);
				}
				else if (reached(565, 565))
				{
					drive_straight(0);
					timer_pending=1;
					odometry_dt=0;
					reset_distance=1;
					stage_action=1;
					interval_ticks=1;
					route.firstStop=true;
				}
			}
			if(route.firstStop)//第一段停止
			{
				route.firstStraight=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.turnLeft1=true;
			}
			if(route.turnLeft1)//第一段左转90°
			{
				if(mission_ready)
				{
					if(stage_tick==1)
					{
						route.firstStop=false;
						interval_ticks=6;
						target_yaw_deg=90;//目标角度90°
						MOTOLU = MOTOLD = -Moto_zitai*0.2;
						MOTORU = MOTORD = -Moto_zitai*1.1;
						if (heading_deg>=89 && heading_deg<=91)
						{
							if(stage_action==1)
							{
								timer_pending=1;
								clear=1;
								stage_action=0;
							}
						}
						if(reset_distance==1)
						{
							reset_odometry();
							reset_distance=0;
						}
						if(timer_pending==1)
						{
							TIM_Cmd(TIM2,ENABLE);
							timer_pending=0;
						}
						route.secondStraight=true;
					}
				}
			}
			if(route.secondStraight)//第二段直线515mm
			{
				if(stage_tick==2)
				{
					route.turnLeft1=false;
					odometry_dt=ENCODER_SAMPLE_S;
					target_yaw_deg=90;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(410, 410))
					{
						drive_straight(240);
					}
					else if (!reached(440, 440))
					{
						drive_straight(210);
					}
					else if (!reached(470, 470))
					{
						drive_straight(150);
					}
					else if (!reached(500, 500))
					{
						drive_straight(60);
					}
					else if (reached(500, 500))
					{
						drive_straight(0);
						timer_pending=1;
						interval_ticks=1;
						odometry_dt=0;
						reset_distance=1;
						stage_action=1;
						route.secondStop=true;
					}
				}
			}
			if(route.secondStop)
			{
				route.secondStraight=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.turnRight1=true;
			}
			if(route.turnRight1)
			{
				if(stage_tick==3)
				{
					route.secondStop=false;
					interval_ticks=6;
					target_yaw_deg=0;
					MOTOLU = MOTOLD = -Moto_zitai*1.12;
					MOTORU = MOTORD = -Moto_zitai*0.18;
					if (heading_deg>=-1 && heading_deg<=1)
					{
						if(stage_action==1)
						{
							timer_pending=1;
							clear=1;

							stage_action=0;
						}
					}
					if(reset_distance==1)
					{
						reset_odometry();
						reset_distance=0;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
				    route.approachBump=true;
				}
			}
			if(route.approachBump)
			{
				if(stage_tick==4)
				{
					route.turnRight1=false;
					odometry_dt=ENCODER_SAMPLE_S;
					target_yaw_deg=0;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(100, 100))
					{
						drive_straight(210);
					}
					else if (!reached(130, 130))
					{
						drive_straight(150);
					}
					else if (!reached(750, 750))
					{
						if(encoder_LU_speed==0&&encoder_RU_speed==0)
						{
							drive_straight(290);
						}
						else
						{
							drive_straight(100);
						}
					}
					else if (reached(750, 750))
					{
						drive_straight(0);
						timer_pending=1;
						clear=1;
						interval_ticks=1;
						reset_distance=1;
						odometry_dt=0;
						route.preBumpStop=true;
					}
				}
			}
			if(route.preBumpStop)
			{
				route.approachBump=false;
				drive_straight(0);
				if(reset_distance==1)
				{
					reset_odometry();
					reset_distance=0;
				}
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.crossBump=true;
			}
			if(route.crossBump)
			{
				if(stage_tick==5)
				{
					route.preBumpStop=false;
					odometry_dt=ENCODER_SAMPLE_S;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (left_mm > -20 || right_mm > -20)
					{
						drive_straight(-210);
					}
					else if (left_mm > -60 || right_mm > -60)
					{
						drive_straight(-150);
					}
					else if (left_mm <= -60 && right_mm <= -60)
					{
						if(encoder_LU_speed==0&&encoder_RU_speed==0)
						{
							drive_straight(0);
							clear=1;
							timer_pending=1;
							interval_ticks=1;//开启计时
							reset_distance=1;
							odometry_dt=0;//禁用计步
							route.postBumpStop=true;//开启下一步
						}
						else
						{
							drive_straight(-60);
						}
					}
				}
			}
			if(route.postBumpStop)
			{
				route.crossBump=false;
				drive_straight(0);
				if(reset_distance==1)
				{
					reset_odometry();
					reset_distance=0;
				}
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.leaveBump=true;
			}
			if(route.leaveBump)
			{
				if(stage_tick==6)
				{
					route.postBumpStop=false;
					odometry_dt=ENCODER_SAMPLE_S;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(75, 75))
					{
						drive_straight(210);
					}
					else if (!reached(105, 105))
					{
						drive_straight(150);
					}
					else if (!reached(135, 135))
					{
						drive_straight(60);
					}
					else if (reached(135, 135))
					{
						drive_straight(0);
						timer_pending=1;
						odometry_dt=0;
						reset_distance=1;
						interval_ticks=1;//开启计时
						stage_action=1;
						route.thirdStop=true;
					}
				}
			}
			if(route.thirdStop)//第三段直线终点停止
			{
				route.leaveBump=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
                if (!bump_test_only) route.turnLeft2 = true;
                else if (stage_tick == 7) finish_route();
			}
			if(route.turnLeft2)//第三段左转90°
			{
				if(stage_tick==7)
				{
					route.thirdStop=false;
					interval_ticks=6;
					target_yaw_deg=90;
					MOTOLU = MOTOLD = -Moto_zitai*0.2;
					MOTORU = MOTORD = -Moto_zitai*1.1;
					if (heading_deg>=89 && heading_deg<=91)
					{
						if(stage_action==1)
						{
							timer_pending=1;
							clear=1;
							stage_action=0;
						}
					}
					if(reset_distance==1)
					{
						reset_odometry();
						reset_distance=0;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					route.fourthStraight=true;
				}
			}
			if(route.fourthStraight)
			{
				if(stage_tick==8)
				{
					route.turnLeft2=false;
					odometry_dt=ENCODER_SAMPLE_S;
					target_yaw_deg=90;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(550, 550))
					{
						drive_straight(240);
					}
					else if (!reached(580, 580))
					{
						drive_straight(210);
					}
					else if (!reached(610, 610))
					{
						drive_straight(150);
					}
					else if (!reached(680, 680))
					{
						drive_straight(60);
					}
					else if (reached(680, 680))
					{
						drive_straight(0);
						timer_pending=1;
						odometry_dt=0;
				        reset_distance=1;
						interval_ticks=1;
						stage_action=1;
						route.fourthStop=true;
					}
				}
			}
			if(route.fourthStop)//第四段直线终点停止
			{
				route.fourthStraight=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.turnRight2=true;
			}
			if(route.turnRight2)//第四段直线终点右转90°时间
			{
				if(stage_tick==9)
				{
					route.fourthStop=false;
					interval_ticks=6;
					target_yaw_deg=0;
					MOTOLU = MOTOLD = -Moto_zitai*1.12;
					MOTORU = MOTORD = -Moto_zitai*0.18;
					if (heading_deg>=-1 && heading_deg<=1)
					{
						if(stage_action==1)
						{
							timer_pending=1;
							clear=1;
							stage_action=0;
						}
					}
					if(reset_distance==1)
					{
						reset_odometry();
						reset_distance=0;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					route.fifthStraight=true;
				}
			}
			if(route.fifthStraight)//第五段直线795mm
			{
				if(stage_tick==10)
				{
					route.turnRight2=false;
					odometry_dt=ENCODER_SAMPLE_S;
					target_yaw_deg=0;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(710, 710))
					{
						drive_straight(240);
					}
					else if (!reached(740, 740))
					{
						drive_straight(210);
					}
					else if (!reached(770, 770))
					{
						drive_straight(150);
					}
					else if (!reached(830, 830))
					{
						drive_straight(60);
					}
					else if (reached(830, 830))
					{
						drive_straight(0);
						timer_pending=1;
						odometry_dt=0;
						reset_distance=1;
						interval_ticks=1;
						stage_action=1;
						route.fifthStop=true;
					}
				}
			}
			if(route.fifthStop)//第五段直线终点停止
			{
				route.fifthStraight=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.turnRight3=true;
			}
			if(route.turnRight3)//第五段右转90°
			{
				if(stage_tick==11)
				{
					route.fifthStop=false;
					interval_ticks=6;
					target_yaw_deg=-90;
					MOTOLU = MOTOLD = -Moto_zitai*1.12;
					MOTORU = MOTORD = -Moto_zitai*0.18;
					if(reset_distance==1)
					{
						reset_odometry();
						reset_distance=0;
					}
					if (heading_deg>=-91 && heading_deg<=-89)
					{
						if(stage_action==1)
						{

							clear=1;
							mv_flag=1;
							arm_flag=1;

							timer_pending=1;
							stage_action=0;
						}
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					route.findBall=true;
				}
			}
			if(route.findBall)//第六段直线识别排爆物
			{
				if(stage_tick==12)
				{
					route.turnRight3=false;
					odometry_dt=ENCODER_SAMPLE_S;
					target_yaw_deg=-90;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(150, 150))
					{
						drive_straight(210);
					}
					else if (!reached(390, 390))
					{
						drive_straight(150);
						if(arm_flag==1)
						{
							arm_pose=1;
							stepper_move=2;
							arm_flag=0;
						}
					}
					else if (!reached(420, 420))
					{
						drive_straight(135);
						if(reset_arm_camera==1)
						{
							clear_camera(ARM_CAMERA);
							reset_arm_camera=0;
						}
					}
					else if (reached(420, 420))
					{
						search_ball();
					}
				}
			}
			if(route.ballStop)//第六段直线排爆区停止
			{
				route.findBall=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.handleBall=true;
			}
			if(route.handleBall)//第六段直线完成排爆
			{

				if(stage_tick==13)
				{
					route.ballStop=false;
					interval_ticks=4;
					drive_straight(0);
					if(arm_flag==2)//夹取
					{
						arm_pose=2;
						arm_flag=0;
					}
					if(stage_action==1)
					{
						timer_pending=1;
						stage_action=2;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
				}
				else if(stage_tick==14)
				{
					arm_flag=3;
					if(stage_action==2)
					{
						timer_pending=1;
						stage_action=3;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==15)
				{
					if(ball_slot==1)
					{
						interval_ticks=8;
					}
					else if(ball_slot==2)
					{
						interval_ticks=10;
					}
					else if(ball_slot==3)
					{
						interval_ticks=12;
					}
					if(arm_flag==3)
					{
						arm_pose=3;
						if(ball_slot==1)
						{
							stepper_move=3;
						}
						else if(ball_slot==2)
						{
							stepper_move=5;
						}
						else if(ball_slot==3)
						{
							stepper_move=6;
						}
						arm_flag=0;
					}
					if(stage_action==3)
					{
						timer_pending=1;
						stage_action=4;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==16)
				{
					arm_flag=4;
					if(stage_action==4)
					{
						timer_pending=1;
						stage_action=5;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==17)
				{
					interval_ticks=4;
					if(arm_flag==4)//下降
					{
						if(ball_slot==1)
						{
							arm_pose=4;
						}
						else if(ball_slot==2)
						{
							arm_pose=7;
						}
						else if(ball_slot==3)
						{
							arm_pose=4;
						}
						arm_flag=0;
					}
					if(stage_action==5)
					{
						timer_pending=1;
						stage_action=6;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==18)
				{
					arm_flag=5;
					if(stage_action==6)
					{
						timer_pending=1;
						stage_action=7;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==19)
				{
					interval_ticks=4;
					if(arm_flag==5)//放置
					{
						arm_pose=5;
						arm_flag=6;
					}
					if(stage_action==7)
					{
						timer_pending=1;
						stage_action=8;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					odometry_dt=ENCODER_SAMPLE_S;
					drive_straight(0);
				}
				else if(stage_tick==20)
				{
					interval_ticks=8;
					if(arm_flag==6)
					{
						arm_pose=66;
						arm_flag=7;
					}
					if(stage_action==8)
					{
						timer_pending=1;
						stage_action=9;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(180);
				}
				else if(stage_tick==21)
				{
					if(ball_slot==1)
					{
						interval_ticks=16;
					}
					else if(ball_slot==2)
					{
						interval_ticks=20;
					}
					else if(ball_slot==3)
					{
						interval_ticks=24;
					}
					if(arm_flag==7)
					{
						if(ball_slot==1)
						{
							stepper_move=4;
						}
						else if(ball_slot==2)
						{
							stepper_move=7;
						}
						else if(ball_slot==3)
						{
							stepper_move=8;
						}
						arm_flag=8;
					}
					if(stage_action==9)
					{
						timer_pending=1;
						stage_action=10;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(180);
				}
				else if(stage_tick==22)
				{
					interval_ticks=6;
					if(arm_flag==8)//复原
					{
						arm_pose=6;
						arm_flag=0;
					}
					if(stage_action==10)
					{
						timer_pending=1;
						stage_action=11;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(180);
					clear=1;
					route.findMarker=true;
				}
			}
			if(route.findMarker)//第六段直线识别反恐靶完成反恐
			{
				if(stage_tick==23)
				{
					route.handleBall=false;
					indicator_pending=1;
					interval_ticks=2;
					if(stage_action==11)
					{
						timer_pending=1;
						stage_action=12;
					}
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(qiu_sl-970, qiu_sr-970))
					{
						drive_straight(240);
					}
					else if (!reached(qiu_sl-940, qiu_sr-940))
					{
						drive_straight(210);
					}
					else if (!reached(qiu_sl-910, qiu_sr-910))
					{
						drive_straight(150);
					}
					else if (!reached(qiu_sl-880, qiu_sr-880))
					{
						drive_straight(135);
						if(reset_front_camera==1)
						{
							clear_camera(FRONT);
							reset_front_camera=0;
						}
					}
					else if (reached((qiu_sl-880), (qiu_sr-880)))
					{

						if(mv_flag==1)
						{
							clear_camera(FRONT);
							USART2_SendByte(0x01);
							mv_flag=0;
						}
						search_marker();
					}
				}
				else if(stage_tick==24)
				{
					interval_ticks=8;
					if(stage_action==12)
					{
						timer_pending=1;
						laser_pulse();
						GPIO_ResetBits(GPIOE, GPIO_Pin_15);
						stage_action=0;
					}
					drive_straight(0);
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
				}
				else if(stage_tick==25)
				{
					interval_ticks=1;
					if(indicator_pending==1)
					{
						laser_off();
						GPIO_SetBits(GPIOE, GPIO_Pin_15);
						indicator_pending=0;
					}
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(qiu_sl-90, qiu_sr-90))
					{
						drive_straight(240);
					}
					else if (!reached(qiu_sl-60, qiu_sr-60))
					{
						drive_straight(210);
					}
					else if (!reached(qiu_sl-30, qiu_sr-30))
					{
						drive_straight(150);
					}
					else if (!reached(qiu_sl, qiu_sr))
					{
						drive_straight(60);
					}
					else if (reached(qiu_sl, qiu_sr))
					{
						drive_straight(0);
						timer_pending=1;
						stage_action=1;
						route.sixthStop=true;
					}
				}
			}
			if(route.sixthStop)//第六段直线终点停止
			{
				route.findMarker=false;
				odometry_dt=0;
				reset_distance=1;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.turnRight4=true;
			}
			if(route.turnRight4)//第六段直线终点右转90°时间
			{
				if(stage_tick==26)
				{
					route.sixthStop=false;
					interval_ticks=6;
					target_yaw_deg=-180;
					MOTOLU = MOTOLD = -Moto_zitai*1.12;
					MOTORU = MOTORD = -Moto_zitai*0.18;
					if(reset_distance==1)
					{
						reset_odometry();
						reset_distance=0;
					}
					if (heading_deg>=-181 && heading_deg<=-179)
					{
						if(stage_action==1)
						{
							clear=1;
							timer_pending=1;
							arm_flag=8;

							stage_action=2;
						}
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					route.findRescue=true;
				}
			}
			if(route.findRescue)//第七段直线识别人质
			{
				if(stage_tick==27)
				{
					route.turnRight4=false;
					odometry_dt=ENCODER_SAMPLE_S;
					interval_ticks=1;
					target_yaw_deg=-180;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if(indicator_pending==1)
					{
						USART1_SendByte(0x01);
						indicator_pending=0;
					}
					if (!reached(560, 560))
					{
						drive_straight(210);
					}
					else if (!reached(710, 710))
					{
						drive_straight(150);
						if(arm_flag==8)
						{
							arm_pose=11;
							stepper_move=2;
							arm_flag=0;
						}
					}
					else if (!reached(740, 740))
					{
						drive_straight(135);
						if(reset_rescue_camera==1)
						{
							clear_camera(RESCUE);
							reset_rescue_camera=0;
						}
					}
					else if (reached(740, 740))
					{
						search_rescue();
					}
				}
			}
			if(route.rescueStop)//第七段直线救援区停止
			{
				route.findRescue=false;
				drive_straight(0);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.handleRescue=true;
			}
			if(route.handleRescue)//第七段直线完成救援
			{

				if(stage_tick==28)
				{
					route.rescueStop=false;
					interval_ticks=12;
					if(arm_flag==9)//下降
					{
						arm_pose=22;
						arm_flag=10;
					}
					if(stage_action==2)
					{
						timer_pending=1;
						stage_action=3;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==29)
				{
					interval_ticks=3;
					if(arm_flag==10)//伸出
					{
						arm_pose=228;
						arm_flag=11;
					}
					if(stage_action==3)
					{
						timer_pending=1;
						stage_action=4;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==30)
				{
					if(stage_action==4)
					{
						timer_pending=1;
						stage_action=5;
					}
					interval_ticks=3;
					if(arm_flag==11)//夹取
					{
						arm_pose=33;
						arm_flag=0;
					}
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					drive_straight(0);
				}
				else if(stage_tick==31)
				{
					if(stage_action==5)
					{
						timer_pending=1;
						stage_action=6;
					}
					arm_flag=11;
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					odometry_dt=ENCODER_SAMPLE_S;
					drive_straight(0);
				}
				else if(stage_tick==32)
				{
					if(stage_action==6)
					{
						timer_pending=1;
						stage_action=7;
					}
					interval_ticks=8;
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					if(arm_flag==11)//上升
					{
						arm_pose=44;
						arm_flag=12;
					}
					drive_straight(180);
				}
				else if(stage_tick==33)
				{
					if(stage_action==7)
					{
						timer_pending=1;
						stage_action=8;
					}
					interval_ticks=10;
					if(timer_pending==1)
					{
						TIM_Cmd(TIM2,ENABLE);
						timer_pending=0;
					}
					if(arm_flag==12)
					{
						stepper_move=100;
						arm_flag=0;
					}
					drive_straight(180);
					clear=1;
					route.finishStraight=true;
				}
			}
			if(route.finishStraight)//第七段直线到达终点
			{
				if(stage_tick==34)
				{
					route.handleRescue=false;

					interval_ticks=1;
					if(clear==1)
					{
						clear_heading();
						clear=0;
					}
					if (!reached(renzhi_sl-90, renzhi_sr-90))
					{
						drive_straight(225);
					}
					else if (!reached(renzhi_sl-60, renzhi_sr-60))
					{
						drive_straight(210);
					}
					else if (!reached(renzhi_sl-30, renzhi_sr-30))
					{
						drive_straight(150);
					}
					else if (!reached(renzhi_sl, renzhi_sr))
					{
						drive_straight(60);
					}
					if (reached(renzhi_sl, renzhi_sr))
					{
						drive_straight(0);
						timer_pending=1;
						odometry_dt=0;
						interval_ticks=5;
						reset_distance=1;
						route.finishStop=true;
					}
				}
			}
			if(route.finishStop)//第七段直线终点停止
			{
				route.finishStraight=false;
				drive_straight(0);
				timing_enabled=0;
				GPIO_ResetBits(GPIOE, GPIO_Pin_15);
				if(timer_pending==1)
				{
					TIM_Cmd(TIM2,ENABLE);
					timer_pending=0;
				}
				route.done=true;
			}
            if (route.done && stage_tick == 35) finish_route();
		}
		publish_drive();
}

static void show_status(void)
{
        float elapsed_sec = elapsed_ms * 0.001f;
        OLED_ShowString(110, 0, (uint8_t *)(heading_ready ? "  " : "IM"), 12, 1);
		if(heading_deg>0)
		{
			OLED_ShowString(0,0,(uint8_t *)"+",12,1);
			OLED_ShowFloat(8,0,heading_deg,3,2,12,1);
		}
		else if(heading_deg<0)
		{
			OLED_ShowString(0,0,(uint8_t *)"-",12,1);
			OLED_ShowFloat(8,0,-heading_deg,3,2,12,1);
		}
		else if(heading_deg==0)
		{
			OLED_ShowString(0,0,(uint8_t *)" ",12,1);
			OLED_ShowFloat(8,0,0,3,2,12,1);
		}

		if(elapsed_sec>0)
		{
			OLED_ShowString(50,0,(uint8_t *)"+",12,1);
			OLED_ShowFloat(58,0,elapsed_sec,3,3,12,1);
		}
		else if(elapsed_sec<0)
		{
			OLED_ShowString(50,0,(uint8_t *)"-",12,1);
			OLED_ShowFloat(58,0,-elapsed_sec,3,3,12,1);
		}
		else if(elapsed_sec==0)
		{
			OLED_ShowString(50,0,(uint8_t *)" ",12,1);
			OLED_ShowFloat(58,0,0,3,3,12,1);
		}

		if(stage_tick>0)
		{
			OLED_ShowString(0,12,(uint8_t *)"+",12,1);
			OLED_ShowNum(8,12,stage_tick,2,12,1);
		}
		else if(stage_tick<0)
		{
			OLED_ShowString(0,12,(uint8_t *)"-",12,1);
			OLED_ShowNum(8,12,-stage_tick,2,12,1);
		}
		else if(stage_tick==0)
		{
			OLED_ShowString(0,12,(uint8_t *)" ",12,1);
			OLED_ShowNum(8,12,0,2,12,1);
		}

		if(key_count>0)
		{
			OLED_ShowString(30,12,(uint8_t *)"+",12,1);
			OLED_ShowNum(38,12,key_count,2,12,1);
		}
		else if(key_count<0)
		{
			OLED_ShowString(30,12,(uint8_t *)"-",12,1);
			OLED_ShowNum(38,12,-key_count,2,12,1);
		}
		else if(key_count==0)
		{
			OLED_ShowString(30,12,(uint8_t *)" ",12,1);
			OLED_ShowNum(38,12,0,2,12,1);
		}

		if(sure>0)
		{
			OLED_ShowString(60,12,(uint8_t *)"+",12,1);
			OLED_ShowNum(68,12,sure,3,12,1);
		}
		else if(sure<0)
		{
			OLED_ShowString(60,12,(uint8_t *)"-",12,1);
			OLED_ShowNum(68,12,-sure,3,12,1);
		}
		else if(sure==0)
		{
			OLED_ShowString(60,12,(uint8_t *)" ",12,1);
			OLED_ShowNum(68,12,0,3,12,1);
		}

        // Display the QR digits in the same order as the printed task.
        OLED_ShowNum(98, 12, ball_color * 100 + marker_color * 10 + rescue_shape, 3, 12, 1);
        for (unsigned i = 0; i < 3; ++i) {
            uint8_t x = (uint8_t)(8 + 40 * i);
            OLED_ShowNum(x, 24, latest[RESCUE].value[i], 4, 12, 1);
            OLED_ShowNum(x, 36, latest[FRONT].value[i], 3, 12, 1);
            OLED_ShowNum(x, 48, latest[ARM_CAMERA].value[i], 3, 12, 1);
        }
		OLED_Refresh();

}

/***********************************************************
传感器数据读取
***********************************************************/
void TIM7_IRQHandler(void)//1ms读取
{
	if(TIM_GetITStatus(TIM7,TIM_IT_Update)!=RESET)
	{
		adc_poll();
		V0=Get_V_value0();
		V2=Get_V_value2();								//小车电量

		encoder_LU_speed=Read_Speed(4);					//速度
		encoder_RU_speed=-Read_Speed(5);				//速度

		Get_Velocity(encoder_LU_speed,encoder_RU_speed);//路程
	}
	TIM_ClearITPendingBit(TIM7,TIM_IT_Update);
}
/***********************************************************
小车运动控制
***********************************************************/
void TIM6_DAC_IRQHandler(void)//1ms控制
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {

        uint32_t now = robot_ms;
        if (!heading_configured || !heading_fresh(now)) {
            drive.permitted = false;
            reset_heading_pid();
            yaw_correction = 0;
            Load(0, 0, 0, 0);
        } else {
            int angle_pwm = Angle_PID(global_angle, target_yaw_deg);
            yaw_correction = Aspeed_PID(-global_omega, Xianfu(angle_pwm, 300));
            /* Only use the measurement which produced these wheel commands.
               A later camera IRQ must not revive an expired command. */
            if (!drive.permitted || (uint32_t)(now - drive.published_ms) >= 500U ||
                (drive.uses_camera && (uint32_t)(now - drive.measurement_ms) >= VISION_MAX_AGE_MS)) {
                drive.permitted = false;
                Load(0, 0, 0, 0);
            } else {
                Load(drive.lu, drive.ld, drive.ru, drive.rd);
            }
        }
    }
	TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
}

void TIM2_IRQHandler(void)//100 ms
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {

        interval_count++;
        if (interval_count >= interval_ticks)
        {
            stage_tick++;
            interval_count = 0;
			TIM_Cmd(TIM2,DISABLE);
        }
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

void TIM3_IRQHandler(void)//1ms控制
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
    {
		++robot_ms;
		laser_tick();
		if(timing_enabled==1)
		{
			++elapsed_ms;
		}
		if(arm_pose==1)
		{
			Servo_y1_PWM+=1.5f;
			Servo_y2_PWM+=2.0f;
			Servo_y3_PWM-=2.0f;
			if(Servo_y1_PWM>=1585)
			{
				Servo_y1_PWM=1585;
			}
			if(Servo_y2_PWM>=250)
			{
				Servo_y2_PWM=250;
			}
			if(Servo_y3_PWM<=-1150)
			{
				Servo_y3_PWM=-1150;
			}
		}
		if(arm_pose==11)
		{
			Servo_y1_PWM+=1.0f;
			Servo_y3_PWM-=1.5f;
			Servo_m1_PWM+=0.5f;
			if(Servo_m1_PWM>=985)
			{
				Servo_m1_PWM=985;
			}
			if(Servo_y1_PWM>=700)
			{
				Servo_y1_PWM=700;
			}
			if(Servo_y3_PWM<=-800)
			{
				Servo_y3_PWM=-800;
			}
		}
		if(arm_pose==2)
		{
			Servo_y1_PWM+=2.0f;
			Servo_y2_PWM+=2.0f;
			Servo_j1_PWM+=2.5f;
			if(Servo_y1_PWM>=1710+(73-qiu_y))
			{
				Servo_y1_PWM=1710+(73-qiu_y);
			}
			if(Servo_y2_PWM>=(360+2.6*(73-qiu_y)))
			{
				Servo_y2_PWM=360+2.6*(73-qiu_y);
			}
			if(Servo_j1_PWM>=760)
			{
				Servo_j1_PWM=760;
			}
		}
		if(arm_pose==22)
		{
			Servo_y3_PWM-=2.5f;
			Servo_y1_PWM+=1.0f;
			Servo_y2_PWM-=2.5f;
			if(Servo_y3_PWM<=-1400)
			{
				Servo_y3_PWM=-1400;
			}
			if(Servo_y1_PWM>=1440)
			{
				Servo_y1_PWM=1440;
			}
			if(Servo_y2_PWM<=0)
			{
				Servo_y2_PWM=0;
			}
		}
		if(arm_pose==228)
		{
			Servo_y2_PWM+=2.0f;
			if(Servo_y2_PWM>=68)
			{
				Servo_y2_PWM=68;
			}
		}
		if(arm_pose==222)
		{
			Servo_y2_PWM+=0.5f;
			if(Servo_y2_PWM>=500)
			{
				Servo_y2_PWM=500;
			}
		}
		if(arm_pose==333)
		{
			Servo_y2_PWM-=0.5f;
			if(Servo_y2_PWM<=0)
			{
				Servo_y2_PWM=0;
			}
		}
		if(arm_pose==33)
		{
			Servo_j1_PWM+=2.5f;
			if(Servo_j1_PWM>=850)
			{
				Servo_j1_PWM=850;
			}
		}

		if(arm_pose==3)
		{
			Servo_y1_PWM+=2.5f;
			if(Servo_y1_PWM>=1200)
			{
				Servo_y1_PWM=1200;
			}
		}
		if(arm_pose==4)
		{
			Servo_y1_PWM+=1.0f;
			Servo_y2_PWM+=1.5f;
			if(Servo_y1_PWM>=(1560+(qiu_y-73)))
			{
				Servo_y1_PWM=1560+(qiu_y-73);
			}
			if(Servo_y2_PWM>=(315+(qiu_y-73)*2.6))
			{
				Servo_y2_PWM=315+(qiu_y-73)*2.6;
			}
		}
		if(arm_pose==5)
		{
			Servo_j1_PWM-=1.5f;
			if(Servo_j1_PWM<=0)
			{
				Servo_j1_PWM=0;
			}
		}
		if(arm_pose==6)
		{
			Servo_y1_PWM-=1.5f;
			Servo_y2_PWM-=1.5f;
			Servo_y3_PWM-=1.5f;
			if(Servo_y1_PWM<=0)
			{
				Servo_y1_PWM=0;
			}
			if(Servo_y2_PWM<=0)
			{
				Servo_y2_PWM=0;
			}
			if(Servo_y3_PWM<=-300)
			{
				Servo_y3_PWM=-300;
			}
		}
		if(arm_pose==66)
		{
			Servo_y1_PWM-=1.0f;
			if(Servo_y1_PWM<=300)
			{
				Servo_y1_PWM=300;
			}
		}
		if(arm_pose==7)
		{
			Servo_y1_PWM+=1.5f;
			Servo_y2_PWM+=2.5f;
			if(Servo_y1_PWM>=(1430+(qiu_y-73)*1))
			{
				Servo_y1_PWM=1430+(qiu_y-73)*1;
			}
			if(Servo_y2_PWM>=(60+(qiu_y-73)*2.6))
			{
				Servo_y2_PWM=60+(qiu_y-73)*2.6;
			}
		}
		if(arm_pose==13)
		{
			if(scan_phase==0)
			{
				Servo_m1_PWM+=5.0f;
				if(Servo_m1_PWM>=985)
				{
					Servo_m1_PWM=985;
					scan_phase=1;
				}
			}
			if(scan_phase==1)
			{
				Servo_m1_PWM+=0.15f;
				if(Servo_m1_PWM>=1055)
				{
					Servo_m1_PWM=1055;
					scan_phase=2;
				}
			}
			if(scan_phase==2)
			{
				Servo_m1_PWM-=0.15f;
				if(Servo_m1_PWM<=915)
				{
					Servo_m1_PWM=915;
					scan_phase=1;
				}
			}
		}
		if(arm_pose==14)
		{
			Servo_m1_PWM-=5.0f;
			if(Servo_m1_PWM<=0)
			{
				Servo_m1_PWM=0;
			}
		}
		if(arm_pose==44)
		{
			Servo_y1_PWM-=1.2f;
			Servo_y2_PWM-=1.0f;
			Servo_m1_PWM-=2.0f;
			if(Servo_m1_PWM<=0)
			{
				Servo_m1_PWM=0;
			}
			if(Servo_y1_PWM<=0)
			{
				Servo_y1_PWM=0;
			}
			if(Servo_y2_PWM<=0)
			{
				Servo_y2_PWM=0;
			}
		}

		TIM9 ->CCR1=560+Servo_y1_PWM;	//大臂560(560~2500)
		TIM9 ->CCR2=1150+Servo_y2_PWM;	//中臂820(820~2500)
		TIM11->CCR1=2500+Servo_y3_PWM;	//小臂1480
		TIM10->CCR1=1400+Servo_j1_PWM;	//夹爪1500(1500~2200)
		TIM13->CCR1=535+Servo_m1_PWM;

		TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
	}
}
