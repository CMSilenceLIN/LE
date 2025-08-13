/**
  ****************************(C) COPYRIGHT 2022 YUELU****************************
  * @file      chassis.c\h
  * @brief
  底盘应用,负责接收robot_cmd的控制命令并根据命令进�?�运动�?�解�?,得到输出注意
  *
  底盘采取右手�?,对于平面视图,底盘纵向运动的�?�前方为x正方�?;�?向运动的右侧�?
  *            y正方向�?
  *            具体控制流程见chassis.md
  *
  * @todo      1.补充chassis_task的pid运算部分
  *
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0                     YUELU              1. 完成
  *  V2.0.0                      qhp               1.适配对应机器�?
  *  V2.1.0                     nan_97             1.适配工程机器�?
  *
  @verbatim
  ================================================================================

  ================================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2022 YUELU****************************
  */
#include "stm32f427xx.h"

#include "arm_math.h"
#include "bsp_dwt.h"
#include "chassis.h"
#include "controller.h"
#include "dji_motor.h"
#include "message_center.h"
#include "referee_UI.h"
#include "referee_task.h"
#include "robot_def.h"
#include "stm32f427xx.h"
#include "time.h"
#include "user_lib.h"

/* 根据robot_def.h�?的macro�?动�?�算的参�? */
#define HALF_WHEEL_BASE  (WHEEL_BASE / 2.0f)     // 半轴�?
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)    // 半轮�?
#define PERIMETER_WHEEL  (RADIUS_WHEEL * 2 * PI) // �?子周�?
#define YAW_EDC_OFFSET   333

/* 底盘应用包含的模块和信息存储,底盘�?单例模式,因�?�不需要为底盘建立单独的结构体
 */
static Publisher_t *chassis_pub;     // 用于发布底盘的数�?
static Subscriber_t *chassis_sub;    // 用于订阅底盘的控制命�? // !ONE_BOARD
Chassis_Ctrl_Cmd_s chassis_cmd_recv; // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数�?

referee_info_t *referee_data;                       // 用于获取裁判系统的数�?
Referee_Interactive_info_t
    ui_data; // UI数据，将底盘�?的数�?传入此结构体的�?�应变量�?，UI会自动�?�测是否变化，对应显示UI

DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back
PIDInstance follow_pid;
DJIMotorInstance DEBUG_CHASSIS;

/* 私有函数计算的中介变�?,设为静态避免参数传递的开销 */
float chassis_vx, chassis_vy;     // 将云台系的速度投影到底�?
float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限�?

/**
 * @brief 底盘初�?�化首先进�?�初始化，`ChasissInit()`会�?�`RobotInit()`调用�?
 *        进�?��?�判系统、底盘电机的初�?�化�?
 *
 * @todo  1.pid相关参数需要重新调整，遥控器的sen发生改变，考虑要不要转回原来的
 *        2.还有就是电机为什么反�?

 */
void ChassisInit(void) {
    // 四个�?子的参数一�?,改tx_id和反�?标志位即�?
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config =
            {
                .speed_PID =
                    {
                        .Kp            = 4.5,       // 15000.0, // 4.5
                        .Ki            = 0.2f,      // 0
                        .Kd            = 0.000002f, // 0
                        .IntegralLimit = 2500.0f,
                        .Improve =
                            (PID_Improvement_e)(PID_Trapezoid_Intergral | PID_Integral_Limit |
                                                PID_Derivative_On_Measurement),
                        .MaxOut = 10000.0f,
                    },
                .current_PID =
                    {
                        .Kp            = 0.5, // 0.4//0.5
                        .Ki            = 0.0, // 0
                        .Kd            = 0.0,
                        .IntegralLimit = 3000,
                        .Improve =
                            (PID_Improvement_e)(PID_Trapezoid_Intergral | PID_Integral_Limit |
                                                PID_Derivative_On_Measurement),
                        .MaxOut = 15000, // 15000,
                    },
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type       = SPEED_LOOP,
                .close_loop_type       = (Closeloop_Type_e)(SPEED_LOOP | CURRENT_LOOP),
                // .output_flag = OTHER_OUTPUT,//感�?�是功率控制特供，暂时取�?
            },
        .motor_type = M2006,
    };
    //  @todo:
    //  当前还没有�?�置电机的�?�反�?,仍然需要手动添加reference的�?�负�?,需要电机module的支�?,待修�?.
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        MOTOR_DIRECTION_REVERSE;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.controller_param_init_config.current_PID.MaxOut = 20000;
    chassis_motor_config.can_init_config.tx_id                           = 3;

    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        MOTOR_DIRECTION_REVERSE;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    referee_data = UITaskInit(&huart7, &ui_data); // 裁判系统初�?�化,会同时初始化UI

    PID_Init_Config_s pid_config = {
        .Kp            = 2000.0f, // 3000.0�?�? o(*￣▽�?*) ~
        .Ki            = 0.1f,    // 0 3.9
        .Kd            = 5.0f,    // 0
        .IntegralLimit = 2.0f,    // 39
        .DeadBand      = 0,
        .Improve       = (PID_Improvement_e)(PID_Trapezoid_Intergral | PID_Integral_Limit |
                                       PID_Derivative_On_Measurement),
        .MaxOut        = 15000.0f, // 15000

    };
    PIDInit(&follow_pid, &pid_config);

    // 发布订阅初�?�化,如果为双�?,则需要can comm来传递消�?
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
}

#define LF_CENTER                                                                                  \
    ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) *      \
     DEGREE_2_RAD)
#define RF_CENTER                                                                                  \
    ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) *      \
     DEGREE_2_RAD)
#define LB_CENTER                                                                                  \
    ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) *      \
     DEGREE_2_RAD)
#define RB_CENTER                                                                                  \
    ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) *      \
     DEGREE_2_RAD)
/**
 * @brief 计算每个�?毂电机的输出,正运动�?�解�?
 *        用宏进�?��?�替换减小开销,运动解算具体过程参考教�?
 */
static void MecanumCalculate(void) {
    vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}

static void Chassis_ref_set() {
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);
}
/**
 * @brief 根据每个�?子的速度反�??,计算底盘的实际运动速度,逆运动解�?
 *        对于双板的情�?,考虑增加来自底盘板IMU的数�?
 *
 * @note  �?用于前�?�控制和判断�?否打�?
 *
 * @todo  工程不�?�坡，不狗洞，有点没有必要啊，考虑补充�?
 */
static void EstimateSpeed(void) {
    // 根据电机速度和陀螺仪的�?�速度进�?�解�?,还可以利用加速度计判�?�?否打�?(如果�?)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

float test;
float RadonSpin(void);

/**
 * @brief 机器人底盘控制核心任�?
 *
 * @note  集成了旧代码的chassis_set_contorl和部分chassis_control_loop
 *
 * @todo  原来的pid控制�?功率限制替代，需要补充pid计算
 *
 */
void ChassisTask(void) {
    // 获取新的控制信息
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
    DEBUG_CHASSIS = *motor_lf;

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE) {
        // 如果出现重�?�模块�?�线或遥控器设置为急停,让电机停�?
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode) {
    case CHASSIS_ZERO_FORCE:
    case CHASSIS_NO_FOLLOW: // 底盘分�?�，遥控器模式，用于debug和录制模�?
    {
        chassis_cmd_recv.wz = 0;
        break;
    }
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 底盘跟随，自定义控制器模�?
    {
        float delat_angle = RadFormat(chassis_cmd_recv.offset_angle - chassis_cmd_recv.yaw);
        // chassis_cmd_recv.wz = PIDCalculate(&follow_pid, delat_angle, 0);
        chassis_cmd_recv.wz = PIDCalculate(&follow_pid, RadFormat(chassis_cmd_recv.offset_angle),
                                           RadFormat(YAW_EDC_OFFSET * DEGREE_2_RAD));

        //		    chassis_cmd_recv.wz = -39.0f * (chassis_cmd_recv.offset_angle/PI*180) *
        // abs(chassis_cmd_recv.offset_angle/PI*180);
        break;
    }
    case CHASSIS_SPIN:
        chassis_cmd_recv.wz = 4000;
        break;
    default:
        break;
    }
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系�?
    // 底盘逆时针旋�?为�?�度正方�?;云台命令的方向以云台指向的方向为x,采用右手�?(x指向正北时y在�?�东)
    static float sin_theta, cos_theta;
    cos_theta =
        arm_cos_f32(RadFormat(chassis_cmd_recv.offset_angle - (YAW_EDC_OFFSET * DEGREE_2_RAD)));
    sin_theta =
        arm_sin_f32(RadFormat(chassis_cmd_recv.offset_angle - (YAW_EDC_OFFSET * DEGREE_2_RAD)));
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
    // 根据控制模式进�?��?�运动�?�解�?,计算底盘输出
    MecanumCalculate();
    // 设置电机输出，进行pid计算
    Chassis_ref_set();
    // 根据电机的反馈速度和IMU(如果�?)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据
    // 建�??将�?�判系统与底盘分离，所以�?��?�数�?应使用消�?�?心发�?
    // // 我方颜色id小于7�?红色,大于7�?蓝色,注意这里发送的�?对方的�?�色,
    // 0:blue , 1:red
    chassis_feedback_data.enemy_color =
        (Enemy_Color_e)(referee_data->GameRobotState.robot_id > 7 ? 1 : 0);
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_42mm_barrel_heat;
    // chassis_feedback_data.hear_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;

    ui_data.chassis_mode  = chassis_cmd_recv.chassis_mode;
    ui_data.robotarm_mode = chassis_cmd_recv.robotarm_mode;
    //	chassis_feedback_data.referee_date = referee_data;

    // 推送反馈消�?
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
    //	test = RadonSpin();
}

// 随机小陀螺，这个就不删了，这�?好玩^—^
#define NUM_COMPONENTS 10   // 频率分量数量
#define SAMPLE_RATE    1000 // 每�?�采样点�?
float RadonSpin() {
    // 静态变量保持状态（C99�?持静态变量初始化�?
    static struct {
        int initialized;                   // 初�?�化标�??
        float frequencies[NUM_COMPONENTS]; // 频率数组
        float amplitudes[NUM_COMPONENTS];  // 幅度数组
        float phases[NUM_COMPONENTS];      // 相位数组
        float current_time;                // 当前时间（�?�）
    } state = {0};                         // 初�?�化为全0

    // 一次性初始化参数
    if (!state.initialized) {
        srand(233); // 固定随机种子
        state.current_time = 50;
        for (int i = 0; i < NUM_COMPONENTS; i++) {
            state.frequencies[i] = 5.0 * rand() / RAND_MAX;    // 0~5 Hz
            state.amplitudes[i]  = 1.0 * rand() / RAND_MAX;    // 0~1
            state.phases[i]      = 1 * PI * rand() / RAND_MAX; // 0~π
        }
        state.initialized = 1;
    }

    // 计算当前时间点的信号�?
    float y       = 0.0;
    const float t = state.current_time;
    for (int i = 0; i < NUM_COMPONENTS; i++) {
        y += state.amplitudes[i] * sin(2 * PI * state.frequencies[i] * t + state.phases[i]);
    }

    // 更新时间并循�?
    state.current_time += 1.0 / SAMPLE_RATE;
    if (state.current_time >= 70) {
        state.current_time = 0.0; // �?动重�?时间
    }
    return float_constrain(3900 * y, 0, 800) + 550;
}
