#include <stdio.h>
#include "uart_debug.h"
#include "ti_msp_dl_config.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "track.h"
#include "key.h"
#include "imu_parser.h"
#include "OLED.h"
#include "delay.h"

/* 蜂鸣器 PWM 周期 11852（≈2.7kHz），50% 占空比 */
#define BEEP_DUTY_ON   (11852U / 2U)
#define BEEP_DUTY_OFF  (0U)
#define BEEP_TICKS_1S  (100U)   /* 100Hz × 1s */
#define BEEP_TICKS_EDGE (10U)   /* 100ms 短鸣：进线/出线提示 */

/* 直行模式撞线判定：连续 N 个 10ms 采样都有线才停，抗反光/灰尘噪点 */
#define LINE_HIT_TICKS (2U)

/* 航向零点采样：按键后先等手离开、车身停止晃动，再取多帧平均 */
#define YAW_SETTLE_MS   (300U)   /* 稳定等待 */
#define YAW_REF_FRAMES   (20U)   /* 平均帧数，每 10ms 取一次 → 200ms */

/* ================== PID 与 基础变量 ================== */
PID_TypeDef pid_A;
PID_TypeDef pid_B;
TrackCar_t myCar;

volatile bool isNewDataAvailable = false;
volatile int32_t PWMA = 0, PWMB = 0;
char rx_buffer[32];
uint8_t rx_index = 0;
uint8_t rx_flag = 0;

/* ================== 运行模式 ================== */
typedef enum {
    MODE_IDLE = 0,   /* 待机停车 */
    MODE_TRACK,      /* KEY_1: 循迹 + 脱线时在 0°/blind_target_yaw 间交替盲走 */
    MODE_STRAIGHT,   /* KEY_2: 保持航向直行，遇黑线停车鸣笛 */
    MODE_SEQ         /* KEY_3 要求2 跑道形 / KEY_4 要求3-4 八字：里程闸门段序列机 */
} RunMode_t;

volatile RunMode_t run_mode = MODE_IDLE;

/* 撞线停车事件：ISR 置位，主循环负责打印（ISR 不碰阻塞的 UART） */
volatile bool line_stop_event = false;

/* 蜂鸣器剩余鸣响时长（100Hz tick），由 Beep_Update() 递减 */
volatile uint16_t beep_ticks = 0;

float track_velocity = 0.4f;   /* 循迹基础速度（弧线段/压线时） */
float blind_velocity = 0.4f;   /* 盲走基础速度（直线保向/无线时） */
float track_Kp = 0.07f;
float track_Kd = 0.01f;

/* ================== 陀螺仪角度 PID ================== */
float yaw_Kp = 0.023f;
float yaw_Kd = 0.005f;

/* 盲走第二段目标角（IMU 坐标系下的值，不是物理方位角）。
   本模块 Yaw 正方向与期望转向相反，所以要物理转 105° 得填 -105。
   按赛道折线角标定时只改绝对值，符号别动。 */
float blind_target_yaw = -108.0f;

/* KEY_1 过圈航向偏置：第 2 圈起给 A→C 直线段目标航向加此值，补偿逐圈陀螺仪漂移。
   保持式不累加；符号实车定；单位 deg。对角段 B→D 不吃此偏置，另用下方显式值。*/
float yaw_lap_bias = 10.0f;

/* KEY_1 八字对角段(B→D)分圈目标航向，补偿逐圈漂移；负向沿用 -108 约定。
   与 yaw_lap_bias 独立——对角段用这两个显式值，不叠加 +10。*/
float fig8_diag_lap1 = -103.0f;   /* 第 1 圈 */
float fig8_diag_rest = -97.0f;   /* 第 2、3 圈 */

/* 盲走转向修正量上限 (m/s)：base=0.3 时 0.25→单侧近乎停转，0.3→单轮原地转 */
float yaw_turn_limit = 0.25f;

/* ================== 软件航向归零 ================== */
float yaw_ref = 0.0f;

/* ================== 交替盲走 ================== */
float current_target_yaw = 0.0f;
bool  was_on_track = false;

/* ================== 段序列机（KEY_3 要求2 / KEY_4 要求3/4） ================== */
typedef enum { SEG_STRAIGHT, SEG_ARC } SegType_t;

typedef struct {
    SegType_t type;
    float     heading;    /* SEG_STRAIGHT 用：相对航向目标(deg)，SEG_ARC 忽略 */
    float     length_m;   /* 预期段长(m)，用于里程闸门 */
} PathSeg_t;

/* 要求3 八字路径，一圈 4 段。非 const，便于 CCS 调试器在线改 heading/length。
   相对航向以 A→C 方向为 0°；段3 的值沿用 KEY_1 已调好的 blind_target_yaw 附近。*/
PathSeg_t s_path_fig8[] = {
    { SEG_STRAIGHT,    0.0f, 1.28f },  /* A→C 对角 */
    { SEG_ARC,         0.0f, 1.26f },  /* 弧 C→B */
    { SEG_STRAIGHT, -108.0f, 1.28f },  /* B→D 对角（理论 -102.7） */
    { SEG_ARC,         0.0f, 1.26f },  /* 弧 D→A */
};

/* 要求2 跑道形路径，一圈 4 段。相对航向以 A→B 方向为 0°。*/
PathSeg_t s_path_oval[] = {
    { SEG_STRAIGHT,   0.0f, 1.00f },  /* A→B 顶边 100cm */
    { SEG_ARC,        0.0f, 1.26f },  /* 弧 B→C 右半圆 */
    { SEG_STRAIGHT, 185.0f, 1.00f },  /* C→D 底边（返程，实测标定值） */
    { SEG_ARC,        0.0f, 1.26f },  /* 弧 D→A 左半圆 */
};

#define FIG8_SEGS  (sizeof(s_path_fig8) / sizeof(s_path_fig8[0]))
#define OVAL_SEGS  (sizeof(s_path_oval) / sizeof(s_path_oval[0]))

/* 走够预期长度的这个比例，才允许接受转换事件（挡误检/漏检） */
#define SEG_GATE_FRAC  0.70f

/* 当前趟：进模式时由 Seq_Start 选定跑哪张表、几圈 */
PathSeg_t *cur_path     = s_path_fig8;
uint8_t    cur_path_len = FIG8_SEGS;
uint16_t   cur_laps     = 1;

volatile uint16_t target_laps = 1;    /* KEY_4 圈数旋钮：要求3=1 / 要求4=4 */
volatile uint8_t  seq_idx = 0;
volatile uint16_t seq_lap = 0;
volatile bool     seq_advance_event = false;  /* 到点事件，主循环打印 */
volatile bool     seq_use_bias = false;       /* 仅 KEY_1 置 true：启用过圈偏置 */
static   float    seg_start_dist = 0.0f;      /* 本段起点里程快照 */

void Delay_ms(uint32_t ms)
{
    delay_cycles((CPUCLK_FREQ / 1000) * ms);
}

/** 角度归一化到 [-180, 180] */
static float NormalizeYaw(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/**
 * @brief  相对航向：当前 Yaw - 启动时锁定的 yaw_ref
 * @note   控制与打印一律用此值，不再发硬件归零指令
 */
float Yaw_Rel(void)
{
    return NormalizeYaw(g_IMU_Data.Yaw - yaw_ref);
}

/** 启动一次非阻塞鸣笛（不能在 ISR 里用 Delay_ms，那会卡死 100Hz 节拍） */
static void Beep_Start(uint16_t ticks)
{
    DL_Timer_setCaptureCompareValue(PWM_BEEP_INST, BEEP_DUTY_ON, GPIO_PWM_BEEP_C0_IDX);
    beep_ticks = ticks;
}

/** 在 100Hz ISR 里调用，倒计数到 0 自动静音 */
static void Beep_Update(void)
{
    if (beep_ticks > 0) {
        if (--beep_ticks == 0) {
            DL_Timer_setCaptureCompareValue(PWM_BEEP_INST, BEEP_DUTY_OFF, GPIO_PWM_BEEP_C0_IDX);
        }
    }
}

/**
 * @brief  取多帧 IMU 航向的平均值
 * @note   跨 ±180 回绕不能直接算术平均（-179 与 +179 的均值是 0，差了 180°），
 *         故以首帧为基准累加归一化差值，最后再加回基准。
 * @note   用 Delay_ms 定时取样而非等 isNewDataAvailable，是为了陀螺仪掉线时
 *         不会死等卡住；IMU 帧率低于 100Hz 只会重复采到同一帧，不会出错。
 */
static float Yaw_SampleRef(uint16_t frames)
{
    float base = g_IMU_Data.Yaw;
    float acc  = 0.0f;

    for (uint16_t i = 0; i < frames; i++) {
        Delay_ms(10);
        acc += NormalizeYaw(g_IMU_Data.Yaw - base);
    }
    return NormalizeYaw(base + acc / (float)frames);
}

/**
 * @brief  按下启动键后统一走这里：等稳定 → 平均锁零 → 鸣一声表示已就绪
 * @note   不能在按键那一瞬间用单帧锁零 —— 手指压着车身会让它歪一下，
 *         那个瞬时姿态会被锁成整趟运行的零点，每次按的力道不同零点就不同。
 */
static void Arm_LockYawRef(void)
{
    Delay_ms(YAW_SETTLE_MS);                  /* 等手离开、车身停止晃动 */
    yaw_ref = Yaw_SampleRef(YAW_REF_FRAMES);
    Beep_Start(BEEP_TICKS_EDGE);              /* 提示：零点已取，即将起跑 */
}

/**
 * @brief  航向保持 PD（盲走与直行模式共用）
 * @param  target    IMU 坐标系下的相对目标航向
 * @param  last_err  调用方持有的上次误差（用于 D 项）
 * @retval 限幅后的左右轮差速修正量 (m/s)
 */
static float YawHold_Calc(float target, float *last_err)
{
    /* 归一化到 [-180,180]，保证走最短转向路径（陀螺仪 ±180 会回绕）*/
    /* 前导负号 = 反馈极性，只管环路稳不稳，不管往哪边转
       （两种写法的平衡点都是 Yaw_Rel = target，完全一样）：
         车原地打转不收敛 → 才动这个负号
         车能稳住但转反了 → 改 blind_target_yaw 的符号 */
    float yaw_err = -NormalizeYaw(target - Yaw_Rel());
    float adj = (yaw_Kp * yaw_err) + yaw_Kd * (yaw_err - *last_err);
    *last_err = yaw_err;

    /* 限幅：yaw_err 可达 ±180，不限幅算出的 adj 会把车甩飞 */
    if (adj >  yaw_turn_limit) adj =  yaw_turn_limit;
    if (adj < -yaw_turn_limit) adj = -yaw_turn_limit;
    return adj;
}

/** 左右轮平均里程(m)，作段序列机的位置基准 */
static float Odo_Dist(void)
{
    return 0.5f * (distance_A + distance_B);
}

/**
 * @brief  段序列机推进一段：到达一个点
 * @note   鸣笛 + 清 PD 历史 + 里程归零 + 段号推进；末圈回 A 则停车长鸣。
 *         在 100Hz ISR 内调用，不碰阻塞的 UART（打印交给主循环）。
 */
static void Seq_Advance(float *last_yaw_err, float *last_track_err)
{
    Beep_Start(BEEP_TICKS_EDGE);        /* 每经过一个点鸣一声 */
    seq_advance_event = true;
    *last_yaw_err   = 0.0f;
    *last_track_err = 0.0f;
    seg_start_dist  = Odo_Dist();

    if (++seq_idx >= cur_path_len) {
        seq_idx = 0;
        if (++seq_lap >= cur_laps) {
            run_mode = MODE_IDLE;
            Motor_SetSpeed(0, 0);
            pid_A.integral = 0.0f;
            pid_B.integral = 0.0f;
            Beep_Start(BEEP_TICKS_1S);  /* 终点长鸣，覆盖上面的短鸣 */
        }
    }
}

/**
 * @brief  启动段序列机：锁零 + 选定路径表/圈数 + 复位段号
 * @note   run_mode 必须最后赋值——Arm_LockYawRef 阻塞约 500ms，期间保持 IDLE，
 *         电机不转；若先切 MODE_SEQ，ISR 会拿着旧零点/旧段号跑起来。
 */
static void Seq_Start(PathSeg_t *path, uint8_t len, uint16_t laps, bool use_bias, char *msg)
{
    Arm_LockYawRef();
    cur_path       = path;
    cur_path_len   = len;
    cur_laps       = laps;
    seq_use_bias   = use_bias;      /* 仅 KEY_1 传 true */
    seq_idx        = 0;
    seq_lap        = 0;
    seg_start_dist = Odo_Dist();    /* Arm 后车静止，此刻快照里程 */
    run_mode       = MODE_SEQ;      /* 最后赋值 */
    UART_SendString(msg);
}

int main(void)
{
    SYSCFG_DL_init();
    delay_init();

    /* ========== 蜂鸣器上电自检（约 2.7kHz，响 500ms 后停） ========== */
    DL_Timer_setCaptureCompareValue(PWM_BEEP_INST, BEEP_DUTY_ON, GPIO_PWM_BEEP_C0_IDX);
    Delay_ms(500);
    DL_Timer_setCaptureCompareValue(PWM_BEEP_INST, BEEP_DUTY_OFF, GPIO_PWM_BEEP_C0_IDX);

    Delay_ms(500);

    NVIC_SetPriority(UART_1_INST_INT_IRQN, 0);
    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);

    UART_SendString("Hello! System Init...\r\n");
    UART_SendString("Beep self-test: 500ms ON then OFF.\r\n");

    /* 新陀螺仪：被动收帧，无需 mems 解锁/硬件归零 */
    Motor_Init();
    Key_Init();
    OLED_Init();
    OLED_ShowString(1, 1, "IMU waiting...");

    PID_Init(&pid_A, 1900.0f, 15.0f, 1.0f, 1000.0f, 100.0f);
    PID_Init(&pid_B, 1900.0f, 15.0f, 1.0f, 1000.0f, 100.0f);
    TrackCar_Init(&myCar, 0, 0.0f, 0.0f, 0.0f);

    /* 清空 UART_1（陀螺仪）RX FIFO 垃圾 */
    while (DL_UART_Main_isRXFIFOEmpty(UART_1_INST) == false) {
        DL_UART_Main_receiveData(UART_1_INST);
    }

    DL_UART_Main_enableInterrupt(UART_1_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_enableInterrupt(UART_DEBUG_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERA_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERB_INT_IRQN);
    NVIC_EnableIRQ(ENCODERA_INT_IRQN);
    NVIC_EnableIRQ(ENCODERB_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_DEBUG_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_DEBUG_INST_INT_IRQN);

    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);

    /* 等几帧 IMU 再锁软件零点（取平均，耗时同样约 200ms）*/
    yaw_ref = Yaw_SampleRef(YAW_REF_FRAMES);
    UART_SendString("IMU ready (soft yaw zero).\r\n");

    /* 初始化期间 TIMER_0 已在跑 Key_Update()，抖动会攒下"按下"事件，
       主循环第一轮就会读到并自启动。进循环前清掉，避免上电自己开走。*/
    Key_Init();

    char tx_buf[128];

    while (1)
    {
        /* ================= 1. 按键启停 ================= */
        /* 注意：三个分支都必须先备好 yaw_ref 等状态、最后才赋 run_mode。
           100Hz ISR 随时可能插进来，先切模式会让它读到还没锁零的航向。*/

        /* KEY_1：段序列机跑要求3 八字 3 圈 */
        if (Key_GetPress(KEY_1) == true)
        {
            if (run_mode == MODE_SEQ) {
                run_mode = MODE_IDLE;
                UART_SendString("\r\n>>> SEQ ABORT <<<\r\n\r\n");
            } else {
                Seq_Start(s_path_fig8, FIG8_SEGS, 3, true, "\r\n>>> FIG8x3 SEQ START <<<\r\n\r\n");
            }
        }

        /* KEY_2：保持航向直行，任意一路探头见黑线即停车鸣笛 */
        if (Key_GetPress(KEY_2) == true)
        {
            if (run_mode == MODE_STRAIGHT) {
                run_mode = MODE_IDLE;
                UART_SendString("\r\n>>> STRAIGHT STOP <<<\r\n\r\n");
            } else {
                Arm_LockYawRef();           /* 等稳定 + 多帧平均归零 */
                current_target_yaw = 0.0f;
                run_mode = MODE_STRAIGHT;
                UART_SendString("\r\n>>> STRAIGHT START <<<\r\n\r\n");
            }
        }

        /* KEY_3：段序列机跑要求2 跑道形（A→B→C→D→A，一圈） */
        if (Key_GetPress(KEY_3) == true)
        {
            if (run_mode == MODE_SEQ) {
                run_mode = MODE_IDLE;
                UART_SendString("\r\n>>> SEQ ABORT <<<\r\n\r\n");
            } else {
                Seq_Start(s_path_oval, OVAL_SEGS, 1, false, "\r\n>>> OVAL SEQ START <<<\r\n\r\n");
            }
        }

        /* KEY_4：段序列机跑要求3/4 八字（target_laps 圈） */
        if (Key_GetPress(KEY_4) == true)
        {
            if (run_mode == MODE_SEQ) {
                run_mode = MODE_IDLE;
                UART_SendString("\r\n>>> SEQ ABORT <<<\r\n\r\n");
            } else {
                Seq_Start(s_path_fig8, FIG8_SEGS, target_laps, false, "\r\n>>> FIG8 SEQ START <<<\r\n\r\n");
            }
        }

        /* 撞线停车事件（ISR 置位，这里打印） */
        if (line_stop_event)
        {
            line_stop_event = false;
            UART_SendString("\r\n>>> LINE DETECTED - STOP <<<\r\n\r\n");
        }

        /* 段序列机到点事件（ISR 置位，这里打印） */
        if (seq_advance_event)
        {
            seq_advance_event = false;
            char seq_buf[64];
            int act_bias = (seq_use_bias && seq_lap >= 1) ? (int)yaw_lap_bias : 0;
            sprintf(seq_buf, ">>> POINT reached | seg=%u lap=%u bias=%d <<<\r\n",
                    (unsigned)seq_idx, (unsigned)seq_lap, act_bias);
            UART_SendString(seq_buf);
        }

        /* ================= 2. 串口监控 + OLED 显示（IMU 新帧触发） ================= */
        if (isNewDataAvailable)
        {
            isNewDataAvailable = false;

            uint16_t sensor_status = TrackCar_ReadRaw12();
            float current_error = myCar.previous_error;

            /* 12 路 1/0 样式：左=A1 … 右=A12，压线为 1，中间空格分左右半区 */
            char sens_bits[14];
            for (int i = 0; i < 12; i++) {
                sens_bits[i < 6 ? i : i + 1] =
                    (sensor_status & (uint16_t)(1u << (11 - i))) ? '1' : '0';
            }
            sens_bits[6]  = ' ';
            sens_bits[13] = '\0';

            /* 快照一次，避免同一行里两次采样被 100Hz 中断插进来改掉 */
            float print_tar = current_target_yaw;
            float print_yr  = Yaw_Rel();
            float print_ye  = NormalizeYaw(print_tar - print_yr);

            /* 只打循迹 + 偏航：Sens 为 12 路 10 样式，Err 为横向误差 */
            sprintf(tx_buf,
                    "Sens:%s Err:%.1f | TarYaw:%d Yr:%.2f YawErr:%.2f Raw:%.2f\r\n",
                    sens_bits,
                    current_error,
                    (int)print_tar,
                    print_yr,
                    print_ye,
                    g_IMU_Data.Yaw);

            UART_SendString(tx_buf);

            /* OLED 四行：Roll / Pitch / Yaw / 相对航向 */
            {
                char oled_line[17];
                sprintf(oled_line, "R:%6.1f      ", g_IMU_Data.Roll);
                OLED_ShowString(1, 1, oled_line);
                sprintf(oled_line, "P:%6.1f      ", g_IMU_Data.Pitch);
                OLED_ShowString(2, 1, oled_line);
                sprintf(oled_line, "Y:%6.1f      ", g_IMU_Data.Yaw);
                OLED_ShowString(3, 1, oled_line);
                sprintf(oled_line, "Yr:%5.1f     ", Yaw_Rel());
                OLED_ShowString(4, 1, oled_line);
            }
        }
    }
}

/* ============ 100Hz：循迹(KEY1) / 直行(KEY2) / 段序列机(KEY3-4) ============ */
void TIMER_0_INST_IRQHandler(void)
{
    static float   last_track_err = 0.0f;
    static float   last_yaw_err   = 0.0f;
    static uint8_t line_hit_cnt   = 0;
    static uint8_t line_lost_cnt  = 0;    /* MODE_SEQ 弧段出线去抖 */
    static float   seq_turn_adj   = 0.0f; /* MODE_SEQ 弧上短暂丢线时维持的转向 */

    switch (DL_TimerA_getPendingInterrupt(TIMER_0_INST))
    {
        case DL_TIMER_IIDX_ZERO:
            Key_Update();
            Encoder_Update();
            Beep_Update();

            if (run_mode == MODE_TRACK)
            {
                uint16_t sensor_status = TrackCar_ReadRaw12();
                float turn_adj = 0.0f;
                float base_v   = blind_velocity;   /* 默认盲走速度；循迹分支下面覆盖 */

                if (sensor_status != 0x00)
                {
                    /* 有黑线：循迹 PD */
                    was_on_track = true;

                    float trk_err = TrackCar_GetError12(&myCar);
                    turn_adj = (track_Kp * trk_err) + track_Kd * (trk_err - last_track_err);
                    last_track_err = trk_err;
                    last_yaw_err = 0.0f;
                    base_v = track_velocity;
                }
                else
                {
                    /* 全白：脱线瞬间切换目标角，Yaw PD 盲走 */
                    if (was_on_track == true) {
                        was_on_track = false;

                        /* 目标角只会被精确赋成 0.0f 或 blind_target_yaw，此处浮点等值比较安全 */
                        if (current_target_yaw == 0.0f) {
                            current_target_yaw = blind_target_yaw;
                        } else {
                            current_target_yaw = 0.0f;
                        }

                        /* 换目标角 = 误差阶跃，清 D 项历史避免一次冲击 */
                        last_yaw_err = 0.0f;
                    }

                    turn_adj = YawHold_Calc(current_target_yaw, &last_yaw_err);
                }

                PID_SetTarget(&pid_A, base_v + turn_adj);
                PID_SetTarget(&pid_B, base_v - turn_adj);

                float out_A = PID_Calc(&pid_A, velocity_A);
                float out_B = PID_Calc(&pid_B, velocity_B);
                Motor_SetSpeed((int)out_A, (int)out_B);
            }
            else if (run_mode == MODE_STRAIGHT)
            {
                /* 保持进入本模式时锁定的航向直行；任意一路见黑线即停车鸣笛 */
                uint16_t sensor_status = TrackCar_ReadRaw12();
                bool hit = false;

                if (sensor_status != 0x00) {
                    if (++line_hit_cnt >= LINE_HIT_TICKS) hit = true;
                } else {
                    line_hit_cnt = 0;
                }

                if (hit)
                {
                    run_mode = MODE_IDLE;
                    line_stop_event = true;      /* 打印交给主循环 */
                    Beep_Start(BEEP_TICKS_1S);

                    Motor_SetSpeed(0, 0);
                    pid_A.integral = 0.0f;
                    pid_B.integral = 0.0f;
                    last_yaw_err = 0.0f;
                    line_hit_cnt = 0;
                }
                else
                {
                    float turn_adj = YawHold_Calc(current_target_yaw, &last_yaw_err);

                    PID_SetTarget(&pid_A, blind_velocity + turn_adj);
                    PID_SetTarget(&pid_B, blind_velocity - turn_adj);

                    float out_A = PID_Calc(&pid_A, velocity_A);
                    float out_B = PID_Calc(&pid_B, velocity_B);
                    Motor_SetSpeed((int)out_A, (int)out_B);
                }
            }
            else if (run_mode == MODE_SEQ)
            {
                /* 段序列机：段类型由 cur_path[seq_idx].type 决定，不用 was_on_track。
                   里程闸门 gate_ok 确保走够预期距离才接受转换，挡误检/漏检。*/
                PathSeg_t *seg = &cur_path[seq_idx];
                float seg_dist = Odo_Dist() - seg_start_dist;
                bool  gate_ok  = (seg_dist >= SEG_GATE_FRAC * seg->length_m);
                uint16_t sensor_status = TrackCar_ReadRaw12();
                float turn_adj = 0.0f;
                /* 弧段=循迹速度，直线段=盲走速度 */
                float base_v = (seg->type == SEG_ARC) ? track_velocity : blind_velocity;

                if (seg->type == SEG_STRAIGHT)
                {
                    /* 盲走保向；走够闸门距离后见线 = 到达弧起点(C 或 A)。*/
                    float tgt;
                    if (seq_use_bias && seg->heading != 0.0f) {
                        /* KEY_1 对角段(B→D)：按圈取显式值，不叠加 yaw_lap_bias */
                        tgt = (seq_lap == 0) ? fig8_diag_lap1 : fig8_diag_rest;
                    } else {
                        /* A→C 段(0°)及 KEY_3/4：基础航向 + 过圈偏置(第2圈起) */
                        tgt = seg->heading;
                        if (seq_use_bias && seq_lap >= 1) {
                            tgt += yaw_lap_bias;
                        }
                    }
                    turn_adj = YawHold_Calc(tgt, &last_yaw_err);
                    if (sensor_status != 0x00 && gate_ok) {
                        Seq_Advance(&last_yaw_err, &last_track_err);
                        line_lost_cnt = 0;
                    }
                }
                else /* SEG_ARC */
                {
                    if (sensor_status != 0x00)
                    {
                        line_lost_cnt = 0;
                        float trk_err = TrackCar_GetError12(&myCar);
                        turn_adj = (track_Kp * trk_err) + track_Kd * (trk_err - last_track_err);
                        last_track_err = trk_err;
                        seq_turn_adj = turn_adj;     /* 记住，供短暂丢线时维持 */
                    }
                    else
                    {
                        /* 走够闸门距离 + 连续丢线确认 = 出弧到达弧终点(B 或 D) */
                        if (++line_lost_cnt >= LINE_HIT_TICKS && gate_ok) {
                            Seq_Advance(&last_yaw_err, &last_track_err);
                            line_lost_cnt = 0;
                        } else {
                            turn_adj = seq_turn_adj; /* 未确认丢线：维持上次转向 */
                        }
                    }
                }

                if (run_mode == MODE_SEQ)            /* Seq_Advance 末圈会切 IDLE */
                {
                    PID_SetTarget(&pid_A, base_v + turn_adj);
                    PID_SetTarget(&pid_B, base_v - turn_adj);

                    float out_A = PID_Calc(&pid_A, velocity_A);
                    float out_B = PID_Calc(&pid_B, velocity_B);
                    Motor_SetSpeed((int)out_A, (int)out_B);
                }
            }
            else
            {
                Motor_SetSpeed(0, 0);
                last_track_err = 0.0f;
                last_yaw_err = 0.0f;
                line_hit_cnt = 0;
                line_lost_cnt = 0;
                seq_turn_adj = 0.0f;
                was_on_track = false;
                pid_A.integral = 0.0f;
                pid_B.integral = 0.0f;
            }
            break;

        default:
            break;
    }
}

/* ================= UART_DEBUG：接收电脑指令 ================= */
void UART_DEBUG_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_DEBUG_INST))
    {
        case DL_UART_MAIN_IIDX_RX:
        {
            char ch = DL_UART_Main_receiveData(UART_DEBUG_INST);
            if (ch == '\n' || ch == '\r') {
                if (rx_index > 0) {
                    rx_buffer[rx_index] = '\0';
                    rx_flag = 1;
                    rx_index = 0;
                }
            } else {
                if (rx_index < 31) rx_buffer[rx_index++] = ch;
            }
            break;
        }
        default:
            break;
    }
}

/* ================= UART_1：陀螺仪 ================= */
void UART_1_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_1_INST)) {

        case DL_UART_MAIN_IIDX_RX:
        {
            uint8_t rx_byte = DL_UART_Main_receiveData(UART_1_INST);
            if (IMU_ParseChar(rx_byte)) {
                isNewDataAvailable = true;
            }
            break;
        }
        default:
            DL_UART_Main_receiveData(UART_1_INST);
            break;
    }
}
