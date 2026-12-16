/**
  ******************************************************************************
  * @file    motor.c
  * @brief   步进电机控制：TIM3 40 kHz 中断里做相位累加产生 STEP 脉冲，
  *          按档位参数表在每段内完成加速/匀速/减速，段间停顿 4 s 后循环。
  *          逻辑与参数均由原机固件反汇编还原，未做功能修改。
  ******************************************************************************
  */
#include "main.h"
#include "motor.h"

/* ---------------- 时基 ---------------- */
#define TIM3_PRESCALER          3U
#define TIM3_PERIOD             399U
#define DWELL_TICKS             160000U      /* 段末停顿：160000 × 25 µs = 4 s */

/* ---------------- 加减速曲线 ---------------- */
#define PHASE_RAMP_START        9000U        /* 加速段起点相位（步频最低） */
#define PHASE_RAMP_END          4500U        /* 减速段终点相位 */
#define RAMP_UP_DIV             5U           /* 加速段占段时长 1/5 */
#define RAMP_DOWN_DIV           4U           /* 减速段占段时长 1/4 */
#define PHASE_MOD               1200000U     /* 相位累加器满量程：满则发一步 */
#define CURVE_ONE               256U
#define CURVE_THREE             0x300U
#define CURVE_SHIFT             16U

/* ---------------- 输出引脚 ---------------- */
#define STEP_PIN                GPIO_PIN_6   /* PA6：步进脉冲 */
#define DIR_PIN                 GPIO_PIN_7   /* PA7：方向 */
#define DRIVER_EN_PIN           GPIO_PIN_0   /* PB0：上电时的高脉冲 */
#define STEP_PULSE_TICKS        1U           /* STEP 高电平宽度：1 拍 = 25 µs */
#define DRIVER_EN_DELAY_MS      2U

/* ---------------- 档位 ---------------- */
#define MOTOR_GEAR_MIN          1U
#define MOTOR_GEAR_MAX          6U

/* 参数表项：每档 64 字节，与原厂固件 Flash 中布局逐字节一致。
   原版寻址：+0x00 u8 段数；+0x02 u16 steps[6]；+0x10 u32 A[6]；+0x28 u32 B[6]。
   1..5 档只用前 3 段，数组后 3 项在原厂常量里为 0；6 档 6 段全用。 */
typedef struct
{
    uint8_t  segment_count;     /* +0x00 该档段数：1..5 档为 3，6 档为 6 */
    uint8_t  reserved0;         /* +0x01 填充 */
    uint16_t steps[6];          /* +0x02 每段步数（只发这么多步） */
    uint8_t  reserved1[2];      /* +0x0E 对齐填充 */
    uint32_t A[6];              /* +0x10 每段总拍数（决定段时长） */
    uint32_t B[6];              /* +0x28 每段最快相位值（决定段最高步频） */
} SegParam;

_Static_assert(sizeof(SegParam) == 0x40, "SegParam layout must match original table");

static const SegParam g_seg_param_tables[6] =
{
    /* 档 1：3 段，每段约 3.33 s；原厂常量区各档差异见 Core/Src/motor.c 真值表 */
    { .segment_count = 3, .steps = { 4267, 4266, 4267 }, .A = { 133333, 133333, 133334 }, .B = { 47758, 47747, 47758 } },
    /* 档 2：3 段，每段 3.00 s */
    { .segment_count = 3, .steps = { 4267, 4266, 4267 }, .A = { 120000, 120000, 120000 }, .B = { 53277, 53264, 53277 } },
    /* 档 3：3 段，每段约 2.67 s */
    { .segment_count = 3, .steps = { 4267, 4266, 4267 }, .A = { 106667, 106666, 106667 }, .B = { 60174, 60160, 60174 } },
    /* 档 4：3 段，每段约 2.33 s */
    { .segment_count = 3, .steps = { 4267, 4266, 4267 }, .A = { 93333, 93334, 93333 }, .B = { 69043, 69025, 69043 } },
    /* 档 5：3 段，每段 2.00 s */
    { .segment_count = 3, .steps = { 4267, 4266, 4267 }, .A = { 80000, 80000, 80000 }, .B = { 80868, 80848, 80868 } },
    /* 档 6：6 段，每段 1.00 s */
    { .segment_count = 6, .steps = { 2133, 2133, 2134, 2133, 2133, 2134 }, .A = { 40000, 40000, 40000, 40000, 40000, 40000 }, .B = { 80849, 80849, 80888, 80849, 80849, 80888 } },
};

/* 电机状态：主循环只写 g_ctrl_gear/g_ctrl_dir，其余仅 ISR 访问 */
static volatile uint8_t  g_ctrl_gear;
static volatile uint8_t  g_ctrl_dir;
static volatile uint8_t  g_motor_last_gear;
static volatile uint8_t  g_motor_last_dir;
static volatile uint8_t  g_seg_idx;
static volatile uint8_t  g_pulse_ticks;
static volatile uint16_t g_steps_left;
static volatile uint32_t g_seg_A;
static volatile uint32_t g_seg_El;
static volatile uint32_t g_seg_B;
static volatile uint32_t g_phase_acc;
static volatile uint32_t g_dwell_left;

static uint32_t phase_curve(uint32_t x, uint32_t total)
{
    if (x >= total)
    {
        return CURVE_ONE;
    }

    uint32_t r = (x << 8) / total;
    uint32_t f = r * r * (CURVE_THREE - (2U * r));
    return f >> CURVE_SHIFT;
}

/* 每拍相位增量：El < A/5 加速（9000→B）；中段恒为 B；El >= A-A/4 减速（B→4500）；
   El >= A 时固定 4500。相位越大，相位累加器越快满量程，步频越高。
   减速分支入口按原厂 0x0800238E..0x0800239A 核对：cmp (A-A/4), El; bhi 返回 B
   → El == A-A/4 这一拍已进入减速曲线。 */
static uint32_t motor_seg_delay(uint32_t A, uint32_t El, uint32_t B)
{
    uint32_t t5 = A / RAMP_UP_DIV;
    uint32_t t6 = A / RAMP_DOWN_DIV;

    if (El < t5)
    {
        return PHASE_RAMP_START + (((B - PHASE_RAMP_START) * phase_curve(El, t5)) >> 8);
    }
    if (El >= A)
    {
        return PHASE_RAMP_END;
    }
    if (El >= A - t6)
    {
        return PHASE_RAMP_END + (((B - PHASE_RAMP_END) * phase_curve(A - 1U - El, t6)) >> 8);
    }
    return B;
}

static void motor_start_pulse(void)
{
    HAL_GPIO_WritePin(GPIOA, STEP_PIN, GPIO_PIN_SET);
    g_pulse_ticks = STEP_PULSE_TICKS;
}

static void motor_pulse_pin_low(void)
{
    HAL_GPIO_WritePin(GPIOA, STEP_PIN, GPIO_PIN_RESET);
    g_pulse_ticks = 0;
}

/* 装载下一段：同档同向则段号循环前进；换档/换向/首次则从第 0 段开始。
   方向只在装段时写入 PA7，段中途不改变。档位 0 或 >6 视为停机。 */
static void motor_load_next_segment(void)
{
    uint8_t gear = g_ctrl_gear;
    uint8_t dir = g_ctrl_dir;

    if (gear == 0 || gear > MOTOR_GEAR_MAX)
    {
        g_motor_last_gear = 0;
        g_steps_left = 0;
        motor_pulse_pin_low();
        return;
    }

    const SegParam *table = &g_seg_param_tables[gear - MOTOR_GEAR_MIN];

    if (g_motor_last_gear == gear && g_motor_last_dir == dir)
    {
        g_seg_idx++;
        if (g_seg_idx >= table->segment_count)
        {
            g_seg_idx = 0;
        }
    }
    else
    {
        g_seg_idx = 0;
    }

    g_motor_last_gear = gear;
    g_motor_last_dir = dir;

    HAL_GPIO_WritePin(GPIOA, DIR_PIN, (g_motor_last_dir != 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    /* 原版这里读回 DIR 输出寄存器再写 HAL_GPIO_WritePin 的 PinState（等效于上面的三元判断） */

    g_steps_left = table->steps[g_seg_idx];
    g_seg_A = table->A[g_seg_idx];
    g_seg_B = table->B[g_seg_idx];
    g_seg_El = 0;
    g_phase_acc = 0;
}

void motor_gpio_input_init(void)
{
    motor_pulse_pin_low();                                 /* PA6=0 */
    HAL_GPIO_WritePin(GPIOA, DIR_PIN, GPIO_PIN_RESET);     /* PA7=0 */
    HAL_GPIO_WritePin(GPIOB, DRIVER_EN_PIN, GPIO_PIN_SET); /* PB0=1 */

    g_ctrl_gear = 0;
    g_ctrl_dir = 0;
    g_motor_last_gear = 0;
    g_motor_last_dir = 0;
    g_seg_idx = 0;
    g_steps_left = 0;
    g_seg_A = 0;
    g_seg_El = 0;
    g_seg_B = 0;
    g_phase_acc = 0;
    g_dwell_left = 0;

    HAL_Delay(DRIVER_EN_DELAY_MS);
    HAL_GPIO_WritePin(GPIOB, DRIVER_EN_PIN, GPIO_PIN_RESET);
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
    {
        Error_Handler();
    }
}

void motor_set_gear(uint8_t gear)
{
    if (gear > MOTOR_GEAR_MAX)
    {
        gear = 0;
    }
    g_ctrl_gear = gear;
}

void motor_set_direction(uint8_t dir)
{
    g_ctrl_dir = (dir != 0) ? 1 : 0;
}

/* TIM3 更新中断回调，每 25 µs 一次。由 stm32f1xx_it.c 的 TIM3_IRQHandler
   → HAL_TIM_IRQHandler → HAL_TIM_PeriodElapsedCallback 转发。 */
void motor_tick_isr_callback(void)
{
    /* 1. STEP 脉冲：高电平持续 1 拍后拉低 */
    if (g_pulse_ticks != 0)
    {
        g_pulse_ticks--;
        if (g_pulse_ticks == 0)
        {
            HAL_GPIO_WritePin(GPIOA, STEP_PIN, GPIO_PIN_RESET);
        }
    }

    /* 2. 段间停顿：倒数到 0 装载下一段，本次不再推进 */
    if (g_dwell_left != 0)
    {
        g_dwell_left--;
        if (g_dwell_left == 0)
        {
            motor_load_next_segment();
        }
        return;
    }

    /* 3. 停机态：持续轮询档位请求 */
    if (g_motor_last_gear == 0)
    {
        motor_load_next_segment();
        return;
    }

    /* 4. 相位累加：满量程且当前无脉冲时发一步 */
    if (g_steps_left != 0)
    {
        g_phase_acc += motor_seg_delay(g_seg_A, g_seg_El, g_seg_B);
        if (g_phase_acc >= PHASE_MOD && g_pulse_ticks == 0)
        {
            g_phase_acc -= PHASE_MOD;
            motor_start_pulse();
            g_steps_left--;
        }
    }

    /* 5. 本段计时；步数发完且段时长到 → 清相位，进入 4 s 停顿 */
    g_seg_El++;
    if (g_steps_left == 0 && g_seg_El >= g_seg_A)
    {
        g_phase_acc = 0;
        g_dwell_left = DWELL_TICKS;
    }
}

/* 原版在 HAL_TIM_PeriodElapsedCallback 里把 TIM3 更新事件转发给电机回调 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        motor_tick_isr_callback();
    }
}
