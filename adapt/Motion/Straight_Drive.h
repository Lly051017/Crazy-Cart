#if 0
/**
 * @file  Straight_Drive.h
 * @brief 麦克纳姆车精准直线定点行驶模块 — 接口声明
 *
 * ═══════════════════════════════════════════════════════════════
 *  架构选择说明: 级联(CASCADE) vs 并联(PARALLEL)
 * ═══════════════════════════════════════════════════════════════
 *
 *  ❌ 级联(CASCADE)模式 — 按轮独立位置环
 *  ─────────────────────────────────────
 *    每个轮子各自的编码器计数独立追踪目标40960。
 *    当小车发生横向漂移时：
 *      • 漂移使各轮编码器出现差异（麦克纳姆运动学造成）
 *      • 但"各轮独立追各自目标"无法区分"因前进产生的计数"
 *        与"因侧移产生的计数"
 *      • 因此无法将车修正回原直线路径
 *    适用：无横向扰动、路面摩擦均匀的简单直线
 *
 *  ✅ 并联(PARALLEL)模式 — 三轴分解控制 [推荐]
 *  ───────────────────────────────────────────
 *    利用麦克纳姆正运动学将编码器计数分解为三个正交分量：
 *
 *      前向位移 pos_vy = (L1 + R1 + L2 + R2) / 4
 *      横向位移 pos_vx = (-L1 + R1 + L2 - R2) / 4  ← 侧偏检测
 *      航向角度           由 IMU660RB 积分提供
 *
 *    三路并联控制器分别输出：
 *      vy  = 前向位置PID(target - pos_vy)   → 控制前进距离
 *      vx  = 横向位置PI(0 - pos_vx)         → 修正侧偏，回到原路径
 *      omega = 航向PID(ref - heading)        → 修正航向偏转
 *
 *    三路输出经麦克纳姆逆运动学合成各轮目标速度：
 *      L1 = vy - vx - omega
 *      R1 = vy + vx + omega
 *      L2 = vy + vx - omega
 *      R2 = vy - vx + omega
 *
 *    内环速度PID (CASCADE部分) 追踪这些合成目标速度。
 *
 *    关键性质：三轴正交，互不干扰
 *      改变 vy 不影响 pos_vx，改变 vx 不影响 pos_vy
 *      改变 omega 对 pos_vy 和 pos_vx 均无贡献
 *
 * ═══════════════════════════════════════════════════════════════
 *  完整调用流程
 * ═══════════════════════════════════════════════════════════════
 *
 *  // ── 系统初始化 ──
 *  Motor_Init();  Encoder_Init();  MyPWM_Init();
 *  Cascade_PID_Init();   // 内环速度PID初始化
 *  Init_IMU660RB();      // IMU校准 (约1秒, 小车必须静止)
 *  Straight_Drive_Init();
 *
 *  // ── 在A点启动 ──
 *  Straight_Drive_Start(40960, STRAIGHT_MODE_PARALLEL);   // 推荐并联模式
 *
 *  // ── 10ms控制任务中 ──
 *  void Motor_Task_ISR(void) {
 *      Straight_Drive_Update();   // 内部完成全部计算和驱动
 *  }
 *
 *  // ── 主循环检查 ──
 *  if (Straight_Drive_Is_Done()) {
 *      // 已精确到达B点
 *  }
 */

#ifndef STRAIGHT_DRIVE_H
#define STRAIGHT_DRIVE_H

#include "zf_common_headfile.h"

/* =====================================================================
 *  控制模式选择
 * ===================================================================== */
typedef enum {
    /**
     * 级联模式: 按轮独立位置环 (原始实现)
     * 每轮各自追踪相同的编码器目标计数。
     * 不具备横向漂移检测和修正能力。
     * 适用于路面均匀、无外部扰动场景。
     */
    STRAIGHT_MODE_CASCADE  = 0,

    /**
     * 并联模式: 三轴分解控制 [推荐]
     * 通过麦克纳姆正运动学将编码器分解为前向/横向/航向三分量，
     * 三路并联PID分别控制，逆运动学合成后驱动内环速度PID。
     * 能检测并修正横向漂移，确保小车始终沿直线路径行进。
     */
    STRAIGHT_MODE_PARALLEL = 1,
} StraightMode_t;

/* =====================================================================
 *  行驶方向枚举
 *
 *  编码器方向约定 (O型麦克纳姆正运动学):
 *    前向位移 pos_vy = (L1+R1+L2+R2)/4    ← 前进为正, 后退为负
 *    横向位移 pos_vx = (-L1+R1+L2-R2)/4   ← 右移为负, 左移为正
 *
 *  counts 参数始终为正整数 (距离大小), 方向由此枚举决定内部符号。
 * ===================================================================== */
typedef enum {
    STRAIGHT_DIR_FORWARD  = 0,  /**< 前进: fwd_pos → +counts, lat稳定在0 */
    STRAIGHT_DIR_BACKWARD = 1,  /**< 后退: fwd_pos → -counts, lat稳定在0 */
    STRAIGHT_DIR_RIGHT    = 2,  /**< 右移: lat_pos → -counts, fwd稳定在0 */
    STRAIGHT_DIR_LEFT     = 3,  /**< 左移: lat_pos → +counts, fwd稳定在0 */
} StraightDir_t;

/* =====================================================================
 *  并联模式 — 前向位置PID参数
 * ===================================================================== */
#define FWD_KP              0.15f    /**< 前向比例增益: 误差×0.15→速度目标(脉冲/周期)     */
#define FWD_KD              0.50f    /**< 前向微分增益: 阻尼误差变化率，抑制超调           */
#define FWD_KI              0.003f   /**< 前向积分增益: 仅在误差<FWD_I_RANGE时累积消静差   */
#define FWD_VY_MAX          250.0f   /**< 前向最大速度输出 (脉冲/周期)                     */
#define FWD_VY_MIN          8.0f     /**< 前向最小速度 (防止接近目标时失速停转)            */
#define FWD_I_RANGE         300      /**< 积分激活区: 仅 |error| < 此值时积分              */
#define FWD_DONE_COUNTS     25       /**< 到位死区: |前向误差| < 此值视为到达目标位置      */

/* =====================================================================
 *  并联模式 — 横向修正PI参数
 * ===================================================================== */
#define LAT_KP              0.35f    /**< 横向比例增益: 50计数侧偏→17.5速度修正           */
#define LAT_KI              0.012f   /**< 横向积分增益: 消除持续侧偏产生的稳态误差        */
#define LAT_VX_MAX          80.0f    /**< 横向最大修正速度 (脉冲/周期), 过大导致蛇形      */
#define LAT_I_LIMIT         200.0f   /**< 横向积分限幅                                    */

/* =====================================================================
 *  到位确认参数
 * ===================================================================== */
#define STRAIGHT_DONE_HOLD_CYCLES   5  /**< 连续此周期数前向误差<FWD_DONE_COUNTS才确认到达 */

/* =====================================================================
 *  状态机
 * ===================================================================== */
typedef enum {
    STRAIGHT_IDLE    = 0,  /**< 未启动                        */
    STRAIGHT_RUNNING = 1,  /**< 行进中                        */
    STRAIGHT_DONE    = 2,  /**< 已到达目标位置, 电机已停止    */
} StraightState_t;

/* =====================================================================
 *  诊断信息结构体
 * ===================================================================== */
typedef struct {
    StraightMode_t  mode;           /**< 当前控制模式                     */
    StraightState_t state;          /**< 状态机状态                       */
    int32           target_counts;  /**< 目标编码器计数                   */
    int32           fwd_pos;        /**< 当前前向位置 (编码器平均)        */
    int32           lat_pos;        /**< 当前横向偏移 (麦克纳姆正运动学)  */
    float           fwd_error;      /**< 前向误差 (counts)               */
    float           lat_error;      /**< 横向误差 (counts)               */
    float           vy;             /**< 前向速度指令 (pulses/cycle)     */
    float           vx;             /**< 横向修正指令 (pulses/cycle)     */
    float           omega;          /**< 航向修正指令 (pulses/cycle)     */
    uint8           done_hold_count;/**< 到位确认计数                     */
} StraightDriveInfo_t;

/* =====================================================================
 *  公开接口
 * ===================================================================== */

/**
 * @brief  初始化模块, 上电调用一次
 * 在 Cascade_PID_Init() 和 Init_IMU660RB() 之后调用
 */
void Straight_Drive_Init(void);

/**
 * @brief  启动直线行驶（前进专用，向后兼容）
 * @param target_counts  目标编码器累计脉冲数 (例: 40960), 始终正值
 * @param mode           控制模式: STRAIGHT_MODE_CASCADE 或 STRAIGHT_MODE_PARALLEL
 *
 * 等价于 Straight_Drive_Start_Dir(target_counts, STRAIGHT_DIR_FORWARD, mode)
 */
void Straight_Drive_Start(int32 target_counts, StraightMode_t mode);

/**
 * @brief  启动指定方向的直线定点行驶（四方向通用接口）
 *
 * @param counts  行驶距离对应的编码器计数 (始终为正整数)
 * @param dir     行驶方向: FORWARD / BACKWARD / RIGHT / LEFT
 * @param mode    控制模式: 推荐 STRAIGHT_MODE_PARALLEL
 *
 * 方向与目标轴的映射:
 *   FORWARD:  fwd_pos 追踪 +counts, lat_pos 稳定在 0
 *   BACKWARD: fwd_pos 追踪 -counts, lat_pos 稳定在 0
 *   RIGHT:    lat_pos 追踪 -counts, fwd_pos 稳定在 0
 *   LEFT:     lat_pos 追踪 +counts, fwd_pos 稳定在 0
 *
 * 三轴正交性保证: fwd_pos 变化不影响 lat_pos，反之亦然。
 * 因此横向移动时 fwd 稳定器有效防止前后漂移。
 *
 * 调用前提: Init_IMU660RB() 和 Cascade_PID_Init() 已完成, 小车静止
 */
void Straight_Drive_Start_Dir(int32 counts, StraightDir_t dir, StraightMode_t mode);

/**
 * @brief  控制周期更新函数, 在10ms定时中断中调用
 * 内部自动完成: 编码器读取→IMU更新→PID计算→电机驱动→到位检测
 */
void Straight_Drive_Update(void);

/**
 * @brief  查询是否已到达目标位置
 * @return 1=已到达并停车, 0=未到达
 */
uint8 Straight_Drive_Is_Done(void);

/**
 * @brief  获取当前状态机状态
 */
StraightState_t Straight_Drive_Get_State(void);

/**
 * @brief  获取完整诊断信息 (调试用)
 */
void Straight_Drive_Get_Info(StraightDriveInfo_t *info);

#endif /* STRAIGHT_DRIVE_H */
#endif /* 0 */