/**
 * @file  SBF_Car_Interface.c
 * @brief SBF 路径规划算法 → 小车运动控制底层 桥接层实现
 * @author RT1064
 * @date  2026
 *
 * 详见 SBF_Car_Interface.h 头文件注释。
 */

#include "SBF_Car_Interface.h"
#include "SBF.h"
#include "PID.h"
#include "Fuzzy_Pid.h"
#include "IMU660RB.h"
#include "Motor.h"
#include "wifi.h"            /* wifi_printf + transitively debug_config.h (DEBUG_PRINTF) */
#include "FreeRTOS.h"
#include "task.h"
#include "zf_common_headfile.h"

#include <stdio.h>
#include <stdarg.h>

/* ================================================================
 *  SECTION A: 配置 & 常量
 * ================================================================ */

static SBF_Config g_config = SBF_CONFIG_DEFAULT;

/**
 * @brief 麦克纳姆轮运动学符号映射表
 * s_mecanumSign[dir][wheel]: wheel 0=L1, 1=L2, 2=R1, 3=R2
 *
 * 前进: 四轮正转 {+1,+1,+1,+1}    后退: 四轮反转 {-1,-1,-1,-1}
 * 左移: L1反,L2正,R1正,R2反 {-1,+1,+1,-1}
 * 右移: L1正,L2反,R1反,R2正 {+1,-1,-1,+1}
 */
static const int8_t s_mecanumSign[4][4] = {
    /* DIR_UP    */ { 1,  1,  1,  1},
    /* DIR_DOWN  */ {-1, -1, -1, -1},
    /* DIR_LEFT  */ {-1,  1,  1, -1},
    /* DIR_RIGHT */ { 1, -1, -1,  1}
};

/**
 * @brief 栅格方向 → 机体方向 换算表: s_gridToBody[车头朝向][栅格方向]
 *
 * s_mecanumSign 描述的是"机体系"四个平移基元(前/后/左/右平移)。
 * 只有当物理车头 = 网格上方(DIR_UP)时, 栅格方向才与机体方向恒等。
 * 车头被 Turn_180 / Face_Target 转到其它方向后, 必须先把"栅格方向"
 * 换算成"机体方向"再查 s_mecanumSign, 否则命令与实际运动镜像/旋转
 * (旧 bug: 掉头后 WiFi 打印左移、实际右移的根因)。
 *
 * 推导基准: 车头UP 时 机体左平移 = 栅格LEFT。
 */
static const Direction s_gridToBody[4][4] = {
    /* 栅格方向:      UP         DOWN       LEFT       RIGHT   */
    /* 车头UP    */ { DIR_UP,    DIR_DOWN,  DIR_LEFT,  DIR_RIGHT },
    /* 车头DOWN  */ { DIR_DOWN,  DIR_UP,    DIR_RIGHT, DIR_LEFT  },
    /* 车头LEFT  */ { DIR_RIGHT, DIR_LEFT,  DIR_UP,    DIR_DOWN  },
    /* 车头RIGHT */ { DIR_LEFT,  DIR_RIGHT, DIR_DOWN,  DIR_UP    },
};

/** @brief 栅格方向 → 机体方向(按当前物理车头 nose 换算) */
static Direction GridDirToBodyDir(Direction gridDir, Direction nose)
{
    if (gridDir > DIR_RIGHT || nose > DIR_RIGHT) return gridDir;
    return s_gridToBody[nose][gridDir];
}

void SBF_SetConfig(const SBF_Config *cfg)
{
    if (cfg != NULL) {
        g_config = *cfg;
    } else {
        SBF_Config def = SBF_CONFIG_DEFAULT;
        g_config = def;
    }
}

SBF_Config SBF_GetConfig(void) { return g_config; }

void SBF_SetBombEnabled(uint8_t on) { g_config.bombEnabled = on ? 1u : 0u; }

/* ================================================================
 *  SECTION B: 日志系统
 *
 *  日志输出由 debug_config.h 的 DEBUG_MODE 宏控制:
 *    DEBUG_MODE_SERIAL → 串口 printf
 *    DEBUG_MODE_WIFI   → WiFi TCP
 *    DEBUG_MODE_OFF    → 关闭
 * ================================================================ */

static void Log(uint8_t level, const char *fmt, ...)
{
    if (level > g_config.logLevel) return;
    char buf[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    DEBUG_PRINTF("%s", buf);
}

/* ================================================================
 *  SECTION C: 内部状态
 * ================================================================ */

static SBF_MoveState_t s_moveState      = SBF_MOVE_IDLE;
static SBF_Phase_t     s_phase          = SBF_PHASE_IDLE;
static SBF_Error_t     s_lastError      = SBF_OK;
static volatile uint8_t s_abortFlag     = 0;
static SokobanPlan     s_plan;
static uint8_t         s_planCached     = 0;
static uint8_t         s_runtimeGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static GridPos         s_carPos;
static Direction       s_currentHeading = DIR_UP;   /* 物理车头朝向: 仅 Turn_180/Face_Target 改变,
                                                     * 平移(含后退/侧移)不改变 —— 航向锁定底盘 */
static uint8_t         s_lastMoveDir    = SBF_DIR_ANY; /* 最近一次移动方向: 仅作 BFS 直行偏好, 非车头 */
static uint8_t         s_gridW = GRID_WIDTH_MAX;
static uint8_t         s_gridH = GRID_HEIGHT_MAX;

/* 本地 BFS 队列 */
static GridPos s_localBfsQ[GRID_WIDTH_MAX * GRID_HEIGHT_MAX];

/* ── 大型工作缓冲区（静态, 不占任务栈）──
 * 以下缓冲区仅在规划/演示阶段被 Sokoban_Task 单线程串行使用,
 * Motor_Task 的 SBF_GridMove_Update 不会触碰, 无并发冲突。
 * 转为静态后 Sokoban_Task 的栈需求大幅下降, 栈尺寸可显著缩小。 */
static uint8_t s_walkGridBuf[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];  /* BFS 行走地图(箱子=障碍) */
static uint8_t s_simGridBuf[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];   /* 预计算用模拟网格 */
static uint8_t s_demoGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];     /* Demo 关卡地图(各 Demo 复用) */

/* ── 运动段队列（预计算 + 连续执行，消除卡顿）── */
static SBF_MotionSegment s_motionQueue[SBF_MAX_SEGMENTS];   /* 运动段数据 */
static uint16_t s_motionCount          = 0;   /* 队列总段数 */
static uint16_t s_motionIndex          = 0;   /* 当前执行到的段索引 */
static int32_t  s_segmentDelta[SBF_MAX_SEGMENTS][4];        /* 每段四轮相对位移(每段停车清零后从0计) */
static int16_t  s_segmentStartXQ8[SBF_MAX_SEGMENTS];         /* 路径段起点中心, Q8网格坐标 */
static int16_t  s_segmentStartYQ8[SBF_MAX_SEGMENTS];
static uint8_t  s_queueActive          = 0;   /* 1=队列自动推进 / 0=单段模式 */

/* ── step7 视觉闭环 ──
 * 只修正当前路径段的横向误差；纵向仍由编码器位置环完成。
 * 这样视觉不会改变 SBF 的路径拓扑，也不会因帧抖动跳过/倒退队列。 */
#define SBF_VISION_MIN_QUALITY       200u  /* 仅接受 step7 双色车标完整检测 */
#define SBF_VISION_DEADBAND_Q8        20   /* 0.078格内不修正 */
#define SBF_VISION_MAX_ERROR_Q8      141   /* 超过0.55格视为误检/跳变 */
#define SBF_VISION_MAX_CORR_Q8        90   /* 单段横向目标最多修正0.35格 */
#define SBF_VISION_ALONG_MARGIN_Q8   192   /* 允许位姿超出段端点0.75格 */
#define SBF_VISION_TIMEOUT_TICKS     pdMS_TO_TICKS(350)

extern Fuzzy_PD_Controller pd_L1, pd_L2, pd_R1, pd_R2;

static volatile int16_t    s_visionPoseXQ8 = 0;
static volatile int16_t    s_visionPoseYQ8 = 0;
static volatile uint8_t    s_visionPoseHeading = 0xFF;
static volatile uint8_t    s_visionPoseQuality = 0;
static volatile TickType_t s_visionPoseTick = 0;
static volatile uint32_t   s_visionPoseSeq = 0;
static uint32_t            s_visionLastPoseSeq = 0;
static int16_t             s_visionFilteredErrorQ8 = 0;
static SBF_VisionStatus    s_visionStatus;

/* ================================================================
 *  SECTION D: 网格管理
 * ================================================================ */

/**
 * @brief 初始化运行时网格 — 从源地图深拷贝
 */
static void RuntimeGrid_Init(uint8_t src[GRID_WIDTH_MAX][GRID_HEIGHT_MAX])
{
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++)
        for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++)
            s_runtimeGrid[x][y] = src[x][y];
}

/**
 * @brief 运行时网格: 移动箱子到新位置
 *
 * 箱子原位置清空 → 新位置设为 GRID_BOX。
 * 用于普通推动（非送达）。
 */
static void RuntimeGrid_MoveBox(GridPos from, GridPos to)
{
    s_runtimeGrid[from.x][from.y] = GRID_EMPTY;
    s_runtimeGrid[to.x][to.y]     = GRID_BOX;
}

/**
 * @brief 运行时网格: 箱子送达目的地（消失）
 *
 * 箱子原位置 + 目的地格均清空为 GRID_EMPTY。
 * 箱子已送达，不再占用格子。
 */
static void RuntimeGrid_DeliverBox(GridPos boxFrom, GridPos boxTo)
{
    s_runtimeGrid[boxFrom.x][boxFrom.y] = GRID_EMPTY;
    s_runtimeGrid[boxTo.x][boxTo.y]     = GRID_EMPTY;
}

/**
 * @brief 运行时网格: 移动炸弹到新位置(普通推动, 同 MoveBox 但写 GRID_BOMB)
 */
static void RuntimeGrid_MoveBomb(GridPos from, GridPos to)
{
    s_runtimeGrid[from.x][from.y] = GRID_EMPTY;
    s_runtimeGrid[to.x][to.y]     = GRID_BOMB;
}

/**
 * @brief 运行时网格: 炸弹引爆 —— 炸弹原位置置空 + 以 center 为心 3×3 内的墙清成空地
 * @param from   炸弹引爆前所在格(被推进墙前的最后一格)
 * @param center 引爆中心(被撞墙格)
 */
static void RuntimeGrid_DetonateBomb(GridPos from, GridPos center)
{
    s_runtimeGrid[from.x][from.y] = GRID_EMPTY;
    for (int dy = -SBF_BOMB_RADIUS; dy <= SBF_BOMB_RADIUS; dy++) {
        for (int dx = -SBF_BOMB_RADIUS; dx <= SBF_BOMB_RADIUS; dx++) {
            GridPos p = { (int8_t)(center.x + dx), (int8_t)(center.y + dy) };
            if (!SBF_IsValidPos(p, s_gridW, s_gridH)) continue;
            if (s_runtimeGrid[p.x][p.y] == GRID_OBSTACLE)
                s_runtimeGrid[p.x][p.y] = GRID_EMPTY;
        }
    }
}

/**
 * @brief 判断格子是否可行走
 *
 * 可行走的条件: 格子在边界内，且为 GRID_EMPTY 或 GRID_TARGET。
 * 注意: GRID_TARGET（目的地）对小车来说也是可通行的。
 */
static uint8_t IsCellWalkable(GridPos p)
{
    if (!SBF_IsValidPos(p, s_gridW, s_gridH)) return 0;
    uint8_t cell = s_runtimeGrid[p.x][p.y];
    return (cell == GRID_EMPTY || cell == GRID_TARGET);
}

/**
 * @brief 构建 BFS 行走地图: 将所有 GRID_BOX 标为 GRID_OBSTACLE
 */
/**
 * @brief 构建 BFS 行走地图 — 将所有箱子视为障碍物
 *
 * 小车行走时不能穿过箱子所在格子，因此将运行时网格中所有 GRID_BOX
 * 替换为 GRID_OBSTACLE，其余格子保持不变。
 *
 * @param[out] walkGrid 输出的行走地图，箱子格=障碍物
 */
static void BuildWalkGrid(uint8_t walkGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX])
{
    for (uint8_t x = 0; x < s_gridW; x++)
        for (uint8_t y = 0; y < s_gridH; y++) {
            uint8_t c = s_runtimeGrid[x][y];
            walkGrid[x][y] = (c == GRID_BOX || c == GRID_BOMB)   /* 箱子/炸弹都不可穿 */
                           ? GRID_OBSTACLE : c;
        }
}

/**
 * @brief BFS 寻找离小车最近的、与 target 相邻的可通行格（关卡二识别用）
 */
static uint8_t FindNearestAdjacentCell(GridPos target, GridPos *adj)
{
    uint8_t (*walkGrid)[GRID_HEIGHT_MAX] = s_walkGridBuf;   /* 静态缓冲, 不占任务栈 */
    BuildWalkGrid(walkGrid);

    if (!SBF_IsValidPos(s_carPos, s_gridW, s_gridH)) return 0;
    if (walkGrid[s_carPos.x][s_carPos.y] == GRID_OBSTACLE) return 0;

    uint16_t head = 0, tail = 0;
    static uint8_t s_visited[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
    for (uint8_t x = 0; x < s_gridW; x++)
        for (uint8_t y = 0; y < s_gridH; y++)
            s_visited[x][y] = 0;

    s_localBfsQ[tail++] = s_carPos;
    s_visited[s_carPos.x][s_carPos.y] = 1;

    while (head < tail) {
        GridPos cur = s_localBfsQ[head++];
        for (uint8_t d = 0; d < 4; d++) {
            GridPos nb = {cur.x + SBF_DirOffset[d].x,
                          cur.y + SBF_DirOffset[d].y};
            if (nb.x == target.x && nb.y == target.y) {
                *adj = cur;
                return 1;
            }
        }
        for (uint8_t d = 0; d < 4; d++) {
            GridPos nb = {cur.x + SBF_DirOffset[d].x,
                          cur.y + SBF_DirOffset[d].y};
            if (!SBF_IsValidPos(nb, s_gridW, s_gridH)) continue;
            if (walkGrid[nb.x][nb.y] == GRID_OBSTACLE) continue;
            if (s_visited[nb.x][nb.y]) continue;
            s_visited[nb.x][nb.y] = 1;
            s_localBfsQ[tail++] = nb;
        }
    }
    return 0;
}

/* ================================================================
 *  SECTION E: 运动控制
 *
 *  单段模式: GridMove_Start(dir,cells) + GridMove_Wait()
 *            用于 WalkTo 和识别阶段。
 *  队列模式: 预计算全部段 → MotionQueue_Build/Begin → 自动推进
 *            用于 ExecutePushSequence，每段停车清零编码器 + 设相对目标。
 * ================================================================ */

/**
 * @brief 单段模式阻塞等待（内部封装）
 *
 * 轮询 s_moveState，阻塞直到当前段完成。
 * 仅在单段模式（WalkTo / ExecuteSinglePush）中使用。
 */
static void GridMove_Wait(void) { SBF_GridMove_Wait(); }

/**
 * @brief 更新小车逻辑坐标（用于路径规划跟踪）
 *
 * 根据运动方向和格数推算小车在网格中的新位置。
 * 注意: 此函数仅更新逻辑坐标，不触发物理移动。
 */
static void UpdateCarPos(Direction dir, uint8_t cells)
{
    s_carPos.x += SBF_DirOffset[dir].x * (int8_t)cells;
    s_carPos.y += SBF_DirOffset[dir].y * (int8_t)cells;
}

/* ── 单段模式 ── */

/**
 * @brief 启动 N 格网格移动（单段模式）
 *
 * 直接调用已验证的 Car_Forward/Backward/Left/Right 接口，
 * 内部走 Mecanum_Move → Cascade_PID_Set_Target 位置串级闭环。
 *
 * 参数 dir 为【栅格方向】; 先按当前物理车头 s_currentHeading 换算成
 * 【机体方向】再选平移基元, 车头任意朝向下运动都正确:
 *   机体UP → Car_Forward   机体DOWN → Car_Backward
 *   机体LEFT → Car_Left    机体RIGHT → Car_Right
 * (默认发车车头=网格UP 时即恒等映射, 与 s_mecanumSign / 设计文档一致;
 *  旧版此处硬编码车头=RIGHT, 与队列模式的车头=UP 约定矛盾, 已修正)
 */
static void GridMove_Start(Direction dir, uint8_t cells)
{
    if (dir > DIR_RIGHT || cells == 0) return;
    int32_t dist = (int32_t)cells * g_config.gridCellPulses;

    Cascade_PID_Clear_Position(0xFF);

    switch (GridDirToBodyDir(dir, s_currentHeading)) {
        case DIR_UP:    Car_Forward(dist);  break;
        case DIR_DOWN:  Car_Backward(dist); break;
        case DIR_LEFT:  Car_Left(dist);     break;
        case DIR_RIGHT: Car_Right(dist);    break;
        default: return;
    }

    s_queueActive = 0;
    s_moveState   = SBF_MOVE_RUNNING;
    Log(2, "[SBF] GridMove_Start: dir=%s cells=%d dist=%ld\r\n",
        SBF_HeadingName(dir), cells, (long)dist);
}

/* ── 队列模式（连续执行）── */

static int16_t Vision_ClampQ8(int16_t v, int16_t a, int16_t b)
{
    int16_t lo = (a < b) ? a : b;
    int16_t hi = (a > b) ? a : b;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int16_t Vision_AbsQ8(int16_t v)
{
    return (v < 0) ? (int16_t)-v : v;
}

/** 直接微调外环目标，不重置模糊PD/速度PID历史。 */
static void Vision_ApplyCorrectionPulses(uint16_t segmentIndex, int32_t corrPulses)
{
    const SBF_MotionSegment *seg = &s_motionQueue[segmentIndex];
    Direction correctionDir = (seg->dir == DIR_UP || seg->dir == DIR_DOWN)
                            ? DIR_RIGHT : DIR_DOWN;
    /* 修正方向是栅格系的, 与运动段一样须换算到机体系再查 s_mecanumSign */
    Direction corrBody = GridDirToBodyDir(correctionDir, s_currentHeading);

    pd_L1.target_position = s_segmentDelta[segmentIndex][0] +
                            (int32_t)s_mecanumSign[corrBody][0] * corrPulses;
    pd_L2.target_position = s_segmentDelta[segmentIndex][1] +
                            (int32_t)s_mecanumSign[corrBody][1] * corrPulses;
    pd_R1.target_position = s_segmentDelta[segmentIndex][2] +
                            (int32_t)s_mecanumSign[corrBody][2] * corrPulses;
    pd_R2.target_position = s_segmentDelta[segmentIndex][3] +
                            (int32_t)s_mecanumSign[corrBody][3] * corrPulses;
}

static void Vision_ResetSegmentCorrection(void)
{
    s_visionFilteredErrorQ8 = 0;
    s_visionLastPoseSeq = s_visionPoseSeq;
    s_visionStatus.crossTrackErrorQ8 = 0;
    s_visionStatus.correctionPulses = 0;
    s_visionStatus.poseValid = 0;
}

static void Vision_ResetRunStatus(void)
{
    uint8_t enabled = s_visionStatus.enabled;
    s_visionStatus.enabled = enabled;
    s_visionStatus.poseValid = 0;
    s_visionStatus.poseCount = 0;
    s_visionStatus.appliedCount = 0;
    s_visionStatus.rejectedCount = 0;
    s_visionStatus.measuredXQ8 = 0;
    s_visionStatus.measuredYQ8 = 0;
    s_visionStatus.pathXQ8 = 0;
    s_visionStatus.pathYQ8 = 0;
    s_visionStatus.crossTrackErrorQ8 = 0;
    s_visionStatus.correctionPulses = 0;
    s_visionFilteredErrorQ8 = 0;
    s_visionLastPoseSeq = s_visionPoseSeq;
}

static void Vision_ClearAppliedCorrection(void)
{
    s_visionFilteredErrorQ8 = 0;
    s_visionStatus.correctionPulses = 0;
    if (s_queueActive && s_motionIndex < s_motionCount)
        Vision_ApplyCorrectionPulses(s_motionIndex, 0);
}

void SBF_VisionClosedLoop_Enable(uint8_t on)
{
    s_visionStatus.enabled = on ? 1u : 0u;
    if (!on) Vision_ResetSegmentCorrection();
}

void SBF_VisionPose_Update(int16_t x_q8, int16_t y_q8,
                           uint8_t heading, uint8_t quality)
{
    /* 发布顺序: 先写数据，最后递增序号；Motor_Task 以序号做一致性快照。 */
    s_visionPoseXQ8 = x_q8;
    s_visionPoseYQ8 = y_q8;
    s_visionPoseHeading = heading;
    s_visionPoseQuality = quality;
    s_visionPoseTick = xTaskGetTickCount();
    s_visionPoseSeq++;
    s_visionStatus.poseCount++;
}

SBF_VisionStatus SBF_VisionClosedLoop_GetStatus(void)
{
    return s_visionStatus;
}

/**
 * 将视觉位置投影到当前 SBF 路径段，只取垂直于路径的横向误差。
 * 合法误差经低通后换算成编码器脉冲，叠加到当前段四轮目标。
 */
static void Vision_ClosedLoopUpdate(void)
{
    uint32_t seq1, seq2;
    int16_t xQ8, yQ8;
    uint8_t quality;
    TickType_t poseTick;

    if (!s_visionStatus.enabled || !s_queueActive ||
        s_motionIndex >= s_motionCount || IMU660RB_Is_Rotating())
        return;

    seq1 = s_visionPoseSeq;
    if (seq1 == s_visionLastPoseSeq)
    {
        /* 视觉断流后撤销旧校正，编码器仍继续完成原 SBF 路径段。 */
        if (s_visionStatus.correctionPulses != 0 &&
            (TickType_t)(xTaskGetTickCount() - s_visionPoseTick) > SBF_VISION_TIMEOUT_TICKS)
        {
            s_visionStatus.poseValid = 0;
            Vision_ClearAppliedCorrection();
        }
        return;
    }

    /* 若视觉任务恰在写下一帧，重读直到序号稳定。 */
    do {
        seq1 = s_visionPoseSeq;
        xQ8 = s_visionPoseXQ8;
        yQ8 = s_visionPoseYQ8;
        quality = s_visionPoseQuality;
        poseTick = s_visionPoseTick;
        seq2 = s_visionPoseSeq;
    } while (seq1 != seq2);
    s_visionLastPoseSeq = seq1;

    s_visionStatus.measuredXQ8 = xQ8;
    s_visionStatus.measuredYQ8 = yQ8;

    if (quality < SBF_VISION_MIN_QUALITY ||
        (TickType_t)(xTaskGetTickCount() - poseTick) > SBF_VISION_TIMEOUT_TICKS)
    {
        s_visionStatus.poseValid = 0;
        s_visionStatus.rejectedCount++;
        Vision_ClearAppliedCorrection();
        return;
    }

    {
        const SBF_MotionSegment *seg = &s_motionQueue[s_motionIndex];
        int16_t startX = s_segmentStartXQ8[s_motionIndex];
        int16_t startY = s_segmentStartYQ8[s_motionIndex];
        int16_t endX = (int16_t)(startX +
            (int16_t)SBF_DirOffset[seg->dir].x * (int16_t)seg->cells * 256);
        int16_t endY = (int16_t)(startY +
            (int16_t)SBF_DirOffset[seg->dir].y * (int16_t)seg->cells * 256);
        int16_t errorQ8;
        int16_t along, alongLo, alongHi;

        if (seg->dir == DIR_UP || seg->dir == DIR_DOWN)
        {
            s_visionStatus.pathXQ8 = startX;
            s_visionStatus.pathYQ8 = Vision_ClampQ8(yQ8, startY, endY);
            errorQ8 = (int16_t)(startX - xQ8);  /* 正值 => 应向右修正 */
            along = yQ8;
            alongLo = (startY < endY) ? startY : endY;
            alongHi = (startY > endY) ? startY : endY;
        }
        else
        {
            s_visionStatus.pathXQ8 = Vision_ClampQ8(xQ8, startX, endX);
            s_visionStatus.pathYQ8 = startY;
            errorQ8 = (int16_t)(startY - yQ8);  /* 正值 => 应向下修正 */
            along = xQ8;
            alongLo = (startX < endX) ? startX : endX;
            alongHi = (startX > endX) ? startX : endX;
        }

        s_visionStatus.crossTrackErrorQ8 = errorQ8;

        /* 位姿不在当前段附近或横向跳变过大：拒绝，不追逐误检。 */
        if (along < (int16_t)(alongLo - SBF_VISION_ALONG_MARGIN_Q8) ||
            along > (int16_t)(alongHi + SBF_VISION_ALONG_MARGIN_Q8) ||
            Vision_AbsQ8(errorQ8) > SBF_VISION_MAX_ERROR_Q8)
        {
            s_visionStatus.poseValid = 0;
            s_visionStatus.rejectedCount++;
            Vision_ClearAppliedCorrection();
            return;
        }

        s_visionStatus.poseValid = 1;
        if (Vision_AbsQ8(errorQ8) <= SBF_VISION_DEADBAND_Q8)
            errorQ8 = 0;
        if (errorQ8 > SBF_VISION_MAX_CORR_Q8) errorQ8 = SBF_VISION_MAX_CORR_Q8;
        if (errorQ8 < -SBF_VISION_MAX_CORR_Q8) errorQ8 = -SBF_VISION_MAX_CORR_Q8;

        /* 一阶低通: 新值占1/4，抑制像素噪声造成的目标抖动。 */
        s_visionFilteredErrorQ8 = (int16_t)(
            ((int32_t)s_visionFilteredErrorQ8 * 3 + errorQ8) / 4);
        s_visionStatus.correctionPulses =
            ((int32_t)s_visionFilteredErrorQ8 * g_config.gridCellPulses) / 256;
        Vision_ApplyCorrectionPulses(s_motionIndex,
                                     s_visionStatus.correctionPulses);
        s_visionStatus.appliedCount++;
    }
}

/**
 * @brief 预计算运动队列 — 将每段转为四轮相对位移目标
 *
 * 设计思路（每段停车清零）:
 *   每段完成停稳后清零编码器, 下一段以"相对当前位置的位移"为目标重新出发。
 *   队列中相邻段恒为换向(同向直线已在 CompressPath/AppendPathToQueue 合并),
 *   换向处小车本就要停, 故清零不额外引入停顿; 且段间 180° 掉头后的清零
 *   与相对目标天然一致, 不再有"累计绝对目标 vs 掉头清零"的失配。
 *   代价: 本段残差不再被下一段绝对目标自动纠正, 可能逐段累积漂移。
 *
 * 以 {UP,2} {RIGHT,2} {DOWN,2} {LEFT,2} 为例(每段从0计的相对位移):
 *   段1 UP   : delta = [+2,+2,+2,+2]
 *   段2 RIGHT: delta = [+2,-2,-2,+2]
 *   段3 DOWN : delta = [-2,-2,-2,-2]
 *   段4 LEFT : delta = [-2,+2,+2,-2]
 *
 * @param segments     压缩后的运动段序列
 * @param count        段数
 * @param startHeading 队列启动时的物理车头朝向(整队位移按它换算到机体系;
 *                     队列执行期间不再旋转, 传 s_currentHeading 即可)
 */
static void MotionQueue_Build(const SBF_MotionSegment *segments, uint16_t count,
                              Direction startHeading)
{
    s_motionCount = count;
    s_motionIndex = 0;
    for (uint16_t i = 0; i < count; i++)
        s_motionQueue[i] = segments[i];

    /* ── 段间不再自动掉头 ──
     * 本底盘是"O型麦轮 + 航向锁定": 平移不改变车头, 任意栅格方向都能
     * 直接用四个平移基元走(反向段=后退), 根本无需原地旋转。
     * 旧逻辑用"假想车头 = 上一段运动方向"判定掉头, 有两个致命错误:
     *   ① 假想车头与物理车头脱节(平移并不会转车头), 使得"送达后原路
     *      退出"(下一段与推动方向相反)被误判为需要掉头 —— 即 map4
     *      推完第 3 箱后突然旋转 180° 的来源;
     *   ② 掉头后 s_segmentDelta 仍按"车头=UP"的栅格系查表, 机体系
     *      翻转导致后续所有平移镜像(打印左移/实际右移), 且触发掉头的
     *      那一段本身也走反。
     * 现在: 位移按【队列启动时的物理车头 startHeading】换算到机体系
     * 一次(队列执行期间车头不再变化, 故整队共用同一换算)。 */
    Direction nose = (startHeading <= DIR_RIGHT) ? startHeading : DIR_UP;
    GridPos simPos = s_carPos;

    for (uint16_t i = 0; i < count; i++) {
        Direction dir  = segments[i].dir;
        Direction body = GridDirToBodyDir(dir, nose);
        int32_t dist = (int32_t)segments[i].cells * g_config.gridCellPulses;

        /* 本段四轮相对位移: s_mecanumSign[机体方向][wheel] * 距离 (不累加) */
        for (uint8_t w = 0; w < 4; w++)
            s_segmentDelta[i][w] = (int32_t)s_mecanumSign[body][w] * dist;

        s_segmentStartXQ8[i] = (int16_t)((int16_t)simPos.x * 256 + 128);
        s_segmentStartYQ8[i] = (int16_t)((int16_t)simPos.y * 256 + 128);
        simPos.x += SBF_DirOffset[dir].x * (int8_t)segments[i].cells;
        simPos.y += SBF_DirOffset[dir].y * (int8_t)segments[i].cells;
    }
    Log(1, "[SBF] 运动队列已构建: %d 段\r\n", count);
}

/** @brief 启动队列第一段 */
static void MotionQueue_Begin(void)
{
    Cascade_PID_Clear_Position(0xFF);
    Cascade_PID_Set_Target(CASCADE_CH_L1, s_segmentDelta[0][0]);
    Cascade_PID_Set_Target(CASCADE_CH_L2, s_segmentDelta[0][1]);
    Cascade_PID_Set_Target(CASCADE_CH_R1, s_segmentDelta[0][2]);
    Cascade_PID_Set_Target(CASCADE_CH_R2, s_segmentDelta[0][3]);

    s_motionIndex = 0;
    s_queueActive = 1;
    s_moveState   = SBF_MOVE_RUNNING;
    Vision_ResetSegmentCorrection();
    Log(1, "[SBF] 运动队列开始: 段 1/%d dir=%s\r\n",
        s_motionCount, SBF_HeadingName(s_motionQueue[0].dir));
}

/* ── 公共接口 ── */

SBF_MoveState_t SBF_GridMove_Get_State(void) { return s_moveState; }
uint8_t SBF_GridMove_Is_Done(void) { return (s_moveState == SBF_MOVE_DONE) ? 1u : 0u; }

/* ── 到位判据（含停稳兜底）──
 *
 * 小车只跑轨迹（无实体箱子负载）。严格判据"四轮 Fuzzy 死区 db_active 同时为真"
 * 在空载到位时偶发失败: 车停在硬死区 (±FUZZY_DB_ENTER=40 脉冲) 外一点点,
 * 电机因静摩擦 / PWM 死区再也动不了, 该轮 db_active 永不置位 → 段永不完成 → 卡死
 * (这正是卡在"段 5"的现象)。
 *
 * 兜底判据: 四轮位置误差都进入更松的 SBF_SETTLE_TOL_PULSES 容差, 并连续保持
 * SBF_SETTLE_CYCLES 周期 → 认为已停稳到位, 推进下一段路径。
 * 运动队列改为"每段停车清零 + 相对目标": 下一段以清零后的当前位置为零点出发,
 * 故本段残差不再被绝对目标自动纠正, 可能逐段累积漂移(容差越松漂移越大)。
 * 判定纯逻辑比较, 不发 WiFi, 不影响 Motor_Task 时序。
 */
#define SBF_SETTLE_TOL_PULSES   200   /* 停稳容差: 3×硬死区(40), 约5%格(2349脉冲/格) */
#define SBF_SETTLE_CYCLES       6    /* 需连续保持周期数(Motor_Task 10ms): 300ms *///4最快

static uint16_t s_nearCount = 0;      /* 四轮均在松容差内的连续周期计数 */

/**
 * @brief 四轮接近检测 — 四轮位置误差是否都已进入停稳容差
 *
 * 供两处使用:
 *   ① SBF_GridMove_Update 据此冻结/恢复航向修正(Heading_Suppress),
 *      防止 omega 持续微调四轮、反复打断停稳计数;
 *   ② SegmentReached 的兜底判据(同一结果传入, 保证两者一致)。
 */
static uint8_t AllWheelsNear(void)
{
    const uint8_t ch[4] = {CASCADE_CH_L1, CASCADE_CH_L2,
                           CASCADE_CH_R1, CASCADE_CH_R2};
    for (uint8_t i = 0; i < 4; i++) {
        int32_t e = (int32_t)Fuzzy_PID_Get_Error(ch[i]);
        if (e < 0) e = -e;
        if (e > SBF_SETTLE_TOL_PULSES) return 0;
    }
    return 1;
}

static uint8_t SegmentReached(uint8_t allNear)
{
    /* ① 精确: 四轮 Fuzzy 死区同步锁定（最优判据，原逻辑） */
    if (Fuzzy_PID_Is_Locked(CASCADE_CH_L1) &&
        Fuzzy_PID_Is_Locked(CASCADE_CH_L2) &&
        Fuzzy_PID_Is_Locked(CASCADE_CH_R1) &&
        Fuzzy_PID_Is_Locked(CASCADE_CH_R2)) {
        s_nearCount = 0;
        return 1;
    }

    /* ② 兜底: 四轮误差都进松容差(allNear, 由调用方算好传入)并保持 → 停稳到位 */
    s_nearCount = allNear ? (uint16_t)(s_nearCount + 1) : 0;
    if (s_nearCount >= SBF_SETTLE_CYCLES) {
        s_nearCount = 0;
        return 1;
    }
    return 0;
}

/**
 * @brief 周期更新 (Motor_Task 10ms)
 *
 * 调用方: Motor_Task 每 10ms 调用一次。
 * 调用链: IMU 姿态更新 → PID 级联计算 → 四轮驱动输出 → 到位检测。
 *
 * 双模式行为:
 *   - 单段模式: 四轮锁住 → 直接设 SBF_MOVE_DONE，由调用方轮询
 *   - 队列模式: 当前段到位 → 自动推进下一段（含掉头），不清零编码器
 */
void SBF_GridMove_Update(void)
{
    /* 视觉反馈先更新本段四轮位置目标，再做本周期到位判定。 */
    Vision_ClosedLoopUpdate();

    /* ⓪ 到位附近冻结航向修正:
     * 四轮误差都进停稳容差时, omega 若继续微调四轮会反复打断停稳
     * 计数(单段耗时 2s~13s 不定的根因)。冻结让位置环安静收敛;
     * 误差变大(新段开始)自动解冻。旋转中绝不冻结(差速靠 omega)。 */
    uint8_t near = AllWheelsNear();
    Heading_Suppress(near && !IMU660RB_Is_Rotating());

    /* ① IMU 航向融合 + PID 级联计算 + 电机输出 */
    Heading_Update();
    Cascade_PID_Calculate(0xFF);
    Cascade_PID_Drive_All_Motor();

    /* ② 到位判据: 精确同步锁定 OR 停稳兜底（防严格锁定永不触发而卡死） */
    if (!SegmentReached(near))
        return;  /* 还未到位，等待下次更新 */

    /* ③ 单段模式 → 直接完成 */
    if (!s_queueActive)
    {
        Heading_Suppress(0);   /* 清抑制: 后续 Turn_180/普通模式不受影响 */
        s_moveState = SBF_MOVE_DONE;
        return;
    }

    /* ④ 队列模式 → 更新逻辑坐标 + 最近移动方向(平移不改变物理车头) */
    {
        const SBF_MotionSegment *seg = &s_motionQueue[s_motionIndex];
        UpdateCarPos(seg->dir, seg->cells);
        s_lastMoveDir = (uint8_t)seg->dir;
    }
    Log(2, "[SBF] 段 %d/%d 完成\r\n", s_motionIndex + 1, s_motionCount);

    /* ⑤ 检查是否全部完成 */
    uint16_t next = s_motionIndex + 1;
    if (next >= s_motionCount) {
        Heading_Suppress(0);   /* 清抑制: Motor_Task 普通模式航向修正恢复正常 */
        s_moveState   = SBF_MOVE_DONE;
        s_queueActive = 0;
        /* 降为 level 2: 不让 Motor_Task(512字栈 / 10ms 闭环)直接发 WiFi。
         * 队列完成提示改由 Sokoban_Task 在 SBF_GridMove_Wait 末尾输出。 */
        Log(2, "[SBF] 运动队列全部 %d 段完成\r\n", s_motionCount);
        return;
    }

    /* (原⑥"段间掉头"已删除: 航向锁定麦轮底盘反向段直接后退即可,
     *  掉头既无必要, 又会翻转机体系使后续平移全部镜像 —— 见
     *  MotionQueue_Build 注释。另: 原实现还在 Motor_Task 的 10ms
     *  闭环里嵌套 while+vTaskDelay 阻塞旋转, 一并移除。) */

    /* ⑥ 停车清零编码器 + 设本段相对目标（每段从当前位置零点出发） */
    Cascade_PID_Clear_Position(0xFF);
    Cascade_PID_Set_Target(CASCADE_CH_L1, s_segmentDelta[next][0]);
    Cascade_PID_Set_Target(CASCADE_CH_L2, s_segmentDelta[next][1]);
    Cascade_PID_Set_Target(CASCADE_CH_R1, s_segmentDelta[next][2]);
    Cascade_PID_Set_Target(CASCADE_CH_R2, s_segmentDelta[next][3]);

    s_motionIndex = next;
    Vision_ResetSegmentCorrection();
    Log(2, "[SBF] 推进到段 %d/%d\r\n", next + 1, s_motionCount);
}

void SBF_GridMove_Wait(void)
{
    /* 段进度打印放在本函数（运行于 Sokoban_Task, 4096 字栈, 优先级 3）,
     * 而非 Motor_Task 的 SBF_GridMove_Update —— 避免在 10ms 控制闭环里
     * 发 WiFi 拖慢控制 / 撑爆 Motor_Task 的 512 字小栈。
     *
     * 仅队列模式 (s_queueActive) 上报; lastReported 初值取当前段索引,
     * 避开与 MotionQueue_Begin 已打印的"段 1"重复。
     * s_motionIndex 由 Motor_Task 推进, 此处经 vTaskDelay 屏障每轮重读。 */
    uint16_t lastReported = s_motionIndex;
    while (s_moveState == SBF_MOVE_RUNNING)
    {
        if (s_queueActive)
        {
            uint16_t idx = s_motionIndex;
            if (idx != lastReported && idx < s_motionCount)
            {
                lastReported = idx;
                const char *segType =
                    (s_motionQueue[idx].type == SBF_SEG_PUSH)    ? "推"   :
                    (s_motionQueue[idx].type == SBF_SEG_DELIVER) ? "送达" : "走";
                Log(1, "[SBF] 执行段 %d/%d dir=%s ×%d [%s]\r\n",
                    idx + 1, s_motionCount,
                    SBF_HeadingName(s_motionQueue[idx].dir),
                    (int)s_motionQueue[idx].cells, segType);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief 紧急中止当前网格运动，立即停车并复位所有运动状态
 *
 * 清除级联PID位置积分、停止电机、将运动状态置为空闲，
 * 并中断运动队列的连续执行，设置中止标志以通知调用方。
 *
 * @note 调用后需检查 s_abortFlag 或通过 SBF_ExecutePushSequence 的返回逻辑
 *       判断是否已被中止，避免继续执行后续推箱步骤。
 */
void SBF_GridMove_Abort(void)
{
    Heading_Suppress(0);       /* 清航向修正抑制, 防止残留 */
    Cascade_PID_Clear_Position(0xFF);
    Motor_Stop();
    s_moveState   = SBF_MOVE_IDLE;
    s_queueActive = 0;
    s_motionCount = 0;
    s_abortFlag   = 1;
    Log(1, "[SBF] GridMove_Abort: 紧急中止\r\n");
}

/**
 * @brief 原地 180° 掉头
 *
 * 调用 Heading_Rotate 启动旋转，轮询 IMU660RB_Is_Rotating 等待完成。
 * 完成后更新 s_currentHeading 为反向。
 */
static void Turn_180(void)
{
    Log(2, "[SBF] Turn_180: 原地旋转 180°\r\n");
    Heading_Rotate(180.0f);
    while (IMU660RB_Is_Rotating())
        vTaskDelay(pdMS_TO_TICKS(10));
    s_currentHeading = SBF_GetReverseDir(s_currentHeading);
}

/**
 * @brief 旋转小车使其面向目标格（关卡二识别用）
 *
 * 根据当前坐标和目标坐标计算旋转角度，调用 Heading_Rotate 执行旋转。
 * 完成后更新 s_currentHeading 为朝向目标的网格方向。
 */
static void Face_Target(GridPos target)
{
    float angleDeg = SBF_FacingAngleDeg(s_carPos, target);
    Log(2, "[SBF] Face_Target: 旋转 %.1f° 面向 (%d,%d)\r\n",
        angleDeg, target.x, target.y);
    Heading_Rotate(angleDeg);
    while (IMU660RB_Is_Rotating())
        vTaskDelay(pdMS_TO_TICKS(10));
    s_currentHeading = SBF_FaceDir(s_carPos, target);
}

/* ================================================================
 *  SECTION F: 路径工具
 * ================================================================ */

/**
 * @brief 路径压缩 — 将逐格路径合并为方向+格数段
 *
 * 输入: path = [A, B, C, D, E]，其中 A→B→C 方向相同(UP)、C→D 方向不同
 * 输出: segments = [{UP,2}, {RIGHT,1}, ...]
 *
 * 意义: 减少运动段数 → 减少 PID 目标切换次数 → 消除段间停顿
 *
 * @param path      BFS 返回的逐格路径
 * @param len       路径长度（格数）
 * @param[out] segments 输出压缩后的运动段数组
 * @return 压缩后的段数，0=失败
 */
static uint16_t CompressPath(const GridPos *path, uint16_t len,
                             SBF_PathSegment *segments)
{
    if (path == NULL || segments == NULL || len < 2) return 0;
    uint16_t segCount = 0;
    Direction cur_dir = SBF_GetHeading(path[0], path[1]);
    uint8_t   count   = 1;

    for (uint16_t i = 1; i + 1 < len; i++) {
        Direction dir = SBF_GetHeading(path[i], path[i + 1]);
        if (dir == cur_dir) { count++; }
        else {
            if (segCount < SBF_MAX_SEGMENTS) {
                segments[segCount].dir = cur_dir;
                segments[segCount].cells = count;
                segCount++;
            }
            cur_dir = dir;
            count = 1;
        }
    }
    /* 收尾最后一段 */
    if (segCount < SBF_MAX_SEGMENTS) {
        segments[segCount].dir = cur_dir;
        segments[segCount].cells = count;
        segCount++;
    }
    return segCount;
}

/* ================================================================
 *  SECTION G: 行走 & 推动执行
 * ================================================================ */

static GridPos       s_walkPath[SBF_MAX_PATH];
static SBF_PathSegment s_segments[SBF_MAX_SEGMENTS];

/**
 * @brief WalkTo — 单段模式走到目标格
 *
 * 用于识别阶段和逐段行走。内部调用 GridMove_Start + Wait。
 */
static uint8_t WalkTo(GridPos target)
{
    Log(1, "[SBF] WalkTo (%d,%d) → (%d,%d)\r\n",
        s_carPos.x, s_carPos.y, target.x, target.y);
    if (s_carPos.x == target.x && s_carPos.y == target.y) return 1;

    uint8_t (*walkGrid)[GRID_HEIGHT_MAX] = s_walkGridBuf;   /* 静态缓冲, 不占任务栈 */
    BuildWalkGrid(walkGrid);

    uint16_t pathLen = 0;
    if (!SBF_FindWalkPath(walkGrid, s_gridW, s_gridH,
                          s_carPos, target, s_lastMoveDir,
                          s_walkPath, &pathLen)) {
        Log(1, "[SBF] WalkTo 失败: 无路径\r\n");
        return 0;
    }

    uint16_t segCount = CompressPath(s_walkPath, pathLen, s_segments);
    Log(2, "[SBF] WalkTo: %d 格 → %d 段\r\n", pathLen, segCount);

    for (uint16_t i = 0; i < segCount; i++) {
        if (s_abortFlag) return 0;
        Direction dir   = s_segments[i].dir;
        uint8_t   cells = s_segments[i].cells;
        /* 不掉头: 反向段由 GridMove_Start 按物理车头换算成后退/平移 */
        GridMove_Start(dir, cells);
        GridMove_Wait();
        UpdateCarPos(dir, cells);
        s_lastMoveDir = (uint8_t)dir;
    }
    Log(2, "[SBF] WalkTo 到达 (%d,%d)\r\n", s_carPos.x, s_carPos.y);
    return 1;
}

/**
 * @brief ExecuteSinglePush — 单段模式推 1 格
 */
static void ExecuteSinglePush(const PushStep *ps)
{
    Log(1, "[SBF] Push: 箱(%d,%d) id=%d 推%s%s\r\n",
        ps->boxFrom.x, ps->boxFrom.y, ps->boxId,
        SBF_HeadingName(ps->pushDir), ps->delivers ? " [送达!]" : "");

    /* 不掉头: 反向推动 = 直接后退推, 航向保持锁定 */
    GridMove_Start(ps->pushDir, 1);
    GridMove_Wait();
    s_carPos = ps->boxFrom;

    if (ps->delivers)
        RuntimeGrid_DeliverBox(ps->boxFrom, ps->boxTo);
    else
        RuntimeGrid_MoveBox(ps->boxFrom, ps->boxTo);

    s_lastMoveDir = (uint8_t)ps->pushDir;
}

/**
 * @brief 将 BFS 路径转换为 SBF_MotionSegment 序列，追加到队列
 *
 * 队尾同向合并: 路径首段方向与队尾段相同时直接并入队尾(cells 相加),
 * 不产生新段。物理连续性由预计算的顺序性保证 —— 队尾段终点恒等于
 * 本路径起点(simCar), 同向即一条直线, 合并后一次走完, 省一次段间停稳。
 * 合并时保留队尾原类型标签(推/送达不被行走冲掉)。
 *
 * @return 实际新增的段数(首段被并入队尾时比压缩段数少 1, 调用方 qIdx += 返回值仍正确)
 */
static uint16_t AppendPathToQueue(const GridPos *path, uint16_t len,
                                  SBF_SegmentType_t type,
                                  uint16_t queueOffset)
{
    if (len < 2) return 0;
    uint16_t segCount = CompressPath(path, len, s_segments);
    uint16_t added = 0;
    for (uint16_t i = 0; i < segCount; i++) {
        /* 首段与队尾同向 → 并入队尾 */
        if (i == 0 && queueOffset > 0 &&
            s_motionQueue[queueOffset - 1].dir == s_segments[0].dir &&
            (uint16_t)s_motionQueue[queueOffset - 1].cells + s_segments[0].cells <= 255u) {
            s_motionQueue[queueOffset - 1].cells =
                (uint8_t)(s_motionQueue[queueOffset - 1].cells + s_segments[0].cells);
            continue;
        }
        if ((uint16_t)(queueOffset + added) >= SBF_MAX_SEGMENTS) break;
        s_motionQueue[queueOffset + added].dir   = s_segments[i].dir;
        s_motionQueue[queueOffset + added].cells = s_segments[i].cells;
        s_motionQueue[queueOffset + added].type  = type;
        added++;
    }
    return added;
}

/* ================================================================
 *  SECTION H: 规划缓存
 * ================================================================ */

/** 打印规划输入摘要；失败时可附带逐行网格，便于区分视觉漏识别与真正死局。 */
static void PlanLogInput(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                         uint8_t w, uint8_t h, GridPos carStart,
                         uint8_t dumpGrid)
{
    uint16_t walls = 0, boxes = 0, targets = 0, bombs = 0;
    for (uint8_t y = 0; y < h; y++) {
        for (uint8_t x = 0; x < w; x++) {
            switch (grid[x][y]) {
                case GRID_OBSTACLE: walls++;   break;
                case GRID_BOX:      boxes++;   break;
                case GRID_TARGET:   targets++; break;
                case GRID_BOMB:     bombs++;   break;
                default:                       break;
            }
        }
    }

    Log(1, "[SBF] 规划输入: 墙=%u 箱=%u 目标=%u 炸弹=%u 车=(%d,%d)\r\n",
        walls, boxes, targets, bombs, carStart.x, carStart.y);
    if (boxes != targets)
        Log(1, "[SBF] 警告: 箱子/目标数量不一致 (%u/%u)\r\n", boxes, targets);
    if (!SBF_IsValidPos(carStart, w, h) ||
        grid[carStart.x][carStart.y] == GRID_OBSTACLE)
        Log(1, "[SBF] 警告: 小车起点非法或落在墙上\r\n");

    if (dumpGrid) {
        Log(1, "[SBF] 失败地图图例: #墙 B箱 T目标 X炸弹 C车 .空地\r\n");
        for (uint8_t y = 0; y < h; y++) {
            char row[GRID_WIDTH_MAX + 1];
            for (uint8_t x = 0; x < w; x++) {
                char c = '.';
                switch (grid[x][y]) {
                    case GRID_OBSTACLE: c = '#'; break;
                    case GRID_BOX:      c = 'B'; break;
                    case GRID_TARGET:   c = 'T'; break;
                    case GRID_BOMB:     c = 'X'; break;
                    default:                     break;
                }
                if (carStart.x == (int8_t)x && carStart.y == (int8_t)y) c = 'C';
                row[x] = c;
            }
            row[w] = '\0';
            Log(1, "[SBF] map[%02u]=%s\r\n", y, row);
        }
    }
}

/**
 * @brief 规划派发: 含炸弹且开关开 → SBF_SolveAllWithBomb(炸墙规划); 否则正常求解
 *
 * 结果写入缓存 s_plan。地图无炸弹或开关关时, 行为与原 SBF_SolveAll 一致
 * (关闭时把炸弹当普通障碍, 避免被当成可通行空地)。
 */
static uint8_t PlanDispatch(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t w, uint8_t h,
                            GridPos carStart, GridPos launchZone)
{
    uint8_t hasBomb = 0;
    PlanLogInput(grid, w, h, carStart, 0);
    for (uint8_t x = 0; x < w && !hasBomb; x++)
        for (uint8_t y = 0; y < h; y++)
            if (grid[x][y] == GRID_BOMB) { hasBomb = 1; break; }

    if (hasBomb && g_config.bombEnabled) {
        Log(1, "[SBF] 检测到炸弹, 启用炸墙规划\r\n");
        return SBF_SolveAllWithBomb(grid, w, h, carStart, launchZone, &s_plan);
    }

    if (hasBomb) {
        /* 开关关闭: 炸弹当普通障碍(复用 sim 缓冲临时转换, 规划阶段单线程, 安全) */
        for (uint8_t x = 0; x < w; x++)
            for (uint8_t y = 0; y < h; y++)
                s_simGridBuf[x][y] = (grid[x][y] == GRID_BOMB) ? GRID_OBSTACLE : grid[x][y];
        uint8_t ok = SBF_SolveAll(s_simGridBuf, w, h, carStart, launchZone, &s_plan);
        s_plan.bombUsed = 0;
        return ok;
    }

    uint8_t ok = SBF_SolveAll(grid, w, h, carStart, launchZone, &s_plan);
    s_plan.bombUsed = 0;
    return ok;
}

uint8_t SBF_CalcPushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h,
                             GridPos carStart, GridPos launchZone)
{
    s_phase = SBF_PHASE_PLANNING;
    s_planCached = 0;
    uint8_t ok = PlanDispatch(grid, w, h, carStart, launchZone);
    if (ok) {
        s_planCached = 1;
        Log(1, "[SBF] 规划完成: %d 箱, %d 步推动\r\n",
            s_plan.boxCount, s_plan.pushCount);
    } else {
        PlanLogInput(grid, w, h, carStart, 1);
        Log(1, "[SBF] 规划失败: 死局\r\n");
    }
    s_phase = s_planCached ? SBF_PHASE_DONE : SBF_PHASE_ERROR;
    return ok;
}

void SBF_InvalidatePlanCache(void)
{
    s_planCached = 0;
}

/* ================================================================
 *  SECTION I: 主执行状态机（连续执行模式）
 *
 *  关键优化: 规划阶段预计算全部 BFS 路径 → MotionQueue
 *           Motor_Task 自动推进，Sokoban_Task 仅等待队列完成。
 *           消除任务切换和 Clear_Position 造成的段间停顿。
 * ================================================================ */

SBF_Phase_t  SBF_GetPhase(void)     { return s_phase; }
SBF_Error_t  SBF_GetLastError(void) { return s_lastError; }

void SBF_RequestAbort(void)
{
    s_abortFlag = 1;
    Log(1, "[SBF] 收到中止请求\r\n");
}

/**
 * @brief 预计算全部运动段到队列（核心优化函数）
 *
 * 在实际执行前，模拟遍历 s_plan 中的所有推动步骤，预计算:
 *   ① 从当前小车位置 BFS 寻路到推动站位 → 生成 WalkTo 运动段
 *   ② 推动 1 格 → 生成 Push 运动段
 *   ③ 更新模拟网格（箱子位置变化）
 *   ④ 全部推动完成后 → 追加返回发车区路径
 *
 * 关键设计: 使用 simGrid（模拟网格）而非 s_runtimeGrid，确保预计算
 *           不会影响实际网格状态。simCar/simHeading 跟踪虚拟小车的
 *           位置和朝向，使 BFS 寻路基于正确的"未来状态"。
 *
 * 与旧版（逐段执行）对比:
 *   - 旧版: 每推一步 → BFS → 走 → 推 → 等锁 → 循环（段间停顿 100-200ms）
 *   - 新版: 全部 BFS 一次性预计算 → 队列连续执行（零停顿）
 *
 * @param startHeading 初始车头朝向（通常 DIR_UP）
 * @return 队列总段数，0=预计算失败
 */
static uint16_t PrecomputeMotionQueue(Direction startHeading)
{
    uint16_t qIdx = 0;

    /* 模拟网格: 用于 BFS 寻路，不影响 s_runtimeGrid (静态缓冲, 不占任务栈) */
    uint8_t (*simGrid)[GRID_HEIGHT_MAX] = s_simGridBuf;
    for (uint8_t x = 0; x < s_gridW; x++)
        for (uint8_t y = 0; y < s_gridH; y++)
            simGrid[x][y] = s_runtimeGrid[x][y];

    GridPos simCar = s_carPos;
    Direction simHeading = startHeading;

    for (uint16_t k = 0; k < s_plan.pushCount && qIdx < SBF_MAX_SEGMENTS; k++) {
        if (s_abortFlag) break;
        PushStep *ps = &s_plan.push[k];

        /* ① 构建行走地图（箱子/炸弹=障碍物，小车不能穿过）(静态缓冲, 不占任务栈) */
        uint8_t (*walkGrid)[GRID_HEIGHT_MAX] = s_walkGridBuf;
        for (uint8_t x = 0; x < s_gridW; x++)
            for (uint8_t y = 0; y < s_gridH; y++)
                walkGrid[x][y] = (simGrid[x][y] == GRID_BOX || simGrid[x][y] == GRID_BOMB)
                               ? GRID_OBSTACLE : simGrid[x][y];

        /* ② 寻路: 小车当前位置 → 推动站位
         * (等长最短路中转弯最少; 第一段优先延续当前运动方向 simHeading,
         *  便于与队列前一段同向合并, 进一步减少停顿) */
        uint16_t pathLen = 0;
        if (!SBF_FindWalkPath(walkGrid, s_gridW, s_gridH,
                              simCar, ps->carStand, (uint8_t)simHeading,
                              s_walkPath, &pathLen)) {
            Log(1, "[SBF] 预计算: 无法到达站位 (%d,%d)\r\n",
                ps->carStand.x, ps->carStand.y);
            s_lastError = SBF_ERR_NO_PATH;
            return 0;
        }

        /* ③ 将路径压缩并追加到运动队列
         * 注意: 首段与队尾同向时会并入队尾, 返回的新增段数可能为 0,
         *       故 ④ 用 pathLen 判断是否实际移动, 不能用 n。 */
        uint16_t n = AppendPathToQueue(s_walkPath, pathLen, SBF_SEG_WALK, qIdx);
        qIdx += n;

        /* ④ 更新模拟小车位置和朝向（到达站位） */
        if (pathLen >= 2) {
            simCar = ps->carStand;
            /* 末段方向直接取路径最后两格(不依赖压缩结果, 合并与否均正确) */
            simHeading = SBF_GetHeading(s_walkPath[pathLen - 2],
                                        s_walkPath[pathLen - 1]);
        }

        /* ⑤ 追加推动段 — 队尾同向即合并为一段
         *
         * 物理连续性: 按预计算顺序, 队尾段终点恒等于本步推动起点
         * (= simCar = carStand), 同向即一条直线, 可安全 cells++:
         *   - 队尾是同向推段(连推): 推完第 k 步小车位于 boxFrom(k),
         *     第 k+1 步站位 = boxTo(k)−dir = boxFrom(k) → 必然相邻同向;
         *   - 队尾是同向行走段(走位末段顺着推动方向滑入站位): 直线
         *     走到站位后不停顿、继续同向推 1 格, 同样连续。
         * 消除逐格/接缝处的到位停稳等待(原先 4 连推 = 4 次完整停稳)。
         * 合并段类型升级为推/送达(段末动作是推, 标签以推为准)。 */
        {
            /* 段类型: 送达 > 推(箱子/炸弹同为推) > 行走 */
            SBF_SegmentType_t t = ps->delivers ? SBF_SEG_DELIVER : SBF_SEG_PUSH;
            if (qIdx > 0 &&
                s_motionQueue[qIdx - 1].dir  == ps->pushDir &&
                s_motionQueue[qIdx - 1].cells < 255) {
                s_motionQueue[qIdx - 1].cells++;
                s_motionQueue[qIdx - 1].type = t;
            } else if (qIdx < SBF_MAX_SEGMENTS) {
                s_motionQueue[qIdx].dir   = ps->pushDir;
                s_motionQueue[qIdx].cells = 1;
                s_motionQueue[qIdx].type  = t;
                qIdx++;
            }
        }

        /* ⑥ 更新模拟网格 — 炸弹移动/引爆 或 箱子移动/送达 */
        if (ps->isBomb) {
            /* 炸弹推动: 先把炸弹从原格移走 */
            simGrid[ps->boxFrom.x][ps->boxFrom.y] = GRID_EMPTY;
            if (ps->detonates) {
                /* 引爆: 以被撞墙格 boxTo 为心, 3×3 范围内的墙清成空地(炸弹消耗) */
                for (int dy = -SBF_BOMB_RADIUS; dy <= SBF_BOMB_RADIUS; dy++)
                    for (int dx = -SBF_BOMB_RADIUS; dx <= SBF_BOMB_RADIUS; dx++) {
                        GridPos p = { (int8_t)(ps->boxTo.x + dx), (int8_t)(ps->boxTo.y + dy) };
                        if (!SBF_IsValidPos(p, s_gridW, s_gridH)) continue;
                        if (simGrid[p.x][p.y] == GRID_OBSTACLE) simGrid[p.x][p.y] = GRID_EMPTY;
                    }
            } else {
                /* 普通推动: 炸弹落到新格 */
                simGrid[ps->boxTo.x][ps->boxTo.y] = GRID_BOMB;
            }
        } else if (ps->delivers) {
            /* 箱子送达目的地 → 箱子 + 目的地格均清空 */
            simGrid[ps->boxFrom.x][ps->boxFrom.y] = GRID_EMPTY;
            simGrid[ps->boxTo.x][ps->boxTo.y]     = GRID_EMPTY;
        } else {
            /* 箱子移动到新位置 */
            simGrid[ps->boxFrom.x][ps->boxFrom.y] = GRID_EMPTY;
            simGrid[ps->boxTo.x][ps->boxTo.y]     = GRID_BOX;
        }

        /* ⑦ 更新模拟小车位置 = 箱子/炸弹原位置（推完后车占其位）
         *    引爆步: 车停在 boxFrom(被撞墙前一格), 正是箱子子方案的起点 carAfter */
        simCar      = ps->boxFrom;
        simHeading  = ps->pushDir;
    }

    /* ⑧ 全部推动完成后 → 追加返回发车区路径 */
    if (s_plan.returnLen >= 2 && qIdx < SBF_MAX_SEGMENTS) {
        uint16_t n = AppendPathToQueue(s_plan.returnPath, s_plan.returnLen,
                                       SBF_SEG_WALK, qIdx);
        qIdx += n;
    }

    Log(1, "[SBF] 预计算完成: 共 %d 段\r\n", qIdx);
    return qIdx;
}

/**
 * @brief 推箱子主执行函数 — 规划 + 预计算 + 连续执行
 *
 * 调用方: Sokoban_Task（应用层推箱子任务）。
 *
 * 执行流程:
 *   ① 初始化: 运行时网格、小车位置、朝向
 *   ② 规划:   SBF_SolveAll 求解推动序列（支持缓存）
 *   ③ 预计算: PrecomputeMotionQueue 一次性生成全部运动段
 *   ④ 建队:   MotionQueue_Build 将段转为四轮累计目标
 *   ⑤ 启动:   MotionQueue_Begin 开始执行第一段
 *   ⑥ 等待:   GridMove_Wait 阻塞等待队列全部完成
 *             （Motor_Task 每 10ms 调用 SBF_GridMove_Update 自动推进）
 *   ⑦ 清理:   解锁航向、清缓存、重置状态
 *
 * @param grid       初始网格地图
 * @param w,h        网格宽高
 * @param carStart   小车起始坐标
 * @param launchZone 发车区坐标（完成后返回此处）
 * @return SBF_OK 成功，其他为错误码
 */
SBF_Error_t SBF_ExecutePushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                    uint8_t w, uint8_t h,
                                    GridPos carStart, GridPos launchZone)
{
    s_lastError = SBF_OK;
    s_abortFlag = 0;
    s_gridW = w;
    s_gridH = h;
    Vision_ResetRunStatus();

    Log(1, "[SBF] ===== 推箱子执行开始 =====\r\n");
    Log(1, "[SBF] 网格: %dx%d, 1格=%ld脉冲\r\n",
        w, h, (long)g_config.gridCellPulses);

    /* ── ① 初始化运行时状态 ── */
    RuntimeGrid_Init(grid);
    s_carPos          = carStart;
    /* s_currentHeading(物理车头)只由 Turn_180/Face_Target 维护, 此处不得
     * 强行写 DIR_UP —— 否则关卡二识别转头后逻辑与物理脱节。默认发车
     * 姿态本就是 DIR_UP(静态初值)。 */
    s_lastMoveDir     = SBF_DIR_ANY;
    s_moveState       = SBF_MOVE_IDLE;

    /* ── ② 规划推动序列（支持缓存复用; 含炸弹自动炸墙规划）── */
    s_phase = SBF_PHASE_PLANNING;
    if (!s_planCached) {
        if (!PlanDispatch(grid, w, h, carStart, launchZone)) {
            s_phase = SBF_PHASE_ERROR;
            s_lastError = SBF_ERR_PLAN_FAILED;
            PlanLogInput(grid, w, h, carStart, 1);
            Log(1, "[SBF] 规划失败\r\n");
            return s_lastError;
        }
        s_planCached = 1;
    }
    if (s_plan.bombUsed) {
        Log(1, "[SBF] 规划: %d 箱, %d 步推动, 动用 %d 颗炸弹\r\n",
            s_plan.boxCount, s_plan.pushCount, s_plan.bombCount);
        for (uint8_t i = 0; i < s_plan.bombCount; i++)
            Log(1, "[SBF]   炸弹 %d 引爆@(%d,%d)\r\n", i + 1,
                s_plan.bombDetonatePositions[i].x,
                s_plan.bombDetonatePositions[i].y);
    } else
        Log(1, "[SBF] 规划: %d 箱, %d 步推动\r\n",
            s_plan.boxCount, s_plan.pushCount);

    /* ── ③ 预计算全部运动段 → 运动队列 ── */
    s_phase = SBF_PHASE_WALKING;
    uint16_t totalSegs = PrecomputeMotionQueue(DIR_UP);
    if (totalSegs == 0 && s_lastError != SBF_OK) {
        s_phase = SBF_PHASE_ERROR;
        goto cleanup;
    }

    /* ── ④ 锁定航向 + 构建累计目标 + 启动第一段 ── */
    Heading_Lock();
    MotionQueue_Build(s_motionQueue, totalSegs, s_currentHeading);
    MotionQueue_Begin();

    /* ── ⑤ 阻塞等待队列全部完成（Motor_Task 每 10ms 自动推进）── */
    GridMove_Wait();

    if (s_abortFlag) {
        s_phase     = SBF_PHASE_ERROR;
        s_lastError = SBF_ERR_ABORTED;
    } else {
        s_phase = SBF_PHASE_DONE;
        Log(1, "[SBF] ===== 推箱子执行完成 =====\r\n");
    }

cleanup:
    Heading_Unlock();
    s_planCached = 0;    /* 规划缓存一次性使用，执行完清除 */
    s_moveState  = SBF_MOVE_IDLE;
    s_queueActive = 0;
    if (s_phase == SBF_PHASE_ERROR)
        Log(1, "[SBF] 异常中止: 错误码=%d\r\n", (int)s_lastError);
    return s_lastError;
}

/* ================================================================
 *  SECTION J: Demo 关卡
 * ================================================================ */

void SBF_Demo_Run_Level1(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    {
        GridPos w1 = {5, 5}; SBF_SetObstacle(grid, w1);
        GridPos w2 = {6, 5}; SBF_SetObstacle(grid, w2);
        GridPos w3 = {5, 6}; SBF_SetObstacle(grid, w3);
        GridPos w4 = {6, 6}; SBF_SetObstacle(grid, w4);
    }
    {
        GridPos b1 = {6, 4};  SBF_SetBox(grid, b1);
        GridPos b2 = {2, 8};  SBF_SetBox(grid, b2);
        GridPos b3 = {10, 3}; SBF_SetBox(grid, b3);
    }
    {
        GridPos t1 = {9, 7};  SBF_SetTarget(grid, t1);
        GridPos t2 = {3, 2};  SBF_SetTarget(grid, t2);
        GridPos t3 = {13, 9}; SBF_SetTarget(grid, t3);
    }

    GridPos carStart   = {6, 2};
    GridPos launchZone = {6, 2};

    Log(0, "[Sokoban] ===== 关卡一 推箱子演示开始 =====\r\n");
    Log(0, "[Sokoban] 网格: %dx%d, 1格=%ld脉冲\r\n",
        (int)GRID_WIDTH_MAX, (int)GRID_HEIGHT_MAX, (long)g_config.gridCellPulses);
    Log(0, "[Sokoban] 箱子: (6,4) (2,8) (10,3)  目的地: (9,7) (3,2) (13,9)\r\n");
    Log(0, "[Sokoban] 小车: (%d,%d)\r\n", carStart.x, carStart.y);

    SBF_Error_t err = SBF_ExecutePushSequence(grid, GRID_WIDTH_MAX,
                                              GRID_HEIGHT_MAX,
                                              carStart, launchZone);
    if (err == SBF_OK)
        Log(0, "[Sokoban] SUCCESS: 所有箱子已送达!\r\n");
    else
        Log(0, "[Sokoban] FAILED: 错误码=%d\r\n", (int)err);
    Log(0, "[Sokoban] ===== 演示结束 =====\r\n");
}

void SBF_Demo_Run_Level2(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    {
        GridPos w1 = {5, 5}; SBF_SetObstacle(grid, w1);
        GridPos w2 = {6, 5}; SBF_SetObstacle(grid, w2);
        GridPos w3 = {5, 6}; SBF_SetObstacle(grid, w3);
        GridPos w4 = {6, 6}; SBF_SetObstacle(grid, w4);
    }

    GridPos carStart   = {6, 2};
    GridPos launchZone = {6, 2};

    Log(0, "[Sokoban] ===== 关卡二 标志配对演示开始 =====\r\n");

    /* ── ① 初始化运行时网格（纯墙体）── */
    s_gridW = GRID_WIDTH_MAX;
    s_gridH = GRID_HEIGHT_MAX;
    RuntimeGrid_Init(grid);
    s_carPos         = carStart;
    s_currentHeading = DIR_UP;
    s_moveState      = SBF_MOVE_IDLE;

    /* ── ② 获取场景 ── (识别结果较大, 静态存放, 不占任务栈) */
    static SBF_Recognition scene;
    if (!SBF_RecognizeScene(&scene)) {
        Log(0, "[Sokoban] 识别失败\r\n");
        return;
    }
    Log(1, "[Sokoban] 场景: %d 箱, %d 目的地\r\n",
        scene.boxCount, scene.targetCount);

    /* ── ③ 构建面向序列 + 逐项走到相邻格面向物品 ── */
    {
        /* 面向序列缓冲较大, 静态存放, 不占任务栈 */
        static GridPos items[SBF_MAX_BOXES * 2];
        uint8_t n = scene.boxCount + scene.targetCount;
        for (uint8_t i = 0; i < scene.boxCount; i++)
            items[i] = scene.boxes[i].pos;
        for (uint8_t i = 0; i < scene.targetCount; i++)
            items[scene.boxCount + i] = scene.targets[i].pos;

        static SBF_FacingStep seq[SBF_MAX_BOXES * 2];
        uint8_t m = SBF_BuildFacingSequence(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX,
                                            carStart, items, n, seq);
        Log(0, "[Sokoban] 开始逐项识别 (%d 项)...\r\n", m);

        for (uint8_t i = 0; i < m; i++) {
            GridPos target = seq[i].pos;
            Log(1, "[Sokoban] 识别 %d/%d: 目标(%d,%d)\r\n",
                i + 1, m, target.x, target.y);

            GridPos adjacent;
            if (!FindNearestAdjacentCell(target, &adjacent)) {
                Log(1, "[Sokoban] 无法到达 (%d,%d) 相邻格, 跳过\r\n",
                    target.x, target.y);
                continue;
            }
            if (!WalkTo(adjacent)) continue;

            Face_Target(target);  /* 内部调用 Heading_Rotate */

            /* TODO: 用户视觉识别 → 读取物品标志 */
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
    Log(0, "[Sokoban] 识别阶段完成\r\n");

    /* ── ④ 返回起点 + 规划 ── */
    WalkTo(carStart);

    /* 识别期间 Face_Target 可能把车头转到任意方向。回正到发车朝向(0°),
     * 使推箱阶段回到默认恒等映射, 且与 IMU/视觉的角度约定一致。
     * (即便忘记回正, 运动层现在也会按 s_currentHeading 自动换算方向,
     *  不会再走反; 回正只为姿态统一。)
     * 注: Heading_Rotate 的参数按 Face_Target 的既有用法为绝对航向角,
     *     0° = 发车初始车头; 若你的实现是相对角, 请改传 -当前航向角。 */
    if (s_currentHeading != DIR_UP) {
        Log(1, "[Sokoban] 车头回正 0°\r\n");
        Heading_Rotate(0.0f);
        while (IMU660RB_Is_Rotating())
            vTaskDelay(pdMS_TO_TICKS(10));
        s_currentHeading = DIR_UP;
    }

    /* 直接求解到静态规划缓存 s_plan (SokobanPlan 约 4.5KB,
     * 原先开在任务栈上再整体拷贝, 既占栈又多一次大拷贝) */
    if (!SBF_SolveLabeled(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX,
                          carStart, launchZone, &scene, &s_plan)) {
        Log(0, "[Sokoban] 规划失败\r\n");
        return;
    }
    Log(0, "[Sokoban] 规划完成: %d 步推动\r\n", s_plan.pushCount);

    /* ── ⑤ 执行 ── */
    s_planCached = 1;
    RuntimeGrid_Init(grid);
    s_carPos = carStart;

    SBF_Error_t err = SBF_ExecutePushSequence(grid, GRID_WIDTH_MAX,
                                              GRID_HEIGHT_MAX,
                                              carStart, launchZone);
    if (err == SBF_OK)
        Log(0, "[Sokoban] SUCCESS: 标志配对送达完成!\r\n");
    else
        Log(0, "[Sokoban] FAILED: 错误码=%d\r\n", (int)err);
    Log(0, "[Sokoban] ===== 演示结束 =====\r\n");
}

/* ================================================================
 *  测试 Demo: 正方形路径 + 往返掉头
 * ================================================================ */

/**
 * @brief 运动控制测试 Demo
 *
 * 在空地图（仅边界墙体）上执行:
 *   【阶段 A】 单段模式: 四方向各 1 格，验证基本移动
 *   【阶段 B】 队列模式: 连续正方形路径 (2格×4边)，验证零停顿
 *   【阶段 C】 掉头测试: 前进 → 180° 掉头 → 前进回起点
 */
void SBF_Demo_Test(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    /* 仅边界设为墙体，内部全空 */
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++) {
        GridPos top = {x, 0}, bot = {x, GRID_HEIGHT_MAX - 1};
        SBF_SetObstacle(grid, top);
        SBF_SetObstacle(grid, bot);
    }
    for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++) {
        GridPos left = {0, y}, right = {GRID_WIDTH_MAX - 1, y};
        SBF_SetObstacle(grid, left);
        SBF_SetObstacle(grid, right);
    }

    GridPos start = {6, 6};

    Log(0, "[Test] ===== 运动控制测试开始 =====\r\n");
    Log(0, "[Test] 起点: (%d,%d), 1格=%ld脉冲\r\n",
        start.x, start.y, (long)g_config.gridCellPulses);

    /* 初始化 */
    s_gridW = GRID_WIDTH_MAX;
    s_gridH = GRID_HEIGHT_MAX;
    RuntimeGrid_Init(grid);
    s_carPos         = start;
    s_currentHeading = DIR_UP;
    s_moveState      = SBF_MOVE_IDLE;
    s_abortFlag      = 0;

    /* ═══════════════════════════════════════════════
     *  阶段 A: 单段模式 — 四方向各 1 格
     * ═══════════════════════════════════════════════ */
    Log(0, "[Test] --- 阶段 A: 单段四方向移动 ---\r\n");
    Heading_Lock();

    Log(0, "[Test] A1 前进 (UP) 1格...\r\n");
    GridMove_Start(DIR_UP, 1); GridMove_Wait(); UpdateCarPos(DIR_UP, 1);
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    Log(0, "[Test] A2 右移 (RIGHT) 1格...\r\n");
    GridMove_Start(DIR_RIGHT, 1); GridMove_Wait(); UpdateCarPos(DIR_RIGHT, 1);
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    Log(0, "[Test] A3 后退 (DOWN) 1格...\r\n");
    GridMove_Start(DIR_DOWN, 1); GridMove_Wait(); UpdateCarPos(DIR_DOWN, 1);
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    Log(0, "[Test] A4 左移 (LEFT) 1格...\r\n");
    GridMove_Start(DIR_LEFT, 1); GridMove_Wait(); UpdateCarPos(DIR_LEFT, 1);
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    if (s_carPos.x == start.x && s_carPos.y == start.y)
        Log(0, "[Test] 阶段 A: 回到起点 ✓\r\n");
    else
        Log(0, "[Test] 阶段 A: 偏差! 预期(%d,%d) 实际(%d,%d)\r\n",
            start.x, start.y, s_carPos.x, s_carPos.y);
    Heading_Unlock();

    /* ═══════════════════════════════════════════════
     *  阶段 B: 队列模式 — 正方形 2格×4边 连续执行
     * ═══════════════════════════════════════════════ */
    Log(0, "[Test] --- 阶段 B: 队列模式正方形 2格×4边 ---\r\n");

    SBF_MotionSegment square[4] = {
        {DIR_UP,    2, SBF_SEG_WALK},
        {DIR_RIGHT, 2, SBF_SEG_WALK},
        {DIR_DOWN,  2, SBF_SEG_WALK},
        {DIR_LEFT,  2, SBF_SEG_WALK},
    };

    s_carPos         = start;
    s_currentHeading = DIR_UP;

    Heading_Lock();
    MotionQueue_Build(square, 4, DIR_UP);
    MotionQueue_Begin();
    GridMove_Wait();   /* Motor_Task 自动推进 4 段 */
    Heading_Unlock();

    Log(0, "[Test] 阶段 B: 位置 (%d,%d) %s\r\n",
        s_carPos.x, s_carPos.y,
        (s_carPos.x == start.x && s_carPos.y == start.y) ? "✓" : "");

    /* ═══════════════════════════════════════════════
     *  阶段 C: 掉头测试 — 前进 → 180° → 前进
     * ═══════════════════════════════════════════════ */
    Log(0, "[Test] --- 阶段 C: 掉头往返测试 ---\r\n");

    s_carPos         = start;
    s_currentHeading = DIR_UP;
    Heading_Lock();

    Log(0, "[Test] C1 前进 1格...\r\n");
    GridMove_Start(DIR_UP, 1); GridMove_Wait(); UpdateCarPos(DIR_UP, 1);
    s_currentHeading = DIR_UP;
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    Log(0, "[Test] C2 掉头 180°...\r\n");
    Turn_180();
    Log(0, "[Test]   → 车头 %s\r\n", SBF_HeadingName(s_currentHeading));

    Log(0, "[Test] C3 前进 1格 (当前车头方向=DOWN)...\r\n");
    GridMove_Start(DIR_DOWN, 1); GridMove_Wait(); UpdateCarPos(DIR_DOWN, 1);
    Log(0, "[Test]   → 位置 (%d,%d)\r\n", s_carPos.x, s_carPos.y);

    Heading_Unlock();

    if (s_carPos.x == start.x && s_carPos.y == start.y)
        Log(0, "[Test] 阶段 C: 回到起点 ✓\r\n");
    else
        Log(0, "[Test] 阶段 C: 偏差! 预期(%d,%d) 实际(%d,%d)\r\n",
            start.x, start.y, s_carPos.x, s_carPos.y);

    Log(0, "[Test] ===== 运动控制测试完成 =====\r\n");
}

/* ================================================================
 *  复杂推箱子 Demo: 1 箱 → 1 目的地（含迷宫墙体）
 * ================================================================ */

/*
 * @brief 复杂推箱子示例: 绕墙推箱
 *
 * 地图布局 (16×12, 含边界墙; 坐标 = (列x, 行y), 与下方逐格一一对齐):
 *
 *   列  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
 *  行0  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *   1  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *   2  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *   3  #  .  C  .  .  .  .  .  .  .  .  .  .  .  .  #   C=小车(2,3)
 *   4  #  .  .  .  #  #  .  .  .  .  .  .  .  .  .  #   #=2×2墙(4,4)(5,4)
 *   5  #  .  .  .  #  #  .  B  .  .  #  .  .  .  .  #   #=2×2墙(4,5)(5,5); B=箱(7,5); #=竖墙(10,5)
 *   6  #  .  .  .  .  .  .  .  .  .  #  T  .  .  .  #   #=竖墙(10,6); T=目的地(11,6)
 *   7  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *   8  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *   9  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *  10  #  .  .  .  .  .  .  .  .  .  .  .  .  .  .  #
 *  11  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *
 * 挑战:
 *   ① 2×2 墙体在 (4,4)~(5,5) — 小车必须从上方或下方绕行
 *   ② 竖墙 (10,5)(10,6) — 挡住箱子在第5/6行直接右推, 必须绕到第7行横穿
 *   ③ 箱子绕开竖墙: 推下2 (7,5)→(7,7) → 推右4 (7,7)→(11,7) → 推上1 送达 (11,7)→(11,6)
 *      注: 箱子 x 须从 7 走到 11 = 净 4 格, 故"推右"必为 4 段, 非 3
 *
 * 预期路径（SBF_SolveAll 自动计算）:
 *   小车从 (2,3) → 绕过 2×2 墙 → 走到箱子左侧 → 逐次推箱绕开竖墙 → 送达
 *
 * 验证点:
 *   - BFS 绕墙寻路
 *   - 多方向推动（上/下/左/右 混合）
 *   - 连续执行队列零停顿
 *   - 送达后返回发车区
 */
void SBF_Demo_SimplePush(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    /* ── 边界墙体 ── */
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++) {
        SBF_SetObstacle(grid, (GridPos){x, 0});
        SBF_SetObstacle(grid, (GridPos){x, GRID_HEIGHT_MAX - 1});
    }
    for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++) {
        SBF_SetObstacle(grid, (GridPos){0, y});
        SBF_SetObstacle(grid, (GridPos){GRID_WIDTH_MAX - 1, y});
    }

    /* ── 迷宫墙体 ── */
    /* 2×2 方块: 挡住直行路线 */
    SBF_SetObstacle(grid, (GridPos){4, 4});
    SBF_SetObstacle(grid, (GridPos){5, 4});
    SBF_SetObstacle(grid, (GridPos){4, 5});
    SBF_SetObstacle(grid, (GridPos){5, 5});

    /* 竖墙: 挡住箱子直接右推到目的地 */
    SBF_SetObstacle(grid, (GridPos){10, 5});
    SBF_SetObstacle(grid, (GridPos){10, 6});

    /* ── 1 箱子 + 1 目的地 ── */
    GridPos boxPos    = {7, 5};
    GridPos targetPos = {11, 6};
    SBF_SetBox(grid, boxPos);
    SBF_SetTarget(grid, targetPos);

    /* ── 小车起点 + 发车区 ── */
    GridPos carStart   = {2, 3};
    GridPos launchZone = {2, 3};

    Log(0, "[Push] ===== 复杂推箱子: 绕墙推箱 =====\r\n");
    Log(0, "[Push] 网格: 16×12, 1格=%ld脉冲\r\n", (long)g_config.gridCellPulses);
    Log(0, "[Push] 墙体: 2×2方块(4,4)~(5,5) + 竖墙(10,5)(10,6)\r\n");
    Log(0, "[Push] 小车: (%d,%d)  箱子: (%d,%d)  目的地: (%d,%d)\r\n",
        carStart.x, carStart.y, boxPos.x, boxPos.y,
        targetPos.x, targetPos.y);
    Log(0, "[Push] 挑战: 小车绕墙→推箱绕竖墙→送达\r\n");

    SBF_Error_t err = SBF_ExecutePushSequence(grid, GRID_WIDTH_MAX,
                                              GRID_HEIGHT_MAX,
                                              carStart, launchZone);
    if (err == SBF_OK) {
        Log(0, "[Push] SUCCESS: 箱子已送达 (%d,%d)!\r\n",
            targetPos.x, targetPos.y);
    } else {
        Log(0, "[Push] FAILED: 错误码=%d\r\n", (int)err);
    }
    Log(0, "[Push] ===== 演示结束 =====\r\n");
}

/* ================================================================
 *  炸弹 Demo: 炸墙打通箱子路径（无炸弹则死局）
 * ================================================================ */

/*
 * @brief 炸弹示例(复杂版): 1 颗炸弹炸开"唯一缺口", 2 个箱子先后穿同一缺口送达
 *
 * 地图布局 (16×12, 含边界墙; 坐标 = (列x, 行y), 与下方逐格一一对齐):
 *
 *   列  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
 *  行0  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *   1  #  C  .  .  .  .  .  .  #  .  .  .  .  .  .  #   C=小车/发车区(1,1)
 *   2  #  .  .  .  .  .  .  .  #  .  .  .  .  .  .  #
 *   3  #  .  B  .  #  .  .  .  #  .  .  .  .  T  .  #   B=箱1(2,3); #=左凸墙(4,3); T=目的地1(13,3)
 *   4  #  .  .  .  #  .  .  .  #  .  .  .  .  .  .  #   #=左凸墙(4,4)
 *   5  #  .  .  .  .  .  .  .  #  .  .  #  .  .  .  #   #=竖墙x=8; #=右凸墙(11,5)
 *   6  #  .  .  .  .  o  .  .  #  .  .  #  .  .  .  #   o=炸弹(5,6); #=右凸墙(11,6)
 *   7  #  .  .  .  .  .  .  .  #  .  .  .  .  .  .  #
 *   8  #  .  B  .  .  .  .  .  #  .  .  .  .  T  .  #   B=箱2(2,8); T=目的地2(13,8)
 *   9  #  .  .  .  .  .  .  .  #  .  .  .  .  .  .  #
 *  10  #  .  .  .  .  .  .  .  #  .  .  .  .  .  .  #
 *  11  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *
 * 看点:
 *   ① 整列竖墙 x=8(y=1..10) 把场地劈成左右两半 → 不炸墙=死局(两箱都过不去);
 *   ② 小车把炸弹沿第 6 行推进墙格 (8,6) 引爆, 以 (8,6) 为心清 3×3 →
 *      墙列只在 (8,5)(8,6)(8,7) 开一个 3 格高缺口;
 *   ③ 两个箱子先后"汇流"穿同一缺口: 箱2 经第 7 行直穿到 (13,7) 下推送达;
 *      箱1 经第 5 行穿过后, 被右凸墙(11,5)(11,6)逼着绕列 10 上行再右推送达;
 *   ④ 左凸墙(4,3)(4,4)逼箱1先下行再横穿, 增加绕行。
 *
 * 验证点:
 *   - 自动检测炸弹 → SBF_SolveAllWithBomb 选 (8,6) 引爆使死局变可解(2 箱);
 *   - 运动队列: 推炸弹 →(清墙)→ 先后推两箱穿缺口 → 各自送达 → 返回;
 *   - 关闭开关 SBF_SetBombEnabled(0) 后应回到"规划失败(死局)"。
 */
void SBF_Demo_Bomb(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    /* ── 边界墙体 ── */
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++) {
        SBF_SetObstacle(grid, (GridPos){x, 0});
        SBF_SetObstacle(grid, (GridPos){x, GRID_HEIGHT_MAX - 1});
    }
    for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++) {
        SBF_SetObstacle(grid, (GridPos){0, y});
        SBF_SetObstacle(grid, (GridPos){GRID_WIDTH_MAX - 1, y});
    }

    /* ── 整列竖墙 x=8 (y=1..10), 把场地劈成左右两半 ── */
    for (uint8_t y = 1; y <= 10; y++)
        SBF_SetObstacle(grid, (GridPos){8, y});

    /* ── 迷宫凸墙: 逼箱子绕行(左 4列上半 / 右 11列中段) ── */
    SBF_SetObstacle(grid, (GridPos){4, 3});
    SBF_SetObstacle(grid, (GridPos){4, 4});
    SBF_SetObstacle(grid, (GridPos){11, 5});
    SBF_SetObstacle(grid, (GridPos){11, 6});

    /* ── 2 箱子(左) + 2 目的地(右) + 1 炸弹(左) ── */
    GridPos box1 = {2, 3}, tgt1 = {13, 3};
    GridPos box2 = {2, 8}, tgt2 = {13, 8};
    GridPos bombPos = {5, 6};
    SBF_SetBox(grid, box1);
    SBF_SetBox(grid, box2);
    SBF_SetTarget(grid, tgt1);
    SBF_SetTarget(grid, tgt2);
    SBF_SetBomb(grid, bombPos);

    /* ── 小车起点 + 发车区 ── */
    GridPos carStart   = {1, 1};
    GridPos launchZone = {1, 1};

    Log(0, "[Bomb] ===== 炸弹炸墙 Demo(复杂版: 2箱共用1缺口) =====\r\n");
    Log(0, "[Bomb] 竖墙 x=8(y1..10) 劈开左右; 不炸墙=死局\r\n");
    Log(0, "[Bomb] 小车:(%d,%d) 箱1:(%d,%d)->目1:(%d,%d) 箱2:(%d,%d)->目2:(%d,%d) 炸弹:(%d,%d)\r\n",
        carStart.x, carStart.y, box1.x, box1.y, tgt1.x, tgt1.y,
        box2.x, box2.y, tgt2.x, tgt2.y, bombPos.x, bombPos.y);
    Log(0, "[Bomb] 期望: 推炸弹进(8,6)引爆开缺口 → 两箱先后穿缺口送达\r\n");

    SBF_Error_t err = SBF_ExecutePushSequence(grid, GRID_WIDTH_MAX,
                                              GRID_HEIGHT_MAX,
                                              carStart, launchZone);
    if (err == SBF_OK)
        Log(0, "[Bomb] SUCCESS: 炸墙打通, 两箱已全部送达!\r\n");
    else
        Log(0, "[Bomb] FAILED: 错误码=%d (开关关闭时死局属预期)\r\n", (int)err);
    Log(0, "[Bomb] ===== 演示结束 =====\r\n");
}

/* ================================================================
 *  炸弹 Demo (Map3): 3 箱 + 3 目的地 + 3 炸弹 复杂关卡
 *
 *  来源: map3.txt — 16×12 网格
 *
 *  地图布局 (坐标 = (列x, 行y)):
 *
 *    列  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
 *   行0  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *    1  #  .  #  .  .  .  #  .  .  #  .  .  .  .  T  #   T=目的地1(14,1)
 *    2  #  .  .  .  #  .  .  #  .  #  #  #  #  .  .  #
 *    3  #  #  .  #  #  #  .  #  .  #  .  .  .  .  .  #
 *    4  #  .  T  #  .  #  .  #  .  #  .  .  #  .  .  #   T=目的地2(2,4)
 *    5  #  .  #  #  .  #  .  .  .  .  .  .  .  .  .  #
 *    6  #  .  .  #  .  .  .  .  .  .  .  #  #  .  .  #
 *    7  #  .  X  .  .  .  .  .  .  .  X  .  #  .  .  #   X=炸弹1(2,7) 炸弹2(10,7)
 *    8  #  .  .  B  .  #  .  .  .  .  .  B  X  .  .  #   B=箱1(3,8) 箱2(11,8) X=炸弹3(12,8)
 *    9  #  .  B  .  .  #  #  #  #  #  #  #  #  .  .  #   B=箱3(2,9)
 *   10  #  .  .  .  .  #  T  .  .  .  .  .  .  .  .  #   T=目的地3(6,10)
 *   11  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #  #
 *
 *   C=小车起点(1,1) / 发车区(1,1)
 *
 *   符号: #墙  B箱  T目的地  X炸弹  C小车  .空地
 *
 *  看点:
 *    ① Row 9 大横墙(列5-12)把场地左右隔开 → 不炸墙=死局
 *    ② 炸弹1(2,7)挡在箱3(2,9)→目的地2(2,4)上行路径上
 *    ③ 炸弹2(10,7)+炸弹3(12,8)夹在箱2(11,8)右侧区域
 *    ④ 3 颗炸弹的分支限界搜索: 子集×顺序×引爆点 → 自动选最优
 * ================================================================ */
void SBF_Demo_Map3(void)
{
    uint8_t (*grid)[GRID_HEIGHT_MAX] = s_demoGrid;   /* 静态缓冲, 不占任务栈 */
    SBF_GridInit(grid);

    /* ── 边界墙体 ── */
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++) {
        SBF_SetObstacle(grid, (GridPos){x, 0});
        SBF_SetObstacle(grid, (GridPos){x, GRID_HEIGHT_MAX - 1});
    }
    for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++) {
        SBF_SetObstacle(grid, (GridPos){0, y});
        SBF_SetObstacle(grid, (GridPos){GRID_WIDTH_MAX - 1, y});
    }

    /* ── 内部墙体 ── */
    /* Row 1: 散墙 */
    SBF_SetObstacle(grid, (GridPos){2, 1});
    SBF_SetObstacle(grid, (GridPos){6, 1});
    SBF_SetObstacle(grid, (GridPos){9, 1});

    /* Row 2: 散墙 + 横墙段 (9,2)-(12,2) */
    SBF_SetObstacle(grid, (GridPos){4, 2});
    SBF_SetObstacle(grid, (GridPos){7, 2});
    {
        uint8_t y = 2;
        for (uint8_t x = 9; x <= 12; x++)
            SBF_SetObstacle(grid, (GridPos){x, y});
    }

    /* Row 3: 散墙 */
    SBF_SetObstacle(grid, (GridPos){1, 3});
    SBF_SetObstacle(grid, (GridPos){3, 3});
    SBF_SetObstacle(grid, (GridPos){4, 3});
    SBF_SetObstacle(grid, (GridPos){5, 3});
    SBF_SetObstacle(grid, (GridPos){7, 3});
    SBF_SetObstacle(grid, (GridPos){9, 3});

    /* Row 4: 散墙 */
    SBF_SetObstacle(grid, (GridPos){3, 4});
    SBF_SetObstacle(grid, (GridPos){5, 4});
    SBF_SetObstacle(grid, (GridPos){7, 4});
    SBF_SetObstacle(grid, (GridPos){9, 4});
    SBF_SetObstacle(grid, (GridPos){12, 4});

    /* Row 5: 散墙 */
    SBF_SetObstacle(grid, (GridPos){2, 5});
    SBF_SetObstacle(grid, (GridPos){3, 5});
    SBF_SetObstacle(grid, (GridPos){5, 5});

    /* Row 6: 散墙 */
    SBF_SetObstacle(grid, (GridPos){3, 6});
    SBF_SetObstacle(grid, (GridPos){11, 6});
    SBF_SetObstacle(grid, (GridPos){12, 6});

    /* Row 7: 单墙 */
    SBF_SetObstacle(grid, (GridPos){12, 7});

    /* Row 8: 单墙 */
    SBF_SetObstacle(grid, (GridPos){5, 8});

    /* Row 9: 大横墙 (5,9)-(12,9) — 把地图左右隔开的关键障碍 */
    {
        uint8_t y = 9;
        for (uint8_t x = 5; x <= 12; x++)
            SBF_SetObstacle(grid, (GridPos){x, y});
    }

    /* Row 10: 单墙 */
    SBF_SetObstacle(grid, (GridPos){5, 10});

    /* ── 3 目的地 ── */
    {
        GridPos t1 = {14, 1};  SBF_SetTarget(grid, t1);
        GridPos t2 = {2, 4};   SBF_SetTarget(grid, t2);
        GridPos t3 = {6, 10};  SBF_SetTarget(grid, t3);
    }

    /* ── 3 箱子 ── */
    {
        GridPos b1 = {3, 8};   SBF_SetBox(grid, b1);
        GridPos b2 = {11, 8};  SBF_SetBox(grid, b2);
        GridPos b3 = {2, 9};   SBF_SetBox(grid, b3);
    }

    /* ── 3 炸弹 ── */
    {
        GridPos x1 = {2, 7};   SBF_SetBomb(grid, x1);
        GridPos x2 = {10, 7};  SBF_SetBomb(grid, x2);
        GridPos x3 = {12, 8};  SBF_SetBomb(grid, x3);
    }

    /* ── 小车起点 + 发车区 ── */
    GridPos carStart   = {1, 1};
    GridPos launchZone = {1, 1};

    Log(0, "[Map3] ===== 3炸弹 3箱 3目的地 复杂关卡 =====\r\n");
    Log(0, "[Map3] 网格: 16×12, 1格=%ld脉冲\r\n", (long)g_config.gridCellPulses);
    Log(0, "[Map3] 箱子: (3,8) (11,8) (2,9)  目的地: (14,1) (2,4) (6,10)\r\n");
    Log(0, "[Map3] 炸弹: (2,7) (10,7) (12,8)  小车: (%d,%d)\r\n",
        carStart.x, carStart.y);
    Log(0, "[Map3] 关键障碍: Row9大横墙(5-12) + 散墙\r\n");
    Log(0, "[Map3] 期望: 多炸弹分支限界 → 炸墙打通 → 3箱送达\r\n");

    SBF_Error_t err = SBF_ExecutePushSequence(grid, GRID_WIDTH_MAX,
                                              GRID_HEIGHT_MAX,
                                              carStart, launchZone);
    if (err == SBF_OK)
        Log(0, "[Map3] SUCCESS: 3箱全部送达!\r\n");
    else
        Log(0, "[Map3] FAILED: 错误码=%d\r\n", (int)err);
    Log(0, "[Map3] ===== 演示结束 =====\r\n");
}
