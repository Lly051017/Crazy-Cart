/**
 * @file  SBF_Car_Interface.h
 * @brief SBF 路径规划算法 → 小车运动控制底层 桥接层
 * @author RT1064
 * @date  2026
 *
 * ───────────────────────────────────────────────────────────────────────
 *  职责
 * ───────────────────────────────────────────────────────────────────────
 *  本模块位于 Algorithm_Processor/SBF.c（纯路径算法）与 adapt/Motion/Motor.c /
 *  adapt/Control/PID.c / adapt/Control/IMU660RB.c（运动控制底层）之间，负责:
 *   ① 将 SBF 规划的推动序列 + 返回路径转换为电机控制指令
 *   ② 单格 / 多格网格移动的启动、周期更新、到位检测
 *   ③ 路径压缩（同方向连续格合并）
 *   ④ 航向锁定 + 原地旋转（180° 掉头 / 面向目标）
 *   ⑤ 关卡一 / 关卡二 Demo
 *
 * ───────────────────────────────────────────────────────────────────────
 *  架构分层（SBF_Car_Interface.c 内部）
 * ───────────────────────────────────────────────────────────────────────
 *   SECTION A  配置 & 常量      — g_config, 运动学映射表
 *   SECTION B  日志系统         — 可插拔 Log()
 *   SECTION C  内部状态         — 全部静态全局变量
 *   SECTION D  网格管理         — RuntimeGrid_*, IsCellWalkable()
 *   SECTION E  运动控制         — GridMove_Start/Update/Wait, Turn_180, Face_Target
 *   SECTION F  路径工具         — CompressPath, UpdateCarPos
 *   SECTION G  行走 & 推动       — WalkTo, ExecuteSinglePush, ExecuteReturnPath
 *   SECTION H  规划缓存         — CalcPushSequence, InvalidatePlanCache
 *   SECTION I  主执行状态机     — ExecutePushSequence
 *   SECTION J  Demo 关卡       — Demo_Level1, Demo_Level2
 *
 * ───────────────────────────────────────────────────────────────────────
 *  坐标系约定（同 SBF.h）
 * ───────────────────────────────────────────────────────────────────────
 *   网格: x=列(0..15), y=行(0..11)
 *   方向: DIR_UP(y-1), DIR_DOWN(y+1), DIR_LEFT(x-1), DIR_RIGHT(x+1)
 *   车头: Forward = 网格上方(y 减小), 航向角 0°=发车初始车头, 顺时针增大
 *   映射: DIR_UP → 前进 (由 s_mecanumSign 查表实现)
 *
 * ───────────────────────────────────────────────────────────────────────
 *  通行规则
 * ───────────────────────────────────────────────────────────────────────
 *   GRID_EMPTY    ✅ 可通行（空地）
 *   GRID_TARGET   ✅ 可通行（目的地，箱子经过不消失）
 *   GRID_BOX      ❌ 不可通行（未送达箱子 = 障碍物）
 *   GRID_OBSTACLE ❌ 不可通行（墙体）
 *   箱子送达目的地后: 箱子格 + 目的地格 → 都变为 GRID_EMPTY
 */

#ifndef SBF_CAR_INTERFACE_H
#define SBF_CAR_INTERFACE_H

#include "SBF.h"

/* ═══════════════════════════════════════════════════════════════
 *  第一节: 配置结构体（集中管理所有可调参数）
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    int32_t    gridCellPulses;      /**< 单格编码器脉冲数（默认 2349）                  */
    uint8_t  doneConfirmCycles;   /**< 到位确认周期数（默认 5）                       */
    int32_t    deadbandPulses;      /**< 到位死区脉冲数（默认 40，与 Fuzzy_PID 对齐）    */
    uint16_t pushTimeoutMs;       /**< 单步推动超时 ms（0=无限）                       */
    uint8_t  logLevel;            /**< 日志级别: 0=静默 1=关键 2=详细                 */
    uint8_t  bombEnabled;         /**< 炸弹功能开关: 1=地图含炸弹时启用炸墙规划 0=炸弹按普通障碍 */
} SBF_Config;

/** @brief 默认配置 */
#define SBF_CONFIG_DEFAULT  { 2600, 5, 40, 30000, 1, 1 }

/* ═══════════════════════════════════════════════════════════════
 *  第二节: 状态 & 错误码
 * ═══════════════════════════════════════════════════════════════ */

/** @brief 单次网格移动状态（供 Motor_Task 查询） */
typedef enum {
    SBF_MOVE_IDLE    = 0,       /**< 空闲，无移动                             */
    SBF_MOVE_RUNNING = 1,       /**< 移动进行中                               */
    SBF_MOVE_DONE    = 2        /**< 移动完成，四轮已锁定                      */
} SBF_MoveState_t;

/** @brief 执行阶段（供外部查询进度） */
typedef enum {
    SBF_PHASE_IDLE      = 0,    /**< 未启动                                   */
    SBF_PHASE_PLANNING  = 1,    /**< 正在规划（SBF_SolveAll / SolveLabeled）   */
    SBF_PHASE_WALKING   = 2,    /**< 正在走到推动站位                          */
    SBF_PHASE_PUSHING   = 3,    /**< 正在推箱子                                */
    SBF_PHASE_RETURNING = 4,    /**< 正在返回发车区                            */
    SBF_PHASE_DONE      = 5,    /**< 全部完成                                  */
    SBF_PHASE_ERROR     = 6     /**< 异常中止                                  */
} SBF_Phase_t;

/** @brief 错误码 */
typedef enum {
    SBF_OK               = 0,   /**< 成功                                      */
    SBF_ERR_NO_PATH      = 1,   /**< BFS 找不到行走路径                        */
    SBF_ERR_PLAN_FAILED  = 2,   /**< 规划无解（死局）                           */
    SBF_ERR_MOVE_TIMEOUT = 3,   /**< 移动超时未到位                             */
    SBF_ERR_ABORTED      = 4    /**< 外部中止（SBF_RequestAbort）               */
} SBF_Error_t;

/** @brief 压缩后的路径段 */
typedef struct {
    Direction dir;              /**< 移动方向                                  */
    uint8_t   cells;            /**< 连续格数（≥1）                            */
} SBF_PathSegment;

/**
 * @brief 运动段类型（供状态机自动切换）
 */
typedef enum {
    SBF_SEG_WALK    = 0,        /**< 普通行走段                                */
    SBF_SEG_PUSH    = 1,        /**< 推动箱子（非送达）                         */
    SBF_SEG_DELIVER = 2         /**< 推动箱子 + 送达目的地                      */
} SBF_SegmentType_t;

/**
 * @brief 运动段（预计算队列元素）
 *
 * 整个推箱子任务的所有移动被预计算为一组 SBF_MotionSegment，
 * 由 Motor_Task 中的状态机连续执行，消除段间停顿。
 */
typedef struct {
    Direction        dir;       /**< 移动方向                                  */
    uint8_t          cells;     /**< 连续格数（≥1）                            */
    SBF_SegmentType_t type;     /**< 段类型: 行走 / 推箱 / 送达               */
} SBF_MotionSegment;

/** @brief 视觉闭环运行统计与最近一次校正状态 */
typedef struct {
    uint8_t  enabled;
    uint8_t  poseValid;
    uint32_t poseCount;
    uint32_t appliedCount;
    uint32_t rejectedCount;
    int16_t  measuredXQ8;
    int16_t  measuredYQ8;
    int16_t  pathXQ8;
    int16_t  pathYQ8;
    int16_t  crossTrackErrorQ8;
    int32_t  correctionPulses;
} SBF_VisionStatus;

/** @brief 最大路径段数（同 SBF_MAX_PATH） */
#define SBF_MAX_SEGMENTS  220

/* ═══════════════════════════════════════════════════════════════
 *  第三节: 配置接口
 * ═══════════════════════════════════════════════════════════════ */

/**
 * @brief 设置运行配置
 * @param cfg 配置结构体指针（NULL 则恢复默认）
 */
void SBF_SetConfig(const SBF_Config *cfg);

/** @brief 获取当前配置副本 */
SBF_Config SBF_GetConfig(void);

/**
 * @brief 炸弹功能开关
 * @param on 1=启用(地图含炸弹时走 SBF_SolveAllWithBomb 炸墙规划) / 0=关闭(炸弹当普通障碍)
 * @note  等价于设置 SBF_Config.bombEnabled, 但无需整体重设配置。
 */
void SBF_SetBombEnabled(uint8_t on);

/* ═══════════════════════════════════════════════════════════════
 *  第四节: 运动控制接口（Motor_Task 侧）
 * ═══════════════════════════════════════════════════════════════ */

/**
 * @brief 获取当前网格移动状态
 * @note  Motor_Task 根据返回值决定走 SBF 控制分支还是正常分支
 */
SBF_MoveState_t SBF_GridMove_Get_State(void);

/**
 * @brief 查询当前网格移动是否已完成
 * @return 1=已到位 / 0=未到位
 */
uint8_t SBF_GridMove_Is_Done(void);

/**
 * @brief 网格移动周期更新（Motor_Task 每 10ms 调用）
 *
 * 内部依次执行:
 *   ① Heading_Update()           — IMU 航向积分 + PID
 *   ② Cascade_PID_Calculate()    — 串级 PID（外环位置 + 内环速度）
 *   ③ Cascade_PID_Drive_All_Motor() — PWM 输出
 *   ④ 四轮 Fuzzy_PID_Is_Locked 全真 → SBF_MOVE_DONE
 *
 * @note  必须在 Motor_Task 的 10ms 循环中调用，且仅在 SBF_MOVE_RUNNING 时调用
 */
void SBF_GridMove_Update(void);

/**
 * @brief 阻塞等待当前网格移动完成
 * @note  在 Sokoban_Task 中调用，内部 vTaskDelay(10ms) 轮询
 */
void SBF_GridMove_Wait(void);

/**
 * @brief 紧急中止当前网格移动
 * @note  清零 PID 目标 + 停止电机 + 状态复位
 */
void SBF_GridMove_Abort(void);

/**
 * @brief 开关 SBF 路径视觉闭环（默认关闭，由应用层在 step7 模式启用）
 */
void SBF_VisionClosedLoop_Enable(uint8_t on);

/**
 * @brief 提交 OpenART 实时位姿
 * @param x_q8,y_q8 连续网格坐标, 1格=256
 * @param heading   0上1右2下3左 / 0xFF未知
 * @param quality   0..255, 闭环默认只接受双车标高质量帧
 * @note 可从视觉接收任务调用；Motor_Task 会在下一控制周期原子式读取。
 */
void SBF_VisionPose_Update(int16_t x_q8, int16_t y_q8,
                           uint8_t heading, uint8_t quality);

/** @brief 获取视觉闭环统计快照 */
SBF_VisionStatus SBF_VisionClosedLoop_GetStatus(void);

/* ═══════════════════════════════════════════════════════════════
 *  第五节: 规划 & 执行接口（Sokoban_Task 侧）
 * ═══════════════════════════════════════════════════════════════ */

/**
 * @brief 获取当前执行阶段
 */
SBF_Phase_t SBF_GetPhase(void);

/**
 * @brief 获取最后一次错误码
 */
SBF_Error_t SBF_GetLastError(void);

/**
 * @brief 仅规划，不执行 —— 填充内部缓存的 SokobanPlan
 * @param grid       原始地图（含墙体 / 箱子 / 目的地）
 * @param w,h        地图宽高
 * @param carStart   小车初始位置
 * @param launchZone 发车区（完成后返回此处）
 * @return 1=规划成功 / 0=无解
 *
 * @note  规划结果缓存在内部，后续 SBF_ExecutePushSequence 可跳过重复规划。
 *        调用 SBF_InvalidatePlanCache 可清除缓存。
 */
uint8_t SBF_CalcPushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h,
                             GridPos carStart, GridPos launchZone);

/**
 * @brief 规划 + 执行推动序列（完整流程）
 * @param grid       原始地图
 * @param w,h        地图宽高
 * @param carStart   小车初始位置
 * @param launchZone 发车区
 * @return SBF_OK(0) 成功，其它值 = 错误码
 *
 * @note  内部流程:
 *        ① 复制 grid → 运行时网格
 *        ② SBF_SolveAll() 一次性规划（若缓存则跳过）
 *        ③ Heading_Lock() 锁航向
 *        ④ 逐条推动: WalkTo(站位) → 推 1 格 → 更新网格
 *        ⑤ 沿 returnPath 返回发车区
 *        ⑥ Heading_Unlock()
 */
SBF_Error_t SBF_ExecutePushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                    uint8_t w, uint8_t h,
                                    GridPos carStart, GridPos launchZone);

/**
 * @brief 清除规划缓存
 * @note  下次 ExecutePushSequence 将重新规划
 */
void SBF_InvalidatePlanCache(void);

/**
 * @brief 请求中止当前执行
 * @note  外部（视觉模块 / 紧急停止）调用此函数后，
 *        主循环将在下一次检查点安全退出
 */
void SBF_RequestAbort(void);

/* ═══════════════════════════════════════════════════════════════
 *  第六节: Demo 关卡（可扩展）
 * ═══════════════════════════════════════════════════════════════ */

/**
 * @brief 关卡一: 直接配对（任意箱子 → 任意目的地）
 *
 * 布局同设计文档 §6.1: 16×12 网格，3 箱 3 目的地，中间有墙体。
 * 小车从 (6,2) 出发，推动完成后返回 (6,2)。
 */
void SBF_Demo_Run_Level1(void);

/**
 * @brief 关卡二: 标志配对（箱子 → 同标志目的地）
 *
 * 与关卡一相同墙体布局。先识别标志再固定配对。
 * 识别阶段依赖用户实现的 SBF_RecognizeScene() 和 Car_Face_Target()。
 */
void SBF_Demo_Run_Level2(void);

/**
 * @brief 运动控制测试 Demo
 *
 * 在空地图上执行正方形路径 + 往返测试，验证:
 *   ① 四方向单格/多格移动
 *   ② 路径压缩（同方向合并）
 *   ③ Turn_180 掉头
 *   ④ 连续执行队列模式
 */
void SBF_Demo_Test(void);

/**
 * @brief 简易推箱子 Demo: 1 箱 → 1 目的地
 *
 * 最小可行示例。无墙体，小车从 (4,6) 出发，
 * 将 (6,6) 的箱子推到 (10,6) 的目的地。
 *
 * 用于快速验证推箱子完整流程（规划 → 执行 → 返回）。
 * 依赖 SBF_SolveAll 自动计算最优推动序列。
 */
void SBF_Demo_SimplePush(void);

/**
 * @brief 炸弹 Demo: 用炸弹炸墙打通箱子路径
 *
 * 一面墙把箱子到目的地的唯一通路封死(不炸墙=死局)。地图放 1 颗炸弹,
 * 小车先把炸弹推进墙里引爆(清 3×3), 再把箱子推到目的地, 最后返回发车区。
 * 验证: 自动检测炸弹 → SBF_SolveAllWithBomb → 推炸弹/清墙/推箱子连续执行。
 */
void SBF_Demo_Bomb(void);

/**
 * @brief 炸弹 Demo (Map3): 3 箱 + 3 目的地 + 3 炸弹 复杂关卡
 *
 * 来自 map3.txt: 16×12 网格, 大横墙把下半部左右隔开,
 * 3 颗炸弹分别位于 (2,7)(10,7)(12,8), 需炸开关键墙体才能打通箱子路径。
 * 验证: 多炸弹分支限界搜索 → 自动选最优引爆子集/顺序/引爆点 → 推箱送达。
 */
void SBF_Demo_Map3(void);

#endif /* SBF_CAR_INTERFACE_H */
