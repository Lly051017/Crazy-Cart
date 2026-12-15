/**
 * @file  SBF.h
 * @brief 推箱子(Sokoban)路径规划算法 —— 多箱子 / 多目的地 / 自动返回发车区
 * @author RT1064
 * @date  2026
 *
 * ───────────────────────────────────────────────────────────────────────
 * 两种关卡
 * ───────────────────────────────────────────────────────────────────────
 *  关卡一 SBF_LEVEL_DIRECT  (SBF_SolveAll):
 *      小车直接把多个箱子推到多个目的地; 任意箱子到达任意目的地即与该目的地一起消失。
 *      "哪个箱子配哪个目的地"由算法择优分配。
 *
 *  关卡二 SBF_LEVEL_LABELED (SBF_SolveLabeled):
 *      先识别箱子与目的地并"打标志"(识别由用户提供, 见 SBF_RecognizeScene 接口),
 *      标志相同的箱子↔目的地一一对应; 把每个箱子推到它对应标志的目的地。
 *      识别阶段: 小车原地把车头"依次朝向每个箱子和每个目的地各一次"(由近到远)用于识别,
 *      见 SBF_BuildFacingSequence; 识别完成后进入推动, 推动阶段不再朝向箱子。
 *      —— 车头朝向箱子/目的地仅用于关卡二识别, 关卡一不涉及。
 *
 *  下面"场景约定"与"算法"以关卡一为主线叙述, 关卡二是其"固定配对"的变体。
 *
 * ───────────────────────────────────────────────────────────────────────
 * 场景约定
 * ───────────────────────────────────────────────────────────────────────
 *  - 地图固定 16(列) × 12(行)，可含迷宫墙体(障碍)。
 *  - 坐标采用 grid[x][y]: x=列(0..15), y=行(0..11)。
 *  - 箱子与目的地一一对应、数量相等且随机(例如 3 个箱子 → 3 个目的地)。
 *  - 任意箱子被推到任意一个目的地上时, 该箱子与该目的地"一起消失"变成空地。
 *    即"哪个箱子配哪个目的地"由算法分配; 箱子在它第一个触到的目的地处完成送达。
 *  - 目的地本身可通行(车可经过, 别的箱子也可路过——但箱子一旦压上目的地就视为送达)。
 *  - 尚未送达的其它箱子, 在推动当前箱子时视为障碍物。
 *  - 小车初始位置随机。箱子、目的地、小车位置均由地图扫描得到。
 *  - 目标: 最小化小车总行驶格数(回位行走 + 推动 + 返回)。
 *
 * ───────────────────────────────────────────────────────────────────────
 * 算法
 * ───────────────────────────────────────────────────────────────────────
 *  1) 单箱求解 SBF_SolvePush():
 *       在状态 (箱子位置, 小车所在侧) 上做 Dijkstra, 目标 = 箱子到达"任一剩余目的地"。
 *       一次"推动"的代价 = 小车从当前位置绕到推动站位的步数 + 1(推一格)。
 *       绕行步数用 BFS 洪泛(把箱子当障碍)一次性求出。 → 单箱最优, 并给出实际消费的目的地。
 *  2) 多箱分配+排序 SBF_SolveAll():
 *       贪心 —— 每轮在所有"尚未送达且当前可解"的箱子里, 求各自到最近可达目的地的代价,
 *       选 (箱子,目的地) 代价最小的一对先送达; 送达后箱子与该目的地一起消失。
 *       被埋住的箱子会在挡路箱子送达消失后变得可解; 若某轮全部不可解则判为死局。
 *  3) 返回发车区: 全部送达后, 对纯墙体地图做 BFS 最短路。
 *
 * ───────────────────────────────────────────────────────────────────────
 * 车头朝向判断 (对接本项目既有底盘代码)
 * ───────────────────────────────────────────────────────────────────────
 *  本车底盘为"O型"麦克纳姆 + 航向锁定 (见 Motor.h / IMU660RB.h):
 *    - 车头方向 Forward = 车体 +Y; IMU660RB_Get_Heading() 0°=发车初始车头, 顺时针增大。
 *    - 行驶时调用 Heading_Lock() 锁定航向, 小车"车头朝向恒定不旋转", 仅做机体平移,
 *      四个平移基元: Car_Forward_To / Car_Backward_To / Car_Left_To / Car_Right_To。
 *
 *  因此本算法对"车头朝向"的处理 = 把每一步的网格移动方向, 映射为上述四个平移基元
 *  之一(而非让小车转向)。提供:
 *    - SBF_GetHeading()    : 由"从某格到相邻格"判断网格移动方向(DIR_*)
 *    - SBF_DirToCarMove()  : 网格方向 → 机体平移命令 CarMove(对接 Car_*_To)
 *    - SBF_PathToHeadings(): 把行走路径转成逐段网格方向序列
 *    - SBF_HeadingName() / SBF_CarMoveName(): 调试打印
 *
 *  网格轴与车体的对应(默认约定: 发车时车头指向网格"上"/y 减小一侧)由 SBF.c 中
 *  唯一一张映射表 s_dirToCarMove[] 决定; 若实际发车朝向不同, 仅改该表即可。
 */

#ifndef SBF_H
#define SBF_H

#include <stdint.h>

/* ── 地图尺寸 ─────────────────────────────────────────────────────────── */
#define GRID_WIDTH_MAX   16   /**< 列数 (x 方向) */
#define GRID_HEIGHT_MAX  12   /**< 行数 (y 方向) */

/* ── 单元格类型 ───────────────────────────────────────────────────────── */
#define GRID_EMPTY        0   /**< 空地，可通行 */
#define GRID_OBSTACLE     1   /**< 墙/障碍，不可通行 */
#define GRID_BOX          2   /**< 箱子 */
#define GRID_TARGET       3   /**< 目的地(可通行的汇; 箱子压上即送达) */
#define GRID_BOMB         4   /**< 炸弹: 可像箱子一样被推动; 推进相邻墙格即引爆 */

/* ── 炸弹 ─────────────────────────────────────────────────────────────── */
/**
 * 炸弹规则: 小车像推箱子一样推动炸弹, 把炸弹推"到墙壁的位置"(炸弹与墙重合)即引爆,
 * 以被撞墙格为中心、半径 SBF_BOMB_RADIUS 的方形范围内所有墙(GRID_OBSTACLE)清成空地。
 * 用途: ① 箱子死局时炸墙救场使其可解; ② 有解时若炸墙能缩短总行驶也主动用。
 */
#define SBF_BOMB_RADIUS   1   /**< 引爆清墙半径(中心 ±1 → 3×3) */

/* ── 规模上限 ─────────────────────────────────────────────────────────── */
#define SBF_MAX_BOXES    24   /**< 一张图最多箱子数 */
#define SBF_MAX_PUSHES  300   /**< 所有箱子推动步数总和上限 */
#define SBF_MAX_PATH    220   /**< 返回路径最大格数 */

/**
 * @brief 网格坐标 (x=列, y=行)
 */
typedef struct {
    int8_t x;
    int8_t y;
} GridPos;

/**
 * @brief 四方向 + 无方向 (同时表示"移动方向/车头朝向")
 * @note UP 使 y 减小, DOWN 使 y 增大, LEFT 使 x 减小, RIGHT 使 x 增大
 */
typedef enum {
    DIR_UP    = 0,
    DIR_DOWN  = 1,
    DIR_LEFT  = 2,
    DIR_RIGHT = 3,
    DIR_NONE  = 4
} Direction;

/**
 * @brief 小车机体平移命令 (一一对应 Motor.h 的四个定点平移基元)
 * @note  航向锁定, 车头不旋转; 这里描述的是"往机体哪个方向平移"。
 */
typedef enum {
    CAR_MOVE_FORWARD  = 0,  /**< 前进(车头方向)  -> Car_Forward_To()  */
    CAR_MOVE_BACKWARD = 1,  /**< 后退(车尾方向)  -> Car_Backward_To() */
    CAR_MOVE_LEFT     = 2,  /**< 左平移          -> Car_Left_To()     */
    CAR_MOVE_RIGHT    = 3,  /**< 右平移          -> Car_Right_To()    */
    CAR_MOVE_NONE     = 4
} CarMove;

/**
 * @brief 一次推动动作(供执行层逐条执行)
 */
typedef struct {
    GridPos   boxFrom;   /**< 推动前箱子/炸弹位置 */
    GridPos   boxTo;     /**< 推动后箱子/炸弹位置(炸弹引爆步: 即被撞墙格=引爆中心) */
    Direction pushDir;   /**< 箱子被推向的方向 = 该推动步小车的移动方向(车头朝向) */
    GridPos   carStand;  /**< 推动前小车应站立的格子(箱子的推动反方向相邻格) */
    uint8_t   boxId;     /**< 该步属于第几个箱子(地图扫描序号) */
    uint8_t   delivers;  /**< 1=此步把箱子压上目的地, 完成送达(箱子与目的地随后消失) */
    uint8_t   isBomb;    /**< 1=此步推动的是炸弹而非箱子 */
    uint8_t   detonates; /**< 1=此炸弹步推完即引爆(引爆中心=boxTo, 清除其 3×3 范围内的墙) */
} PushStep;

/**
 * @brief 完整方案
 */
typedef struct {
    uint8_t  success;                        /**< 1=全部箱子可送达 */
    PushStep push[SBF_MAX_PUSHES];           /**< 跨所有箱子的有序推动序列 */
    uint16_t pushCount;                      /**< 推动总步数 */
    uint8_t  deliverOrder[SBF_MAX_BOXES];    /**< 箱子送达顺序(boxId/标志 序列) */
    GridPos  deliverTarget[SBF_MAX_BOXES];   /**< 与 deliverOrder 对应: 各箱子实际送到的目的地 */
    uint8_t  boxCount;                       /**< 箱子总数 */
    GridPos  returnPath[SBF_MAX_PATH];       /**< 返回发车区的行走路径(含起止点) */
    uint16_t returnLen;                      /**< 返回路径格数; 0=无法返回 */
    GridPos  carEnd;                         /**< 全部完成后小车最终位置 */
    uint16_t totalCarCost;                   /**< 小车总行驶格数(行走+推动+返回) */
    uint8_t  bombUsed;                       /**< 1=本方案动用了炸弹炸墙(SBF_SolveAllWithBomb 输出) */
    GridPos  bombDetonatePos;                /**< 兼容字段: 第一颗炸弹的引爆中心; 未使用时 {-1,-1} */
    uint8_t  bombCount;                      /**< 本方案实际引爆的炸弹数量 */
    GridPos  bombDetonatePositions[SBF_MAX_BOXES]; /**< 按执行顺序排列的全部引爆中心 */
} SokobanPlan;

/* ───────────────────────── 关卡类型 / 识别接口 ───────────────────────── */

/**
 * @brief 关卡类型
 */
typedef enum {
    SBF_LEVEL_DIRECT  = 0,  /**< 关卡一: 任意箱子→任意目的地, 到达即消失(SBF_SolveAll) */
    SBF_LEVEL_LABELED = 1   /**< 关卡二: 带标志, 箱子→同标志目的地(SBF_SolveLabeled) */
} SBF_LevelType;

/**
 * @brief 带标志的格子(识别结果中的一个箱子或目的地)
 * @note  箱子与目的地通过相同 label 配对: 标志为 k 的箱子 → 标志为 k 的目的地。
 */
typedef struct {
    GridPos pos;     /**< 网格位置 */
    uint8_t label;   /**< 标志/编号 */
} SBF_LabeledItem;

/**
 * @brief 识别结果(关卡二输入; 由用户的识别功能填充)
 */
typedef struct {
    SBF_LabeledItem boxes[SBF_MAX_BOXES];     /**< 带标志的箱子 */
    uint8_t         boxCount;
    SBF_LabeledItem targets[SBF_MAX_BOXES];   /**< 带标志的目的地 */
    uint8_t         targetCount;
} SBF_Recognition;

/**
 * @brief 一次"车头朝向某目标"的动作(关卡二: 依次朝向每个箱子/目的地各一次)
 */
typedef struct {
    GridPos   pos;        /**< 被朝向的目标格(箱子或目的地) */
    Direction coarseDir;  /**< 粗略 4 向(主导轴), 便于简单转向 */
    float     angleDeg;   /**< 精确朝向角(度): 0°=发车初始车头, 顺时针增大(IMU660RB 约定) */
} SBF_FacingStep;

/* ── 方向偏移(外部可用) ───────────────────────────────────────────────── */
extern const GridPos SBF_DirOffset[4];

/* ───────────────────────── 地图编辑辅助 ───────────────────────── */

/** @brief 整图清为空地 */
void    SBF_GridInit (uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]);
/** @brief 坐标是否在 [0,w)×[0,h) 内 */
uint8_t SBF_IsValidPos(GridPos p, uint8_t w, uint8_t h);
/** @brief 设置墙/障碍 */
uint8_t SBF_SetObstacle(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p);
/** @brief 设置目的地 */
uint8_t SBF_SetTarget  (uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p);
/** @brief 放置箱子 */
uint8_t SBF_SetBox     (uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p);
/** @brief 放置炸弹(可被推动; 推进相邻墙格即引爆清墙) */
uint8_t SBF_SetBomb    (uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p);
/** @brief 清为空地 */
uint8_t SBF_ClearCell  (uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p);

/* ───────────────────────── 车头朝向判断 ───────────────────────── */

/**
 * @brief 由"从 from 走到相邻格 to"判断移动方向(即车头朝向)
 * @return DIR_UP/DOWN/LEFT/RIGHT; 若 from==to 或非四邻相邻则返回 DIR_NONE
 * @note  这是对接小车"移动方向接口"的核心判断函数
 */
Direction SBF_GetHeading(GridPos from, GridPos to);

/** @brief 取相反方向 (UP<->DOWN, LEFT<->RIGHT) */
Direction SBF_GetReverseDir(Direction d);

/**
 * @brief 网格移动方向 → 小车机体平移命令(对接 Car_Forward_To/Backward_To/Left_To/Right_To)
 * @param gridDir DIR_UP/DOWN/LEFT/RIGHT
 * @return 对应的 CarMove; gridDir 非法时返回 CAR_MOVE_NONE
 * @note  映射由 SBF.c 中 s_dirToCarMove[] 表决定(默认: 车头指向网格"上")。
 *        执行层据此选择调用哪个 Car_*_To, 全程保持 Heading_Lock() 不旋转。
 */
CarMove   SBF_DirToCarMove(Direction gridDir);

/** @brief CarMove → 中文名("前进"/"后退"/"左移"/"右移"/"-")，用于调试打印 */
const char *SBF_CarMoveName(CarMove m);

/**
 * @brief 把一条行走路径(含起止点)转换为逐段移动方向(车头朝向)序列
 * @param path     路径点数组(长度 pathLen)
 * @param pathLen  路径点数
 * @param[out] headings 输出朝向数组, 长度应 >= pathLen-1
 * @return 写入的朝向段数 = pathLen-1 (pathLen<=1 时为 0)
 */
uint16_t SBF_PathToHeadings(const GridPos *path, uint16_t pathLen, Direction *headings);

/** @brief 朝向 → 中文名("上"/"下"/"左"/"右"/"-")，用于调试打印 */
const char *SBF_HeadingName(Direction d);

/* ───────────────────────── 核心求解 ───────────────────────── */

/**
 * @brief 主入口: 规划把所有箱子推到各目的地，再返回发车区
 *
 * @param grid       输入地图(含 GRID_OBSTACLE / GRID_BOX / GRID_TARGET)
 * @param w,h        地图实际宽高(通常 16,12)
 * @param carStart   小车初始格
 * @param launchZone 发车区(完成后返回的目标格)
 * @param[out] plan  输出方案
 * @return 1=成功(plan.success 同步置位)，0=存在无法送达的箱子(死局)
 */
uint8_t SBF_SolveAll(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                     uint8_t w, uint8_t h,
                     GridPos carStart, GridPos launchZone,
                     SokobanPlan *plan);

/**
 * @brief 含炸弹主入口: 在 SBF_SolveAll 之上自动决定是否炸墙(可行性 + 最短路)
 *
 * grid 中 GRID_BOMB 标记炸弹。算法:
 *   ① 不炸墙基准: 把所有炸弹当障碍, 跑 SBF_SolveAll 得代价 C0(若有解);
 *   ② 多炸弹搜索: 每次从剩余炸弹中任选一颗, 枚举所有可达引爆点, 更新墙体、
 *      小车位置和剩余炸弹后继续搜索; 每个中间状态都尝试直接完成箱子任务;
 *   ③ 用分支限界比较所有可行的炸弹子集、引爆顺序和引爆点, 取总行驶代价最小者。
 * 未使用的炸弹始终作为障碍; 已引爆炸弹从地图移除。炸弹动作全部排在箱子动作之前。
 *
 * 地图不含炸弹时, 行为与 SBF_SolveAll 完全一致。
 *
 * @param grid       输入地图(含 GRID_OBSTACLE / GRID_BOX / GRID_TARGET / GRID_BOMB)
 * @param w,h        地图宽高
 * @param carStart   小车初始格
 * @param launchZone 发车区(完成后返回的目标格)
 * @param[out] plan  输出方案(bombCount/Positions 给出完整引爆顺序; push[] 前段为炸弹推动步)
 * @return 1=成功, 0=即便用炸弹也无解(死局)
 */
uint8_t SBF_SolveAllWithBomb(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h,
                             GridPos carStart, GridPos launchZone,
                             SokobanPlan *plan);

/**
 * @brief 关卡二主入口: 带标志, 把每个箱子推到"同标志的目的地", 再返回发车区
 *
 * 与 SBF_SolveAll 的区别:
 *   - 配对固定: 标志 k 的箱子只能送到标志 k 的目的地(不是任意配对)。
 *   - 其它目的地视为可通行地面(箱子可路过, 不在那里消失)。
 *   - 识别阶段的车头朝向不在本函数处理, 见 SBF_BuildFacingSequence(关卡二识别专用)。
 *
 * 箱子与目的地的位置+标志由 scene 提供(识别功能由用户实现, 见 SBF_RecognizeScene)。
 * grid 只需包含墙体(GRID_OBSTACLE); 箱子/目的地不必预先写入 grid。
 *
 * @param grid       墙体地图(GRID_OBSTACLE=墙; 其余可不填)
 * @param w,h        地图宽高
 * @param carStart   小车初始格
 * @param launchZone 发车区
 * @param scene      识别得到的带标志箱子与目的地
 * @param[out] plan  输出方案
 * @return 1=全部可送达, 0=存在无法送达/无匹配标志的箱子
 */
uint8_t SBF_SolveLabeled(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                         uint8_t w, uint8_t h,
                         GridPos carStart, GridPos launchZone,
                         const SBF_Recognition *scene,
                         SokobanPlan *plan);

/**
 * @brief 求"从 from 朝 to 的粗略 4 向"(to 不必相邻; 取主导轴)
 * @return DIR_*; from==to 时 DIR_NONE。用于关卡二识别阶段把车头朝向目标(取粗略 4 向)。
 */
Direction SBF_FaceDir(GridPos from, GridPos to);

/**
 * @brief 关卡二识别接口(由用户实现): 扫描场地, 把带标志的箱子/目的地填入 out
 * @param[out] out 识别结果
 * @return 1=识别成功
 * @note  算法不关心识别如何实现(视觉/预置等)。SBF_Levels_Demo.c 提供一个 __weak 示例桩,
 *        用户在自己的文件里定义同名强符号即可覆盖接入真实识别。
 */
uint8_t SBF_RecognizeScene(SBF_Recognition *out);

/**
 * @brief 计算"识别顺序": 把若干箱子/目的地位置按离 carStart "由近到远"排序
 *
 * 关卡二要求每个箱子和目的地都要识别, 且识别顺序由近到远。本函数给出访问顺序,
 * 供用户的识别流程依次靠近/转向每个目标读取其标志。
 * 距离 = 墙体地图上的 BFS 最短行走步数(迷宫感知, 绕开墙体); 不可达者排最后(稳定排序)。
 *
 * @param grid     墙体地图(GRID_OBSTACLE=墙; 其余可不填)
 * @param w,h      地图宽高
 * @param carStart 小车初始格
 * @param items    待识别位置数组(箱子与目的地合在一起传入)
 * @param n        位置数(<= 2*SBF_MAX_BOXES, 越界截断)
 * @param[out] outOrder 输出访问顺序(items 的下标), 由近到远; 调用方数组长度需 >= n
 * @return 实际写入的顺序个数
 */
uint8_t SBF_RecognitionOrder(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h, GridPos carStart,
                             const GridPos *items, uint8_t n,
                             uint8_t *outOrder);

/**
 * @brief 计算小车在 carStart 处把车头转向 item 所需的航向角(度)
 * @return [0,360)，0°=发车初始车头方向，顺时针增大(与 IMU660RB_Get_Heading 同约定)
 * @note  角度基准跟随 s_dirToCarMove 标定(默认车头=网格上); item==carStart 时返回 0。
 */
float SBF_FacingAngleDeg(GridPos carStart, GridPos item);

/**
 * @brief 生成"车头依次朝向每个箱子/目的地各一次"的序列(由近到远)
 *
 * 实现关卡二"对每个箱子和每个目的地朝向一次"的需求: 小车停在 carStart 原地,
 * 按由近到远顺序逐个把车头转向各目标(用于识别)。每项给出目标格、粗略 4 向、精确航向角。
 *
 * @param grid     墙体地图(用于由近到远的距离度量, GRID_OBSTACLE=墙)
 * @param w,h      地图宽高
 * @param carStart 小车所在格(朝向以此为视点)
 * @param items    全部待朝向的目标(箱子与目的地合在一起)
 * @param n        目标数(<= 2*SBF_MAX_BOXES, 越界截断)
 * @param[out] outSeq 输出朝向序列(长度需 >= n), 顺序为由近到远
 * @return 实际写入的步数
 */
uint8_t SBF_BuildFacingSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                uint8_t w, uint8_t h, GridPos carStart,
                                const GridPos *items, uint8_t n,
                                SBF_FacingStep *outSeq);

/**
 * @brief 单箱求解: 把一个箱子从 box 推到"任一 GRID_TARGET 格"(Dijkstra, 最优)
 *
 * grid 约定: GRID_OBSTACLE=不可通行(墙或其它未送达箱子); GRID_TARGET=剩余目的地(可通行,
 * 箱子压上即送达并终止); 其余可通行。box 当前所在格不必预先清空。
 *
 * @param[out] outPush     推动序列
 * @param[out] outCount    推动步数
 * @param[out] outCarEnd   送达后小车所在格(箱子原最后一格)
 * @param[out] outTarget   实际送到的目的地坐标
 * @param[out] outCost     该箱子的小车行驶格数
 * @return 1=可送达，0=不可达
 */
uint8_t SBF_SolvePush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t w, uint8_t h,
                      GridPos carStart, GridPos box,
                      PushStep *outPush, uint16_t *outCount,
                      GridPos *outCarEnd, GridPos *outTarget, int16_t *outCost);

/** @brief SBF_FindWalkPath 的 startDir 取值: 无方向偏好 */
#define SBF_DIR_ANY  0xFFu

/**
 * @brief 小车自由行走最短路, 等长路径中转弯最少。GRID_OBSTACLE 不可通行，其余可通行。
 *
 * (位置,方向) 状态 Dijkstra: 主代价=步数、次代价=转弯数 → 路径格数仍是
 * 最短(与旧 BFS 一致), 但在等长路径中选转弯最少的一条(L 形优于之字形),
 * 压缩后段数最少 → 小车段间停稳次数最少。
 *
 * @param      startDir 起点运动方向偏好(0~3=Direction): 第一段与之同向不计
 *                      转弯, 使路径尽量延续小车当前运动方向; SBF_DIR_ANY=无偏好
 * @param[out] path    路径(含起点与终点)
 * @param[out] pathLen 路径格数
 * @return 1=找到，0=不可达
 */
uint8_t SBF_FindWalkPath(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                         uint8_t w, uint8_t h,
                         GridPos start, GridPos target, uint8_t startDir,
                         GridPos *path, uint16_t *pathLen);

#endif /* SBF_H */
