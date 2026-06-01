/**
 * @file SBF.h
 * @brief 推箱子路径规划算法头文件
 * @author RT1064
 * @date 2026
 * 
 * 本模块用于智能车推箱子场景的路径规划:
 * - 基于BFS算法计算最短路径
 * - 支持小车推动箱子从起点到终点的路径规划
 * - 适用于RT1064等嵌入式平台
 */

#ifndef SBF_H
#define SBF_H

#include <stdint.h>

/**
 * @brief 网格地图最大尺寸定义
 * @{
 */
#define GRID_WIDTH_MAX  16   /**< 网格最大宽度 */
#define GRID_HEIGHT_MAX 12   /**< 网格最大高度 */
#define PATH_MAX_LEN    200  /**< 路径最大长度 */
/** @} */

/**
 * @brief 网格单元格类型定义
 * @{
 */
#define GRID_EMPTY      0   /**< 空地，小车和箱子可通行 */
#define GRID_OBSTACLE   1   /**< 障碍物，不可通行 */
#define GRID_BOX        2   /**< 箱子位置 */
#define GRID_TARGET     3   /**< 目标位置 */
/** @} */

/**
 * @brief 网格坐标结构体
 * 
 * 表示网格地图中的二维坐标位置
 */
typedef struct {
    int8_t x;  /**< X坐标(列索引) */
    int8_t y;  /**< Y坐标(行索引) */
} GridPos;

/**
 * @brief 方向枚举类型
 * 
 * 定义小车移动的四个基本方向
 */
typedef enum {
    DIR_UP    = 0,   /**< 向上移动(Y轴减小) */
    DIR_DOWN  = 1,   /**< 向下移动(Y轴增大) */
    DIR_LEFT  = 2,   /**< 向左移动(X轴减小) */
    DIR_RIGHT = 3,   /**< 向右移动(X轴增大) */
    DIR_NONE  = 4    /**< 无方向/停止 */
} Direction;

/**
 * @brief 小车状态结构体
 * 
 * 记录小车的位置和朝向
 */
typedef struct {
    GridPos pos;     /**< 小车当前位置 */
    Direction dir;   /**< 小车当前朝向 */
} CarState;

/**
 * @brief 推动动作结构体
 *
 * 描述一次推箱子的动作
 */
typedef struct {
    GridPos pos;        /**< 箱子当前位置(推动前) */
    Direction pushDir;   /**< 推动方向 */
} PushAction;

/**
 * @brief 关卡类型
 * @{
 */
#define SBF_LEVEL_DIRECT  0   /**< 关卡1: 直接把箱子推到目的地 */
#define SBF_LEVEL_MARKED  1   /**< 关卡2: 先识别(标记)箱子种类, 推到同标记目的地 */
/** @} */

/**
 * @brief 箱子/目标的种类标记
 *
 * 0 表示未标记(通配), 其余值表示具体种类。视觉识别功能后续接入时, 在识别完成后
 * 调用 SBF_MarkBox() 写入该标记即可, 算法据此做"箱子-目的地"匹配。
 */
typedef uint8_t BoxLabel;
#define SBF_LABEL_NONE  0   /**< 未标记 / 通配 */

#define SBF_MAX_BOXES    8  /**< 单关卡最大箱子数 */
#define SBF_MAX_TARGETS  8  /**< 单关卡最大目标数 */

/** @brief 箱子(含种类标记) */
typedef struct {
    GridPos  pos;      /**< 箱子位置 */
    BoxLabel label;    /**< 种类标记(识别结果), SBF_LABEL_NONE 表示未标记 */
    uint8_t  active;   /**< 是否有效 */
} SBF_Box;

/** @brief 目标(含种类标记) */
typedef struct {
    GridPos  pos;      /**< 目标位置 */
    BoxLabel label;    /**< 种类标记, 与同标记箱子配对 */
    uint8_t  active;   /**< 是否有效 */
} SBF_Target;

/** @brief 关卡场景: 描述一关的小车/箱子/目标布局 */
typedef struct {
    uint8_t    levelType;                  /**< 关卡类型 SBF_LEVEL_* */
    GridPos    carPos;                     /**< 小车位置 */
    Direction  carDir;                     /**< 小车朝向 */
    SBF_Box    boxes[SBF_MAX_BOXES];       /**< 箱子表 */
    SBF_Target targets[SBF_MAX_TARGETS];   /**< 目标表 */
    uint8_t    boxCount;                   /**< 箱子数量 */
    uint8_t    targetCount;                /**< 目标数量 */
} SBF_Scene;

/** @brief 关卡规划结果(单个箱子) */
typedef struct {
    uint8_t    success;                    /**< 是否成功求解 */
    Direction  faceDir;                    /**< 关卡2: 车头应先朝向箱子的方向; 关卡1为DIR_NONE */
    uint8_t    boxIndex;                   /**< 被推动的箱子索引 */
    uint8_t    targetIndex;                /**< 匹配到的目标索引(0xFF表示无) */
    PushAction sequence[PATH_MAX_LEN];     /**< 最优推动序列 */
    uint8_t    seqLength;                  /**< 推动序列长度 */
} SBF_PlanResult;

/** @brief 多箱子编排中的一步(推一个箱子到一个目的地) */
typedef struct {
    uint8_t   boxIndex;     /**< 本步推动的箱子索引 */
    uint8_t   targetIndex;  /**< 本步箱子去往的目的地索引 */
    Direction faceDir;      /**< 关卡2: 推该箱前车头应朝向箱子的方向; 关卡1为DIR_NONE */
    GridPos   carStart;     /**< 推该箱前小车的位置 */
    uint8_t   pushCount;    /**< 该步推动次数(参考) */
} SBF_Step;

/** @brief 多箱子整体编排结果 */
typedef struct {
    uint8_t  success;                  /**< 1=所有箱子都已编排可行; 0=存在卡死箱子 */
    uint8_t  total;                    /**< 场景中有效箱子总数 */
    uint8_t  count;                    /**< 已成功编排的步数(箱子数) */
    SBF_Step steps[SBF_MAX_BOXES];     /**< 按执行先后排列的推箱步骤 */
    GridPos  homePos;                  /**< 发车区(小车初始位置), 推完所有箱子后需返回此处 */
    GridPos  finalCar;                 /**< 推完最后一个箱子后小车所在位置(返程起点) */
} SBF_MultiPlan;

/**
 * @brief 方向偏移量数组(外部可访问)
 * 
 * 用于将方向转换为坐标偏移量
 * - SBF_DirOffset[DIR_UP].x = 0,    SBF_DirOffset[DIR_UP].y = -1
 * - SBF_DirOffset[DIR_DOWN].x = 0,   SBF_DirOffset[DIR_DOWN].y = 1
 * - SBF_DirOffset[DIR_LEFT].x = -1,  SBF_DirOffset[DIR_LEFT].y = 0
 * - SBF_DirOffset[DIR_RIGHT].x = 1,  SBF_DirOffset[DIR_RIGHT].y = 0
 */
extern const GridPos SBF_DirOffset[4];

/**
 * @brief 初始化网格地图
 * 
 * 将整个网格地图初始化为空地(GRID_EMPTY)
 * 
 * @param grid  指向网格地图数组的指针
 *             - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * 
 * @return 无返回值
 * 
 * @note 初始化后所有单元格默认为空地,需要重新设置障碍物、箱子、目标等
 * 
 * @code
 * uint8_t grid[64][64];
 * SBF_GridInit(grid);  // 初始化为空地
 * @endcode
 */
void SBF_GridInit(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]);

/**
 * @brief 检查坐标是否在有效范围内
 * 
 * @param grid  指向网格地图数组的指针(未使用,可为NULL)
 * @param pos   要检查的坐标位置
 *             - 类型: GridPos
 * @param width 网格地图宽度
 *             - 类型: uint8_t
 *             - 范围: 1 ~ GRID_WIDTH_MAX
 * @param height 网格地图高度
 *             - 类型: uint8_t
 *             - 范围: 1 ~ GRID_HEIGHT_MAX
 * 
 * @return uint8_t 检查结果
 *             - 1: 坐标有效,在地图范围内
 *             - 0: 坐标无效,超出地图范围
 * 
 * @code
 * GridPos pos = {5, 3};
 * if (SBF_IsValidPos(pos, 20, 20)) {
 *     // 坐标有效
 * }
 * @endcode
 */
uint8_t SBF_IsValidPos(GridPos pos, uint8_t width, uint8_t height);

/**
 * @brief 设置障碍物
 * 
 * 将指定位置设置为障碍物(GRID_OBSTACLE),小车和箱子不可进入
 * 
 * @param grid  指向网格地图数组的指针
 *             - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param pos   障碍物位置
 *             - 类型: GridPos
 * 
 * @return uint8_t 操作结果
 *             - 1: 设置成功
 *             - 0: 设置失败,坐标超出范围
 * 
 * @code
 * SBF_SetObstacle(grid, (GridPos){5, 5});  // 在(5,5)位置设置障碍物
 * @endcode
 */
uint8_t SBF_SetObstacle(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos);

/**
 * @brief 设置目标位置
 * 
 * 将指定位置设置为目标位置(GRID_TARGET),用于标记箱子需要到达的位置
 * 
 * @param grid  指向网格地图数组的指针
 *             - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param pos   目标位置
 *             - 类型: GridPos
 * 
 * @return uint8_t 操作结果
 *             - 1: 设置成功
 *             - 0: 设置失败,坐标超出范围
 * 
 * @note 目标位置在推箱子过程中可被小车通行,但不能有障碍物
 * 
 * @code
 * SBF_SetTarget(grid, (GridPos){10, 10});  // 设置目标位置
 * @endcode
 */
uint8_t SBF_SetTarget(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos);

/**
 * @brief 设置箱子位置
 * 
 * 将指定位置设置为箱子(GRID_BOX),小车需要推动箱子到达目标位置
 * 
 * @param grid  指向网格地图数组的指针
 *             - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param pos   箱子位置
 *             - 类型: GridPos
 * 
 * @return uint8_t 操作结果
 *             - 1: 设置成功
 *             - 0: 设置失败,坐标超出范围
 * 
 * @note 一个地图只能有一个箱子,多次调用会移动箱子位置
 * 
 * @code
 * SBF_SetBox(grid, (GridPos){5, 3});  // 在(5,3)位置放置箱子
 * @endcode
 */
uint8_t SBF_SetBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos);

/**
 * @brief 清除单元格
 * 
 * 将指定位置恢复为空地(GRID_EMPTY)
 * 
 * @param grid  指向网格地图数组的指针
 *             - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param pos   要清除的位置
 *             - 类型: GridPos
 * 
 * @return uint8_t 操作结果
 *             - 1: 清除成功
 *             - 0: 清除失败,坐标超出范围
 * 
 * @code
 * SBF_ClearCell(grid, (GridPos){5, 5});  // 清除障碍物,恢复为空地
 * @endcode
 */
uint8_t SBF_ClearCell(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos);

/**
 * @brief 获取推箱子时小车需要站立的位置
 * 
 * 计算推动箱子时,小车应该在箱子后方的哪个位置
 * 
 * @param boxPos   箱子当前位置
 *                - 类型: GridPos
 * @param pushDir  推动方向
 *                - 类型: Direction
 * @param behindPos 输出的后方位置
 *                - 类型: GridPos*
 * 
 * @return 无返回值
 * 
 * @note 例如:箱子在(5,5),推动方向为DIR_UP,则后方位置为(5,6)
 * 
 * @code
 * GridPos behind;
 * SBF_GetPushBehindPos(boxPos, DIR_UP, &behind);  // 获取推箱子时小车应站位置
 * @endcode
 */
void SBF_GetPushBehindPos(GridPos boxPos, Direction pushDir, GridPos *behindPos);

/**
 * @brief 检查是否可以推动箱子
 * 
 * 判断从指定方向推动箱子是否可行(小车能站到箱子后方,且前方有空间)
 * 
 * @param boxPos  箱子当前位置
 *               - 类型: GridPos
 * @param pushDir 推动方向
 *               - 类型: Direction
 * @param width   网格地图宽度
 *               - 类型: uint8_t
 * @param height  网格地图高度
 *               - 类型: uint8_t
 * 
 * @return uint8_t 检查结果
 *             - 1: 可以推动
 *             - 0: 不可以推动(小车无法到达箱子后方或前方无空间)
 * 
 * @code
 * if (SBF_CanPush(boxPos, DIR_UP, 20, 20)) {
 *     // 可以从上方推动箱子
 * }
 * @endcode
 */
uint8_t SBF_CanPush(GridPos boxPos, Direction pushDir, uint8_t width, uint8_t height);

/**
 * @brief 获取相反方向
 * 
 * @param dir 输入方向
 *           - 类型: Direction
 * 
 * @return Direction 相反方向
 *         - DIR_UP <-> DIR_DOWN
 *         - DIR_LEFT <-> DIR_RIGHT
 *         - DIR_NONE <-> DIR_NONE
 * 
 * @code
 * Direction opposite = SBF_GetReverseDir(DIR_UP);  // 返回DIR_DOWN
 * @endcode
 */
Direction SBF_GetReverseDir(Direction dir);

/**
 * @brief BFS寻路算法
 * 
 * 使用广度优先搜索(BFS)算法计算从起点到目标的最短路径
 * 路径不经过障碍物,返回的路径包含起点和终点
 * 
 * @param grid        指向网格地图数组的指针
 *                    - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 *                    - 注意: GRID_OBSTACLE为不可通行区域
 * @param width       网格地图宽度
 *                    - 类型: uint8_t
 * @param height      网格地图高度
 *                    - 类型: uint8_t
 * @param start       起点位置
 *                    - 类型: GridPos
 * @param target      目标位置
 *                    - 类型: GridPos
 * @param[out] path   输出的路径数组,用于存储计算得到的路径点
 *                    - 类型: GridPos*
 *                    - 需保证数组长度 >= PATH_MAX_LEN
 * @param[out] pathLength 输出的路径长度
 *                    - 类型: uint8_t*
 *                    - 返回路径包含的坐标点数量
 * 
 * @return uint8_t 寻路结果
 *             - 1: 找到路径,path和pathLength已更新
 *             - 0: 未找到路径,起点或终点不可达
 * 
 * @note 使用四方向移动(上下左右),不支持斜向移动
 * @note 路径长度即为最短步数
 * 
 * @code
 * GridPos path[256];
 * uint8_t pathLen;
 * if (SBF_FindPathToTarget(grid, 20, 20, start, target, path, &pathLen)) {
 *     // 找到路径,pathLen为路径长度,path[0]为起点,path[pathLen-1]为终点
 *     for (int i = 0; i < pathLen; i++) {
 *         printf("(%d,%d) ", path[i].x, path[i].y);
 *     }
 * }
 * @endcode
 */
uint8_t SBF_FindPathToTarget(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t width, uint8_t height,
                            GridPos start, GridPos target,
                            GridPos *path, uint8_t *pathLength);

/**
 * @brief 计算推箱子序列
 * 
 * 计算将箱子从起点推到终点的所有推动动作序列
 * 采用贪心策略,每一步都选择使箱子距离目标更近的方向
 * 
 * @param grid        指向网格地图数组的指针
 *                    - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param width       网格地图宽度
 *                    - 类型: uint8_t
 * @param height       网格地图高度
 *                    - 类型: uint8_t
 * @param boxStart    箱子起始位置
 *                    - 类型: GridPos
 * @param target       目标位置
 *                    - 类型: GridPos
 * @param[out] sequence 输出的推动序列数组
 *                    - 类型: PushAction*
 *                    - 需保证数组长度 >= PATH_MAX_LEN
 * @param[out] seqLength 输出的推动序列长度
 *                    - 类型: uint8_t*
 *                    - 返回推动次数
 * 
 * @return uint8_t 计算结果
 *             - 1: 成功计算出推动序列
 *             - 0: 无法计算出有效的推动序列
 * 
 * @note 每个PushAction包含推动前的箱子位置和推动方向
 * @note sequence[i].pushDir表示箱子被推向哪个方向
 * 
 * @code
 * PushAction sequence[256];
 * uint8_t seqLen;
 * SBF_CalcPushSequence(grid, 20, 20, boxStart, target, sequence, &seqLen);
 * for (int i = 0; i < seqLen; i++) {
 *     printf("推动%d: 箱子在(%d,%d), 推向",
 *            i+1, sequence[i].pos.x, sequence[i].pos.y);
 *     switch (sequence[i].pushDir) {
 *         case DIR_UP:    printf("上\n"); break;
 *         case DIR_DOWN:  printf("下\n"); break;
 *         case DIR_LEFT:  printf("左\n"); break;
 *         case DIR_RIGHT: printf("右\n"); break;
 *     }
 * }
 * @endcode
 */
uint8_t SBF_CalcPushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t width, uint8_t height,
                            GridPos boxStart, GridPos target,
                            PushAction *sequence, uint8_t *seqLength);

/**
 * @brief 计算小车到达推动位置的路径
 * 
 * 计算小车从当前位置移动到推动箱子位置的路径
 * 小车需要先移动到箱子后方,然后准备推动
 * 
 * @param grid        指向网格地图数组的指针
 *                    - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param carStart    小车起始位置
 *                    - 类型: GridPos
 * @param boxPos      箱子当前位置
 *                    - 类型: GridPos
 * @param pushDir     推动方向
 *                    - 类型: Direction
 * @param[out] path   输出的路径数组
 *                    - 类型: GridPos*
 * @param[out] pathLength 输出的路径长度
 *                    - 类型: uint8_t*
 * 
 * @return 无返回值
 * 
 * @note 路径终点是小车应该站立的位置(箱子后方)
 * 
 * @code
 * GridPos path[256];
 * uint8_t pathLen;
 * SBF_CalcCarPathToPush(grid, carPos, boxPos, DIR_UP, path, &pathLen);
 * // 小车沿着path移动到箱子下方,然后向上推动箱子
 * @endcode
 */
void SBF_CalcCarPathToPush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], uint8_t width, uint8_t height,
                           GridPos carStart, GridPos boxPos, Direction pushDir,
                           GridPos *path, uint8_t *pathLength);

/**
 * @brief 计算推动后小车的移动路径
 * 
 * 计算推动箱子后小车应该移动到的位置(通常是箱子新位置)
 * 
 * @param grid        指向网格地图数组的指针
 *                    - 类型: uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]
 * @param boxPos      箱子被推动后的位置
 *                    - 类型: GridPos
 * @param target      箱子最终目标位置
 *                    - 类型: GridPos
 * @param[out] path   输出的路径数组
 *                    - 类型: GridPos*
 * @param[out] pathLength 输出的路径长度
 *                    - 类型: uint8_t*
 * 
 * @return 无返回值
 * 
 * @note 通常小车推动后可以跟随箱子移动到目标附近
 * 
 * @code
 * GridPos path[256];
 * uint8_t pathLen;
 * SBF_CalcCarPathAfterPush(grid, newBoxPos, target, path, &pathLen);
 * @endcode
 */
void SBF_CalcCarPathAfterPush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                              GridPos boxPos, GridPos target,
                              GridPos *path, uint8_t *pathLength);

/**
 * @brief 根据坐标变化获取方向
 * 
 * 根据从一个位置到另一个位置的坐标变化,计算出方向
 * 
 * @param from 起始位置
 *            - 类型: GridPos
 * @param to   目标位置
 *            - 类型: GridPos
 * 
 * @return Direction 计算出的方向
 *         - DIR_UP:    to.y < from.y (向上)
 *         - DIR_DOWN:  to.y > from.y (向下)
 *         - DIR_LEFT:  to.x < from.x (向左)
 *         - DIR_RIGHT: to.x > from.x (向右)
 *         - DIR_NONE:  两位置不相邻或坐标相同
 * 
 * @note 只处理相邻两个格子之间的方向
 * 
 * @code
 * GridPos from = {5, 5};
 * GridPos to = {5, 6};
 * Direction dir = SBF_GetDirFromDelta(from, to);  // 返回DIR_DOWN
 * @endcode
 */
Direction SBF_GetDirFromDelta(GridPos from, GridPos to);

/**
 * @brief 获取推动方向的偏移量
 * 
 * 根据推动方向计算推动时坐标的变化量
 * 
 * @param pushDir 推动方向
 *              - 类型: Direction
 * @param[out] dx X方向偏移量输出
 *              - 类型: int8_t*
 * @param[out] dy Y方向偏移量输出
 *              - 类型: int8_t*
 * 
 * @return 无返回值
 * 
 * @code
 * int8_t dx, dy;
 * SBF_GetPushDelta(DIR_RIGHT, &dx, &dy);  // dx=1, dy=0
 * @endcode
 */
void SBF_GetPushDelta(Direction pushDir, int8_t *dx, int8_t *dy);

/**
 * @brief 单箱最优推动序列求解器(状态空间BFS)
 *
 * 把"推箱子"建模为状态空间最短路: 状态 = (箱子位置, 小车所在边)。每次推动后小车
 * 一定落在箱子正后方, 故每个箱子格只有4种小车状态。BFS 同时校验:
 *   - 箱子被推入的格子在界内且非障碍;
 *   - 小车能从当前位置绕到箱子后方(以箱子为障碍做可达性判断)。
 * 因此结果是"推动次数最少"的解, 且只要有解必能找到 —— 解决旧贪心算法陷入局部最优、
 * 忽略小车可达性与障碍的问题。
 *
 * @param grid        网格地图(GRID_OBSTACLE 为障碍)
 * @param width       地图宽度
 * @param height      地图高度
 * @param carStart    小车起始位置; 传入越界坐标(如{-1,-1})则进入"任意起点"模式,
 *                    不约束小车初始可达性
 * @param boxStart    箱子起始位置
 * @param target      目标位置
 * @param[out] sequence  推动序列(长度需 >= PATH_MAX_LEN)
 * @param[out] seqLength 推动序列长度(箱子已在目标时为0)
 *
 * @return 1 求解成功; 0 无解
 *
 * @code
 * PushAction seq[PATH_MAX_LEN]; uint8_t len;
 * if (SBF_SolveSingleBox(grid, W, H, carPos, boxPos, target, seq, &len)) {
 *     // 依次执行 len 次推动
 * }
 * @endcode
 */
uint8_t SBF_SolveSingleBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                           uint8_t width, uint8_t height,
                           GridPos carStart, GridPos boxStart, GridPos target,
                           PushAction *sequence, uint8_t *seqLength);

/**
 * @brief 计算车头朝向某点的方向(取变化更大的轴为主朝向)
 *
 * 与 SBF_GetDirFromDelta 不同, 本函数适用于任意两格(不要求相邻), 用于关卡2中
 * "先将车头朝向箱子"的动作。
 *
 * @param from 小车位置
 * @param to   目标点(如箱子位置)
 * @return Direction 朝向; 两点相同返回 DIR_NONE
 */
Direction SBF_GetFacingDir(GridPos from, GridPos to);

/**
 * @brief 初始化关卡场景
 * @param scene     场景指针
 * @param levelType 关卡类型 SBF_LEVEL_DIRECT / SBF_LEVEL_MARKED
 */
void SBF_SceneInit(SBF_Scene *scene, uint8_t levelType);

/**
 * @brief 设置小车位置与朝向
 */
void SBF_SetCar(SBF_Scene *scene, GridPos pos, Direction dir);

/**
 * @brief 向场景添加一个箱子
 * @param label 种类标记(未知可传 SBF_LABEL_NONE, 之后用 SBF_MarkBox 写入)
 * @return 箱子索引; 已满返回 -1
 */
int8_t SBF_AddBox(SBF_Scene *scene, GridPos pos, BoxLabel label);

/**
 * @brief 向场景添加一个目标
 * @param label 种类标记(关卡2用于与箱子配对)
 * @return 目标索引; 已满返回 -1
 */
int8_t SBF_AddTarget(SBF_Scene *scene, GridPos pos, BoxLabel label);

/**
 * @brief 标记箱子种类(识别功能的接入点)
 *
 * 视觉识别功能后续接入后, 在识别出箱子种类时调用本函数写入标记即可,
 * 算法据此把箱子推到同标记的目的地。
 *
 * @return 1 成功; 0 索引无效
 */
uint8_t SBF_MarkBox(SBF_Scene *scene, uint8_t boxIndex, BoxLabel label);

/**
 * @brief 按标记查找匹配的目标
 *
 * label == SBF_LABEL_NONE 时返回第一个可用目标(通配, 用于关卡1);
 * 否则返回同标记的目标, 找不到返回 -1。
 *
 * @return 目标索引; 无匹配返回 -1
 */
int8_t SBF_FindMatchingTarget(const SBF_Scene *scene, BoxLabel label);

/**
 * @brief 关卡规划: 为指定箱子生成完整推动方案
 *
 * 同时支持两种关卡:
 *   - SBF_LEVEL_DIRECT: 直接把箱子推到(通配)目的地;
 *   - SBF_LEVEL_MARKED: 先给出车头朝向箱子的方向(result->faceDir, 供识别动作使用),
 *     再按箱子标记匹配同标记目的地并求解推动序列。
 * 场景中其余箱子会被自动视为障碍。
 *
 * @param scene    关卡场景(含小车/箱子/目标/标记)
 * @param grid     网格地图(障碍布局); 调用后内容不变
 * @param width    地图宽度
 * @param height   地图高度
 * @param boxIndex 要推动的箱子索引
 * @param[out] result 规划结果
 * @return 1 成功; 0 失败(无匹配目标或无解)
 */
uint8_t SBF_PlanLevel(SBF_Scene *scene,
                      uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t width, uint8_t height,
                      uint8_t boxIndex,
                      SBF_PlanResult *result);

/**
 * @brief 多箱子编排: 支持随机数量的箱子与目的地
 *
 * 对场景中所有箱子做"贪心可行性编排": 每轮在(未完成箱子 × 可用目的地)中选一个当前
 * 可解且推动次数最少的提交, 提交后把该箱子落在目的地当作后续障碍, 更新小车位置, 直到
 * 全部完成或卡死。
 *   - 关卡1: 箱子可互换, 自动做箱子-目的地分配;
 *   - 关卡2: 按箱子标记(SBF_MarkBox 写入)与同标记目的地配对。
 * 结果只保存"顺序 + 分配 + 每步车头朝向/起点", 具体推动序列在执行时用 SBF_SolveStep
 * 现算, 以节省内存。本函数不改动调用方的 grid。
 *
 * @param scene  关卡场景(含小车/所有箱子/所有目的地/标记)
 * @param grid   网格地图(障碍布局)
 * @param width  地图宽度
 * @param height 地图高度
 * @param[out] plan 编排结果; plan->steps[0..count-1] 为执行顺序
 * @return 1 全部可行; 0 存在无法完成的箱子(plan->count 为已编排成功的步数)
 *
 * @note 关卡2需先对每个箱子完成识别并 SBF_MarkBox 写入标记, 再调用本函数。
 */
uint8_t SBF_PlanAll(SBF_Scene *scene,
                    uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                    uint8_t width, uint8_t height,
                    SBF_MultiPlan *plan);

/**
 * @brief 求解多箱子编排中某一步的实际推动序列
 *
 * 按 SBF_PlanAll 给出的编排, 还原该步的障碍状态(之前各步的箱子已落在目的地当障碍,
 * 其余未完成箱子在原位当障碍), 求出该步箱子到目的地的推动序列。逐步执行时对每个
 * stepIndex 调用一次即可。
 *
 * @param scene     关卡场景
 * @param grid      网格地图(障碍布局); 调用后内容不变
 * @param width     地图宽度
 * @param height    地图高度
 * @param plan      SBF_PlanAll 的编排结果
 * @param stepIndex 步骤索引(0 ~ plan->count-1)
 * @param[out] sequence  推动序列(长度需 >= PATH_MAX_LEN)
 * @param[out] seqLength 推动序列长度
 * @return 1 成功; 0 失败(索引越界或无解)
 */
uint8_t SBF_SolveStep(SBF_Scene *scene,
                      uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t width, uint8_t height,
                      const SBF_MultiPlan *plan, uint8_t stepIndex,
                      PushAction *sequence, uint8_t *seqLength);

/**
 * @brief 计算推完所有箱子后小车返回发车区的路径
 *
 * 所有箱子推到目的地后均已消失, 故返程只需在原始障碍地图上, 从最后位置(plan->finalCar)
 * BFS 回到发车区(plan->homePos)。
 *
 * @param grid   网格地图(障碍布局)
 * @param width  地图宽度
 * @param height 地图高度
 * @param plan   SBF_PlanAll 的编排结果
 * @param[out] path      返程路径(长度需 >= PATH_MAX_LEN), path[0] 为终点, 末元素为发车区
 * @param[out] pathLength 路径长度
 * @return 1 找到返程路径; 0 无法返回
 */
uint8_t SBF_GetReturnPath(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                          uint8_t width, uint8_t height,
                          const SBF_MultiPlan *plan,
                          GridPos *path, uint8_t *pathLength);

#endif
