/**
 * @file  SBF.c
 * @brief 推箱子(Sokoban)路径规划算法实现 —— 多箱子 / 多目的地 / 返回发车区
 * @author RT1064
 * @date  2026
 *
 * 设计要点见 SBF.h 文件头注释。本实现不使用动态内存, 全部静态数组, 适配嵌入式。
 */

#include "SBF.h"
#include <math.h>

#ifndef NULL
#define NULL ((void *)0)
#endif

#define SBF_INF  0x7FFF   /**< 距离/代价无穷大 */

/* 四方向偏移: UP / DOWN / LEFT / RIGHT */
static const GridPos s_off[4] = {
    { 0, -1},   /* UP    : y-1 */
    { 0,  1},   /* DOWN  : y+1 */
    {-1,  0},   /* LEFT  : x-1 */
    { 1,  0}    /* RIGHT : x+1 */
};

/* 对外暴露的方向偏移 */
const GridPos SBF_DirOffset[4] = {
    { 0, -1}, { 0, 1}, {-1, 0}, { 1, 0}
};

/* ───────────────────────── 基础小工具 ───────────────────────── */

/** @brief 构造一个网格坐标 */
static inline GridPos pos_make(int x, int y) { GridPos p; p.x = (int8_t)x; p.y = (int8_t)y; return p; }

/** @brief 判断两个网格坐标是否相等 */
static inline uint8_t pos_eq(GridPos a, GridPos b) { return (a.x == b.x && a.y == b.y); }

/** @brief 网格坐标加法: a + d */
static inline GridPos pos_add(GridPos a, GridPos d) { return pos_make(a.x + d.x, a.y + d.y); }

/** @brief 网格坐标减法: a - d */
static inline GridPos pos_sub(GridPos a, GridPos d) { return pos_make(a.x - d.x, a.y - d.y); }

/** @brief 取反方向: 上↔下, 左↔右 */
static inline Direction dir_opposite(Direction d)
{
    switch (d) {
        case DIR_UP:    return DIR_DOWN;
        case DIR_DOWN:  return DIR_UP;
        case DIR_LEFT:  return DIR_RIGHT;
        case DIR_RIGHT: return DIR_LEFT;
        default:        return DIR_NONE;
    }
}

/** @brief 检查坐标是否在网格范围内 */
uint8_t SBF_IsValidPos(GridPos p, uint8_t w, uint8_t h)
{
    return (p.x >= 0 && p.y >= 0 && p.x < (int8_t)w && p.y < (int8_t)h);
}

/**
 * @brief 判断该格小车/箱子是否可踏入
 * @note 在界内且非障碍。GRID_TARGET 视为可通行(箱子可以经过目的地)。
 */
static inline uint8_t cell_walkable(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                    GridPos p, uint8_t w, uint8_t h)
{
    if (!SBF_IsValidPos(p, w, h)) return 0;
    return (grid[p.x][p.y] != GRID_OBSTACLE);
}

/* ───────────────────────── 地图编辑辅助 ───────────────────────── */

/** @brief 初始化网格: 全部置为 GRID_EMPTY(空地) */
void SBF_GridInit(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX])
{
    for (uint8_t x = 0; x < GRID_WIDTH_MAX; x++)
        for (uint8_t y = 0; y < GRID_HEIGHT_MAX; y++)
            grid[x][y] = GRID_EMPTY;
}

/** @brief 在指定位置设置障碍物, 返回 1 成功 / 0 越界 */
uint8_t SBF_SetObstacle(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p)
{
    if (!SBF_IsValidPos(p, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[p.x][p.y] = GRID_OBSTACLE; return 1;
}

/** @brief 在指定位置设置目的地(目标格), 返回 1 成功 / 0 越界 */
uint8_t SBF_SetTarget(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p)
{
    if (!SBF_IsValidPos(p, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[p.x][p.y] = GRID_TARGET; return 1;
}

/** @brief 在指定位置放置箱子, 返回 1 成功 / 0 越界 */
uint8_t SBF_SetBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p)
{
    if (!SBF_IsValidPos(p, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[p.x][p.y] = GRID_BOX; return 1;
}

/** @brief 在指定位置放置炸弹, 返回 1 成功 / 0 越界 */
uint8_t SBF_SetBomb(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p)
{
    if (!SBF_IsValidPos(p, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[p.x][p.y] = GRID_BOMB; return 1;
}

/** @brief 清除指定位置为空地, 返回 1 成功 / 0 越界 */
uint8_t SBF_ClearCell(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos p)
{
    if (!SBF_IsValidPos(p, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[p.x][p.y] = GRID_EMPTY; return 1;
}

/* ───────────────────────── 车头朝向判断 ───────────────────────── */

/**
 * @brief 根据相邻两格获取行走方向
 * @note 要求 from 和 to 是四邻相邻(上下左右), 否则返回 DIR_NONE。
 */
Direction SBF_GetHeading(GridPos from, GridPos to)
{
    int dx = to.x - from.x;
    int dy = to.y - from.y;
    if (dx == 0 && dy == -1) return DIR_UP;
    if (dx == 0 && dy ==  1) return DIR_DOWN;
    if (dx == -1 && dy == 0) return DIR_LEFT;
    if (dx ==  1 && dy == 0) return DIR_RIGHT;
    return DIR_NONE;   /* 同格或非四邻相邻 */
}

/** @brief 获取反方向(上↔下, 左↔右) */
Direction SBF_GetReverseDir(Direction d) { return dir_opposite(d); }

/*
 * 网格方向 → 小车机体平移命令 映射表 (唯一约定处)。
 * 默认约定: 发车时车头(Forward, 车体+Y)指向网格"上"(y 减小, 地图 row 0 一侧)。
 *   DIR_UP    → 前进     (车头方向, y 减小)
 *   DIR_DOWN  → 后退     (车尾方向, y 增大)
 *   DIR_LEFT  → 左平移   (车体左侧)
 *   DIR_RIGHT → 右平移   (车体右侧)
 * 若实际发车朝向不同(例如车头指向网格"右"), 只改这张表即可, 算法其余部分无需改动。
 */
static const CarMove s_dirToCarMove[4] = {
    CAR_MOVE_FORWARD,   /* DIR_UP    → 前进 */
    CAR_MOVE_BACKWARD,  /* DIR_DOWN  → 后退 */
    CAR_MOVE_LEFT,      /* DIR_LEFT  → 左移 */
    CAR_MOVE_RIGHT      /* DIR_RIGHT → 右移 */
};

/** @brief 将网格方向转换为小车机体平移命令 */
CarMove SBF_DirToCarMove(Direction gridDir)
{
    if (gridDir < DIR_UP || gridDir > DIR_RIGHT) return CAR_MOVE_NONE;
    return s_dirToCarMove[gridDir];
}

/** @brief 获取小车移动命令的中文名称(调试用) */
const char *SBF_CarMoveName(CarMove m)
{
    switch (m) {
        case CAR_MOVE_FORWARD:  return "前进";
        case CAR_MOVE_BACKWARD: return "后退";
        case CAR_MOVE_LEFT:     return "左移";
        case CAR_MOVE_RIGHT:    return "右移";
        default:                return "-";
    }
}

/**
 * @brief 将路径坐标序列转换为方向序列
 * @param path     路径坐标数组
 * @param pathLen  路径长度(格数)
 * @param headings 输出的方向数组(长度 = pathLen - 1)
 * @return 转换后的方向个数(即 pathLen - 1)
 */
uint16_t SBF_PathToHeadings(const GridPos *path, uint16_t pathLen, Direction *headings)
{
    if (path == NULL || headings == NULL || pathLen < 2) return 0;
    uint16_t n = 0;
    for (uint16_t i = 0; i + 1 < pathLen; i++)
        headings[n++] = SBF_GetHeading(path[i], path[i + 1]);
    return n;
}

/** @brief 获取方向的中文名称(调试用) */
const char *SBF_HeadingName(Direction d)
{
    switch (d) {
        case DIR_UP:    return "上";
        case DIR_DOWN:  return "下";
        case DIR_LEFT:  return "左";
        case DIR_RIGHT: return "右";
        default:        return "-";
    }
}

/* ───────────────────────── BFS 洪泛(小车行走距离) ───────────────────────── */

/* 行走距离图: s_walk[x][y] = 从某起点出发到 (x,y) 的最短步数, -1 表示不可达 */
static int16_t s_walk[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

/* BFS 队列: 存储待访问的网格坐标 */
static GridPos s_bfsQ[GRID_WIDTH_MAX * GRID_HEIGHT_MAX];

/**
 * @brief 以 from 为起点做 BFS 洪泛, 计算各格最短行走步数, 结果写入全局 s_walk。
 * @param block       额外障碍坐标
 * @param blockValid  1 表示把 block 这一格当作额外障碍(用于挡住"待推的箱子")
 *
 * @note 只考虑墙体障碍, 不考虑箱子。GRID_TARGET 视为可通行。
 *       若 blockValid=0, block 参数被忽略。
 */
static void walk_flood(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                       uint8_t w, uint8_t h,
                       GridPos from, GridPos block, uint8_t blockValid)
{
    /* 初始化所有格为不可达(-1) */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_walk[x][y] = -1;

    /* 起点不可通行或与障碍重合 → 无法洪泛 */
    if (!cell_walkable(grid, from, w, h)) return;
    if (blockValid && pos_eq(from, block)) return;

    /* BFS 标准流程: 队列 + 标记访问 */
    uint16_t head = 0, tail = 0;
    s_bfsQ[tail++] = from;
    s_walk[from.x][from.y] = 0;           /* 起点距离为 0 */

    while (head < tail) {
        GridPos cur = s_bfsQ[head++];      /* 出队 */
        /* 尝试四个方向扩展 */
        for (uint8_t d = 0; d < 4; d++) {
            GridPos nb = pos_add(cur, s_off[d]);
            if (!cell_walkable(grid, nb, w, h)) continue;       /* 不可通行 */
            if (blockValid && pos_eq(nb, block)) continue;       /* 被额外障碍阻挡 */
            if (s_walk[nb.x][nb.y] >= 0) continue;               /* 已访问过 */
            s_walk[nb.x][nb.y] = (int16_t)(s_walk[cur.x][cur.y] + 1);  /* 距离+1 */
            s_bfsQ[tail++] = nb;                                 /* 入队 */
        }
    }
}

/* ───────────────────────── 小车自由行走最短路(带回溯, 转弯最少) ───────────────────────── */

/* (位置, 进入方向) 状态空间 Dijkstra:
 *   主代价 = 步数 × WP_STEP_W, 次代价 = 转弯数 × 1。
 *   WP_STEP_W 大于单条路径可能的最大转弯数(≤192) → 步数永远优先,
 *   返回的仍是"格数最短"路径; 在所有等长最短路中选转弯最少的一条。
 *
 * 意义: 普通 BFS 受方向遍历顺序影响常返回之字形路径(右/下/右/下...),
 *   CompressPath 压出 5~6 段; 转弯最少则返回 L 形(右右右/下下), 段数最少
 *   → 小车段间停稳次数最少 → 总耗时最短。
 *
 * 状态数 = 16×12×4 = 768, 线性扫描 Dijkstra 最坏 ~59 万次比较,
 * 仅在规划阶段(Sokoban_Task)一次性执行, 耗时毫秒级, 可忽略。 */
#define WP_STATES  (GRID_WIDTH_MAX * GRID_HEIGHT_MAX * 4)
#define WP_STEP_W  1024u            /* 步数权重: 必须 > 单状态链最大转弯数(<768) */
#define WP_INF     0xFFFFFFFFu

static uint32_t s_wpCost[WP_STATES];   /* 状态最小代价(uint32: 767边×1024+转弯 远小于上限, 无回绕) */
static int16_t  s_wpPrev[WP_STATES];   /* 前驱状态索引, -1=起点/未达 */
static uint8_t  s_wpDone[WP_STATES];   /* Dijkstra 已确定标记 */

/** @brief (位置, 方向) → 状态索引 */
static inline int wp_idx(GridPos p, uint8_t d)
{
    return ((int)p.x * GRID_HEIGHT_MAX + (int)p.y) * 4 + (int)d;
}

/**
 * @brief 求小车自由行走(不推箱子)的最短路径, 等长路径中转弯最少。
 * @param grid     地图(仅墙体不可通行)
 * @param start    起点坐标
 * @param target   终点坐标
 * @param startDir 起点运动方向偏好(0~3=Direction): 第一段与之相同则不计转弯,
 *                 使路径尽量延续小车当前运动方向(可与队列前一段合并);
 *                 传 SBF_DIR_ANY(≥4) 表示无偏好。
 * @param path     输出路径坐标数组(从 start 到 target)
 * @param pathLen  输出路径长度(格数)
 * @return 1 找到路径 / 0 不可达
 *
 * @note 使用全局静态数组 s_wpCost/s_wpPrev/s_wpDone(~4KB, 不占任务栈)。
 *       不考虑箱子, 只考虑墙体。路径格数与原 BFS 版完全一致(仍是最短),
 *       仅在等长路径间的取舍不同, 不影响 SolveAll 的代价统计。
 */
uint8_t SBF_FindWalkPath(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                         uint8_t w, uint8_t h,
                         GridPos start, GridPos target, uint8_t startDir,
                         GridPos *path, uint16_t *pathLen)
{
    /* 起点/终点不可通行 → 无解 */
    if (!cell_walkable(grid, start, w, h) || !cell_walkable(grid, target, w, h)) {
        if (pathLen) *pathLen = 0;
        return 0;
    }

    /* 起点即终点: 路径仅含起点本身(与原 BFS 行为一致) */
    if (pos_eq(start, target)) {
        path[0] = start;
        if (pathLen) *pathLen = 1;
        return 1;
    }

    /* 初始化状态空间 */
    for (int i = 0; i < WP_STATES; i++) {
        s_wpCost[i] = WP_INF;
        s_wpPrev[i] = -1;
        s_wpDone[i] = 0;
    }

    /* 起点 4 个朝向状态: 与 startDir 同向代价 0, 否则记 1 次"虚拟转弯"
     * → 第一段优先延续当前运动方向(无偏好时 4 向均 0, 不影响最短性) */
    for (uint8_t d = 0; d < 4; d++) {
        s_wpCost[wp_idx(start, d)] = (startDir < 4 && d != startDir) ? 1u : 0u;
    }

    /* 线性扫描 Dijkstra */
    while (1) {
        uint32_t best = WP_INF;
        int bi = -1;
        for (int i = 0; i < WP_STATES; i++) {
            if (!s_wpDone[i] && s_wpCost[i] < best) { best = s_wpCost[i]; bi = i; }
        }
        if (bi < 0) break;                          /* 无可扩展状态, 结束 */
        s_wpDone[bi] = 1;

        int cell = bi >> 2;
        uint8_t d  = (uint8_t)(bi & 3);
        GridPos p  = pos_make(cell / GRID_HEIGHT_MAX, cell % GRID_HEIGHT_MAX);
        if (pos_eq(p, target)) continue;            /* 终点不外扩(代价已确定) */

        for (uint8_t nd = 0; nd < 4; nd++) {
            GridPos nb = pos_add(p, s_off[nd]);
            if (!cell_walkable(grid, nb, w, h)) continue;
            uint32_t nc = s_wpCost[bi] + WP_STEP_W + ((nd != d) ? 1u : 0u);
            int ni = wp_idx(nb, nd);
            if (nc < s_wpCost[ni]) {
                s_wpCost[ni] = nc;
                s_wpPrev[ni] = (int16_t)bi;
            }
        }
    }

    /* 终点 4 个朝向状态取代价最小者 */
    int ti = -1;
    {
        uint32_t bestc = WP_INF;
        for (uint8_t d = 0; d < 4; d++) {
            int i = wp_idx(target, d);
            if (s_wpCost[i] < bestc) { bestc = s_wpCost[i]; ti = i; }
        }
    }
    if (ti < 0) { if (pathLen) *pathLen = 0; return 0; }

    /* 回溯状态链 → 格子序列(每条边移动一格, 链上状态与路径格一一对应) */
    static GridPos s_pathTmp[SBF_MAX_PATH];
    uint16_t n = 0;
    for (int si = ti; si >= 0 && n < SBF_MAX_PATH; si = s_wpPrev[si]) {
        int cell = si >> 2;
        s_pathTmp[n++] = pos_make(cell / GRID_HEIGHT_MAX, cell % GRID_HEIGHT_MAX);
    }

    /* 反转得到 start → target 的正序路径 */
    for (uint16_t i = 0; i < n; i++) path[i] = s_pathTmp[n - 1 - i];
    if (pathLen) *pathLen = n;
    return 1;
}

/* ───────────────────────── 单箱 Dijkstra 求解 ───────────────────────── */
/*
 * 状态 = (箱子位置, 小车所在侧 side)。
 * side 表示小车相对箱子的方位: 小车格 = 箱子格 + s_off[side]。
 * 每次推动后小车恰好落在箱子原来的格, 因此非初始状态下小车一定与箱子四邻相邻。
 * 状态总数 = W*H*4。
 *
 * 状态编码: stateIdx = (box.x * H + box.y) * 4 + side。
 */

/** 最大状态数: 每个格子 × 4 个方向(side) */
#define ST_N   (GRID_WIDTH_MAX * GRID_HEIGHT_MAX * 4)

/** 前驱标记: 表示从 carStart 出发的第一次推动(初始状态) */
#define ST_START_MARK  (-2)

/** 前驱标记: 无前驱 / 不可达 */
#define ST_NONE        (-1)

static int16_t s_dist[ST_N];         /**< Dijkstra 距离(代价)数组 */
static int16_t s_prev[ST_N];         /**< 前驱状态索引(ST_START_MARK / ST_NONE / 有效索引) */
static uint8_t s_pdir[ST_N];         /**< 进入该状态所用的推动方向 */
static uint8_t s_done[ST_N];         /**< Dijkstra 已访问标记 */
static PushStep s_recon[SBF_MAX_PUSHES];  /**< 单箱回溯缓冲(静态, 避免占用任务栈) */

/**
 * @brief 将(箱子坐标, side)编码为状态索引
 * @param box  箱子位置
 * @param side 小车在箱子的哪一侧(0=上, 1=下, 2=左, 3=右)
 */
static inline int state_idx(GridPos box, int side)
{
    return ((int)box.x * GRID_HEIGHT_MAX + (int)box.y) * 4 + side;
}

/**
 * @brief 从状态索引解码出箱子坐标
 * @param s 状态索引
 */
static inline GridPos state_box(int s)
{
    int bi = s >> 2;                                    /* bi = box.x * H + box.y */
    return pos_make(bi / GRID_HEIGHT_MAX, bi % GRID_HEIGHT_MAX);
}

/**
 * @brief 检查箱子能否被推往指定方向 pd
 * @param[out] stand   小车推动站位(箱子 pd 反向相邻格)
 * @param[out] nextBox 箱子被推后的落点
 * @return 1 可以推动 / 0 不可推(落点或站位不可通行)
 *
 * @note 推动前提: 箱子 pd 方向的落点可通行, 且小车站位(pd 反向)可通行。
 */
static uint8_t push_geom_ok(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t w, uint8_t h,
                            GridPos box, uint8_t pd,
                            GridPos *stand, GridPos *nextBox)
{
    GridPos nb = pos_add(box, s_off[pd]);               /* 箱子被推后落点 */
    GridPos st = pos_sub(box, s_off[pd]);               /* 小车推动站位(箱子反向) */
    if (!cell_walkable(grid, nb, w, h)) return 0;       /* 落点不可通行 */
    if (!cell_walkable(grid, st, w, h)) return 0;       /* 站位不可通行 */
    *stand = st; *nextBox = nb;
    return 1;
}

/**
 * @brief 单箱 Dijkstra 求解: 将指定箱子推到最近目的地的最优方案。
 * @param grid      地图(墙体 + 目的地)
 * @param carStart  小车初始位置
 * @param box       要推送的箱子位置
 * @param[out] outPush   输出的推动步骤序列
 * @param[out] outCount  推动步数
 * @param[out] outCarEnd 小车最终位置(推完后)
 * @param[out] outTarget 箱子送达的目的地坐标
 * @param[out] outCost   总代价(小车行走步数 + 推动次数)
 * @return 1 有解 / 0 无解(该箱无法送达任一目的地)
 *
 * @note 状态空间 = 箱子位置 × 小车在箱子四侧的方位, 总状态数 ST_N = W*H*4。
 *       使用 Dijkstra 算法求最小代价(行走步数 + 推动次数)。
 *       全局静态数组避免动态内存分配。
 */
uint8_t SBF_SolvePush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t w, uint8_t h,
                      GridPos carStart, GridPos box,
                      PushStep *outPush, uint16_t *outCount,
                      GridPos *outCarEnd, GridPos *outTarget, int16_t *outCost)
{
    /* 箱子起始就压在目的地上 → 已送达, 无需推动 */
    if (SBF_IsValidPos(box, w, h) && grid[box.x][box.y] == GRID_TARGET) {
        if (outCount) *outCount = 0;
        if (outCarEnd) *outCarEnd = carStart;
        if (outTarget) *outTarget = box;
        if (outCost) *outCost = 0;
        return 1;
    }

    /* 初始化 Dijkstra 数据结构 */
    for (int i = 0; i < ST_N; i++) {
        s_dist[i] = SBF_INF; s_prev[i] = ST_NONE; s_pdir[i] = DIR_NONE; s_done[i] = 0;
    }

    /* —— 第一阶段: 初始化 ——
     * 小车在 carStart, 把待推箱子当作障碍, 计算到各个推动站位的步数。
     * 对每个可行推动方向, 计算"走过去 + 推一下"的总代价, 作为初始状态。
     */
    walk_flood(grid, w, h, carStart, box, 1);              /* 把箱子当障碍做洪泛 */
    for (uint8_t pd = 0; pd < 4; pd++) {
        GridPos stand, nextBox;
        if (!push_geom_ok(grid, w, h, box, pd, &stand, &nextBox)) continue;
        int16_t wd = s_walk[stand.x][stand.y];              /* 从 carStart 走到站位的步数 */
        if (wd < 0) continue;                               /* 走不到站位 → 不可行 */
        int side = dir_opposite((Direction)pd);             /* 推完后小车落在箱子的哪一侧 */
        int ns = state_idx(nextBox, side);                  /* 新状态索引 */
        int16_t cost = (int16_t)(wd + 1);                   /* 代价 = 行走步数 + 1 次推动 */
        if (cost < s_dist[ns]) {
            s_dist[ns] = cost; s_prev[ns] = ST_START_MARK; s_pdir[ns] = pd;
        }
    }

    /* —— 第二阶段: Dijkstra 主循环 ——
     * 状态数最多 W*H*4(例如 12*16*4=768), 线性扫描取最小值即可, 无需堆优化。
     */
    int goal = ST_NONE;                                     /* 目标状态(箱子压上目的地) */
    for (;;) {
        /* 从未处理的状态中选取距离最小的 */
        int best = ST_NONE; int16_t bd = SBF_INF;
        for (int s = 0; s < ST_N; s++)
            if (!s_done[s] && s_dist[s] < bd) { bd = s_dist[s]; best = s; }
        if (best == ST_NONE) break;                         /* 所有可达状态已处理完 */
        s_done[best] = 1;                                   /* 标记已处理 */

        GridPos B = state_box(best);
        /* 箱子已压上某目的地 → 送达! 首个被取出的即最优解 */
        if (grid[B.x][B.y] == GRID_TARGET) { goal = best; break; }

        /* 从当前状态出发, 尝试所有可能的推动方向 */
        int side = best & 3;                                /* 解码: 小车在箱子的哪一侧 */
        GridPos car = pos_add(B, s_off[side]);              /* 小车当前位置 */
        walk_flood(grid, w, h, car, B, 1);                  /* 洪泛: 小车到各处的步数(箱子当障碍) */

        for (uint8_t pd = 0; pd < 4; pd++) {
            GridPos stand, nextBox;
            if (!push_geom_ok(grid, w, h, B, pd, &stand, &nextBox)) continue;
            int16_t wd = s_walk[stand.x][stand.y];          /* 从 car 走到站位的步数 */
            if (wd < 0) continue;                           /* 走不到 */
            int nside = dir_opposite((Direction)pd);        /* 推完后小车的新 side */
            int ns = state_idx(nextBox, nside);             /* 新状态 */
            if (s_done[ns]) continue;                       /* 已处理过 */
            int16_t cost = (int16_t)(s_dist[best] + wd + 1); /* 总代价 = 当前代价 + 行走 + 推动 */
            if (cost < s_dist[ns]) {                        /* 松弛操作 */
                s_dist[ns] = cost; s_prev[ns] = (int16_t)best; s_pdir[ns] = pd;
            }
        }
    }

    /* 无解: 该箱无法送达任一目的地 */
    if (goal == ST_NONE) {
        if (outCount) *outCount = 0;
        return 0;
    }

    /* —— 第三阶段: 回溯推动序列(从 goal 沿 s_prev 回到初始) —— */
    uint16_t n = 0;
    int s = goal;
    while (s != ST_NONE) {
        uint8_t pd = s_pdir[s];                             /* 推动方向 */
        GridPos nb = state_box(s);                          /* 推动后箱子落点 */
        GridPos bf = pos_sub(nb, s_off[pd]);                /* 推动前箱子位置(反推) */
        if (n < SBF_MAX_PUSHES) {
            s_recon[n].boxFrom  = bf;                       /* 箱子起始位置 */
            s_recon[n].boxTo    = nb;                       /* 箱子目标位置 */
            s_recon[n].pushDir  = (Direction)pd;            /* 推动方向 */
            s_recon[n].carStand = pos_sub(bf, s_off[pd]);   /* 小车站位(箱子反向相邻) */
            s_recon[n].boxId    = 0;                        /* 由上层调用者填写箱子 ID */
            s_recon[n].delivers = 0;                        /* 是否完成送达(稍后设置) */
            s_recon[n].isBomb   = 0;                        /* 箱子步, 非炸弹 */
            s_recon[n].detonates= 0;
            n++;
        }
        if (s_prev[s] == ST_START_MARK) break;              /* 回溯到初始推 */
        s = s_prev[s];
    }

    /* 反转得到正序推动序列(start → goal) */
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < n; i++) outPush[cnt++] = s_recon[n - 1 - i];
    if (cnt > 0) outPush[cnt - 1].delivers = 1;             /* 最后一步标记为"完成送达" */

    GridPos deliveredTarget = state_box(goal);              /* 箱子最终位置 = 目的地 */
    GridPos carEnd = (cnt > 0)
        ? pos_sub(deliveredTarget, s_off[outPush[cnt - 1].pushDir])  /* 小车落在箱子被推前的位置 */
        : carStart;

    /* 填充输出参数 */
    if (outCount)  *outCount  = cnt;
    if (outCarEnd) *outCarEnd = carEnd;
    if (outTarget) *outTarget = deliveredTarget;
    if (outCost)   *outCost   = s_dist[goal];
    return 1;
}

/* ───────────────────────── 多箱分配 + 排序(贪心) ───────────────────────── */

/**
 * @brief 构建单箱求解用的工作图
 * @param base       原始地图
 * @param[out] work  输出的工作图
 * @param boxes      所有箱子位置数组
 * @param boxAlive   箱子是否存活(未送达)标记
 * @param nBox       箱子总数
 * @param candidate  当前候选箱子索引(不将其视为障碍)
 * @param targets    所有目的地位置数组
 * @param tgtAlive   目的地是否存活(未占用)标记
 * @param nTgt       目的地总数
 *
 * @note 工作图 = 墙体 + 剩余目的地(标为 GRID_TARGET)
 *       + 其它未送达箱子作为障碍(候选箱自身位置留空)。
 */
static void build_work_grid(uint8_t base[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t work[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t w, uint8_t h,
                            const GridPos *boxes, const uint8_t *boxAlive, uint8_t nBox,
                            uint8_t candidate,
                            const GridPos *targets, const uint8_t *tgtAlive, uint8_t nTgt)
{
    /* 第一步: 复制墙体, 其余置为空地 */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            work[x][y] = (base[x][y] == GRID_OBSTACLE) ? GRID_OBSTACLE : GRID_EMPTY;

    /* 第二步: 标记剩余目的地(所有未占用的目标) */
    for (uint8_t t = 0; t < nTgt; t++)
        if (tgtAlive[t]) work[targets[t].x][targets[t].y] = GRID_TARGET;

    /* 第三步: 其它未送达箱子作为障碍(候选箱自身位置保持空地) */
    for (uint8_t b = 0; b < nBox; b++)
        if (boxAlive[b] && b != candidate)
            work[boxes[b].x][boxes[b].y] = GRID_OBSTACLE;
}

/* 全局静态工作数组, 避免频繁分配栈内存 */
static uint8_t    s_work[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];  /**< 单箱求解的工作图 */
static PushStep   s_tmpPush[SBF_MAX_PUSHES];                /**< 单次求解临时结果 */
static PushStep   s_bestPush[SBF_MAX_PUSHES];               /**< 本轮最优推动序列 */

/**
 * @brief 关卡一: 多箱分配 + 贪心排序
 * @param grid        原始地图
 * @param carStart    小车初始位置
 * @param launchZone  发车区坐标(全部送完后返回此处)
 * @param[out] plan   输出完整规划结果
 * @return 1 成功 / 0 无解
 *
 * @note 每轮从剩余箱子中贪心选择代价最小的送达, 直到所有箱子送达或死局。
 *       全部送达后规划返回发车区的最短路径。
 *       箱子与目的地不区分标志, 任意箱子送到任意目的地即可。
 */
uint8_t SBF_SolveAll(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                     uint8_t w, uint8_t h,
                     GridPos carStart, GridPos launchZone,
                     SokobanPlan *plan)
{
    /* —— 扫描地图: 收集所有箱子与目的地 —— */
    GridPos boxes[SBF_MAX_BOXES];   uint8_t boxAlive[SBF_MAX_BOXES];  uint8_t nBox = 0;
    GridPos targets[SBF_MAX_BOXES]; uint8_t tgtAlive[SBF_MAX_BOXES];  uint8_t nTgt = 0;

    for (uint8_t x = 0; x < w; x++) {
        for (uint8_t y = 0; y < h; y++) {
            if (grid[x][y] == GRID_BOX && nBox < SBF_MAX_BOXES) {
                boxes[nBox] = pos_make(x, y); boxAlive[nBox] = 1; nBox++;
            } else if (grid[x][y] == GRID_TARGET && nTgt < SBF_MAX_BOXES) {
                targets[nTgt] = pos_make(x, y); tgtAlive[nTgt] = 1; nTgt++;
            }
        }
    }

    /* 初始化输出结构 */
    plan->success = 0; plan->pushCount = 0; plan->boxCount = nBox;
    plan->returnLen = 0; plan->totalCarCost = 0; plan->carEnd = carStart;
    plan->bombUsed = 0; plan->bombCount = 0;
    plan->bombDetonatePos = pos_make(-1, -1);

    GridPos carPos = carStart;                              /* 小车当前位置(动态更新) */
    uint8_t delivered = 0;                                  /* 已送达箱子数 */

    /* —— 贪心循环: 每轮选择代价最小的(箱子, 目的地)对送达 —— */
    while (delivered < nBox) {
        int     bestBox  = -1;                              /* 本轮最优箱子索引 */
        int16_t bestCost = SBF_INF;                         /* 本轮最优代价 */
        uint16_t bestCnt = 0;                               /* 本轮最优推动步数 */
        GridPos bestCarEnd = carPos, bestTarget = pos_make(-1, -1);

        /* 遍历所有存活箱子, 分别求解取最优 */
        for (uint8_t i = 0; i < nBox; i++) {
            if (!boxAlive[i]) continue;                     /* 已送达, 跳过 */
            build_work_grid(grid, s_work, w, h, boxes, boxAlive, nBox, i,
                            targets, tgtAlive, nTgt);       /* 构建该箱的工作图 */

            uint16_t cnt = 0; GridPos carEnd, tgt; int16_t cost = SBF_INF;
            uint8_t ok = SBF_SolvePush(s_work, w, h, carPos, boxes[i],
                                       s_tmpPush, &cnt, &carEnd, &tgt, &cost);
            if (ok && cost < bestCost) {                    /* 找到更优解 */
                bestCost = cost; bestBox = i; bestCnt = cnt;
                bestCarEnd = carEnd; bestTarget = tgt;
                for (uint16_t k = 0; k < cnt; k++) s_bestPush[k] = s_tmpPush[k];
            }
        }

        if (bestBox < 0) {                                  /* 本轮无任何箱子可送达 → 死局 */
            plan->success = 0;
            return 0;
        }

        /* 追加最优箱子的完整推动序列到总规划中 */
        for (uint16_t k = 0; k < bestCnt; k++) {
            if (plan->pushCount >= SBF_MAX_PUSHES) break;   /* 缓冲区保护 */
            PushStep ps = s_bestPush[k];
            ps.boxId = (uint8_t)bestBox;                    /* 填入箱子索引 ID */
            plan->push[plan->pushCount++] = ps;
        }
        plan->deliverOrder[delivered]  = (uint8_t)bestBox;  /* 记录送达顺序 */
        plan->deliverTarget[delivered] = bestTarget;        /* 记录该箱送达的目的地 */
        plan->totalCarCost += (uint16_t)bestCost;           /* 累加总代价 */
        carPos = bestCarEnd;                                /* 更新小车位置 */

        /* 消费: 标记该箱子已送达, 对应目的地已占用 */
        boxAlive[bestBox] = 0;
        for (uint8_t t = 0; t < nTgt; t++)
            if (tgtAlive[t] && pos_eq(targets[t], bestTarget)) { tgtAlive[t] = 0; break; }

        delivered++;
    }

    /* —— 全部送达后, 规划返回发车区(纯墙体地图, 箱子已清空) —— */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_work[x][y] = (grid[x][y] == GRID_OBSTACLE) ? GRID_OBSTACLE : GRID_EMPTY;

    uint16_t rlen = 0;
    /* 返回路径第一段优先延续最后一次推动方向(可与队列末推段合并, 省一次停顿) */
    uint8_t retDir = (plan->pushCount > 0)
                   ? (uint8_t)plan->push[plan->pushCount - 1].pushDir
                   : SBF_DIR_ANY;
    if (SBF_FindWalkPath(s_work, w, h, carPos, launchZone, retDir,
                         plan->returnPath, &rlen)) {
        plan->returnLen = rlen;
        if (rlen > 0) plan->totalCarCost += (uint16_t)(rlen - 1);  /* 返回步数 = 路径格数 - 1 */
        plan->carEnd = launchZone;                                   /* 小车回到发车区 */
    } else {
        plan->returnLen = 0;                                         /* 送达成功但无法回到发车区 */
        plan->carEnd = carPos;
    }

    plan->success = 1;
    return 1;
}

/* ───────────────────────── 炸弹: 推动 + 引爆清墙 ─────────────────────────
 *
 * 炸弹被当作"可推物", 与箱子同款 (箱子位置, 小车所在侧) 状态做 Dijkstra(bomb_reach),
 * 但目标不是目的地, 而是"把炸弹推进相邻的墙格引爆"。引爆点(被撞墙格) = 引爆中心,
 * 以其为心的 (2*SBF_BOMB_RADIUS+1) 方形内的墙全部清空。
 *
 * SBF_SolveAllWithBomb 对"剩余炸弹 + 当前墙体 + 小车位置"做深度优先分支限界搜索。
 * 每个节点都尝试立刻完成箱子任务, 同时继续枚举下一颗炸弹及其全部可达引爆点,
 * 因而会比较不使用炸弹、使用任意子集、不同引爆顺序与不同引爆中心的总行驶代价。
 * ──────────────────────────────────────────────────────────────────────── */

/** @brief 以 center 为心、半径 SBF_BOMB_RADIUS 的方形内, 把墙(GRID_OBSTACLE)清成空地 */
static void clear_blast(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                        uint8_t w, uint8_t h, GridPos center)
{
    for (int dy = -SBF_BOMB_RADIUS; dy <= SBF_BOMB_RADIUS; dy++) {
        for (int dx = -SBF_BOMB_RADIUS; dx <= SBF_BOMB_RADIUS; dx++) {
            GridPos p = pos_make(center.x + dx, center.y + dy);
            if (!SBF_IsValidPos(p, w, h)) continue;
            if (grid[p.x][p.y] == GRID_OBSTACLE) grid[p.x][p.y] = GRID_EMPTY;
        }
    }
}

/* 炸弹移动 Dijkstra 结果(专用数组, 与单箱 SolvePush 的 s_dist 等分开,
 * 可跨后续 SBF_SolveAll 调用存活, 供回溯炸弹推动链) */
static int16_t s_bombDist[ST_N];
static int16_t s_bombPrev[ST_N];
static uint8_t s_bombPdir[ST_N];

/* 每个"可引爆墙格 × 撞墙方向"的最小推动代价 + 终态。
 * 同一墙格从不同方向引爆后，小车会停在墙的不同侧；连续使用多颗炸弹时，
 * 这些状态的后续可达性并不等价，不能像单炸弹方案那样只保留全局最便宜的一种。 */
static int16_t s_detCost [GRID_WIDTH_MAX][GRID_HEIGHT_MAX][4];
static int16_t s_detState[GRID_WIDTH_MAX][GRID_HEIGHT_MAX][4];

/**
 * @brief 在某终态(炸弹在 B, 小车在某侧)下, 枚举"把炸弹推进相邻墙格引爆"的候选, 松弛 s_det*
 * @param stateCost 到达该终态的代价
 * @param termState 终态索引(ST_START_MARK=炸弹起点未推动, 或有效状态索引)
 * @param B         炸弹当前格
 * @param moveGrid  炸弹移动障碍图(站位需在其上可站)
 * @param wallGrid  真实墙参照(原图; 仅 GRID_OBSTACLE 才是可被引爆的墙)
 * @note 调用前 s_walk 须为"从该终态小车位置、以 B 为额外障碍"的洪泛结果。
 */
static void bomb_try_detonate(int16_t stateCost, int termState, GridPos B,
                              uint8_t moveGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                              uint8_t wallGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                              uint8_t w, uint8_t h)
{
    for (uint8_t d = 0; d < 4; d++) {
        GridPos nb = pos_add(B, s_off[d]);          /* 撞向的墙格 = 引爆中心 */
        GridPos st = pos_sub(B, s_off[d]);          /* 推动站位(炸弹反向相邻) */
        if (!SBF_IsValidPos(nb, w, h)) continue;
        if (wallGrid[nb.x][nb.y] != GRID_OBSTACLE) continue;   /* 只能撞真实墙 */
        if (!cell_walkable(moveGrid, st, w, h)) continue;       /* 站位需可站 */
        int16_t wd = s_walk[st.x][st.y];
        if (wd < 0) continue;                                   /* 走不到站位 */
        int16_t cost = (int16_t)(stateCost + wd + 1);
        if (cost < s_detCost[nb.x][nb.y][d]) {
            s_detCost [nb.x][nb.y][d] = cost;
            s_detState[nb.x][nb.y][d] = (int16_t)termState;
        }
    }
}

/**
 * @brief 炸弹可达 + 引爆枚举: 在 moveGrid 上把炸弹当可推物做完整 Dijkstra(不提前终止),
 *        同时为每个可引爆墙格记录最小推动代价(写入 s_bombDist/Prev/Pdir 与 s_det*)。
 * @param moveGrid 炸弹移动障碍图(墙/箱子/其它炸弹=障碍; 活动炸弹自身格留空; 目的地=可走)
 * @param wallGrid 真实墙参照(原图)
 */
static void bomb_reach(uint8_t moveGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                       uint8_t wallGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                       uint8_t w, uint8_t h,
                       GridPos carStart, GridPos bomb)
{
    for (int i = 0; i < ST_N; i++) {
        s_bombDist[i] = SBF_INF; s_bombPrev[i] = ST_NONE; s_bombPdir[i] = DIR_NONE; s_done[i] = 0;
    }
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            for (uint8_t d = 0; d < 4; d++)
                s_detCost[x][y][d] = SBF_INF;

    /* —— 初态: 炸弹在 bomb, 小车在 carStart, 把炸弹当障碍洪泛 —— */
    walk_flood(moveGrid, w, h, carStart, bomb, 1);
    bomb_try_detonate(0, ST_START_MARK, bomb, moveGrid, wallGrid, w, h);  /* 起点旁就有墙 → 直接引爆 */
    for (uint8_t pd = 0; pd < 4; pd++) {
        GridPos stand, nextBox;
        if (!push_geom_ok(moveGrid, w, h, bomb, pd, &stand, &nextBox)) continue;
        int16_t wd = s_walk[stand.x][stand.y];
        if (wd < 0) continue;
        int side = dir_opposite((Direction)pd);
        int ns = state_idx(nextBox, side);
        int16_t cost = (int16_t)(wd + 1);
        if (cost < s_bombDist[ns]) {
            s_bombDist[ns] = cost; s_bombPrev[ns] = ST_START_MARK; s_bombPdir[ns] = pd;
        }
    }

    /* —— Dijkstra 主循环(全场, 不提前终止) —— */
    for (;;) {
        int best = ST_NONE; int16_t bd = SBF_INF;
        for (int s = 0; s < ST_N; s++)
            if (!s_done[s] && s_bombDist[s] < bd) { bd = s_bombDist[s]; best = s; }
        if (best == ST_NONE) break;
        s_done[best] = 1;

        GridPos B = state_box(best);
        int side = best & 3;
        GridPos car = pos_add(B, s_off[side]);
        walk_flood(moveGrid, w, h, car, B, 1);

        bomb_try_detonate(s_bombDist[best], best, B, moveGrid, wallGrid, w, h);

        for (uint8_t pd = 0; pd < 4; pd++) {
            GridPos stand, nextBox;
            if (!push_geom_ok(moveGrid, w, h, B, pd, &stand, &nextBox)) continue;
            int16_t wd = s_walk[stand.x][stand.y];
            if (wd < 0) continue;
            int nside = dir_opposite((Direction)pd);
            int ns = state_idx(nextBox, nside);
            if (s_done[ns]) continue;
            int16_t cost = (int16_t)(s_bombDist[best] + wd + 1);
            if (cost < s_bombDist[ns]) {
                s_bombDist[ns] = cost; s_bombPrev[ns] = (int16_t)best; s_bombPdir[ns] = pd;
            }
        }
    }
}

/**
 * @brief 回溯炸弹推动序列: 把炸弹从起点推到撞墙引爆 center(正序, 末步 detonates=1)
 * @param center      引爆中心(被撞墙格)
 * @param detDir      把炸弹推入 center 的方向；对应候选须可达
 * @param bombStart   炸弹起点
 * @param[out] out    推动步序列(全 isBomb=1; 末步 detonates=1)
 * @param[out] outCarAfter 引爆后小车位置(= 末步 boxFrom = 终态炸弹格 B)
 * @return 推动步数(含引爆步); 0=该 center 不可引爆
 * @note 使用 s_bombPrev/s_bombPdir/s_detState(均为专用数组), 不依赖 SolveAll 的共享数组。
 */
static uint16_t bomb_reconstruct(GridPos center, uint8_t detDir,
                                 GridPos bombStart,
                                 PushStep *out, GridPos *outCarAfter)
{
    if (detDir >= 4 || s_detCost[center.x][center.y][detDir] >= SBF_INF) return 0;
    int termState = s_detState[center.x][center.y][detDir];
    GridPos B = (termState == ST_START_MARK) ? bombStart : state_box(termState);

    /* 普通推动链(termState → START), 逆序暂存 s_recon */
    uint16_t n = 0;
    if (termState != ST_START_MARK) {
        int s = termState;
        while (s != ST_NONE) {
            uint8_t pd = s_bombPdir[s];
            GridPos nb = state_box(s);
            GridPos bf = pos_sub(nb, s_off[pd]);
            if (n >= SBF_MAX_PUSHES) return 0; /* 必须为末尾引爆步留出有效空间 */
            s_recon[n].boxFrom   = bf;
            s_recon[n].boxTo     = nb;
            s_recon[n].pushDir   = (Direction)pd;
            s_recon[n].carStand  = pos_sub(bf, s_off[pd]);
            s_recon[n].boxId     = 0;
            s_recon[n].delivers  = 0;
            s_recon[n].isBomb    = 1;
            s_recon[n].detonates = 0;
            n++;
            if (s_bombPrev[s] == ST_START_MARK) break;
            s = s_bombPrev[s];
        }
    }

    /* 反转为正序 */
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < n; i++) out[cnt++] = s_recon[n - 1 - i];

    /* 末步: 把炸弹 B 推进墙格 center 引爆 */
    if (cnt >= SBF_MAX_PUSHES) return 0;
    out[cnt].boxFrom   = B;
    out[cnt].boxTo     = center;
    out[cnt].pushDir   = (Direction)detDir;
    out[cnt].carStand  = pos_sub(B, s_off[detDir]);
    out[cnt].boxId     = 0;
    out[cnt].delivers  = 0;
    out[cnt].isBomb    = 1;
    out[cnt].detonates = 1;
    cnt++;
    if (outCarAfter) *outCarAfter = B;
    return cnt;
}

/* 多炸弹搜索全部使用静态缓冲, 避免递归层在任务栈上放置大数组。 */
static uint8_t s_bombMoveGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static uint8_t s_modGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static uint8_t s_bombSearchGrid[SBF_MAX_BOXES + 1][GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static uint8_t s_bestBombGrid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static SokobanPlan s_subPlan;

static GridPos s_searchBombs[SBF_MAX_BOXES];
static uint8_t s_searchBombTotal;
static PushStep s_searchStepPush[SBF_MAX_PUSHES];
static PushStep s_searchCurrentPush[SBF_MAX_PUSHES];
static PushStep s_searchBestPush[SBF_MAX_PUSHES];
static uint16_t s_searchCurrentPushCount;
static uint16_t s_searchBestPushCount;
static GridPos s_searchCurrentCenters[SBF_MAX_BOXES];
static GridPos s_searchBestCenters[SBF_MAX_BOXES];
static uint8_t s_searchCurrentBombCount;
static uint8_t s_searchBestBombCount;
static GridPos s_searchBestCarAfter;
static int32_t s_searchBestTotal;

/* 穷举 16x12 地图上的全部引爆点会让 3 颗炸弹产生数十万次子求解。
 * 每颗炸弹只扩展综合质量最好的候选；不同方向仍分别保留，以免破坏后续可达性。 */
#define SBF_BOMB_BRANCH_MAX   8
typedef struct {
    GridPos center;
    uint8_t dir;
    uint8_t cleared;
    int16_t cost;
} BombCandidate;
static BombCandidate s_bombCandidate[SBF_BOMB_BRANCH_MAX];

static uint8_t bomb_cleared_count(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                  uint8_t w, uint8_t h, GridPos center)
{
    uint8_t count = 0;
    for (int dy = -SBF_BOMB_RADIUS; dy <= SBF_BOMB_RADIUS; dy++)
        for (int dx = -SBF_BOMB_RADIUS; dx <= SBF_BOMB_RADIUS; dx++) {
            GridPos p = pos_make(center.x + dx, center.y + dy);
            if (SBF_IsValidPos(p, w, h) && grid[p.x][p.y] == GRID_OBSTACLE) count++;
        }
    return count;
}

/* 排序键优先清更多墙，再选推动代价小的候选。用有界插入避免动态内存。 */
static uint8_t bomb_collect_candidates(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                       uint8_t w, uint8_t h)
{
    uint8_t count = 0;
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            for (uint8_t d = 0; d < 4; d++) {
                if (s_detCost[x][y][d] >= SBF_INF) continue;
                BombCandidate c = { pos_make(x, y), d,
                                    bomb_cleared_count(grid, w, h, pos_make(x, y)),
                                    s_detCost[x][y][d] };
                uint8_t at = count;
                if (at > SBF_BOMB_BRANCH_MAX) at = SBF_BOMB_BRANCH_MAX;
                while (at > 0) {
                    BombCandidate *p = &s_bombCandidate[at - 1];
                    if (p->cleared > c.cleared ||
                        (p->cleared == c.cleared && p->cost <= c.cost)) break;
                    if (at < SBF_BOMB_BRANCH_MAX) s_bombCandidate[at] = *p;
                    at--;
                }
                if (at < SBF_BOMB_BRANCH_MAX) {
                    s_bombCandidate[at] = c;
                    if (count < SBF_BOMB_BRANCH_MAX) count++;
                }
            }
    return count;
}

/** 保存当前节点的完整候选。调用前 s_modGrid 是炸弹已转障碍的箱子求解图。 */
static void bomb_save_best(int32_t total, GridPos carAfter,
                           uint8_t w, uint8_t h)
{
    s_searchBestTotal = total;
    s_searchBestCarAfter = carAfter;
    s_searchBestPushCount = s_searchCurrentPushCount;
    s_searchBestBombCount = s_searchCurrentBombCount;
    for (uint16_t i = 0; i < s_searchCurrentPushCount; i++)
        s_searchBestPush[i] = s_searchCurrentPush[i];
    for (uint8_t i = 0; i < s_searchCurrentBombCount; i++)
        s_searchBestCenters[i] = s_searchCurrentCenters[i];
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_bestBombGrid[x][y] = s_modGrid[x][y];
}

/**
 * @brief 枚举从当前状态继续引爆任意剩余炸弹的所有方案。
 *
 * 搜索深度等于已消耗炸弹数, 因此必然终止。每次引爆至少清除作为中心的一个墙格。
 * 深层搜索会覆盖 bomb_reach 的全局结果, 返回后重跑当前炸弹即可恢复并继续枚举。
 */
static void bomb_search(uint8_t depth, uint8_t w, uint8_t h,
                        GridPos carStart, GridPos launchZone,
                        int32_t bombCost)
{
    uint8_t (*nodeGrid)[GRID_HEIGHT_MAX] = s_bombSearchGrid[depth];

    if (bombCost >= s_searchBestTotal) return; /* 后续代价非负 */

    /* 任意中间状态都允许停止使用炸弹。剩余炸弹对箱子/小车仍是障碍。 */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_modGrid[x][y] = (nodeGrid[x][y] == GRID_BOMB)
                            ? GRID_OBSTACLE : nodeGrid[x][y];

    if (SBF_SolveAll(s_modGrid, w, h, carStart, launchZone, &s_subPlan)) {
        int32_t total = bombCost + (int32_t)s_subPlan.totalCarCost;
        if (total < s_searchBestTotal &&
            (uint32_t)s_searchCurrentPushCount + s_subPlan.pushCount <= SBF_MAX_PUSHES)
            bomb_save_best(total, carStart, w, h);
    }

    if (depth >= s_searchBombTotal) return;

    for (uint8_t bi = 0; bi < s_searchBombTotal; bi++) {
        GridPos bomb = s_searchBombs[bi];
        if (nodeGrid[bomb.x][bomb.y] != GRID_BOMB) continue; /* 已引爆 */

        /* 墙/箱子/其它炸弹均不可通行, 仅当前活动炸弹的起点留空。 */
        for (uint8_t x = 0; x < w; x++) {
            for (uint8_t y = 0; y < h; y++) {
                uint8_t cell = nodeGrid[x][y];
                s_bombMoveGrid[x][y] = (cell == GRID_BOX || cell == GRID_BOMB)
                                     ? GRID_OBSTACLE : cell;
            }
        }
        s_bombMoveGrid[bomb.x][bomb.y] = GRID_EMPTY;
        bomb_reach(s_bombMoveGrid, nodeGrid, w, h, carStart, bomb);

        uint8_t candidateCount = bomb_collect_candidates(nodeGrid, w, h);
        for (uint8_t ci = 0; ci < candidateCount; ci++) {
                    /* 递归会复用候选缓冲；进入递归前复制当前项。 */
                    BombCandidate candidate = s_bombCandidate[ci];
                    GridPos center = candidate.center;
                    uint8_t detDir = candidate.dir;
                    int16_t stepCost = candidate.cost;
                    int32_t nextCost = bombCost + (int32_t)stepCost;
                    if (nextCost >= s_searchBestTotal) continue;

                    GridPos carAfter;
                    uint16_t stepCount = bomb_reconstruct(center, detDir, bomb,
                                                           s_searchStepPush, &carAfter);
                    if (stepCount == 0 ||
                        (uint32_t)s_searchCurrentPushCount + stepCount > SBF_MAX_PUSHES)
                        continue;

                    uint8_t (*nextGrid)[GRID_HEIGHT_MAX] = s_bombSearchGrid[depth + 1];
                    for (uint8_t xx = 0; xx < w; xx++)
                        for (uint8_t yy = 0; yy < h; yy++)
                            nextGrid[xx][yy] = nodeGrid[xx][yy];
                    nextGrid[bomb.x][bomb.y] = GRID_EMPTY;
                    clear_blast(nextGrid, w, h, center);

                    uint16_t oldPushCount = s_searchCurrentPushCount;
                    for (uint16_t i = 0; i < stepCount; i++)
                        s_searchCurrentPush[s_searchCurrentPushCount++] = s_searchStepPush[i];
                    s_searchCurrentCenters[s_searchCurrentBombCount++] = center;

                    bomb_search((uint8_t)(depth + 1), w, h, carAfter, launchZone, nextCost);

                    s_searchCurrentBombCount--;
                    s_searchCurrentPushCount = oldPushCount;

                    /* 递归层使用同一组 Dijkstra 缓冲; 恢复父节点结果后再看后续方向。 */
                    for (uint8_t xx = 0; xx < w; xx++) {
                        for (uint8_t yy = 0; yy < h; yy++) {
                            uint8_t cell = nodeGrid[xx][yy];
                            s_bombMoveGrid[xx][yy] = (cell == GRID_BOX || cell == GRID_BOMB)
                                                       ? GRID_OBSTACLE : cell;
                        }
                    }
                    s_bombMoveGrid[bomb.x][bomb.y] = GRID_EMPTY;
                    bomb_reach(s_bombMoveGrid, nodeGrid, w, h, carStart, bomb);
                    /* bomb_reach 已覆盖候选缓冲，恢复父层排序表。 */
                    candidateCount = bomb_collect_candidates(nodeGrid, w, h);
        }
    }
}

uint8_t SBF_SolveAllWithBomb(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h,
                             GridPos carStart, GridPos launchZone,
                             SokobanPlan *plan)
{
    /* —— 收集炸弹位置 —— */
    uint8_t nBomb = 0;
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            if (grid[x][y] == GRID_BOMB && nBomb < SBF_MAX_BOXES)
                s_searchBombs[nBomb++] = pos_make(x, y);

    /* —— 无炸弹 → 等价于 SBF_SolveAll —— */
    if (nBomb == 0) {
        return SBF_SolveAll(grid, w, h, carStart, launchZone, plan);
    }

    s_searchBombTotal = nBomb;
    s_searchCurrentPushCount = 0;
    s_searchBestPushCount = 0;
    s_searchCurrentBombCount = 0;
    s_searchBestBombCount = 0;
    s_searchBestTotal = 0x7FFFFFFF;
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_bombSearchGrid[0][x][y] = grid[x][y];

    bomb_search(0, w, h, carStart, launchZone, 0);

    /* —— 所有炸弹组合均无解 —— */
    if (s_searchBestTotal == 0x7FFFFFFF) {
        plan->success = 0;
        plan->bombUsed = 0;
        plan->bombCount = 0;
        plan->bombDetonatePos = pos_make(-1, -1);
        return 0;
    }

    /* 最优炸墙状态已保存; 重算箱子子方案并拼接炸弹链。 */
    SBF_SolveAll(s_bestBombGrid, w, h, s_searchBestCarAfter, launchZone, &s_subPlan);

    plan->success  = 1;
    plan->boxCount = s_subPlan.boxCount;

    uint16_t pc = 0;
    for (uint16_t i = 0; i < s_searchBestPushCount && pc < SBF_MAX_PUSHES; i++)
        plan->push[pc++] = s_searchBestPush[i];             /* 多颗炸弹推动链在前 */
    for (uint16_t i = 0; i < s_subPlan.pushCount && pc < SBF_MAX_PUSHES; i++)
        plan->push[pc++] = s_subPlan.push[i];               /* 箱子推动链在后 */
    plan->pushCount = pc;

    for (uint8_t i = 0; i < s_subPlan.boxCount; i++) {
        plan->deliverOrder[i]  = s_subPlan.deliverOrder[i];
        plan->deliverTarget[i] = s_subPlan.deliverTarget[i];
    }
    for (uint16_t i = 0; i < s_subPlan.returnLen && i < SBF_MAX_PATH; i++)
        plan->returnPath[i] = s_subPlan.returnPath[i];
    plan->returnLen        = s_subPlan.returnLen;
    plan->carEnd           = s_subPlan.carEnd;
    plan->totalCarCost = (s_searchBestTotal > 0xFFFF)
                       ? 0xFFFFu : (uint16_t)s_searchBestTotal;
    plan->bombCount = s_searchBestBombCount;
    plan->bombUsed = (s_searchBestBombCount > 0) ? 1u : 0u;
    plan->bombDetonatePos = (s_searchBestBombCount > 0)
                           ? s_searchBestCenters[0] : pos_make(-1, -1);
    for (uint8_t i = 0; i < s_searchBestBombCount; i++)
        plan->bombDetonatePositions[i] = s_searchBestCenters[i];
    return 1;
}

/* ───────────────────────── 车头朝向计算(识别用) ───────────────────────── */

/**
 * @brief 计算网格向量 (dx, dy) 相对"网格上方"的顺时针夹角
 * @return 角度(度, [0, 360))
 *
 * @note 网格 y 向下, 顺时针(俯视)即 上→右→下→左, 与 IMU660RB 航向一致。
 *       使用 atan2f(dx, -dy) 实现: 上(0,-1)→0°, 右(1,0)→90°, 下(0,1)→180°, 左(-1,0)→270°。
 */
static float sbf_angle_from_up_deg(int dx, int dy)
{
    if (dx == 0 && dy == 0) return 0.0f;
    float a = atan2f((float)dx, (float)(-dy)) * (180.0f / 3.14159265358979f);
    if (a < 0.0f) a += 360.0f;                              /* 归一化到 [0, 360) */
    return a;
}

/**
 * @brief 获取小车"前进方向"相对网格上方的基准角度
 * @note 根据 s_dirToCarMove 映射表查找哪个网格方向对应 CAR_MOVE_FORWARD,
 *       然后计算该方向的绝对角度。默认车头=网格上 → 0°。
 */
static float sbf_forward_base_deg(void)
{
    for (int d = 0; d < 4; d++)
        if (s_dirToCarMove[d] == CAR_MOVE_FORWARD)
            return sbf_angle_from_up_deg(s_off[d].x, s_off[d].y);
    return 0.0f;                                            /* 未找到, 默认 0° */
}

/**
 * @brief 计算小车面对某物品时应转到的航向角度
 * @param carStart  小车当前位置
 * @param item      目标物品坐标
 * @return 角度(度, [0, 360)), 相对小车初始车头朝向的顺时针角度
 */
float SBF_FacingAngleDeg(GridPos carStart, GridPos item)
{
    float a    = sbf_angle_from_up_deg(item.x - carStart.x, item.y - carStart.y);
    float base = sbf_forward_base_deg();                    /* 车头基准方向 */
    float h    = a - base;                                  /* 相对车头初始朝向的目标航向 */
    while (h < 0.0f)    h += 360.0f;                        /* 归一化 */
    while (h >= 360.0f) h -= 360.0f;
    return h;
}

/**
 * @brief 构建"车头依次朝向各目标"的识别动作序列
 * @param items     目标物品坐标数组
 * @param n         物品个数
 * @param[out] outSeq 输出的朝向步骤序列(按由近到远排序)
 * @return 实际输出的步骤数
 *
 * @note 先按由近到远排序, 再逐个计算车头朝向角度。
 */
uint8_t SBF_BuildFacingSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                uint8_t w, uint8_t h, GridPos carStart,
                                const GridPos *items, uint8_t n,
                                SBF_FacingStep *outSeq)
{
    if (n == 0 || items == NULL || outSeq == NULL) return 0;
    if (n > 2 * SBF_MAX_BOXES) n = 2 * SBF_MAX_BOXES;      /* 安全截断 */

    /* 先求"由近到远"的访问顺序 */
    uint8_t order[2 * SBF_MAX_BOXES];
    uint8_t m = SBF_RecognitionOrder(grid, w, h, carStart, items, n, order);

    /* 再逐个算朝向 */
    for (uint8_t k = 0; k < m; k++) {
        GridPos p = items[order[k]];
        outSeq[k].pos       = p;                            /* 物品坐标 */
        outSeq[k].coarseDir = SBF_FaceDir(carStart, p);     /* 粗粒度方向(上下左右) */
        outSeq[k].angleDeg  = SBF_FacingAngleDeg(carStart, p); /* 精确角度 */
    }
    return m;
}

/* ───────────────────────── 关卡二: 带标志固定配对 ───────────────────────── */

/**
 * @brief 粗粒度方向判断: 根据主导轴给出上下左右大方向
 * @return 主导轴方向(DIR_UP/DIR_DOWN/DIR_LEFT/DIR_RIGHT), 或 DIR_NONE(同格)
 *
 * @note 比较 |dx| 与 |dy|, 取绝对值更大的轴作为主导方向。
 *       例如 dx=-5, dy=2 → 主导轴 x → 返回 DIR_LEFT。
 */
Direction SBF_FaceDir(GridPos from, GridPos to)
{
    int dx = to.x - from.x;
    int dy = to.y - from.y;
    int adx = (dx < 0) ? -dx : dx;                          /* |dx| */
    int ady = (dy < 0) ? -dy : dy;                          /* |dy| */
    if (adx == 0 && ady == 0) return DIR_NONE;              /* 同格 */
    if (adx >= ady) return (dx > 0) ? DIR_RIGHT : DIR_LEFT; /* 主导轴为 x */
    return (dy > 0) ? DIR_DOWN : DIR_UP;                    /* 主导轴为 y */
}

/**
 * @brief 识别顺序: 按小车行走距离由近到远排列物品
 * @param items     物品坐标数组
 * @param n         物品个数
 * @param[out] outOrder 输出的物品索引排序(由近到远)
 * @return 排序后的物品个数
 *
 * @note 从小车出发做一次 BFS 洪泛(仅墙体), 得到到各格的最短步数,
 *       然后按距离升序排列。不可达的物品排在最后。
 */
uint8_t SBF_RecognitionOrder(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t w, uint8_t h, GridPos carStart,
                             const GridPos *items, uint8_t n,
                             uint8_t *outOrder)
{
    if (n == 0 || items == NULL || outOrder == NULL) return 0;
    if (n > 2 * SBF_MAX_BOXES) n = 2 * SBF_MAX_BOXES;      /* 安全截断 */

    /* 从小车出发做一次行走洪泛(仅墙体, blockValid=0), 得到各格最短步数 */
    walk_flood(grid, w, h, carStart, carStart, 0);

    /* 获取每个物品的行走距离 */
    int16_t dist[2 * SBF_MAX_BOXES];
    for (uint8_t i = 0; i < n; i++) {
        GridPos p = items[i];
        int16_t d = SBF_IsValidPos(p, w, h) ? s_walk[p.x][p.y] : -1;
        dist[i]     = (d < 0) ? SBF_INF : d;                /* 不可达 → 最大值, 排最后 */
        outOrder[i] = i;                                    /* 初始顺序 = 原始索引 */
    }

    /* 稳定插入排序: 按距离升序(由近到远), 距离相等时保持原序 */
    for (uint8_t i = 1; i < n; i++) {
        uint8_t key = outOrder[i];
        int16_t dk  = dist[key];
        int     j   = (int)i - 1;
        while (j >= 0 && dist[outOrder[j]] > dk) {
            outOrder[j + 1] = outOrder[j];
            j--;
        }
        outOrder[j + 1] = key;
    }
    return n;
}

/**
 * @brief 关卡二工作图构建: 墙体 + 仅"目标目的地"标 GRID_TARGET + 其它未送达箱子标障碍
 * @param onlyTarget  当前候选箱子唯一对应的目的地(由标志匹配决定)
 *
 * @note 与关卡一的 build_work_grid 不同: 此处只标一个目的地, 其它目的地保持空地,
 *       箱子可以路过它们但不会在那里"消失"(非目标目的地不触发送达)。
 */
static void build_labeled_work(uint8_t base[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                               uint8_t w, uint8_t h,
                               const GridPos *boxes, const uint8_t *boxAlive, uint8_t nBox,
                               uint8_t candidate, GridPos onlyTarget)
{
    /* 复制墙体, 其余置为空地 */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_work[x][y] = (base[x][y] == GRID_OBSTACLE) ? GRID_OBSTACLE : GRID_EMPTY;

    /* 仅标记本箱对应标志的目的地 */
    s_work[onlyTarget.x][onlyTarget.y] = GRID_TARGET;

    /* 其它未送达箱子作为障碍(候选箱自身保持空地) */
    for (uint8_t b = 0; b < nBox; b++)
        if (boxAlive[b] && b != candidate)
            s_work[boxes[b].x][boxes[b].y] = GRID_OBSTACLE;
}

/**
 * @brief 关卡二: 带标志固定配对求解
 * @param grid        原始地图
 * @param carStart    小车初始位置
 * @param launchZone  发车区坐标
 * @param scene       识别结果(箱子/目的地及其标志 label)
 * @param[out] plan   输出完整规划结果
 * @return 1 成功 / 0 无解
 *
 * @note 与关卡一(SBF_SolveAll)的区别:
 *       箱子与目的地通过 label(标志) 一一配对, 不可交叉匹配。
 *       车头朝向各目标的识别动作由 SBF_BuildFacingSequence 完成, 不在此函数内。
 *       boxId 使用 label 标志值而非数组索引。
 */
uint8_t SBF_SolveLabeled(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                         uint8_t w, uint8_t h,
                         GridPos carStart, GridPos launchZone,
                         const SBF_Recognition *scene,
                         SokobanPlan *plan)
{
    /* —— 载入识别结果: 箱子与目的地各自带 label 标志 —— */
    GridPos boxes[SBF_MAX_BOXES];  uint8_t boxLabel[SBF_MAX_BOXES];  uint8_t boxAlive[SBF_MAX_BOXES];
    GridPos tgts[SBF_MAX_BOXES];   uint8_t tgtLabel[SBF_MAX_BOXES];  uint8_t tgtAlive[SBF_MAX_BOXES];
    uint8_t nBox = scene->boxCount, nTgt = scene->targetCount;
    if (nBox > SBF_MAX_BOXES) nBox = SBF_MAX_BOXES;
    if (nTgt > SBF_MAX_BOXES) nTgt = SBF_MAX_BOXES;
    for (uint8_t i = 0; i < nBox; i++) {
        boxes[i] = scene->boxes[i].pos; boxLabel[i] = scene->boxes[i].label; boxAlive[i] = 1;
    }
    for (uint8_t i = 0; i < nTgt; i++) {
        tgts[i] = scene->targets[i].pos; tgtLabel[i] = scene->targets[i].label; tgtAlive[i] = 1;
    }

    /* 初始化输出结构 */
    plan->success = 0; plan->pushCount = 0; plan->boxCount = nBox;
    plan->returnLen = 0; plan->totalCarCost = 0; plan->carEnd = carStart;
    plan->bombUsed = 0; plan->bombCount = 0;
    plan->bombDetonatePos = pos_make(-1, -1);

    GridPos carPos = carStart;
    uint8_t delivered = 0;

    /* —— 贪心循环: 每轮选择代价最小的(箱子, 其标志匹配的目的地)对 —— */
    while (delivered < nBox) {
        int      bestBox = -1, bestTgt = -1;
        int16_t  bestCost = SBF_INF;
        uint16_t bestCnt = 0;
        GridPos  bestCarEnd = carPos, bestTarget = pos_make(-1, -1);

        for (uint8_t i = 0; i < nBox; i++) {
            if (!boxAlive[i]) continue;
            /* 找到与该箱子同标志且未送达的目的地 */
            int mt = -1;
            for (uint8_t t = 0; t < nTgt; t++)
                if (tgtAlive[t] && tgtLabel[t] == boxLabel[i]) { mt = t; break; }
            if (mt < 0) continue;                              /* 该箱暂无匹配的目的地 */

            build_labeled_work(grid, w, h, boxes, boxAlive, nBox, i, tgts[mt]);

            uint16_t cnt = 0; GridPos carEnd, tgt; int16_t cost = SBF_INF;
            uint8_t ok = SBF_SolvePush(s_work, w, h, carPos, boxes[i],
                                       s_tmpPush, &cnt, &carEnd, &tgt, &cost);
            if (ok && cost < bestCost) {
                bestCost = cost; bestBox = i; bestTgt = mt; bestCnt = cnt;
                bestCarEnd = carEnd; bestTarget = tgt;
                for (uint16_t k = 0; k < cnt; k++) s_bestPush[k] = s_tmpPush[k];
            }
        }

        if (bestBox < 0) { plan->success = 0; return 0; }     /* 无可送达箱子(死局/标志缺失) */

        /* 追加推动序列, boxId 使用标志(label)值而非数组索引 */
        for (uint16_t k = 0; k < bestCnt; k++) {
            if (plan->pushCount >= SBF_MAX_PUSHES) break;
            PushStep ps = s_bestPush[k];
            ps.boxId = boxLabel[bestBox];                      /* 用标志值标识箱子 */
            plan->push[plan->pushCount++] = ps;
        }
        plan->deliverOrder[delivered]  = boxLabel[bestBox];
        plan->deliverTarget[delivered] = bestTarget;
        plan->totalCarCost += (uint16_t)bestCost;
        carPos = bestCarEnd;

        /* 消费该箱子与对应目的地 */
        boxAlive[bestBox] = 0;
        tgtAlive[bestTgt] = 0;
        delivered++;
    }

    /* 全部送达后, 规划返回发车区(纯墙体地图) */
    for (uint8_t x = 0; x < w; x++)
        for (uint8_t y = 0; y < h; y++)
            s_work[x][y] = (grid[x][y] == GRID_OBSTACLE) ? GRID_OBSTACLE : GRID_EMPTY;

    uint16_t rlen = 0;
    /* 返回路径第一段优先延续最后一次推动方向(可与队列末推段合并, 省一次停顿) */
    uint8_t retDir = (plan->pushCount > 0)
                   ? (uint8_t)plan->push[plan->pushCount - 1].pushDir
                   : SBF_DIR_ANY;
    if (SBF_FindWalkPath(s_work, w, h, carPos, launchZone, retDir,
                         plan->returnPath, &rlen)) {
        plan->returnLen = rlen;
        if (rlen > 0) plan->totalCarCost += (uint16_t)(rlen - 1);
        plan->carEnd = launchZone;
    } else {
        plan->returnLen = 0;                                   /* 无法回到发车区 */
        plan->carEnd = carPos;
    }

    plan->success = 1;
    return 1;
}
