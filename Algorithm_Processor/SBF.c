/**
 * @file SBF.c
 * @brief 推箱子路径规划算法实现
 * @author RT1064
 * @date 2026
 */

#include "SBF.h"

#ifndef NULL
#define NULL ((void*)0)
#endif

/**
 * @brief 内部使用的访问标记数组
 * 
 * 用于BFS算法中标记已访问的格子
 * 静态变量,整个模块共享
 */
static uint8_t visited[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

/**
 * @brief 内部使用的父节点数组
 * 
 * 用于BFS算法中记录每个节点的父节点,用于路径回溯
 * parent[x][y] 表示从哪个节点到达(x,y)
 */
static GridPos parent[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

/**
 * @brief 四个方向的坐标偏移量(内部使用)
 * 
 * 用于计算四方向移动时的新坐标:
 * - 0: 上 {0, -1}
 * - 1: 下 {0, +1}
 * - 2: 左 {-1, 0}
 * - 3: 右 {+1, 0}
 */
static const GridPos dirOffset[4] = {
    {0, -1},  {0, 1},  {-1, 0},  {1, 0}
};

/**
 * @brief 四个方向的后方位置偏移量(内部使用)
 * 
 * 用于计算推箱子时小车应站的位置(箱子后方):
 * - 0: DIR_UP    -> {0, +1}  小车在箱子下方
 * - 1: DIR_DOWN  -> {0, -1}  小车在箱子上方
 * - 2: DIR_LEFT  -> {+1, 0}  小车在箱子右方
 * - 3: DIR_RIGHT -> {-1, 0}  小车在箱子左方
 */
static const GridPos behindOffset[4] = {
    {0, 1},   {0, -1}, {1, 0},   {-1, 0}
};

/**
 * @brief 方向偏移量数组(外部可访问)
 * 
 * 供外部模块使用,用于方向到坐标偏移的转换
 */
const GridPos SBF_DirOffset[4] = {
    {0, -1},  {0, 1},  {-1, 0},  {1, 0}
};

/**
 * @brief BFS算法使用的循环队列
 * 
 * 手动实现的循环队列,避免使用动态内存分配
 * 适用于嵌入式系统的固定内存需求
 */
typedef struct {
    GridPos data[PATH_MAX_LEN];   /**< 队列数据存储区 */
    uint8_t front;                 /**< 队首索引 */
    uint8_t rear;                   /**< 队尾索引 */
    uint8_t count;                 /**< 当前队列元素数量 */
} BFSQueue;

/**
 * @brief 初始化循环队列
 * 
 * 将队列置为空状态
 * 
 * @param q 指向队列结构体的指针
 * @return 无返回值
 */
static void BFSQueue_Init(BFSQueue *q) {
    q->front = 0;
    q->rear = 0;
    q->count = 0;
}

/**
 * @brief 检查队列是否为空
 * 
 * @param q 指向队列结构体的指针
 * @return uint8_t 
 *         - 1: 队列为空
 *         - 0: 队列非空
 */
static uint8_t BFSQueue_IsEmpty(BFSQueue *q) {
    return (q->count == 0);
}

/**
 * @brief 检查队列是否已满
 * 
 * @param q 指向队列结构体的指针
 * @return uint8_t 
 *         - 1: 队列已满
 *         - 0: 队列未满
 */
static uint8_t BFSQueue_IsFull(BFSQueue *q) {
    return (q->count >= PATH_MAX_LEN);
}

/**
 * @brief 入队操作
 * 
 * 将一个位置加入队列尾部
 * 
 * @param q 指向队列结构体的指针
 * @param pos 要加入的位置
 * @return uint8_t 
 *         - 1: 入队成功
 *         - 0: 队列已满,入队失败
 */
static uint8_t BFSQueue_Enqueue(BFSQueue *q, GridPos pos) {
    if (BFSQueue_IsFull(q)) return 0;
    q->data[q->rear] = pos;
    q->rear = (q->rear + 1) % PATH_MAX_LEN;
    q->count++;
    return 1;
}

/**
 * @brief 出队操作
 * 
 * 从队列头部取出一个位置
 * 
 * @param q 指向队列结构体的指针
 * @param pos 输出参数,存储取出的位置
 * @return uint8_t 
 *         - 1: 出队成功
 *         - 0: 队列为空,出队失败
 */
static uint8_t BFSQueue_Dequeue(BFSQueue *q, GridPos *pos) {
    if (BFSQueue_IsEmpty(q)) return 0;
    *pos = q->data[q->front];
    q->front = (q->front + 1) % PATH_MAX_LEN;
    q->count--;
    return 1;
}

void SBF_GridInit(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX]) {
    /* 遍历整个网格地图,将所有单元格设置为空地 */
    for (uint8_t i = 0; i < GRID_WIDTH_MAX; i++) {
        for (uint8_t j = 0; j < GRID_HEIGHT_MAX; j++) {
            grid[i][j] = GRID_EMPTY;
        }
    }
}

uint8_t SBF_IsValidPos(GridPos pos, uint8_t width, uint8_t height) {
    /* 检查坐标是否在有效范围内: x和y都必须在[0, 边界)内 */
    return (pos.x >= 0 && pos.y >= 0 && pos.x < width && pos.y < height);
}

uint8_t SBF_SetObstacle(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos) {
    /* 先检查坐标有效性,再设置障碍物标记 */
    if (!SBF_IsValidPos(pos, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[pos.x][pos.y] = GRID_OBSTACLE;
    return 1;
}

uint8_t SBF_SetTarget(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos) {
    /* 先检查坐标有效性,再设置目标位置标记 */
    if (!SBF_IsValidPos(pos, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[pos.x][pos.y] = GRID_TARGET;
    return 1;
}

uint8_t SBF_SetBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos) {
    /* 先检查坐标有效性,再设置箱子标记 */
    if (!SBF_IsValidPos(pos, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[pos.x][pos.y] = GRID_BOX;
    return 1;
}

uint8_t SBF_ClearCell(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos pos) {
    /* 先检查坐标有效性,再清除单元格为空地 */
    if (!SBF_IsValidPos(pos, GRID_WIDTH_MAX, GRID_HEIGHT_MAX)) return 0;
    grid[pos.x][pos.y] = GRID_EMPTY;
    return 1;
}

void SBF_GetPushBehindPos(GridPos boxPos, Direction pushDir, GridPos *behindPos) {
    /* 推动方向与后方位置的偏移量是对应的 */
    /* 例如:向上推箱子 -> 小车站在箱子下方 -> behindOffset[DIR_UP] = {0, +1} */
    if (pushDir >= 4) {
        behindPos->x = -1;
        behindPos->y = -1;
        return;
    }
    behindPos->x = boxPos.x + behindOffset[pushDir].x;
    behindPos->y = boxPos.y + behindOffset[pushDir].y;
}

uint8_t SBF_CanPush(GridPos boxPos, Direction pushDir, uint8_t width, uint8_t height) {
    /* 计算推箱子时小车应该站的位置(箱子后方) */
    GridPos behind;
    SBF_GetPushBehindPos(boxPos, pushDir, &behind);
    
    /* 检查小车位置是否在地图内 */
    if (!SBF_IsValidPos(behind, width, height)) return 0;
    
    /* 计算箱子被推动后的位置 */
    GridPos behindBehind;
    behindBehind.x = behind.x + dirOffset[pushDir].x;
    behindBehind.y = behind.y + dirOffset[pushDir].y;
    
    /* 检查箱子移动后的位置是否在地图内 */
    return SBF_IsValidPos(behindBehind, width, height);
}

Direction SBF_GetReverseDir(Direction dir) {
    /* 返回相反方向 */
    switch (dir) {
        case DIR_UP:    return DIR_DOWN;
        case DIR_DOWN:  return DIR_UP;
        case DIR_LEFT:  return DIR_RIGHT;
        case DIR_RIGHT: return DIR_LEFT;
        default:        return DIR_NONE;
    }
}

void SBF_GetPushDelta(Direction pushDir, int8_t *dx, int8_t *dy) {
    /* 根据推动方向设置坐标偏移量 */
    if (pushDir >= 4) {
        *dx = 0;
        *dy = 0;
        return;
    }
    *dx = dirOffset[pushDir].x;
    *dy = dirOffset[pushDir].y;
}

uint8_t SBF_FindPathToTarget(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t width, uint8_t height,
                            GridPos start, GridPos target,
                            GridPos *path, uint8_t *pathLength) {
    BFSQueue queue;
    
    /* 参数有效性检查 */
    if (!SBF_IsValidPos(start, width, height) || !SBF_IsValidPos(target, width, height)) {
        return 0;
    }
    /* 起点或终点不能是障碍物 */
    if (grid[start.x][start.y] == GRID_OBSTACLE) return 0;
    if (grid[target.x][target.y] == GRID_OBSTACLE) return 0;
    
    /* 初始化visited和parent数组 */
    for (uint8_t i = 0; i < width; i++) {
        for (uint8_t j = 0; j < height; j++) {
            visited[i][j] = 0;
            parent[i][j].x = -1;
            parent[i][j].y = -1;
        }
    }
    
    /* 初始化BFS队列,将起点加入 */
    BFSQueue_Init(&queue);
    BFSQueue_Enqueue(&queue, start);
    visited[start.x][start.y] = 1;
    
    /* BFS主循环:逐层扩展搜索 */
    while (!BFSQueue_IsEmpty(&queue)) {
        GridPos current;
        BFSQueue_Dequeue(&queue, &current);
        
        /* 到达目标,开始回溯路径 */
        if (current.x == target.x && current.y == target.y) {
            GridPos tempPath[PATH_MAX_LEN];
            uint8_t idx = 0;
            GridPos temp = target;
            
            /* 从目标点回溯到起点 */
            while (temp.x != -1 && temp.y != -1) {
                tempPath[idx++] = temp;
                if (idx >= PATH_MAX_LEN) break;
                temp = parent[temp.x][temp.y];
            }
            
            /* 反转路径:从起点到终点 */
            for (uint8_t i = 0; i < idx; i++) {
                path[i] = tempPath[idx - 1 - i];
            }
            *pathLength = idx;
            return 1;
        }
        
        /* 探索四个相邻方向 */
        for (uint8_t i = 0; i < 4; i++) {
            GridPos next = {current.x + dirOffset[i].x, current.y + dirOffset[i].y};
            
            /* 检查:坐标有效,未访问,不是障碍物 */
            if (SBF_IsValidPos(next, width, height) &&
                !visited[next.x][next.y] && 
                grid[next.x][next.y] != GRID_OBSTACLE) {
                
                /* 标记为已访问,记录父节点 */
                visited[next.x][next.y] = 1;
                parent[next.x][next.y] = current;
                BFSQueue_Enqueue(&queue, next);
            }
        }
    }
    
    /* 未找到路径 */
    return 0;
}

/*============================================================================
 *  推箱子状态空间 BFS 求解器(核心优化)
 *
 *  旧版本采用"贪心 + 曼哈顿距离"策略, 存在三个致命缺陷:
 *    1. 贪心会陷入局部最优, 大量随机布局无解(其实有解);
 *    2. 不检查箱子被推入的格子是否为障碍物/越界;
 *    3. 不检查小车能否真正绕到箱子后方(忽略了小车的可达性)。
 *
 *  新版本把问题建模为"状态空间最短路":
 *    - 状态 = (箱子位置, 小车所在的边 carSide)
 *    - carSide = d 表示小车正站在 boxPos + behindOffset[d], 即可朝 d 推箱;
 *      每次推动后小车一定落在新箱子的正后方, 故每个箱子格子只有 4 种小车状态,
 *      状态总数 = GRID_W * GRID_H * 4 = 768, 内存与算力对 RT1064 完全可控。
 *    - 状态转移 = 一次合法推动, 需同时满足:
 *        a) 箱子目标格在界内且非障碍;
 *        b) 小车能从当前格走到箱子后方(以箱子为障碍做洪泛可达性判断)。
 *    - BFS 保证得到"推动次数最少"的解, 且只要有解必能找到。
 *==========================================================================*/

#define SBF_INVALID_SIDE 0xFF   /**< 初始状态的父节点哨兵标记 */

/** @brief 推箱子搜索状态: 箱子位置 + 小车所在边 */
typedef struct {
    int8_t  bx;     /**< 箱子 X */
    int8_t  by;     /**< 箱子 Y */
    uint8_t side;   /**< 小车所在边(0~3), 站在 box + behindOffset[side] */
} BoxState;

/* 状态空间 BFS 用到的静态数组(避免动态分配, 适配嵌入式) */
static uint8_t  bs_visited[GRID_WIDTH_MAX][GRID_HEIGHT_MAX][4];
static BoxState bs_parent[GRID_WIDTH_MAX][GRID_HEIGHT_MAX][4];
static uint8_t  bs_parentDir[GRID_WIDTH_MAX][GRID_HEIGHT_MAX][4];
static BoxState bs_queue[GRID_WIDTH_MAX * GRID_HEIGHT_MAX * 4];

/* 小车可达性洪泛(把箱子当成障碍)用到的静态数组 */
static uint8_t reachMap[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static GridPos reachQueue[GRID_WIDTH_MAX * GRID_HEIGHT_MAX];

/**
 * @brief 计算小车在"箱子作为障碍"前提下的可达区域
 *
 * 从 from 出发做四方向洪泛(BFS), 结果写入 reachMap:
 * reachMap[x][y]==1 表示小车可从 from 走到 (x,y)。
 * 障碍物、越界以及 boxPos 所在格均不可通过。
 *
 * @param grid   网格地图
 * @param width  地图宽
 * @param height 地图高
 * @param boxPos 当前箱子位置(视为障碍)
 * @param from   小车当前位置(洪泛起点)
 */
static void SBF_ComputeReach(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                             uint8_t width, uint8_t height,
                             GridPos boxPos, GridPos from) {
    for (uint8_t i = 0; i < width; i++) {
        for (uint8_t j = 0; j < height; j++) {
            reachMap[i][j] = 0;
        }
    }

    /* 起点非法或被占用则可达区域为空 */
    if (!SBF_IsValidPos(from, width, height)) return;
    if (grid[from.x][from.y] == GRID_OBSTACLE) return;
    if (from.x == boxPos.x && from.y == boxPos.y) return;

    uint16_t head = 0, tail = 0;
    reachMap[from.x][from.y] = 1;
    reachQueue[tail++] = from;

    while (head < tail) {
        GridPos cur = reachQueue[head++];
        for (uint8_t i = 0; i < 4; i++) {
            GridPos nx = {cur.x + dirOffset[i].x, cur.y + dirOffset[i].y};
            if (!SBF_IsValidPos(nx, width, height)) continue;
            if (reachMap[nx.x][nx.y]) continue;
            if (grid[nx.x][nx.y] == GRID_OBSTACLE) continue;
            if (nx.x == boxPos.x && nx.y == boxPos.y) continue;  /* 箱子是障碍 */
            reachMap[nx.x][nx.y] = 1;
            reachQueue[tail++] = nx;
        }
    }
}

uint8_t SBF_SolveSingleBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                           uint8_t width, uint8_t height,
                           GridPos carStart, GridPos boxStart, GridPos target,
                           PushAction *sequence, uint8_t *seqLength) {
    *seqLength = 0;

    /* 参数有效性检查 */
    if (!SBF_IsValidPos(boxStart, width, height)) return 0;
    if (!SBF_IsValidPos(target, width, height)) return 0;
    if (grid[boxStart.x][boxStart.y] == GRID_OBSTACLE) return 0;
    if (grid[target.x][target.y] == GRID_OBSTACLE) return 0;

    /* 箱子已经在目标点: 无需推动 */
    if (boxStart.x == target.x && boxStart.y == target.y) return 1;

    /* 清空访问标记 */
    for (uint8_t i = 0; i < width; i++) {
        for (uint8_t j = 0; j < height; j++) {
            for (uint8_t s = 0; s < 4; s++) bs_visited[i][j][s] = 0;
        }
    }

    /* carStart 非法 -> "任意起点"模式: 不约束小车初始可达性
     * (用于无小车信息的旧接口 SBF_CalcPushSequence) */
    uint8_t anyCar = !SBF_IsValidPos(carStart, width, height);
    if (!anyCar) SBF_ComputeReach(grid, width, height, boxStart, carStart);

    uint16_t qHead = 0, qTail = 0;

    /* 生成初始状态: 小车能站到箱子哪条边, 就是一个合法起始状态 */
    for (uint8_t s = 0; s < 4; s++) {
        GridPos behind = {boxStart.x + behindOffset[s].x, boxStart.y + behindOffset[s].y};
        if (!SBF_IsValidPos(behind, width, height)) continue;
        if (grid[behind.x][behind.y] == GRID_OBSTACLE) continue;
        if (!anyCar && !reachMap[behind.x][behind.y]) continue;  /* 小车走不到这条边 */

        bs_visited[boxStart.x][boxStart.y][s] = 1;
        bs_parent[boxStart.x][boxStart.y][s].side = SBF_INVALID_SIDE;  /* 哨兵 */
        BoxState st = {boxStart.x, boxStart.y, s};
        bs_queue[qTail++] = st;
    }

    /* BFS 主循环 */
    while (qHead < qTail) {
        BoxState cur = bs_queue[qHead++];
        GridPos curBox = {cur.bx, cur.by};

        /* 到达目标: 回溯推动序列 */
        if (cur.bx == target.x && cur.by == target.y) {
            PushAction tmp[PATH_MAX_LEN];
            uint8_t n = 0;
            BoxState s = cur;
            while (bs_parent[s.bx][s.by][s.side].side != SBF_INVALID_SIDE) {
                uint8_t d = bs_parentDir[s.bx][s.by][s.side];
                BoxState p = bs_parent[s.bx][s.by][s.side];
                if (n < PATH_MAX_LEN) {
                    tmp[n].pos.x = p.bx;
                    tmp[n].pos.y = p.by;
                    tmp[n].pushDir = (Direction)d;
                    n++;
                }
                s = p;
            }
            for (uint8_t i = 0; i < n; i++) sequence[i] = tmp[n - 1 - i];
            *seqLength = n;
            return 1;
        }

        /* 小车当前所在格 */
        GridPos carCell = {curBox.x + behindOffset[cur.side].x,
                           curBox.y + behindOffset[cur.side].y};
        SBF_ComputeReach(grid, width, height, curBox, carCell);

        /* 尝试四个推动方向 */
        for (uint8_t d = 0; d < 4; d++) {
            GridPos boxNew = {curBox.x + dirOffset[d].x, curBox.y + dirOffset[d].y};
            if (!SBF_IsValidPos(boxNew, width, height)) continue;
            if (grid[boxNew.x][boxNew.y] == GRID_OBSTACLE) continue;

            GridPos behind = {curBox.x + behindOffset[d].x, curBox.y + behindOffset[d].y};
            if (!SBF_IsValidPos(behind, width, height)) continue;
            if (!reachMap[behind.x][behind.y]) continue;  /* 小车到不了后方, 无法推 */

            uint8_t ns = d;  /* 推完后小车落在新箱子的 d 边 */
            if (bs_visited[boxNew.x][boxNew.y][ns]) continue;

            bs_visited[boxNew.x][boxNew.y][ns] = 1;
            bs_parent[boxNew.x][boxNew.y][ns] = cur;
            bs_parentDir[boxNew.x][boxNew.y][ns] = d;
            BoxState st = {boxNew.x, boxNew.y, ns};
            bs_queue[qTail++] = st;
        }
    }

    /* 无解 */
    return 0;
}

uint8_t SBF_CalcPushSequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                            uint8_t width, uint8_t height,
                            GridPos boxStart, GridPos target,
                            PushAction *sequence, uint8_t *seqLength) {
    /* 兼容旧接口: 无小车信息, 以"任意起点"模式调用最优求解器 */
    GridPos anyCar = {-1, -1};
    return SBF_SolveSingleBox(grid, width, height, anyCar, boxStart, target,
                              sequence, seqLength);
}

void SBF_CalcCarPathToPush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], uint8_t width, uint8_t height,
                           GridPos carStart, GridPos boxPos, Direction pushDir,
                           GridPos *path, uint8_t *pathLength) {
    /* 计算小车应该站的位置(箱子后方) */
    GridPos behind;
    SBF_GetPushBehindPos(boxPos, pushDir, &behind);

    /* 寻路时必须把箱子本身当成障碍, 否则小车可能"穿过"箱子。
     * 临时将箱子格置为障碍, 计算完成后恢复原值。 */
    uint8_t saved = GRID_EMPTY;
    uint8_t boxInside = SBF_IsValidPos(boxPos, width, height);
    if (boxInside) {
        saved = grid[boxPos.x][boxPos.y];
        grid[boxPos.x][boxPos.y] = GRID_OBSTACLE;
    }

    SBF_FindPathToTarget(grid, width, height, carStart, behind, path, pathLength);

    if (boxInside) grid[boxPos.x][boxPos.y] = saved;
}

void SBF_CalcCarPathAfterPush(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                              GridPos boxPos, GridPos target,
                              GridPos *path, uint8_t *pathLength) {
    /* 推动后小车通常跟随箱子或移动到目标附近 */
    /* 这里简化为从箱子位置到目标的路径 */
    SBF_FindPathToTarget(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX, boxPos, target, path, pathLength);
}

Direction SBF_GetDirFromDelta(GridPos from, GridPos to) {
    int8_t dx = to.x - from.x;  /* X方向变化 */
    int8_t dy = to.y - from.y;  /* Y方向变化 */

    /* 根据坐标变化确定方向 */
    if (dx == 0 && dy == -1) return DIR_UP;    /* 向上: y减小 */
    if (dx == 0 && dy == 1)  return DIR_DOWN;   /* 向下: y增大 */
    if (dx == -1 && dy == 0) return DIR_LEFT;   /* 向左: x减小 */
    if (dx == 1 && dy == 0)  return DIR_RIGHT; /* 向右: x增大 */
    return DIR_NONE;  /* 非相邻位置或相同位置 */
}

Direction SBF_GetFacingDir(GridPos from, GridPos to) {
    int8_t dx = to.x - from.x;
    int8_t dy = to.y - from.y;
    int8_t adx = (dx < 0) ? -dx : dx;   /* |dx| */
    int8_t ady = (dy < 0) ? -dy : dy;   /* |dy| */

    if (dx == 0 && dy == 0) return DIR_NONE;  /* 同一格, 无朝向 */

    /* 取变化量更大的轴作为主朝向(适用于非相邻的任意两格) */
    if (adx >= ady) {
        return (dx > 0) ? DIR_RIGHT : DIR_LEFT;
    } else {
        return (dy > 0) ? DIR_DOWN : DIR_UP;
    }
}

/*============================================================================
 *  关卡场景与标记(Marking)支持
 *
 *  需求: 小车把箱子推到目的地, 两种关卡:
 *    - SBF_LEVEL_DIRECT: 直接把箱子推到目的地;
 *    - SBF_LEVEL_MARKED: 先让车头朝向箱子, 识别箱子种类与目的地(识别功能后续
 *      添加, 此处只提供"标记"机制), 再把标记的箱子推到同标记的目的地。
 *
 *  本模块只负责"标记"与"匹配 + 规划", 不含视觉识别。识别功能接入后, 只需在识别
 *  完成时调用 SBF_MarkBox() 写入箱子种类即可。
 *==========================================================================*/

void SBF_SceneInit(SBF_Scene *scene, uint8_t levelType) {
    scene->levelType   = levelType;
    scene->carPos.x    = -1;
    scene->carPos.y    = -1;
    scene->carDir      = DIR_NONE;
    scene->boxCount    = 0;
    scene->targetCount = 0;
    for (uint8_t i = 0; i < SBF_MAX_BOXES; i++) {
        scene->boxes[i].active = 0;
        scene->boxes[i].label  = SBF_LABEL_NONE;
    }
    for (uint8_t i = 0; i < SBF_MAX_TARGETS; i++) {
        scene->targets[i].active = 0;
        scene->targets[i].label  = SBF_LABEL_NONE;
    }
}

void SBF_SetCar(SBF_Scene *scene, GridPos pos, Direction dir) {
    scene->carPos = pos;
    scene->carDir = dir;
}

int8_t SBF_AddBox(SBF_Scene *scene, GridPos pos, BoxLabel label) {
    if (scene->boxCount >= SBF_MAX_BOXES) return -1;
    uint8_t idx = scene->boxCount++;
    scene->boxes[idx].pos    = pos;
    scene->boxes[idx].label  = label;
    scene->boxes[idx].active = 1;
    return (int8_t)idx;
}

int8_t SBF_AddTarget(SBF_Scene *scene, GridPos pos, BoxLabel label) {
    if (scene->targetCount >= SBF_MAX_TARGETS) return -1;
    uint8_t idx = scene->targetCount++;
    scene->targets[idx].pos    = pos;
    scene->targets[idx].label  = label;
    scene->targets[idx].active = 1;
    return (int8_t)idx;
}

uint8_t SBF_MarkBox(SBF_Scene *scene, uint8_t boxIndex, BoxLabel label) {
    if (boxIndex >= scene->boxCount) return 0;
    if (!scene->boxes[boxIndex].active) return 0;
    scene->boxes[boxIndex].label = label;
    return 1;
}

int8_t SBF_FindMatchingTarget(const SBF_Scene *scene, BoxLabel label) {
    /* DIRECT 关卡或未标记箱子: 返回第一个可用目标(通配匹配) */
    int8_t firstFree = -1;
    for (uint8_t i = 0; i < scene->targetCount; i++) {
        if (!scene->targets[i].active) continue;
        if (firstFree < 0) firstFree = (int8_t)i;
        if (label != SBF_LABEL_NONE && scene->targets[i].label == label) {
            return (int8_t)i;  /* 标记匹配优先 */
        }
    }
    return (label == SBF_LABEL_NONE) ? firstFree : -1;
}

/**
 * @brief 把场景中"除指定箱子外"的其余箱子写入网格作为障碍
 * @return 被改写的格子保存到 saved[]/savedPos[], 返回改写数量, 供调用方恢复
 */
static uint8_t SBF_StampOtherBoxes(const SBF_Scene *scene,
                                   uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                                   uint8_t width, uint8_t height,
                                   uint8_t exceptIndex,
                                   uint8_t saved[SBF_MAX_BOXES],
                                   GridPos savedPos[SBF_MAX_BOXES]) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < scene->boxCount; i++) {
        if (i == exceptIndex || !scene->boxes[i].active) continue;
        GridPos p = scene->boxes[i].pos;
        if (!SBF_IsValidPos(p, width, height)) continue;
        saved[n]    = grid[p.x][p.y];
        savedPos[n] = p;
        grid[p.x][p.y] = GRID_OBSTACLE;
        n++;
    }
    return n;
}

uint8_t SBF_PlanLevel(SBF_Scene *scene,
                      uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t width, uint8_t height,
                      uint8_t boxIndex,
                      SBF_PlanResult *result) {
    result->success     = 0;
    result->faceDir     = DIR_NONE;
    result->boxIndex    = boxIndex;
    result->targetIndex = 0xFF;
    result->seqLength   = 0;

    if (boxIndex >= scene->boxCount || !scene->boxes[boxIndex].active) return 0;

    GridPos boxPos = scene->boxes[boxIndex].pos;

    /* 关卡2: 先给出"车头朝向箱子"的方向, 供识别动作使用 */
    if (scene->levelType == SBF_LEVEL_MARKED &&
        SBF_IsValidPos(scene->carPos, width, height)) {
        result->faceDir = SBF_GetFacingDir(scene->carPos, boxPos);
    }

    /* 选目标: 关卡1按通配, 关卡2按箱子标记匹配同标记目标 */
    BoxLabel label = (scene->levelType == SBF_LEVEL_MARKED)
                     ? scene->boxes[boxIndex].label : SBF_LABEL_NONE;
    int8_t tIdx = SBF_FindMatchingTarget(scene, label);
    if (tIdx < 0) return 0;  /* 找不到匹配目标 */
    result->targetIndex = (uint8_t)tIdx;
    GridPos target = scene->targets[tIdx].pos;

    /* 其余箱子视为障碍, 求解最优推动序列 */
    uint8_t saved[SBF_MAX_BOXES];
    GridPos savedPos[SBF_MAX_BOXES];
    uint8_t nStamp = SBF_StampOtherBoxes(scene, grid, width, height,
                                         boxIndex, saved, savedPos);

    uint8_t ok = SBF_SolveSingleBox(grid, width, height,
                                    scene->carPos, boxPos, target,
                                    result->sequence, &result->seqLength);

    /* 恢复被临时改写的格子 */
    for (uint8_t i = 0; i < nStamp; i++) {
        grid[savedPos[i].x][savedPos[i].y] = saved[i];
    }

    result->success = ok;
    return ok;
}

/*============================================================================
 *  多箱子编排器(支持随机数量的箱子与目的地)
 *
 *  底层求解器一次只解一个箱子。多箱子的难点在于:
 *    1. 顺序: 先推哪个箱子 —— 不当的顺序会让某个箱子挡住别人的路;
 *    2. 分配: 关卡1箱子可互换(哪个箱子去哪个目的地是分配问题), 关卡2按标记配对。
 *  规则: 目的地本身可通行; 箱子推到目的地后, 箱子与目的地一起消失, 该格变为空地,
 *  因此已完成的箱子不会成为后续障碍 —— 只有"尚未推走的其他箱子"和原始障碍物挡路。
 *
 *  这里用"贪心可行性编排": 每一轮在所有(未完成箱子 × 可用目的地)中, 选一个当前
 *  可解且推动次数最少的提交; 提交后更新小车位置, 继续下一轮, 直到全部完成或卡死。
 *  每轮都重试所有组合, 因此只要不是真正的死局就不会卡。
 *
 *  完整的多箱推箱(Sokoban)最优解是 NP 难, 对小车竞赛而言贪心编排足够且实时。
 *==========================================================================*/

/* 编排 / 执行共用的工作网格副本(避免改动调用方的 grid) */
static uint8_t wgrid_buf[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

uint8_t SBF_PlanAll(SBF_Scene *scene,
                    uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                    uint8_t width, uint8_t height,
                    SBF_MultiPlan *plan) {
    plan->success  = 0;
    plan->count    = 0;
    plan->homePos  = scene->carPos;   /* 发车区 = 小车初始位置 */
    plan->finalCar = scene->carPos;

    /* 统计有效箱子数 */
    uint8_t total = 0;
    for (uint8_t i = 0; i < scene->boxCount; i++) {
        if (scene->boxes[i].active) total++;
    }
    plan->total = total;
    if (total == 0) { plan->success = 1; return 1; }

    /* 复制工作网格 */
    for (uint8_t i = 0; i < width; i++) {
        for (uint8_t j = 0; j < height; j++) wgrid_buf[i][j] = grid[i][j];
    }

    uint8_t boxDone[SBF_MAX_BOXES]   = {0};
    uint8_t tgtUsed[SBF_MAX_TARGETS] = {0};
    GridPos car = scene->carPos;

    PushAction seq[PATH_MAX_LEN];
    uint8_t    seqLen;
    uint8_t    remaining = total;

    while (remaining > 0) {
        int8_t  bestB = -1, bestT = -1;
        uint8_t bestLen = 0xFF;
        GridPos bestCarEnd = car;

        for (uint8_t b = 0; b < scene->boxCount; b++) {
            if (!scene->boxes[b].active || boxDone[b]) continue;

            BoxLabel label = (scene->levelType == SBF_LEVEL_MARKED)
                             ? scene->boxes[b].label : SBF_LABEL_NONE;

            /* 把其余未完成箱子临时设为障碍(已完成的已烘焙进 wgrid) */
            uint8_t savedV[SBF_MAX_BOXES];
            GridPos savedP[SBF_MAX_BOXES];
            uint8_t ns = 0;
            for (uint8_t o = 0; o < scene->boxCount; o++) {
                if (o == b || !scene->boxes[o].active || boxDone[o]) continue;
                GridPos p = scene->boxes[o].pos;
                if (!SBF_IsValidPos(p, width, height)) continue;
                savedV[ns] = wgrid_buf[p.x][p.y];
                savedP[ns] = p;
                wgrid_buf[p.x][p.y] = GRID_OBSTACLE;
                ns++;
            }

            /* 在可用目的地中寻找可解且最短的 */
            for (uint8_t t = 0; t < scene->targetCount; t++) {
                if (!scene->targets[t].active || tgtUsed[t]) continue;
                if (label != SBF_LABEL_NONE && scene->targets[t].label != label) continue;

                uint8_t ok = SBF_SolveSingleBox(wgrid_buf, width, height,
                                                car, scene->boxes[b].pos,
                                                scene->targets[t].pos, seq, &seqLen);
                if (ok && seqLen < bestLen) {
                    bestB = (int8_t)b;
                    bestT = (int8_t)t;
                    bestLen = seqLen;
                    /* 推完后小车停在最后一次推动前的箱子格 */
                    bestCarEnd = (seqLen > 0) ? seq[seqLen - 1].pos : car;
                }
            }

            /* 恢复临时障碍 */
            for (uint8_t k = 0; k < ns; k++) {
                wgrid_buf[savedP[k].x][savedP[k].y] = savedV[k];
            }
        }

        if (bestB < 0) break;  /* 本轮无任何可推箱子 -> 卡死 */

        /* 提交本步 */
        SBF_Step *st = &plan->steps[plan->count];
        st->boxIndex    = (uint8_t)bestB;
        st->targetIndex = (uint8_t)bestT;
        st->carStart    = car;
        st->pushCount   = bestLen;
        st->faceDir     = (scene->levelType == SBF_LEVEL_MARKED)
                          ? SBF_GetFacingDir(car, scene->boxes[bestB].pos)
                          : DIR_NONE;
        plan->count++;

        boxDone[bestB] = 1;
        tgtUsed[bestT] = 1;
        /* 箱子推到目的地后, 箱子与目的地一起消失, 该格变空地(可通行), 故不设障碍 */
        car = bestCarEnd;
        remaining--;
    }

    plan->finalCar = car;             /* 返程起点 = 推完最后一个箱子后的小车位置 */
    plan->success  = (remaining == 0);
    return plan->success;
}

uint8_t SBF_SolveStep(SBF_Scene *scene,
                      uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t width, uint8_t height,
                      const SBF_MultiPlan *plan, uint8_t stepIndex,
                      PushAction *sequence, uint8_t *seqLength) {
    *seqLength = 0;
    if (stepIndex >= plan->count) return 0;

    /* 复制工作网格 */
    for (uint8_t i = 0; i < width; i++) {
        for (uint8_t j = 0; j < height; j++) wgrid_buf[i][j] = grid[i][j];
    }

    /* 之前各步已完成的箱子已推到目的地并消失, 不作障碍, 仅标记为已完成 */
    uint8_t done[SBF_MAX_BOXES] = {0};
    for (uint8_t k = 0; k < stepIndex; k++) {
        done[plan->steps[k].boxIndex] = 1;
    }

    uint8_t b = plan->steps[stepIndex].boxIndex;
    uint8_t t = plan->steps[stepIndex].targetIndex;

    /* 其余尚未完成的箱子(本步要推的除外): 当作障碍 */
    for (uint8_t o = 0; o < scene->boxCount; o++) {
        if (o == b || done[o] || !scene->boxes[o].active) continue;
        GridPos p = scene->boxes[o].pos;
        if (SBF_IsValidPos(p, width, height)) wgrid_buf[p.x][p.y] = GRID_OBSTACLE;
    }

    return SBF_SolveSingleBox(wgrid_buf, width, height,
                              plan->steps[stepIndex].carStart,
                              scene->boxes[b].pos, scene->targets[t].pos,
                              sequence, seqLength);
}

uint8_t SBF_GetReturnPath(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                          uint8_t width, uint8_t height,
                          const SBF_MultiPlan *plan,
                          GridPos *path, uint8_t *pathLength) {
    /* 所有箱子已推到目的地并消失, 返程地图只剩原始障碍, 直接 BFS 回发车区 */
    return SBF_FindPathToTarget(grid, width, height,
                                plan->finalCar, plan->homePos,
                                path, pathLength);
}
