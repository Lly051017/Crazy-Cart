# SBF 推箱子路径规划算法 使用说明

> 适用平台：RT1064 等嵌入式平台
> 文件：[`SBF.h`](SBF.h) / [`SBF.c`](SBF.c)
> 场景：智能小车把箱子推到目的地，小车 / 箱子 / 目的地位置随机。

---

## 目录

1. [总体介绍](#1-总体介绍)
2. [坐标系与数据结构](#2-坐标系与数据结构)
3. [核心算法说明](#3-核心算法说明)
4. [函数说明](#4-函数说明)
5. [关卡 1：直接推箱（DIRECT）示例](#5-关卡-1直接推箱direct示例)
6. [关卡 2：标记后推箱（MARKED）示例](#6-关卡-2标记后推箱marked示例)
7. [识别功能接入接口](#7-识别功能接入接口)
8. [执行端：把推动序列变成小车动作](#8-执行端把推动序列变成小车动作)
9. [多箱子 + 返回发车区（完整流程）](#9-多箱子--返回发车区完整流程)
10. [常见问题](#10-常见问题)

---

## 1. 总体介绍

本模块解决「小车推箱子到目的地」的路径规划，支持两种关卡：

| 关卡 | 宏 | 说明 |
| --- | --- | --- |
| 关卡 1 | `SBF_LEVEL_DIRECT` | 直接把箱子推到目的地 |
| 关卡 2 | `SBF_LEVEL_MARKED` | 先让车头朝向箱子，**识别**箱子种类与目的地，再把箱子推到**同种类**的目的地 |

> 识别（视觉）功能本模块**不实现**，只提供「标记」机制：识别出种类后调用
> [`SBF_MarkBox`](#sbf_markbox) 写入即可。详见[第 7 节](#7-识别功能接入接口)。

**关键场地规则**：

- 目的地（target）格子是**可通行**的；
- 箱子被推到目的地后，**箱子和目的地一起消失，该格变为空地**（可通行）——
  因此已完成的箱子不会挡路，挡路的只有「尚未推走的其他箱子」和原始障碍物；
- 箱子和目的地的**数量随机**，支持多箱子；
- **所有箱子推完后，小车需返回发车区（初始位置）**。

算法分三层：

- **底层求解器** `SBF_SolveSingleBox`：给定地图 + 小车 + 一个箱子 + 一个目标，
  算出**推动次数最少**的推动序列。
- **单箱关卡规划器** `SBF_PlanLevel`：在场景（`SBF_Scene`）之上，处理两种关卡的
  目标匹配、车头朝向、把其余箱子当障碍等，调用底层求解器。
- **多箱子编排器** `SBF_PlanAll`：决定多个箱子的推动顺序与「箱子↔目的地」分配，
  并给出返回发车区的接口（见[第 9 节](#9-多箱子--返回发车区完整流程)）。

---

## 2. 坐标系与数据结构

### 坐标系

- `GridPos{ int8_t x, y }`，`x` 为列（0 ~ width-1），`y` 为行（0 ~ height-1）。
- 方向定义（`Direction`）：

  | 方向 | 值 | 坐标变化 |
  | --- | --- | --- |
  | `DIR_UP` | 0 | y 减小 `{0,-1}` |
  | `DIR_DOWN` | 1 | y 增大 `{0,+1}` |
  | `DIR_LEFT` | 2 | x 减小 `{-1,0}` |
  | `DIR_RIGHT` | 3 | x 增大 `{+1,0}` |
  | `DIR_NONE` | 4 | 无 |

### 网格单元格类型

| 宏 | 值 | 含义 |
| --- | --- | --- |
| `GRID_EMPTY` | 0 | 空地，可通行 |
| `GRID_OBSTACLE` | 1 | 障碍物，不可通行 |
| `GRID_BOX` | 2 | 箱子 |
| `GRID_TARGET` | 3 | 目标 |

### 尺寸宏（可在 `SBF.h` 调整）

```c
#define GRID_WIDTH_MAX  16   // 网格最大宽度
#define GRID_HEIGHT_MAX 12   // 网格最大高度
#define PATH_MAX_LEN    200  // 路径 / 推动序列最大长度
#define SBF_MAX_BOXES   8    // 单关卡最大箱子数
#define SBF_MAX_TARGETS 8    // 单关卡最大目标数
```

### 关键结构体

```c
typedef struct { GridPos pos; Direction pushDir; } PushAction;   // 一次推动

typedef uint8_t BoxLabel;            // 种类标记, 0 = 未标记/通配
#define SBF_LABEL_NONE 0

typedef struct { GridPos pos; BoxLabel label; uint8_t active; } SBF_Box;
typedef struct { GridPos pos; BoxLabel label; uint8_t active; } SBF_Target;

typedef struct {
    uint8_t    levelType;                  // SBF_LEVEL_DIRECT / SBF_LEVEL_MARKED
    GridPos    carPos;  Direction carDir;  // 小车位置 / 朝向
    SBF_Box    boxes[SBF_MAX_BOXES];
    SBF_Target targets[SBF_MAX_TARGETS];
    uint8_t    boxCount, targetCount;
} SBF_Scene;

typedef struct {
    uint8_t    success;        // 是否求解成功
    Direction  faceDir;        // 关卡2: 车头先朝向箱子的方向; 关卡1为 DIR_NONE
    uint8_t    boxIndex;       // 被推动的箱子索引
    uint8_t    targetIndex;    // 匹配到的目标索引 (0xFF = 无)
    PushAction sequence[PATH_MAX_LEN];  // 最优推动序列
    uint8_t    seqLength;      // 推动序列长度
} SBF_PlanResult;
```

---

## 3. 核心算法说明

### 为什么不用「贪心」

朴素做法是「每步把箱子推向离目标更近的方向」（贪心 + 曼哈顿距离），它有三个致命问题：

1. **陷入局部最优**：遇到墙就卡死，很多其实有解的随机布局被判无解；
2. **不校验障碍**：不检查箱子被推入的格子是否越界 / 是障碍；
3. **忽略小车**：不检查小车能否真正绕到箱子后方。

### 状态空间 BFS（本模块采用）

把问题建模为「状态空间最短路」：

- **状态 = (箱子位置, 小车所在边)**。每次推动后小车一定落在箱子正后方，
  所以每个箱子格只有 4 种小车状态 → 状态总数 `= W × H × 4 = 768`，对 RT1064 完全可控。
- **状态转移 = 一次合法推动**，需同时满足：
  - 箱子被推入的格子在界内且非障碍；
  - 小车能从当前格绕到箱子后方（以箱子为障碍做洪泛可达性判断）。
- **BFS 保证推动次数最少**，且只要有解必能找到。

> 内存：约 7 KB 静态数组（状态 / 父节点 / 洪泛队列），均为静态分配，无动态内存。

---

## 4. 函数说明

### 地图构建

| 函数 | 说明 |
| --- | --- |
| `void SBF_GridInit(grid)` | 把整张地图初始化为空地 |
| `uint8_t SBF_IsValidPos(pos, w, h)` | 坐标是否在界内 |
| `uint8_t SBF_SetObstacle(grid, pos)` | 设置障碍物 |
| `uint8_t SBF_SetTarget(grid, pos)` | 设置目标格（仅地图标记，规划用 Scene） |
| `uint8_t SBF_SetBox(grid, pos)` | 设置箱子格 |
| `uint8_t SBF_ClearCell(grid, pos)` | 恢复为空地 |

### 底层求解器

#### `SBF_SolveSingleBox`

```c
uint8_t SBF_SolveSingleBox(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                           uint8_t width, uint8_t height,
                           GridPos carStart, GridPos boxStart, GridPos target,
                           PushAction *sequence, uint8_t *seqLength);
```

- **作用**：单箱最优推动序列求解器（状态空间 BFS）。
- **参数**：
  - `carStart`：小车起点。传越界坐标（如 `{-1,-1}`）进入「任意起点」模式，不约束小车初始可达性。
  - `sequence`：输出的推动序列，数组长度需 `>= PATH_MAX_LEN`。
  - `seqLength`：输出推动次数（箱子已在目标时为 0）。
- **返回**：`1` 成功，`0` 无解。

#### `SBF_CalcPushSequence`（兼容旧接口）

无小车信息时的包装，内部以「任意起点」模式调用 `SBF_SolveSingleBox`。
新代码建议直接用 `SBF_SolveSingleBox` 或 `SBF_PlanLevel`。

### 关卡 / 标记 API

| 函数 | 说明 |
| --- | --- |
| `void SBF_SceneInit(scene, levelType)` | 初始化场景，指定关卡类型 |
| `void SBF_SetCar(scene, pos, dir)` | 设置小车位置 / 朝向 |
| `int8_t SBF_AddBox(scene, pos, label)` | 添加箱子，返回索引；满返回 -1 |
| `int8_t SBF_AddTarget(scene, pos, label)` | 添加目标，返回索引；满返回 -1 |
| `uint8_t SBF_MarkBox(scene, boxIndex, label)` | **识别接入点**：写入箱子种类标记 |
| `int8_t SBF_FindMatchingTarget(scene, label)` | 按标记找匹配目标，无匹配返回 -1 |
| `uint8_t SBF_PlanLevel(scene, grid, w, h, boxIndex, result)` | 单箱关卡规划 |

### 多箱子编排 API

| 函数 | 说明 |
| --- | --- |
| `uint8_t SBF_PlanAll(scene, grid, w, h, plan)` | 多箱子编排：定顺序 + 分配，返回 `SBF_MultiPlan` |
| `uint8_t SBF_SolveStep(scene, grid, w, h, plan, stepIndex, seq, &len)` | 求第 `stepIndex` 步的实际推动序列 |
| `uint8_t SBF_GetReturnPath(grid, w, h, plan, path, &len)` | 推完所有箱子后返回发车区的路径 |

- `SBF_PlanAll` 只保存「顺序 + 分配 + 每步车头朝向/起点」（`plan->steps[]`），
  实际推动序列在执行时用 `SBF_SolveStep` 现算，省内存。
- `plan->homePos` = 发车区，`plan->finalCar` = 推完最后一箱后的位置；
  `SBF_GetReturnPath` 据此算返程。

#### `SBF_PlanLevel`

```c
uint8_t SBF_PlanLevel(SBF_Scene *scene,
                      uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                      uint8_t width, uint8_t height,
                      uint8_t boxIndex,
                      SBF_PlanResult *result);
```

- 关卡 1：直接把 `boxIndex` 推到通配目的地。
- 关卡 2：先在 `result->faceDir` 给出车头朝向箱子的方向（供识别动作），
  再按箱子标记匹配同标记目的地并求解。
- 场景中**其余箱子自动当作障碍**。`grid` 调用后内容不变。
- 返回 `1` 成功（结果在 `result`），`0` 失败（无匹配目标或无解）。

### 几何辅助

| 函数 | 说明 |
| --- | --- |
| `Direction SBF_GetFacingDir(from, to)` | 车头朝向某点（取变化更大的轴，支持非相邻两格） |
| `Direction SBF_GetDirFromDelta(from, to)` | 相邻两格之间的方向 |
| `Direction SBF_GetReverseDir(dir)` | 相反方向 |
| `void SBF_GetPushBehindPos(boxPos, pushDir, &behind)` | 推箱时小车应站的位置（箱子后方） |
| `void SBF_GetPushDelta(pushDir, &dx, &dy)` | 推动方向的坐标增量 |
| `uint8_t SBF_CanPush(boxPos, pushDir, w, h)` | 几何上能否推（仅边界，障碍由求解器内部判定） |
| `void SBF_CalcCarPathToPush(grid, w, h, carStart, boxPos, pushDir, path, &len)` | 小车绕到箱子后方的路径（箱子已当障碍） |

---

## 5. 关卡 1：直接推箱（DIRECT）示例

```c
#include "SBF.h"

void demo_level1(void) {
    uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
    const uint8_t W = 8, H = 8;

    /* 1. 建图：随机布局由上位机 / 摄像头给出，这里手填演示 */
    SBF_GridInit(grid);
    SBF_SetObstacle(grid, (GridPos){4, 2});
    SBF_SetObstacle(grid, (GridPos){4, 3});

    /* 2. 建场景 */
    SBF_Scene sc;
    SBF_SceneInit(&sc, SBF_LEVEL_DIRECT);
    SBF_SetCar(&sc, (GridPos){0, 0}, DIR_UP);
    int8_t b = SBF_AddBox(&sc, (GridPos){3, 3}, SBF_LABEL_NONE);  // 关卡1不关心种类
    SBF_AddTarget(&sc, (GridPos){6, 5}, SBF_LABEL_NONE);

    /* 3. 规划 */
    SBF_PlanResult res;
    if (SBF_PlanLevel(&sc, grid, W, H, (uint8_t)b, &res)) {
        // res.seqLength 次推动，res.sequence[i] = {推动前箱子位置, 推动方向}
        for (uint8_t i = 0; i < res.seqLength; i++) {
            // 见第 8 节：把每次推动变成「小车走到后方 + 推一格」
        }
    } else {
        // 无解：换个箱子 / 报告失败
    }
}
```

---

## 6. 关卡 2：标记后推箱（MARKED）示例

关卡 2 的流程：**车头朝向箱子 → 识别（标记） → 匹配同种目标 → 推箱**。

```c
#include "SBF.h"

void demo_level2(void) {
    uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
    const uint8_t W = 8, H = 8;
    SBF_GridInit(grid);

    /* 1. 建场景：两个目标，标记 1 和 2 */
    SBF_Scene sc;
    SBF_SceneInit(&sc, SBF_LEVEL_MARKED);
    SBF_SetCar(&sc, (GridPos){0, 0}, DIR_UP);
    int8_t b = SBF_AddBox(&sc, (GridPos){3, 3}, SBF_LABEL_NONE);  // 种类未知
    SBF_AddTarget(&sc, (GridPos){6, 3}, 1);   // 1 号目的地
    SBF_AddTarget(&sc, (GridPos){6, 6}, 2);   // 2 号目的地

    /* 2. 第一次规划：先拿到「车头朝向箱子」的方向 */
    SBF_PlanResult res;
    SBF_PlanLevel(&sc, grid, W, H, (uint8_t)b, &res);
    Direction face = res.faceDir;   // 让小车转到该朝向，对准箱子
    // car_turn_to(face);           // 执行端：转向

    /* 3. 识别（当前为占位，后续接入视觉）→ 写入标记 */
    BoxLabel kind = identify_box_kind();   // 见第 7 节，暂时可返回固定值
    SBF_MarkBox(&sc, (uint8_t)b, kind);

    /* 4. 第二次规划：按标记匹配同种目的地，得到推动序列 */
    if (SBF_PlanLevel(&sc, grid, W, H, (uint8_t)b, &res)) {
        // res.targetIndex = 匹配到的目标；res.sequence[0..seqLength-1] = 推动序列
        execute_push_sequence(grid, W, H, &sc, &res);   // 见第 8 节
    }
}
```

> 多箱子时：对每个箱子重复「识别 → 标记 → `SBF_PlanLevel`」即可，
> 规划单个箱子时其余箱子会被自动当作障碍。

---

## 7. 识别功能接入接口

识别（视觉）功能本模块不实现，预留如下接入点。**接入时只需实现 `identify_box_kind()`
并在识别完成后调用 `SBF_MarkBox()`**，算法其余部分无需改动。

### 7.1 约定的接口原型（建议放在视觉模块）

```c
/**
 * @brief 识别车头正前方箱子的种类
 * @return BoxLabel  箱子种类标记 (1, 2, 3 ...); 识别失败返回 SBF_LABEL_NONE
 *
 * @note 调用前应先用 res.faceDir 把车头对准箱子。
 *       当前未接入视觉时，可临时 return 一个固定/串口下发的值。
 */
BoxLabel identify_box_kind(void);

/**
 * @brief 识别目的地的种类（若目的地种类也需现场识别）
 * @param targetPos 目的地位置
 * @return BoxLabel  目的地种类标记
 */
BoxLabel identify_target_kind(GridPos targetPos);
```

### 7.2 接入步骤

1. 用 `SBF_AddTarget(scene, pos, label)` 添加目的地时写入其种类标记
   （若现场识别，可先填 `SBF_LABEL_NONE`，识别后改 `scene.targets[i].label`）。
2. 关卡 2 中先 `SBF_PlanLevel` 拿 `res.faceDir`，让小车转向对准箱子。
3. 调用你实现的 `identify_box_kind()` 得到种类。
4. `SBF_MarkBox(scene, boxIndex, kind)` 写入标记。
5. 再次 `SBF_PlanLevel`，算法据标记匹配同种目的地并给出推动序列。

> 标记的语义完全由使用方约定：例如 `1=红`、`2=蓝`、`3=绿`。只要箱子与目的地用
> **相同的数值**表示同一种类即可，`SBF_LABEL_NONE(0)` 保留为「未标记 / 通配」。

---

## 8. 执行端：把推动序列变成小车动作

`SBF_PlanLevel` / `SBF_SolveSingleBox` 输出的是**推动序列** `PushAction[]`，每个元素为
「推动前箱子位置 + 推动方向」。把它转成小车动作的参考实现：

```c
/* 依次执行推动序列：每次推动 = 小车走到箱子后方 + 向前推一格 */
void execute_push_sequence(uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX],
                           uint8_t W, uint8_t H,
                           SBF_Scene *sc, SBF_PlanResult *res) {
    GridPos car = sc->carPos;
    for (uint8_t i = 0; i < res->seqLength; i++) {
        GridPos   boxPos  = res->sequence[i].pos;
        Direction pushDir = res->sequence[i].pushDir;

        /* a. 小车绕到箱子后方（箱子被当作障碍） */
        GridPos path[PATH_MAX_LEN]; uint8_t plen;
        SBF_CalcCarPathToPush(grid, W, H, car, boxPos, pushDir, path, &plen);
        // 沿 path[0..plen-1] 驱动小车；path[plen-1] 即箱子后方

        /* b. 朝 pushDir 推进一格：小车与箱子各前进一格 */
        // car_move_one_step(pushDir);

        /* c. 更新小车位置（落在原箱子格） */
        car = boxPos;
    }
}
```

要点：

- `SBF_CalcCarPathToPush` 内部会把箱子格临时设为障碍，保证小车**绕行**而不是穿过箱子。
- 一次推动后，小车正好停在「原箱子位置」，即新箱子的正后方，可直接进入下一次推动。
- 方向 → 坐标增量可用 `SBF_DirOffset[pushDir]` 或 `SBF_GetPushDelta()`。

---

## 9. 多箱子 + 返回发车区（完整流程）

箱子和目的地数量随机时，用 `SBF_PlanAll` 一次性编排，然后逐步执行，最后返回发车区。

```c
#include "SBF.h"

void run_full_match(void) {
    uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
    const uint8_t W = 12, H = 10;
    SBF_GridInit(grid);
    /* ... 用 SBF_SetObstacle 填入随机障碍 ... */

    /* 1. 建场景：随机数量的箱子与目的地 */
    SBF_Scene sc;
    SBF_SceneInit(&sc, SBF_LEVEL_MARKED);            // 关卡2；关卡1传 SBF_LEVEL_DIRECT
    SBF_SetCar(&sc, (GridPos){0, 0}, DIR_UP);        // (0,0) 即发车区
    int8_t b0 = SBF_AddBox(&sc, (GridPos){3, 3}, SBF_LABEL_NONE);
    int8_t b1 = SBF_AddBox(&sc, (GridPos){5, 7}, SBF_LABEL_NONE);
    SBF_AddTarget(&sc, (GridPos){9, 2}, 1);
    SBF_AddTarget(&sc, (GridPos){9, 8}, 2);

    /* 2. 关卡2：对每个箱子先朝向 + 识别 + 标记（关卡1可跳过本步） */
    SBF_MarkBox(&sc, (uint8_t)b0, identify_box_kind());   // 见第 7 节
    SBF_MarkBox(&sc, (uint8_t)b1, identify_box_kind());

    /* 3. 一次性编排所有箱子（定顺序 + 分配箱子↔目的地） */
    SBF_MultiPlan plan;
    if (!SBF_PlanAll(&sc, grid, W, H, &plan)) {
        // plan.count < plan.total：有箱子卡死，已编排的部分仍可执行
    }

    /* 4. 按编排顺序逐个箱子执行 */
    for (uint8_t s = 0; s < plan.count; s++) {
        SBF_Step *st = &plan.steps[s];

        // 关卡2：推该箱前先把车头转向箱子并识别（若识别放在此处）
        // car_turn_to(st->faceDir);

        PushAction seq[PATH_MAX_LEN]; uint8_t len;
        if (SBF_SolveStep(&sc, grid, W, H, &plan, s, seq, &len)) {
            // 依次执行 len 次推动（见第 8 节 execute_push_sequence 的单步逻辑）
            // 注意 car 起点为 st->carStart
        }
        // 推到目的地后箱子与目的地消失，无需在 grid 里做任何标记
    }

    /* 5. 全部推完，返回发车区 */
    GridPos home[PATH_MAX_LEN]; uint8_t hlen;
    if (SBF_GetReturnPath(grid, W, H, &plan, home, &hlen)) {
        // 沿 home[0..hlen-1] 驱动小车回发车区（home[hlen-1] == plan.homePos）
    }
}
```

要点：

- `SBF_PlanAll` 用**贪心可行性编排**：每轮挑一个当前可解、推动次数最少的箱子先推；
  已推完的箱子会消失，不再挡路。返回 0 表示有箱子卡死，`plan.count` 是已成功编排的步数。
- 执行时每个箱子调一次 `SBF_SolveStep` 现算推动序列，避免一次性存所有序列。
- `SBF_GetReturnPath` 在「所有箱子已消失」的干净地图上算返程，`plan.homePos` 即发车区。
- 关卡 1 流程相同，只是 `SBF_SceneInit` 传 `SBF_LEVEL_DIRECT`、省去识别/标记。

---

## 10. 常见问题

**Q：`SBF_PlanLevel` 返回 0 怎么办？**
A：两种原因 —— ① 找不到匹配标记的目的地（检查箱子/目标 label 是否一致）；
② 物理上无解（箱子被推到死角、目标被障碍包围等）。可换箱子或上报失败。

**Q：地图最大多大？**
A：`GRID_WIDTH_MAX × GRID_HEIGHT_MAX`，默认 16×12。调大需注意静态内存随
`W×H×4` 增长。

**Q：箱子和目的地数量随机，能推多个箱子吗？**
A：能。用 `SBF_PlanAll` 一次性编排顺序与「箱子↔目的地」分配，再用 `SBF_SolveStep`
逐步执行（见[第 9 节](#9-多箱子--返回发车区完整流程)）。底层求解器仍是一次解一个箱子，
编排器负责定顺序、避免互相挡路。

**Q：箱子推到目的地后会怎样？需要在地图上标记吗？**
A：箱子和目的地会一起消失，该格变空地（可通行）。已完成的箱子不会挡路，执行端
**无需**在 `grid` 上做任何标记，编排器已按此规则处理。

**Q：推完所有箱子后怎么回发车区？**
A：调 `SBF_GetReturnPath(grid, W, H, &plan, path, &len)`，它在「箱子已全部消失」的
干净地图上从 `plan.finalCar` BFS 回到 `plan.homePos`（发车区＝小车初始位置）。

**Q：`SBF_PlanAll` 返回 0？**
A：存在卡死的箱子（死角、被障碍/其他箱子围死）。`plan.count` 是已成功编排的步数，
这部分仍可正常执行。

**Q：关卡 1 和关卡 2 代码差异？**
A：仅 `SBF_SceneInit` 传入的 `levelType` 不同。关卡 2 多了「读 `res.faceDir` 转向 +
识别 + `SBF_MarkBox`」三步；目标匹配由 `label` 自动完成。
