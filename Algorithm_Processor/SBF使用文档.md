# SBF 推箱子算法 使用文档

> 模块：`Algorithm_Processor/SBF.h`、`Algorithm_Processor/SBF.c`
> 算法原理见 [SBF算法说明.md](SBF算法说明.md)

本文说明如何调用 SBF 规划出推箱子方案，并把方案对接到小车底盘执行。

## 0. 两种关卡概览

| 关卡 | 入口函数 | 配对 | 识别 | 车头朝向目标 |
|---|---|---|---|---|
| 关卡一 | `SBF_SolveAll` | 任意箱子→任意目的地(到达即消失) | 不需要 | 不涉及 |
| 关卡二 | `SBF_SolveLabeled` | 同标志箱子→对应目的地(固定配对) | 需要：每个箱子和目的地都识别，**由近到远**(`SBF_RecognitionOrder`)，用户实现 `SBF_RecognizeScene` | 仅识别阶段：依次朝向各目标各一次(`SBF_BuildFacingSequence`) |

两关卡共用建图/平移/执行方式；区别在「如何提供箱子-目的地」与「关卡二识别阶段需依次朝向各目标」。
推动阶段两关卡都航向锁定、不朝向箱子。
Demo 见 `SBF_Levels_Demo.c`：`SBF_Demo_Level1_Direct()` / `SBF_Demo_Level2_Labeled()`。

---

## 1. 依赖与集成

- SBF 模块**仅依赖 `<stdint.h>`**，可独立编译、单元测试，不含任何硬件相关代码。
- 执行（驱动电机）由上层「执行层」负责，调用 `Motor.h` 的平移基元
  `Car_Forward_To / Car_Backward_To / Car_Left_To / Car_Right_To` 并保持 `Heading_Lock()`。
- IAR 工程需把 `Algorithm_Processor/SBF.c` 加入编译，头文件搜索路径包含 `Algorithm_Processor/`。

---

## 2. 数据结构速查

```c
typedef struct { int8_t x, y; } GridPos;          // x=列(0..15), y=行(0..11)

typedef enum { DIR_UP, DIR_DOWN, DIR_LEFT, DIR_RIGHT, DIR_NONE } Direction;

typedef enum { CAR_MOVE_FORWARD, CAR_MOVE_BACKWARD,
               CAR_MOVE_LEFT, CAR_MOVE_RIGHT, CAR_MOVE_NONE } CarMove;

typedef struct {
    GridPos   boxFrom;   // 推动前箱子位置
    GridPos   boxTo;     // 推动后箱子位置
    Direction pushDir;   // 箱子被推方向 = 该步小车移动方向
    GridPos   carStand;  // 推动前小车应站立的格(箱子推动反方向相邻格)
    uint8_t   boxId;     // 属于第几个箱子(扫描序号)
    uint8_t   delivers;  // 1=此步把箱子压上目的地, 完成送达(箱子与目的地随后消失)
} PushStep;

typedef struct {
    uint8_t  success;                      // 1=全部箱子可送达
    PushStep push[SBF_MAX_PUSHES];         // 跨所有箱子的有序推动序列
    uint16_t pushCount;                    // 推动总步数
    uint8_t  deliverOrder[SBF_MAX_BOXES];  // 箱子送达顺序(boxId)
    GridPos  deliverTarget[SBF_MAX_BOXES]; // 各箱子实际送到的目的地
    uint8_t  boxCount;                     // 箱子总数
    GridPos  returnPath[SBF_MAX_PATH];     // 返回发车区路径(含起止点)
    uint16_t returnLen;                    // 返回路径格数; 0=无法返回
    GridPos  carEnd;                       // 全部完成后小车最终位置
    uint16_t totalCarCost;                 // 小车总行驶格数(行走+推动+返回)
} SokobanPlan;
// 注: 关卡二的"车头朝向各目标"属于识别阶段, 由 SBF_BuildFacingSequence 单独给出,
//     不在 SokobanPlan 内(推动计划与朝向解耦)。

// 关卡二: 识别结果(由用户的 SBF_RecognizeScene 填充)
typedef struct { GridPos pos; uint8_t label; } SBF_LabeledItem;  // 同 label 配对
typedef struct {
    SBF_LabeledItem boxes[SBF_MAX_BOXES];   uint8_t boxCount;
    SBF_LabeledItem targets[SBF_MAX_BOXES]; uint8_t targetCount;
} SBF_Recognition;
```

常量：`GRID_WIDTH_MAX=16`、`GRID_HEIGHT_MAX=12`、`GRID_EMPTY/OBSTACLE/BOX/TARGET`、
`SBF_MAX_BOXES=24`、`SBF_MAX_PUSHES=300`、`SBF_MAX_PATH=220`。

---

## 3. 使用四步

### ① 建图

```c
static uint8_t grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

SBF_GridInit(grid);                              // 全清为空地
SBF_SetObstacle(grid, (GridPos){ x, y });        // 逐个设置墙体
SBF_SetBox(grid,      (GridPos){ x, y });        // 逐个放置箱子
SBF_SetTarget(grid,   (GridPos){ x, y });        // 逐个设置目的地
```

> 箱子与目的地数量应相等。小车位置不写进 grid，用参数传入。

### ② 求解

```c
static SokobanPlan plan;   // ★ 必须 static / 全局, 切勿放任务栈(约5.5KB)

GridPos carStart   = { cx, cy };   // 小车初始格(随机)
GridPos launchZone = { lx, ly };   // 发车区(完成后返回的目标格)

if (!SBF_SolveAll(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX, carStart, launchZone, &plan)) {
    // plan.success==0: 存在无法送达的箱子(死局)
}
```

### ③ 读取方案

```c
printf("总步数=%d, 总行驶=%d 格\n", plan.pushCount, plan.totalCarCost);
for (uint8_t i = 0; i < plan.boxCount; i++)
    printf("第%d个送达: 箱子#%d -> 目的地(%d,%d)\n",
           i + 1, plan.deliverOrder[i],
           plan.deliverTarget[i].x, plan.deliverTarget[i].y);
```

### ④ 执行（对接底盘）

对 `plan.push[]` 逐条执行：先把小车走到 `carStand`，再朝 `pushDir` 推一格；
最后沿 `plan.returnPath[]` 返回。全程保持 `Heading_Lock()`，**不旋转车头**。

```c
#define CELL_PULSE  2342      // 1 格对应的编码器计数(按实车标定)

// 工具: 走一格(网格方向) —— 由执行层实现
static void Step_OneCell(Direction gridDir) {
    switch (SBF_DirToCarMove(gridDir)) {
        case CAR_MOVE_FORWARD:  Car_Forward_To(CELL_PULSE);  break;
        case CAR_MOVE_BACKWARD: Car_Backward_To(CELL_PULSE); break;
        case CAR_MOVE_LEFT:     Car_Left_To(CELL_PULSE);     break;
        case CAR_MOVE_RIGHT:    Car_Right_To(CELL_PULSE);    break;
        default: return;
    }
    while (!Straight_Drive_Is_Done()) vTaskDelay(pdMS_TO_TICKS(10));  // 等待到位
}

// 工具: 小车从 cur 走到 dst(BFS 行走, 中途不碰箱子) —— 用当前 grid
static GridPos Walk_To(uint8_t g[GRID_WIDTH_MAX][GRID_HEIGHT_MAX], GridPos cur, GridPos dst) {
    static GridPos path[SBF_MAX_PATH]; uint16_t n = 0;
    if (SBF_FindWalkPath(g, GRID_WIDTH_MAX, GRID_HEIGHT_MAX, cur, dst, path, &n)) {
        for (uint16_t i = 0; i + 1 < n; i++)
            Step_OneCell(SBF_GetHeading(path[i], path[i + 1]));
        return dst;
    }
    return cur;
}
```

执行主循环示意：

```c
Heading_Lock();                          // 锁定航向, 全程不旋转
GridPos car = carStart;

for (uint16_t k = 0; k < plan.pushCount; k++) {
    PushStep *p = &plan.push[k];

    // (a) 走到推动站位(以"当前 grid 含未送达箱子"为障碍做 BFS)
    car = Walk_To(grid, car, p->carStand);

    // (b) 朝 pushDir 推一格: 小车与箱子一起前进一格
    Step_OneCell(p->pushDir);
    car = p->boxFrom;                    // 推完后小车落在箱子原来的格(carStand 前进一格)

    // (c) 更新地图: 箱子从 boxFrom 移到 boxTo
    SBF_ClearCell(grid, p->boxFrom);
    if (p->delivers) {
        SBF_ClearCell(grid, p->boxTo);   // 送达: 箱子与目的地一起消失
    } else {
        SBF_SetBox(grid, p->boxTo);
    }
}

// 返回发车区
for (uint16_t i = 0; i + 1 < plan.returnLen; i++)
    Step_OneCell(SBF_GetHeading(plan.returnPath[i], plan.returnPath[i + 1]));
```

> 上面把行走交给执行层用 `SBF_FindWalkPath` 现算（地图随箱子移动而变），与规划阶段口径一致；
> `plan.push[k].carStand / pushDir / boxTo` 已给出每步关键信息，执行层无需自行重新规划推动顺序。

---

## 3.5 关卡二：带标志 + 识别接口 + 识别阶段依次朝向各目标

### (1) 实现识别接口（用户提供）

算法通过下面这个接口取得「带标志的箱子/目的地」。在你自己的源文件里定义它（视觉/雷达/预置皆可），即可覆盖 Demo 里的 `__weak` 示例桩：

```c
// 标志相同的箱子↔目的地配对: label=k 的箱子 → label=k 的目的地
uint8_t SBF_RecognizeScene(SBF_Recognition *out)
{
    out->boxCount = 3;  out->targetCount = 3;
    out->boxes[0]   = (SBF_LabeledItem){ {6,4},  1 };
    out->boxes[1]   = (SBF_LabeledItem){ {2,8},  2 };
    out->boxes[2]   = (SBF_LabeledItem){ {11,5}, 3 };
    out->targets[0] = (SBF_LabeledItem){ {9,7},  1 };
    out->targets[1] = (SBF_LabeledItem){ {3,2},  2 };
    out->targets[2] = (SBF_LabeledItem){ {13,9}, 3 };
    return 1;   // 识别成功
}
```

> 识别若需要小车「先把车头依次转向各目标看清标志」，那段转向+视觉逻辑放在这个函数内部即可；算法只取它的返回结果。

### (1') 车头依次朝向每个箱子/目的地各一次（由近到远）

关卡二要求**每个箱子和每个目的地都要识别**，且**识别顺序由近到远**。`SBF_BuildFacingSequence()` 直接给出「小车原地依次把车头转向各目标」的序列，每项含**目标格 + 精确航向角(度) + 粗略 4 向**。航向角与 `IMU660RB_Get_Heading()` 同约定（0°=发车初始车头，顺时针增大），执行层转到该角度后做视觉识别即可：

```c
GridPos        items[2*SBF_MAX_BOXES];  uint8_t m = 0;
SBF_FacingStep face [2*SBF_MAX_BOXES];
for (uint8_t i = 0; i < scene.boxCount; i++)    items[m++] = scene.boxes[i].pos;
for (uint8_t i = 0; i < scene.targetCount; i++) items[m++] = scene.targets[i].pos;

uint8_t fn = SBF_BuildFacingSequence(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX,
                                     carStart, items, m, face);
for (uint8_t k = 0; k < fn; k++) {
    Car_Turn_To_Heading(face[k].angleDeg);   // ← 执行层: 用 IMU 把车头转到该航向
    // ... 视觉识别 face[k].pos 处的标志, 填入 scene ...
}
```

- 距离用墙体地图上的 BFS 最短行走步数（绕开迷宫墙体），不可达者排最后。
- 角度基准跟随 `s_dirToCarMove` 标定（默认车头=网格上方）；只想要 4 向时可用 `face[k].coarseDir` 或单点 `SBF_FacingAngleDeg(carStart, item)`。
- 若识别在「位置已知、仅标志待读」流程，先用本函数定好顺序与朝向，再逐个转向识别。

### (2) 规划

```c
static uint8_t         grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];  // 只需写墙体
static SBF_Recognition scene;
static SokobanPlan     plan;

SBF_GridInit(grid);
SBF_SetObstacle(grid, (GridPos){5,5});           // 迷宫墙体

SBF_RecognizeScene(&scene);                       // ① 识别(用户实现)
SBF_SolveLabeled(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX,
                 carStart, launchZone, &scene, &plan);   // ② 规划(固定配对)
```

### (3) 执行

得到 `plan` 后，关卡二的推动/返回执行与关卡一**完全相同**（见 §3④）：逐条走到 `carStand` → 朝 `pushDir` 推一格 → 更新地图 → 最后沿 `returnPath` 返回。**推动阶段航向锁定、不再朝向箱子**（车头朝向只在上面的识别阶段 §3.5(1') 发生）。

---

## 4. 车头朝向 / CarMove 对接要点

- 小车**不转向**：`Heading_Lock()` 锁定后由航向 PID 自动保持 0°，移动只用四个平移基元。
- 网格方向 → 平移命令由 `SBF_DirToCarMove()` 给出，映射集中在 `SBF.c` 的 `s_dirToCarMove[]`：

  | 网格方向 | CarMove | 平移基元 |
  |---|---|---|
  | `DIR_UP` | `CAR_MOVE_FORWARD` | `Car_Forward_To` |
  | `DIR_DOWN` | `CAR_MOVE_BACKWARD` | `Car_Backward_To` |
  | `DIR_LEFT` | `CAR_MOVE_LEFT` | `Car_Left_To` |
  | `DIR_RIGHT` | `CAR_MOVE_RIGHT` | `Car_Right_To` |

- **标定发车朝向**：默认假设「发车时车头指向网格上方(y 减小)」。若实车车头指向别的网格方向，
  只改 `s_dirToCarMove[]` 一张表，例如车头指向网格「右」(x 增大)时：

  ```c
  static const CarMove s_dirToCarMove[4] = {
      CAR_MOVE_LEFT,     /* DIR_UP    */
      CAR_MOVE_RIGHT,    /* DIR_DOWN  */
      CAR_MOVE_BACKWARD, /* DIR_LEFT  */
      CAR_MOVE_FORWARD   /* DIR_RIGHT */
  };
  ```

---

## 5. 调试打印

```c
const char *dn = SBF_HeadingName(p->pushDir);     // "上/下/左/右"
const char *cm = SBF_CarMoveName(SBF_DirToCarMove(p->pushDir)); // "前进/后退/左移/右移"
printf("步%d: 箱#%d (%d,%d)->(%d,%d) 推向%s(%s)%s\n",
       k, p->boxId, p->boxFrom.x, p->boxFrom.y, p->boxTo.x, p->boxTo.y,
       dn, cm, p->delivers ? " [送达]" : "");
```

---

## 6. 注意事项

| 事项 | 说明 |
|---|---|
| `SokobanPlan` 分配 | 约 5.5 KB，**必须 `static`/全局**，不可放 2 KB 任务栈 |
| 箱子=目的地数量 | 应相等；目的地少于箱子时多出的箱子无处可送，返回失败 |
| `carStart` 合法性 | 不能落在墙体上；可落在目的地上(可通行) |
| 规划时机 | `SBF_SolveAll`/`SBF_SolveLabeled` 一次性算完全程方案，建议在任务起始、IMU/编码器就绪后调用一次 |
| 坐标系 | 全程 `grid[x][y]`，x=列 y=行；勿与「行列」习惯弄反 |
| 关卡二识别 | `SBF_RecognizeScene` 需用户实现；Demo 里是 `__weak` 桩，定义同名强符号即可覆盖 |
| 关卡二配对 | 靠 `label` 配对，不是数组下标；同 label 的箱子/目的地数量须一致 |
| 执行层尚需实现 | `SBF_Car_Interface`（把 `PushStep` 转成 `Car_*_To` 调用、关卡二识别阶段的依次朝向）目前为空，需按本文 §3④/§3.5 实现 |

---

## 7. 最小可运行示例

```c
static uint8_t     grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
static SokobanPlan plan;

void Sokoban_Plan_Demo(void) {
    SBF_GridInit(grid);

    // 迷宫墙体(示例)
    SBF_SetObstacle(grid, (GridPos){5, 5});
    SBF_SetObstacle(grid, (GridPos){5, 6});

    // 3 个箱子 + 3 个目的地
    SBF_SetBox(grid, (GridPos){6, 4});
    SBF_SetBox(grid, (GridPos){2, 8});
    SBF_SetBox(grid, (GridPos){10, 3});
    SBF_SetTarget(grid, (GridPos){9, 7});
    SBF_SetTarget(grid, (GridPos){3, 2});
    SBF_SetTarget(grid, (GridPos){13, 9});

    GridPos carStart   = {6, 2};
    GridPos launchZone = {0, 0};

    if (SBF_SolveAll(grid, GRID_WIDTH_MAX, GRID_HEIGHT_MAX, carStart, launchZone, &plan)
        && plan.success) {
        printf("OK: %d 步, 总行驶 %d 格, 返回路径 %d 格\n",
               plan.pushCount, plan.totalCarCost, plan.returnLen);
        // ... 按 §3④ 执行 plan ...
    } else {
        printf("FAIL: 存在无法送达的箱子(死局)\n");
    }
}
```

---

## 8. 关卡 Demo（开箱即用）

`SBF_Levels_Demo.c / .h` 提供两个可直接调用的规划 Demo（仅规划+打印，不驱动电机）：

```c
#include "SBF_Levels_Demo.h"

GridPos carStart   = {6, 2};
GridPos launchZone = {0, 0};

SBF_Demo_Level1_Direct(carStart, launchZone);    // 关卡一: 任意配对
SBF_Demo_Level2_Labeled(carStart, launchZone);   // 关卡二: 带标志 + 识别朝向
```

- 关卡一 Demo 内置墙体/箱子/目的地，调用 `SBF_SolveAll` 并打印方案。
- 关卡二 Demo 调用 `SBF_RecognizeScene`（Demo 内置 `__weak` 示例桩，按 `label` 配对）→ `SBF_BuildFacingSequence`（打印识别阶段「车头依次朝向各目标」的由近到远顺序与航向角）→ `SBF_SolveLabeled`，并打印完整推动方案。
- 接真实场地时：①把墙体改成实际迷宫；②关卡二用真实识别覆盖 `SBF_RecognizeScene`；③把打印替换为 §3④ 的执行调用。
