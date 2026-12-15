/**
 * @file  Vision_Map.h
 * @brief OpenART 视觉地图帧 接收解析模块 (UART4)
 * @date  2026
 *
 * ───────────────────────────────────────────────────────────────────────
 *  职责
 * ───────────────────────────────────────────────────────────────────────
 *  从 UART4 (115200, 接 OpenART) 逐字节解析视觉地图帧, 校验通过后:
 *    ① 把摄像头 map[row][col] 转成 SBF 的 grid[x=列][y=行]
 *    ② 提取小车初始格 carStart 与车头朝向 heading
 *    ③ 置 valid 标志供 Sokoban_Task 取用, 并回 ACK(0x06) 给 OpenART
 *
 *  帧协议 (与 OpenART step5/step6 build_frame 完全一致):
 *    [0xAA][0x55] 帧头
 *    [rows][cols]                          网格行列 (rows<=12, cols<=16)
 *    [map × rows*cols]                     按 行优先 排列, 每字节一个类型码
 *    [car_r][car_c][heading]               小车行/列 / 朝向(0上1右2下3左, 0xFF未知)
 *    [n_hi][n_lo][move × n]                BFS 路径(车端忽略, 仅参与校验)
 *    [chk]                                 异或校验: rows 起到最后一个 move 字节
 *    [0x0D][0x0A]                          可选帧尾(按校验定帧, 解析时自动忽略)
 *
 *  step7 实时位姿帧:
 *    [0xA5][0x5A][seq][x_hi][x_lo][y_hi][y_lo][heading][quality][chk][0x0D][0x0A]
 *    x/y 为无符号 Q8 网格坐标(1格=256, 格中心=col/row+0.5格),
 *    chk 为 seq 到 quality 的逐字节异或。合法位姿会立即送入 SBF 闭环控制器。
 *
 *  摄像头类型码 → SBF 单元格类型:
 *    0 路面/空地 → GRID_EMPTY(0)
 *    1 墙体      → GRID_OBSTACLE(1)
 *    2 可移动箱子 → GRID_BOX(2)
 *    3 目的地    → GRID_TARGET(3)
 *    4 小车      → GRID_EMPTY, 记 carStart=(x=col,y=row)
 *    6 炸弹      → GRID_BOMB(4)
 *    其它        → GRID_EMPTY
 */

#ifndef VISION_MAP_H
#define VISION_MAP_H

#include "zf_common_typedef.h"
#include "SBF.h"

/** @brief 解析出的视觉地图 (SBF 坐标系) */
typedef struct {
    uint8   valid;                                      /**< 1=已收到一帧合法地图          */
    uint8   rows;                                       /**< 摄像头行数 = SBF 高 h (y方向)  */
    uint8   cols;                                       /**< 摄像头列数 = SBF 宽 w (x方向)  */
    uint8   grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];      /**< SBF 网格 grid[x=列][y=行]       */
    GridPos carStart;                                   /**< 小车初始格 (x=列, y=行)        */
    uint8   heading;                                    /**< 车头朝向 0上1右2下3左 / 0xFF未知 */
    uint32  frame_count;                                /**< 累计收到的合法帧数            */
} Vision_Map_t;

/** @brief step7 实时视觉位姿（Q8 网格坐标） */
typedef struct {
    uint8   valid;          /**< 1=至少收到过一帧合法位姿                     */
    uint8   seq;            /**< OpenART 发送序号                             */
    uint16  x_q8;           /**< x=列方向连续坐标, 1格=256                    */
    uint16  y_q8;           /**< y=行方向连续坐标, 1格=256                    */
    uint8   heading;        /**< 0上1右2下3左 / 0xFF未知                      */
    uint8   quality;        /**< 0..255; step7 双色车标完整检测时为255        */
    uint32  frame_count;    /**< 累计收到的合法位姿帧数                       */
} Vision_Pose_t;

/**
 * @brief  初始化视觉地图模块 (清状态机与缓存)
 * @note   UART4 本身由 main 的 uart4_init() 配置, 此处不重复初始化串口
 */
void Vision_Map_Init(void);

/**
 * @brief  轮询 UART4, 推进帧解析状态机
 * @return 1=本次轮询刚解析出一帧新的合法地图 / 0=无
 * @note   在 Sokoban_Task 里周期调用(配 vTaskDelay)。解析成功会自动回 ACK(0x06)。
 */
uint8 Vision_Map_Poll(void);

/**
 * @brief  是否已有合法地图可用
 */
uint8 Vision_Map_Ready(void);

/**
 * @brief  获取解析结果 (可写, 便于直接把 grid 传给 SBF_ExecutePushSequence)
 */
Vision_Map_t *Vision_Map_Get(void);

/** @brief 获取最新实时视觉位姿（只读使用） */
Vision_Pose_t *Vision_Pose_Get(void);

#endif /* VISION_MAP_H */
