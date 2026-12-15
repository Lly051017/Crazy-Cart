/**
 * @file  Vision_Map.c
 * @brief OpenART 视觉地图帧 接收解析模块 (UART4) —— 实现
 * @date  2026
 *
 * 逐字节状态机解析, 校验通过后转成 SBF grid + carStart, 回 ACK(0x06)。
 * 协议与字段说明见 Vision_Map.h。
 */

#include "Vision_Map.h"
#include "UART.h"
#include "SBF_Car_Interface.h"

/* ── 摄像头类型码 ── */
#define CAM_EMPTY   0
#define CAM_WALL    1
#define CAM_BOX     2
#define CAM_TARGET  3
#define CAM_CAR     4
#define CAM_BOMB    6

#define VM_ACK_BYTE 0x06

/* ── 状态机 ── */
typedef enum {
    VM_WAIT_AA = 0,
    VM_WAIT_55,
    VM_WAIT_5A,
    VM_ROWS,
    VM_COLS,
    VM_MAP,
    VM_CAR_R,
    VM_CAR_C,
    VM_HEAD,
    VM_NHI,
    VM_NLO,
    VM_MOVES,
    VM_CHK,
    VM_POSE_SEQ,
    VM_POSE_XHI,
    VM_POSE_XLO,
    VM_POSE_YHI,
    VM_POSE_YLO,
    VM_POSE_HEAD,
    VM_POSE_QUALITY,
    VM_POSE_CHK
} vm_state_t;

#define VM_MAP_MAX (GRID_WIDTH_MAX * GRID_HEIGHT_MAX)   /* 16*12 = 192 */

/* ── 模块内部状态 ── */
static Vision_Map_t s_map;
static Vision_Pose_t s_pose;

static vm_state_t s_state;
static uint8   s_rows, s_cols;
static uint8   s_car_r, s_car_c, s_head;
static uint8   s_nhi;
static uint16  s_need;            /* 待收的 map 字节数 = rows*cols   */
static uint16  s_idx;             /* map 已收计数                     */
static uint16  s_nmoves;          /* 路径 move 字节数(只跳过)         */
static uint16  s_mvidx;           /* move 已收计数                    */
static uint8   s_chk;             /* 运行异或校验                     */
static uint8   s_linebuf[VM_MAP_MAX];
static uint8   s_pose_seq, s_pose_head, s_pose_quality;
static uint16  s_pose_x, s_pose_y;
static uint8   s_pose_chk;

/* ── 工具: 收到合法帧后把缓存转成 SBF 网格 ── */
static void vm_commit(void)
{
    uint8 r, c;
    uint8 code;
    GridPos p;

    SBF_GridInit(s_map.grid);
    s_map.rows = s_rows;
    s_map.cols = s_cols;
    s_map.carStart.x = -1;
    s_map.carStart.y = -1;

    for (r = 0; r < s_rows; r++)
    {
        for (c = 0; c < s_cols; c++)
        {
            code = s_linebuf[(uint16)r * s_cols + c];
            p.x  = (int8_t)c;     /* SBF x = 列 */
            p.y  = (int8_t)r;     /* SBF y = 行 */
            switch (code)
            {
            case CAM_WALL:   SBF_SetObstacle(s_map.grid, p); break;
            case CAM_BOX:    SBF_SetBox(s_map.grid, p);      break;
            case CAM_TARGET: SBF_SetTarget(s_map.grid, p);   break;
            case CAM_BOMB:   SBF_SetBomb(s_map.grid, p);     break;
            case CAM_CAR:    s_map.carStart = p;             break; /* 车格当空地, 记起点 */
            case CAM_EMPTY:
            default:                                         break;
            }
        }
    }

    /* 帧里显式携带的 car_r/car_c 更可靠(来自 find_car), 有效则覆盖地图扫描结果 */
    if (s_car_r != 0xFF && s_car_c != 0xFF &&
        s_car_r < s_rows && s_car_c < s_cols)
    {
        s_map.carStart.x = (int8_t)s_car_c;
        s_map.carStart.y = (int8_t)s_car_r;
    }

    s_map.heading = s_head;
    s_map.frame_count++;
    s_map.valid = 1;

    /* 回 ACK 给 OpenART (收到合法帧 → OpenART 停止周期重发) */
    {
        uint8 ack = VM_ACK_BYTE;
        uart4_send_data(&ack, 1);
    }
}

/* ── 工具: 提交 step7 实时位姿并转发给 SBF 闭环 ── */
static void vp_commit(void)
{
    /* 地图到达后才接受位姿，且坐标必须仍在当前地图范围内。 */
    if (!s_map.valid ||
        s_pose_x >= (uint16)s_map.cols * 256u ||
        s_pose_y >= (uint16)s_map.rows * 256u)
        return;

    s_pose.seq     = s_pose_seq;
    s_pose.x_q8    = s_pose_x;
    s_pose.y_q8    = s_pose_y;
    s_pose.heading = s_pose_head;
    s_pose.quality = s_pose_quality;
    s_pose.frame_count++;
    s_pose.valid = 1;

    SBF_VisionPose_Update((int16_t)s_pose_x, (int16_t)s_pose_y,
                          s_pose_head, s_pose_quality);
}

/* ── 喂一个字节进状态机; 刚解析出合法帧返回 1 ── */
static uint8 vm_feed(uint8 b)
{
    switch (s_state)
    {
    case VM_WAIT_AA:
        if      (b == 0xAA) s_state = VM_WAIT_55;
        else if (b == 0xA5) s_state = VM_WAIT_5A;
        break;

    case VM_WAIT_55:
        if      (b == 0x55) s_state = VM_ROWS;
        else if (b == 0xAA) s_state = VM_WAIT_55;
        else if (b == 0xA5) s_state = VM_WAIT_5A;
        else                s_state = VM_WAIT_AA;
        break;

    case VM_WAIT_5A:
        if      (b == 0x5A) s_state = VM_POSE_SEQ;
        else if (b == 0xAA) s_state = VM_WAIT_55;
        else if (b == 0xA5) s_state = VM_WAIT_5A;
        else                s_state = VM_WAIT_AA;
        break;

    case VM_ROWS:
        s_rows = b;
        s_chk  = b;                 /* 校验从 rows 起算 */
        s_state = VM_COLS;
        break;

    case VM_COLS:
        s_cols = b;
        s_chk ^= b;
        if (s_rows == 0 || s_cols == 0 ||
            s_rows > GRID_HEIGHT_MAX || s_cols > GRID_WIDTH_MAX)
        {
            s_state = VM_WAIT_AA;   /* 行列非法 → 丢弃重新找帧头 */
            break;
        }
        s_need  = (uint16)s_rows * s_cols;
        s_idx   = 0;
        s_state = VM_MAP;
        break;

    case VM_MAP:
        s_linebuf[s_idx++] = b;
        s_chk ^= b;
        if (s_idx >= s_need) s_state = VM_CAR_R;
        break;

    case VM_CAR_R: s_car_r = b; s_chk ^= b; s_state = VM_CAR_C; break;
    case VM_CAR_C: s_car_c = b; s_chk ^= b; s_state = VM_HEAD;  break;
    case VM_HEAD:  s_head  = b; s_chk ^= b; s_state = VM_NHI;   break;
    case VM_NHI:   s_nhi   = b; s_chk ^= b; s_state = VM_NLO;   break;

    case VM_NLO:
        s_chk   ^= b;
        s_nmoves = ((uint16)s_nhi << 8) | b;
        s_mvidx  = 0;
        s_state  = (s_nmoves > 0) ? VM_MOVES : VM_CHK;
        break;

    case VM_MOVES:
        s_chk ^= b;                 /* move 字节只参与校验, 内容车端忽略 */
        if (++s_mvidx >= s_nmoves) s_state = VM_CHK;
        break;

    case VM_CHK:
        if (b == (uint8)(s_chk & 0xFF))
        {
            vm_commit();
            s_state = VM_WAIT_AA;
            return 1;
        }
        s_state = VM_WAIT_AA;       /* 校验失败 → 丢弃 */
        break;

    case VM_POSE_SEQ:
        s_pose_seq = b;
        s_pose_chk = b;
        s_state = VM_POSE_XHI;
        break;
    case VM_POSE_XHI:
        s_pose_x = (uint16)b << 8;
        s_pose_chk ^= b;
        s_state = VM_POSE_XLO;
        break;
    case VM_POSE_XLO:
        s_pose_x |= b;
        s_pose_chk ^= b;
        s_state = VM_POSE_YHI;
        break;
    case VM_POSE_YHI:
        s_pose_y = (uint16)b << 8;
        s_pose_chk ^= b;
        s_state = VM_POSE_YLO;
        break;
    case VM_POSE_YLO:
        s_pose_y |= b;
        s_pose_chk ^= b;
        s_state = VM_POSE_HEAD;
        break;
    case VM_POSE_HEAD:
        s_pose_head = b;
        s_pose_chk ^= b;
        s_state = VM_POSE_QUALITY;
        break;
    case VM_POSE_QUALITY:
        s_pose_quality = b;
        s_pose_chk ^= b;
        s_state = VM_POSE_CHK;
        break;
    case VM_POSE_CHK:
        if (b == s_pose_chk)
        {
            vp_commit();
            s_state = VM_WAIT_AA;
            return 1;
        }
        s_state = VM_WAIT_AA;
        break;

    default:
        s_state = VM_WAIT_AA;
        break;
    }
    return 0;
}

/* ───────────────────────── 对外接口 ───────────────────────── */

void Vision_Map_Init(void)
{
    s_state = VM_WAIT_AA;
    s_map.valid       = 0;
    s_map.frame_count = 0;
    s_map.carStart.x  = -1;
    s_map.carStart.y  = -1;
    s_map.heading     = 0xFF;
    s_pose.valid       = 0;
    s_pose.frame_count = 0;
    s_pose.seq         = 0;
    s_pose.x_q8        = 0;
    s_pose.y_q8        = 0;
    s_pose.heading     = 0xFF;
    s_pose.quality     = 0;
}

uint8 Vision_Map_Poll(void)
{
    uint8 b;
    uint8 got_new = 0;
    while (uart4_read_byte(&b))
    {
        if (vm_feed(b)) got_new = 1;
    }
    return got_new;
}

uint8 Vision_Map_Ready(void)
{
    return s_map.valid;
}

Vision_Map_t *Vision_Map_Get(void)
{
    return &s_map;
}

Vision_Pose_t *Vision_Pose_Get(void)
{
    return &s_pose;
}
