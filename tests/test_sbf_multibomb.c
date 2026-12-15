#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../Algorithm_Processor/SBF.h"

static uint8_t s_grid[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];

static GridPos p(int x, int y)
{
    GridPos v = { (int8_t)x, (int8_t)y };
    return v;
}

static void build_two_wall_level(uint8_t withFirst, uint8_t withSecond,
                                 uint8_t withDecoy)
{
    SBF_GridInit(s_grid);
    for (int x = 0; x < 12; x++) {
        SBF_SetObstacle(s_grid, p(x, 0));
        SBF_SetObstacle(s_grid, p(x, 6));
    }
    for (int y = 0; y < 7; y++) {
        SBF_SetObstacle(s_grid, p(0, y));
        SBF_SetObstacle(s_grid, p(11, y));
        SBF_SetObstacle(s_grid, p(4, y));
        SBF_SetObstacle(s_grid, p(8, y));
    }

    SBF_SetBox(s_grid, p(2, 3));
    SBF_SetTarget(s_grid, p(10, 3));
    if (withFirst)  SBF_SetBomb(s_grid, p(3, 2));
    if (withSecond) SBF_SetBomb(s_grid, p(7, 4));
    if (withDecoy)  SBF_SetBomb(s_grid, p(2, 5));
}

static void replay_and_check(const SokobanPlan *plan)
{
    uint8_t sim[GRID_WIDTH_MAX][GRID_HEIGHT_MAX];
    unsigned detonations = 0;
    memcpy(sim, s_grid, sizeof(sim));

    for (uint16_t i = 0; i < plan->pushCount; i++) {
        const PushStep *step = &plan->push[i];
        uint8_t expected = step->isBomb ? GRID_BOMB : GRID_BOX;
        assert(sim[step->boxFrom.x][step->boxFrom.y] == expected);
        sim[step->boxFrom.x][step->boxFrom.y] = GRID_EMPTY;

        if (step->isBomb && step->detonates) {
            assert(sim[step->boxTo.x][step->boxTo.y] == GRID_OBSTACLE);
            detonations++;
            for (int dy = -SBF_BOMB_RADIUS; dy <= SBF_BOMB_RADIUS; dy++) {
                for (int dx = -SBF_BOMB_RADIUS; dx <= SBF_BOMB_RADIUS; dx++) {
                    GridPos q = p(step->boxTo.x + dx, step->boxTo.y + dy);
                    if (SBF_IsValidPos(q, 12, 7) && sim[q.x][q.y] == GRID_OBSTACLE)
                        sim[q.x][q.y] = GRID_EMPTY;
                }
            }
        } else if (!step->isBomb && step->delivers) {
            assert(sim[step->boxTo.x][step->boxTo.y] == GRID_TARGET);
            sim[step->boxTo.x][step->boxTo.y] = GRID_EMPTY;
        } else {
            sim[step->boxTo.x][step->boxTo.y] = expected;
        }
    }

    assert(detonations == plan->bombCount);
    for (int x = 0; x < 12; x++)
        for (int y = 0; y < 7; y++)
            assert(sim[x][y] != GRID_BOX);
}

int main(void)
{
    SokobanPlan plan;
    GridPos car = p(1, 2);

    /* 无炸弹入口保持原行为, 并清空新增元数据。 */
    SBF_GridInit(s_grid);
    SBF_SetBox(s_grid, p(2, 2));
    SBF_SetTarget(s_grid, p(3, 2));
    assert(SBF_SolveAllWithBomb(s_grid, 12, 7, car, car, &plan));
    assert(!plan.bombUsed && plan.bombCount == 0);

    /* 任意单颗任务炸弹都无法打通两堵贯穿墙。 */
    build_two_wall_level(1, 0, 0);
    assert(!SBF_SolveAllWithBomb(s_grid, 12, 7, car, car, &plan));
    build_two_wall_level(0, 1, 0);
    assert(!SBF_SolveAllWithBomb(s_grid, 12, 7, car, car, &plan));

    /* 两颗任务炸弹 + 一颗可达诱饵：最优方案应只连续引爆前两类墙。 */
    build_two_wall_level(1, 1, 1);
    assert(SBF_SolveAllWithBomb(s_grid, 12, 7, car, car, &plan));
    assert(plan.success);
    assert(plan.bombUsed);
    assert(plan.bombCount == 2);
    assert(plan.bombDetonatePositions[0].x == 4);
    assert(plan.bombDetonatePositions[1].x == 8);
    replay_and_check(&plan);

    printf("multi-bomb ok: bombs=%u pushes=%u cost=%u\n",
           plan.bombCount, plan.pushCount, plan.totalCarCost);
    return 0;
}
