#include <stdio.h>
#include <string.h>

#include "log.h"
#include "navigation.h"

static const char *const city_map[GRID_SIZE] =
{
    "........",
    ".####...",
    "....#...",
    "..#.#.#.",
    "..#...#.",
    "..####..",
    "......#.",
    "...#...."
};

typedef struct
{
    bool open;        /* discovered, waiting to be expanded */
    bool closed;      /* already expanded, best cost is known */
    uint16_t g;       /* cost from the start */
    uint16_t h;       /* estimated cost to the goal */
    int16_t parent;   /* index of the previous cell, -1 for the start */

} AStarNode;

static uint16_t manhattan(Cell a, Cell b)
{
    int rows = (int)a.row - (int)b.row;
    int cols = (int)a.col - (int)b.col;

    return (uint16_t)((rows < 0 ? -rows : rows) + (cols < 0 ? -cols : cols));
}

static int cell_index(Cell cell)
{
    return cell.row * GRID_SIZE + cell.col;
}

/*
 * Open cell with the lowest f = g + h. On a tie prefer the larger g, which is
 * the cell closest to the goal. A linear scan is enough for 64 cells.
 */
static int pick_best_open(const AStarNode nodes[GRID_CELLS])
{
    int best = -1;

    for (int i = 0; i < GRID_CELLS; i++)
    {
        if (!nodes[i].open)
            continue;

        if (best < 0)
        {
            best = i;
            continue;
        }

        int f = nodes[i].g + nodes[i].h;
        int best_f = nodes[best].g + nodes[best].h;

        if (f < best_f || (f == best_f && nodes[i].g > nodes[best].g))
            best = i;
    }

    return best;
}

/* Follow the parent links back from the goal, writing the path in order. */
static uint8_t rebuild_path(const AStarNode nodes[GRID_CELLS], int goal,
                            Cell path[GRID_CELLS])
{
    uint8_t length = (uint8_t)(nodes[goal].g + 1);
    int current = goal;

    for (int i = length - 1; i >= 0; i--)
    {
        path[i].row = (uint8_t)(current / GRID_SIZE);
        path[i].col = (uint8_t)(current % GRID_SIZE);
        current = nodes[current].parent;
    }

    return length;
}

uint8_t astar_find_path(const bool blocked[GRID_SIZE][GRID_SIZE],
                        Cell start, Cell goal, Cell path[GRID_CELLS])
{
    /* Right, down, left, up. */
    static const int row_step[] = {0, 1, 0, -1};
    static const int col_step[] = {1, 0, -1, 0};

    AStarNode nodes[GRID_CELLS];
    memset(nodes, 0, sizeof(nodes));

    if (blocked[goal.row][goal.col])
        return 0;

    int start_index = cell_index(start);
    nodes[start_index].open = true;
    nodes[start_index].h = manhattan(start, goal);
    nodes[start_index].parent = -1;

    int current;

    while ((current = pick_best_open(nodes)) >= 0)
    {
        if (current == cell_index(goal))
            return rebuild_path(nodes, current, path);

        nodes[current].open = false;
        nodes[current].closed = true;

        for (int i = 0; i < 4; i++)
        {
            int row = current / GRID_SIZE + row_step[i];
            int col = current % GRID_SIZE + col_step[i];

            if (row < 0 || row >= GRID_SIZE || col < 0 || col >= GRID_SIZE ||
                blocked[row][col])
                continue;

            Cell cell = {(uint8_t)row, (uint8_t)col};
            AStarNode *next = &nodes[cell_index(cell)];
            uint16_t g = (uint16_t)(nodes[current].g + 1);

            if (next->closed || (next->open && g >= next->g))
                continue;

            next->open = true;
            next->g = g;
            next->h = manhattan(cell, goal);
            next->parent = (int16_t)current;
        }
    }

    return 0; /* the open set is empty: no route */
}

static bool plan_from_here(Navigator *nav)
{
    nav->route_length = astar_find_path(nav->blocked, nav->position, nav->goal,
                                        nav->route);
    nav->route_index = 0;
    return nav->route_length > 0;
}

bool nav_init(Navigator *nav)
{
    memset(nav, 0, sizeof(*nav));
    nav->goal = (Cell){GRID_SIZE - 1, GRID_SIZE - 1};

    for (int row = 0; row < GRID_SIZE; row++)
    {
        for (int col = 0; col < GRID_SIZE; col++)
            nav->blocked[row][col] = city_map[row][col] == '#';
    }

    return plan_from_here(nav);
}

bool nav_close_road(Navigator *nav, uint8_t row, uint8_t col)
{
    if (row >= GRID_SIZE || col >= GRID_SIZE)
        return false;

    nav->blocked[row][col] = true;
    plan_from_here(nav);
    return true;
}

bool nav_arrived(const Navigator *nav)
{
    return nav->position.row == nav->goal.row &&
           nav->position.col == nav->goal.col;
}

bool nav_update(Navigator *nav, bool moving)
{
    if (!moving || nav->route_index + 1 >= nav->route_length)
        return false;

    nav->moving_seconds++;

    if (nav->moving_seconds < SECONDS_PER_CELL)
        return false;

    nav->moving_seconds = 0;
    nav->route_index++;
    nav->position = nav->route[nav->route_index];
    return true;
}

double nav_latitude(Cell cell)
{
    return GPS_BASE_LAT + GPS_DEGREES_PER_CELL * cell.row;
}

double nav_longitude(Cell cell)
{
    return GPS_BASE_LON + GPS_DEGREES_PER_CELL * cell.col;
}

void nav_log_route(const Navigator *nav, const char *title)
{
    if (nav->route_length == 0)
    {
        log_msg("NAV", "%s: NO ROUTE to (%u,%u)", title,
                nav->goal.row, nav->goal.col);
        return;
    }

    /* "(r,c)" needs 5 characters per cell. */
    char text[GRID_CELLS * 5 + 1] = "";
    size_t used = 0;

    for (uint8_t i = nav->route_index; i < nav->route_length; i++)
        used += (size_t)snprintf(text + used, sizeof(text) - used, "(%u,%u)",
                                 nav->route[i].row % 10u,
                                 nav->route[i].col % 10u);

    log_msg("NAV", "%s: %u moves %s", title,
            (unsigned)(nav->route_length - 1 - nav->route_index), text);
}
