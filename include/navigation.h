#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <stdbool.h>
#include <stdint.h>

#define GRID_SIZE         8
#define GRID_CELLS        (GRID_SIZE * GRID_SIZE)
#define SECONDS_PER_CELL  5

#define GPS_BASE_LAT      12.9340
#define GPS_BASE_LON      77.5340
#define GPS_DEGREES_PER_CELL 0.0005

typedef struct
{
    uint8_t row;
    uint8_t col;

} Cell;

typedef struct
{
    bool blocked[GRID_SIZE][GRID_SIZE];
    Cell position;
    Cell goal;
    Cell route[GRID_CELLS]; /* route[0] is where the route was planned from */
    uint8_t route_length;   /* number of cells; 0 = no route exists */
    uint8_t route_index;    /* current position within route[] */
    uint8_t moving_seconds; /* driving time since entering this cell */

} Navigator;

/* Load the city map and plan the initial route. */
bool nav_init(Navigator *nav);

/*
 * A* search. Writes the cells from start to goal into path[] and returns how
 * many there are, or 0 if the goal cannot be reached.
 */
uint8_t astar_find_path(const bool blocked[GRID_SIZE][GRID_SIZE],
                        Cell start, Cell goal, Cell path[GRID_CELLS]);

/* Mark a cell as closed. False if it is not on the map. */
bool nav_block_cell(Navigator *nav, uint8_t row, uint8_t col);

/*
 * Plan again from the current position, after all closures of this tick have
 * been marked. Returns false if no route is left.
 */
bool nav_replan(Navigator *nav);

/* Call once per second. Returns true when the vehicle enters a new cell. */
bool nav_update(Navigator *nav, bool moving);

bool nav_arrived(const Navigator *nav);

double nav_latitude(Cell cell);
double nav_longitude(Cell cell);

/* Log the route, or the rest of it, as (row,col) pairs. */
void nav_log_route(const Navigator *nav, const char *title);

#endif
