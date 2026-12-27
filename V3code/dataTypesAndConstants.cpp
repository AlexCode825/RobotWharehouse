#ifndef TYPES_AND_CONSTANTS_H
#define TYPES_AND_CONSTANTS_H

#include <vector>

/* Authors: Alejandro Lacosta and Bitanya Hailu */

//	Constants of the application

inline constexpr int 	MIN_SLEEP_TIME = 1000;

inline constexpr int    GRID_PANE_WIDTH = 900,
						GRID_PANE_HEIGHT = GRID_PANE_WIDTH,
						STATE_PANE_WIDTH = 300,
						STATE_PANE_HEIGHT = GRID_PANE_HEIGHT,
						H_PADDING = 5,
						WINDOW_WIDTH = GRID_PANE_WIDTH + STATE_PANE_WIDTH + H_PADDING,
						WINDOW_HEIGHT = GRID_PANE_HEIGHT;

//===============================================
//	Custom data types
//===============================================

//	Travel direction data type
enum Direction {
	NORTH = 0,
	WEST,
    SOUTH,
	EAST,
	NUM_TRAVEL_DIRECTIONS
};

enum FontSize {
	SMALL_FONT_SIZE,
	MEDIUM_FONT_SIZE,
	LARGE_FONT_SIZE,
	NUM_FONT_SIZES
};

enum class SquareType
{
	FREE_SQUARE,
	DOOR,
	ROBOT,
	BOX,
	VERTICAL_PARTITION,
	HORIZONTAL_PARTITION,
	NUM_SQUARE_TYPES

};

//Rows and columns of the grid 
struct GridPosition
{
	int row;
	int col;
};

struct Robot { GridPosition position; };
struct Box { GridPosition position; };


// The task index is the ID of both the robot and its box.
struct RobotTask
{
    Robot robot;
    Box box;
    int doorId;
    bool delivered = false;
};

/**
 *	Data type to represent a sliding partition
 */
struct SlidingPartition
{
	bool isVertical;
	std::vector<GridPosition> blockList;

};

#endif //	TYPES_AND_CONSTANTS_H