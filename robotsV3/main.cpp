 /*-------------------------------------------------------------------------+
 |	Final Project CSC412 - Fall 2026										|
 |	A graphic front end for a box-pushing simulation.						|
 |																			|
 |	This application simply creates a glut window with a pane to display	|
 |	a colored grid and the other to display some state information.			|
 |																			|
 |	Current GUI:															|
 |		- 'ESC' --> exit the application									|
 |		- ',' --> slows down the simulation									|
 |		- '.' --> speeds up the simulation									|
 |																			|
 |	Created by Jean-Yves Hervé on 2018-12-05 (C version)					|
 |	Revised 2026-12-04														|
 |	Modified by Alejandro Lacosta and Bitanya Hailu, December 2026			|
 |																			|
 |	This is public domain code.  By all means appropriate it and change		|
 |	it to your heart's content.												|
 +-------------------------------------------------------------------------*/

#include <algorithm>
#include <atomic>
#include <charconv>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <latch>
#include <memory>
#include <optional>
#include <queue>
#include <stdexcept>
#include <fstream>
#include <sstream>
#include <string>
#include <random>
#include <vector>
#include <map>
#include <thread>
#include <mutex>
#include <chrono>
#include <cstdio>
#include <cstdlib>
//
#include "glPlatform.h"
#include "typesAndConstants.h"
#include "gl_frontEnd.h"

using namespace std;

#if 0
//=================================================================
#pragma mark -
#pragma mark Function prototypes
//=================================================================
#endif

void displayGridPane(void);
void displayStatePane(void);
void printHorizontalBorder(ostringstream& outStream);
string printGrid(void);
void initializeApplication(void);
void generatePartitions(void);
void robotFunc(int id);

#if 0
//=================================================================
#pragma mark -
#pragma mark Application-level global variables
//=================================================================
#endif

//	Don't touch
extern int gMainWindow, gSubwindow[2];

//-------------------------------------
//	Don't rename any of these variables
//-------------------------------------
//	The state grid's dimensions (arguments to the program)
int numRows = -1;	//	height of the grid
int numCols = -1;	//	width
int numBoxes = -1;	//	also the number of robots
int numDoors = -1;	//	The number of doors.

atomic<int> numLiveThreads = 0;	//	the number of live robot threads

//	robot sleep time between moves (in microseconds)
atomic<int> robotSleepTime = 100000;

// V3 has one mutex per grid square. A robot thread owns the mutexes of the
// square it stands on and of the square its box stands on, and keeps them for
// as long as those squares stay occupied. To advance, it first locks the next
// square and only then releases the one left behind.
vector<vector<timed_mutex>> squareLock;

// What stands on each square. Only the owner of a square's mutex writes its
// entry. Path planning reads the entries without locking, so what it sees may
// be out of date: the mutex, not this grid, decides who enters a square.
vector<vector<atomic<SquareType>>> grid;

// The coordinates of doors are permanent. Only movable objects occupy squares.
vector<GridPosition> robotLoc, boxLoc, doorLoc;
vector<int> doorAssign;
vector<bool> delivered;

// Protects what the outside sees: the output file and the positions that the
// display reads. It is always the last lock taken and is held only briefly.
mutex outputLock;
ofstream outFile;

// Lets the program interrupt the pause between two moves in order to close.
mutex stopLock;
condition_variable stopRequested;
bool stopping = false;

// No robot moves until every robot has locked its two starting squares.
unique_ptr<latch> startLine;
vector<thread> robotThreads;

// Longest time that a robot sleeps on a taken square's mutex before it plans
// again. It also bounds how long the program takes to close.
constexpr chrono::milliseconds LOCK_PATIENCE{50};

random_device randDev;
default_random_engine engine(randDev());
vector<SlidingPartition> partitionList;
bernoulli_distribution headsOrTails(1.0);

static bool sameCell(GridPosition a, GridPosition b)
{
	return a.row == b.row && a.col == b.col;
}

// A negative distance finds the standing position behind the box.
static GridPosition step(GridPosition p, Direction dir, int distance = 1)
{
	switch (dir)
	{
		case NORTH: p.row -= distance; break;
		case WEST:  p.col -= distance; break;
		case SOUTH: p.row += distance; break;
		case EAST:  p.col += distance; break;
		default: break;
	}
	return p;
}

static bool inBounds(GridPosition p)
{
	return p.row >= 0 && p.row < numRows && p.col >= 0 && p.col < numCols;
}

static bool isFree(GridPosition p)
{
	return inBounds(p) && grid[p.row][p.col] == SquareType::FREE_SQUARE;
}

struct Action
{
	Direction direction;
	bool push;
};

// What a robot should do now. Without an action, obstacle is the taken square
// that stands in its way.
struct Plan
{
	optional<Action> action;
	optional<GridPosition> obstacle;
};

static int distance(GridPosition a, GridPosition b)
{
	return abs(a.row - b.row) + abs(a.col - b.col);
}

// Breadth-first search keeps only the first move on each path. A robot can
// walk around its own box, even if it starts on the opposite side of it.
// If there is no path, obstacle becomes the taken square closest to the goal.
static optional<Direction> firstMove(GridPosition start, GridPosition goal,
                                     GridPosition ownBox, optional<GridPosition>& obstacle)
{
	if (!inBounds(goal))
		return nullopt;

	optional<GridPosition> nearest;
	queue<GridPosition> pending;
	vector<vector<Direction>> first(numRows, vector<Direction>(numCols, NUM_TRAVEL_DIRECTIONS));
	pending.push(start);
	while (!pending.empty())
	{
		GridPosition p = pending.front();
		pending.pop();
		for (Direction dir : {NORTH, WEST, SOUTH, EAST})
		{
			GridPosition q = step(p, dir);
			if (!inBounds(q) || sameCell(q, start) || sameCell(q, ownBox) ||
			    first[q.row][q.col] != NUM_TRAVEL_DIRECTIONS)
				continue;
			if (!isFree(q))
			{
				if (!nearest || distance(q, goal) < distance(*nearest, goal))
					nearest = q;
				continue;
			}
			first[q.row][q.col] = sameCell(p, start) ? dir : first[p.row][p.col];
			if (sameCell(q, goal))
				return first[q.row][q.col];
			pending.push(q);
		}
	}
	if (!obstacle)
		obstacle = nearest;
	return nullopt;
}

// When two boxes line up at a turn, one can block the other's only pushing
// position. Returns the square of the box that takes away that room, if any.
static optional<GridPosition> turnBlocker(GridPosition box, GridPosition landing, GridPosition door)
{
	if (sameCell(landing, door) || (landing.col != door.col && landing.row != door.row))
		return nullopt;

	const bool vertical = landing.col == door.col;
	for (Direction dir : {vertical ? NORTH : EAST, vertical ? SOUTH : WEST})
	{
		const GridPosition p = step(landing, dir);
		if (inBounds(p) && !sameCell(p, box) && grid[p.row][p.col] == SquareType::BOX)
			return p;
	}
	return nullopt;
}

// Try a horizontal push first, then a vertical one if traffic blocks the
// horizontal route. Both reduce the distance from the box to its door.
static Plan nextAction(int id)
{
	const GridPosition robot = robotLoc[id];
	const GridPosition box = boxLoc[id];
	const GridPosition door = doorLoc[doorAssign[id]];
	const Direction horizontal = door.col > box.col ? EAST : WEST;
	const Direction vertical = door.row > box.row ? SOUTH : NORTH;

	Plan plan;
	for (Direction dir : {horizontal, vertical})
	{
		if ((dir == horizontal && box.col == door.col) ||
		    (dir == vertical && box.row == door.row))
			continue;

		const GridPosition landing = step(box, dir);
		const GridPosition behind = step(box, dir, -1);
		// The robot may be standing on the landing square before its detour.
		optional<GridPosition> blocker;
		if (!isFree(landing) && !sameCell(robot, landing))
			blocker = landing;
		else
			blocker = turnBlocker(box, landing, door);
		if (!plan.obstacle)
			plan.obstacle = blocker;

		if (sameCell(robot, behind))
		{
			if (!blocker)
				return {Action{dir, true}, nullopt};
			continue;
		}

		if (auto move = firstMove(robot, behind, box, plan.obstacle))
		{
			if (!blocker)
				return {Action{*move, false}, nullopt};
			// With one axis left, approaching a busy push may free another
			// robot's path. Never alternate between two blocked push sides.
			if (box.col == door.col || box.row == door.row)
				plan.action = Action{*move, false};
		}
	}
	return plan;
}

// Called by the owner of every square involved, the next one included.
// Returns true when the box has reached its door.
static bool applyAction(int id, Action action)
{
	const GridPosition oldRobot = robotLoc[id];
	const GridPosition robot = step(oldRobot, action.direction);
	const GridPosition box = action.push ? step(boxLoc[id], action.direction) : boxLoc[id];
	const bool done = sameCell(box, doorLoc[doorAssign[id]]);

	// On a final push the robot has just stepped onto the previous box square.
	// Both disappear together. The destination door stays usable.
	grid[robot.row][robot.col] = done ? SquareType::FREE_SQUARE : SquareType::ROBOT;
	grid[box.row][box.col] = done ? SquareType::FREE_SQUARE : SquareType::BOX;
	{
		lock_guard<mutex> lock(outputLock);
		robotLoc[id] = robot;
		boxLoc[id] = box;
		delivered[id] = done;
		constexpr char letters[] = {'N', 'W', 'S', 'E'};
		outFile << "robot " << id << (action.push ? " push " : " move ")
		        << letters[action.direction] << '\n';
		if (done)
			outFile << "robot " << id << " end\n";
		outFile.flush();
	}
	grid[oldRobot.row][oldRobot.col] = SquareType::FREE_SQUARE;
	return done;
}

// Sleeps between two moves. Returns true if the program is closing.
static bool pauseOrStop()
{
	unique_lock<mutex> lock(stopLock);
	return stopRequested.wait_for(lock, chrono::microseconds(robotSleepTime),
	                              [] { return stopping; });
}

void robotFunc(int id)
{
	const auto lockOf = [](GridPosition p) -> timed_mutex& { return squareLock[p.row][p.col]; };

	// All starting squares are different, so these two locks never wait.
	unique_lock<timed_mutex> robotSquare(lockOf(robotLoc[id]));
	unique_lock<timed_mutex> boxSquare(lockOf(boxLoc[id]));
	startLine->arrive_and_wait();

	for (bool done = false; !done && !pauseOrStop(); )
	{
		const Plan plan = nextAction(id);
		if (!plan.action)
		{
			// Stuck in traffic. Sleep on the mutex of the square in the way
			// until its owner leaves it, then plan again.
			if (plan.obstacle)
				unique_lock<timed_mutex> vacated(lockOf(*plan.obstacle), LOCK_PATIENCE);
			continue;
		}

		// A push needs the square beyond the box, a move the one beside the robot.
		const Action action = *plan.action;
		const GridPosition from = action.push ? boxLoc[id] : robotLoc[id];
		const GridPosition next = step(from, action.direction);
		unique_lock<timed_mutex> nextSquare(lockOf(next), LOCK_PATIENCE);
		if (!nextSquare)
			continue;	// Another robot took it first.

		if (action.push)
		{
			// Two boxes could enter neighbouring squares at the same instant,
			// each robot having seen the other square empty. Announce the box
			// before checking again, so at least one of the two backs off.
			grid[next.row][next.col] = SquareType::BOX;
			if (turnBlocker(from, next, doorLoc[doorAssign[id]]))
			{
				grid[next.row][next.col] = SquareType::FREE_SQUARE;
				continue;
			}
		}

		done = applyAction(id, action);

		// Assigning to robotSquare unlocks the square left behind. This comes
		// after the log entry, so whoever enters that square is logged later
		// and a replay of robotSimulOut.txt sees the moves in a valid order.
		if (action.push)
		{
			robotSquare = std::move(boxSquare);
			boxSquare = std::move(nextSquare);
		}
		else
			robotSquare = std::move(nextSquare);
	}
	// The mutexes still held are released here, when their guards go away.
	--numLiveThreads;
}

// GLUT may call exit on Escape instead of returning from glutMainLoop.
// Run this only at process shutdown, before shared state is destroyed.
static void stopRobots()
{
	{
		lock_guard<mutex> lock(stopLock);
		stopping = true;
	}
	stopRequested.notify_all();
	for (auto& worker : robotThreads)
		if (worker.joinable())
			worker.join();
	if (outFile.is_open())
		outFile.close();
}

static bool parseNumber(const char* text, int& value)
{
	const char* end = text + strlen(text);
	const auto result = from_chars(text, end, value);
	return result.ec == errc{} && result.ptr == end;
}

int main(int argc, char** argv)
{
	if (argc != 5 || !parseNumber(argv[1], numCols) || !parseNumber(argv[2], numRows) ||
	    !parseNumber(argv[3], numBoxes) || !parseNumber(argv[4], numDoors) ||
	    numRows < 5 || numCols < 5 || numBoxes < 1 || numDoors < 1 || numDoors > 3)
	{
		cerr << "Usage: " << argv[0] << " <width> <height> <boxes> <doors>\n"
		     << "Width and height >= 5, boxes >= 1, doors in 1-3\n";
		return EXIT_FAILURE;
	}
	if (numBoxes > 1LL * (numRows - 2) * (numCols - 2) ||
	    2LL * numBoxes + numDoors > 1LL * numRows * numCols)
	{
		cerr << "The requested boxes, robots and doors do not fit.\n";
		return EXIT_FAILURE;
	}

	initializeFrontEnd(argc, argv, displayGridPane, displayStatePane);
	if (atexit(stopRobots) != 0)
		return EXIT_FAILURE;
	try
	{
		initializeApplication();
		cout << printGrid() << endl;  // Initial positions, before any robot moves.
		robotThreads.reserve(numBoxes);
		numLiveThreads = numBoxes;
		startLine = make_unique<latch>(numBoxes);
		for (int id = 0; id < numBoxes; ++id)
			robotThreads.emplace_back(robotFunc, id);
	}
	catch (const exception& error)
	{
		cerr << "Unable to start simulation: " << error.what() << '\n';
		// Stand in for the threads that were never created, so that the
		// others can pass the start line and be joined.
		if (startLine)
			startLine->count_down(numBoxes - static_cast<int>(robotThreads.size()));
		return EXIT_FAILURE;
	}

	glutMainLoop();
	return EXIT_SUCCESS;
}

void initializeApplication(void)
{
	// Mutexes and atomics cannot be copied or moved, so each row is built in place.
	squareLock = vector<vector<timed_mutex>>(numRows);
	grid = vector<vector<atomic<SquareType>>>(numRows);
	for (int row = 0; row < numRows; ++row)
	{
		squareLock[row] = vector<timed_mutex>(numCols);
		grid[row] = vector<atomic<SquareType>>(numCols);	// Zero is FREE_SQUARE.
	}
	delivered.assign(numBoxes, false);

	// Reserve interior cells for boxes first. Sampling without replacement
	// also terminates when every interior square is needed.
	vector<GridPosition> cells;
	for (int row = 1; row < numRows - 1; ++row)
		for (int col = 1; col < numCols - 1; ++col)
			cells.push_back({row, col});
	shuffle(cells.begin(), cells.end(), engine);
	for (int id = 0; id < numBoxes; ++id)
	{
		GridPosition p = cells.back();
		cells.pop_back();
		boxLoc.push_back(p);
		grid[p.row][p.col] = SquareType::BOX;
	}

	// The remaining interior cells and the perimeter can hold robots or doors.
	for (int row = 0; row < numRows; ++row)
		for (int col = 0; col < numCols; ++col)
			if (row == 0 || col == 0 || row == numRows - 1 || col == numCols - 1)
				cells.push_back({row, col});
	shuffle(cells.begin(), cells.end(), engine);
	for (int k = 0; k < numDoors; ++k)
	{
		doorLoc.push_back(cells.back());
		cells.pop_back();
	}
	uniform_int_distribution<int> doorDist(0, numDoors - 1);
	for (int id = 0; id < numBoxes; ++id)
	{
		GridPosition p = cells.back();
		cells.pop_back();
		robotLoc.push_back(p);
		grid[p.row][p.col] = SquareType::ROBOT;
		doorAssign.push_back(doorDist(engine));
	}

	//	Open output file and write header
	outFile.open("robotSimulOut.txt");
	outFile << numCols << " " << numRows << " " << numBoxes << " " << numDoors << "\n\n";
	for (int k = 0; k < numDoors; k++)
		outFile << "door " << k << ": " << doorLoc[k].row << " " << doorLoc[k].col << "\n";
	outFile << "\n";
	for (int k = 0; k < numBoxes; k++)
		outFile << "box " << k << ": " << boxLoc[k].row << " " << boxLoc[k].col << "\n";
	outFile << "\n";
	for (int k = 0; k < numBoxes; k++)
		outFile << "robot " << k << ": " << robotLoc[k].row << " " << robotLoc[k].col
		        << " door " << doorAssign[k] << "\n";
	outFile << "\n";

	outFile.flush();
	if (!outFile)
		throw runtime_error("Cannot write robotSimulOut.txt");
}

#if 0
//=================================================================
#pragma mark -
#pragma mark Display callbacks
//=================================================================
#endif

void displayGridPane(void)
{
	//	This is OpenGL/glut magic.  Do not touch
	glutSetWindow(gSubwindow[0]);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();
	glTranslatef(0.f, GRID_PANE_WIDTH, 0.f);
	glScalef(1.f, -1.f, 1.f);

	// Copy a consistent frame, then release the lock before making GL calls.
	vector<GridPosition> robots, boxes;
	vector<bool> done;
	{
		lock_guard<mutex> lock(outputLock);
		robots = robotLoc;
		boxes = boxLoc;
		done = delivered;
	}
	for (int i = 0; i < numDoors; ++i)
		drawDoor(i, doorLoc[i].row, doorLoc[i].col);
	for (int i = 0; i < numBoxes; ++i)
		if (!done[i])
			drawRobotAndBox(i, robots[i].row, robots[i].col,
			                boxes[i].row, boxes[i].col, doorAssign[i]);

	//	This call does nothing important. It only draws lines.
	//	There is nothing to synchronize here.
	drawGrid();

	//	Enable this if you do the EC
	//drawPartitions();

	//	This is OpenGL/glut magic.  Do not touch
	glutSwapBuffers();
	glutSetWindow(gMainWindow);
}

void displayStatePane(void)
{
	//	This is OpenGL/glut magic.  Do not touch
	glutSetWindow(gSubwindow[1]);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();

	char labels[3][32];
	char* messages[] = {labels[0], labels[1], labels[2]};
	snprintf(labels[0], sizeof labels[0], "Boxes:  %d", numBoxes);
	snprintf(labels[1], sizeof labels[1], "Doors:  %d", numDoors);
	snprintf(labels[2], sizeof labels[2], "Grid:   %dx%d", numCols, numRows);
	drawState(3, messages);

	//	This is OpenGL/glut magic.  Do not touch
	glutSwapBuffers();
	glutSetWindow(gMainWindow);
}

#if 0
//=================================================================
#pragma mark -
#pragma mark You probably do not need to look or edit below
//=================================================================
#endif

//	Rather than writing a function that prints out only to the terminal,
//	we produce a string and let the caller decide what to do with it.
string printGrid(void)
{
	//	some ugly hard-coded stuff
	static string doorStr[]  = {"D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9"};
	static string robotStr[] = {"r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9"};
	static string boxStr[]   = {"b0", "b1", "b2", "b3", "b4", "b5", "b6", "b7", "b8", "b9"};

	if (numDoors > 10 || numBoxes > 10)
		return "Grid printout only works for small numbers of doors and robots.\n";

	//	I use sparse storage for my grid
	map<int, map<int, string>> strGrid;

	//	Add doors
	for (int k = 0; k < numDoors; k++)
		strGrid[doorLoc[k].row][doorLoc[k].col] = doorStr[k];

	//	Add boxes and robots
	for (int k = 0; k < numBoxes; k++)
	{
		strGrid[boxLoc[k].row][boxLoc[k].col]     = boxStr[k];
		strGrid[robotLoc[k].row][robotLoc[k].col]  = robotStr[k];
	}

	ostringstream outStream;

	//	Print top border
	printHorizontalBorder(outStream);

	for (int i = 0; i < numRows; i++)
	{
		outStream << "|";
		for (int j = 0; j < numCols; j++)
		{
			if (strGrid[i][j].length() > 0)
				outStream << " " << strGrid[i][j];
			else
				outStream << " . ";
		}
		outStream << "|" << endl;
	}

	//	Print bottom border
	printHorizontalBorder(outStream);

	strGrid.clear();
	return outStream.str();
}

void printHorizontalBorder(ostringstream& outStream)
{
	outStream << "+--";
	for (int j = 1; j < numCols; j++)
		outStream << "---";
	outStream << "-+" << endl;
}

void generatePartitions(void)
{
	const unsigned int NUM_PARTS = (numCols + numRows) / 4;

	//	A partition length cannot be less than 3 and not more than
	//	1/4 the grid dimension in its direction
	const unsigned int MIN_PARTITION_LENGTH = 3;
	const unsigned int MAX_HORIZ_PART_LENGTH = numCols / 4;
	const unsigned int MAX_VERT_PART_LENGTH  = numRows / 4;
	const unsigned int MAX_NUM_TRIES = 20;
	uniform_int_distribution<unsigned int> horizPartLengthDist(MIN_PARTITION_LENGTH, MAX_HORIZ_PART_LENGTH);
	uniform_int_distribution<unsigned int> vertPartLengthDist(MIN_PARTITION_LENGTH, MAX_VERT_PART_LENGTH);
	uniform_int_distribution<unsigned int> rowDist(1, numRows - 2);
	uniform_int_distribution<unsigned int> colDist(1, numCols - 2);

	for (unsigned int w = 0; w < NUM_PARTS; w++)
	{
		//	Case of a vertical partition
		if (headsOrTails(engine))
		{
			bool goodPart = false;

			//	I try a few times before giving up
			for (unsigned int k = 0; k < MAX_NUM_TRIES && !goodPart; k++)
			{
				//	Let's be hopeful
				goodPart = true;

				//	Select a column index
				unsigned int col    = colDist(engine);
				unsigned int length = vertPartLengthDist(engine);

				//	Now a random start row
				unsigned int startRow = 1 + rowDist(engine) % (numRows - length - 1);
				for (unsigned int row = startRow, i = 0; i < length && goodPart; i++, row++)
				{
					if (grid[row][col] != SquareType::FREE_SQUARE)
						goodPart = false;
				}

				//	If the partition is possible, add it to the grid and to the partition list
				if (goodPart)
				{
					SlidingPartition part;
					part.isVertical = true;
					for (unsigned int row = startRow, i = 0; i < length && goodPart; i++, row++)
					{
						grid[row][col] = SquareType::VERTICAL_PARTITION;
						GridPosition pos = {(int)row, (int)col};
						part.blockList.push_back(pos);
					}
					partitionList.push_back(part);
				}
			}
		}
		//	Case of a horizontal partition
		else
		{
			bool goodPart = false;

			//	I try a few times before giving up
			for (unsigned int k = 0; k < MAX_NUM_TRIES && !goodPart; k++)
			{
				//	Let's be hopeful
				goodPart = true;

				//	Select a row index
				unsigned int row    = rowDist(engine);
				unsigned int length = horizPartLengthDist(engine);

				//	Now a random start column
				unsigned int startCol = 1 + colDist(engine) % (numCols - length - 1);
				for (unsigned int col = startCol, i = 0; i < length && goodPart; i++, col++)
				{
					if (grid[row][col] != SquareType::FREE_SQUARE)
						goodPart = false;
				}

				//	If the wall fits, add it to the grid and build SlidingPartition object
				if (goodPart)
				{
					SlidingPartition part;
					part.isVertical = false;
					for (unsigned int col = startCol, i = 0; i < length && goodPart; i++, col++)
					{
						grid[row][col] = SquareType::HORIZONTAL_PARTITION;
						GridPosition pos = {(int)row, (int)col};
						part.blockList.push_back(pos);
					}
					partitionList.push_back(part);
				}
			}
		}
	}
}
