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

#include <iostream>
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
#include <atomic>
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
void cleanupAndQuit(void);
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

atomic<int> numLiveThreads = 0;		//	the number of live robot threads

//	robot sleep time between moves (in microseconds)
int robotSleepTime = 100000;

//	An array of C-strings to display in the state pane (for debugging)
//	Don't change the dimensions as this may break the front end
const int MAX_NUM_MESSAGES = 8;
const int MAX_LENGTH_MESSAGE = 32;
char** message;

//	Only absolutely needed if you tackle the partition EC
SquareType** grid;

//	Dynamic storage for robots, boxes, doors.
//	Using GridPosition (has .row and .col) and vector<int> for door assignments.
//	Feel free to go vectors all the way -- just don't declare oversized arrays.
vector<int> doorAssign;
vector<GridPosition> robotLoc;
vector<GridPosition> boxLoc;
vector<GridPosition> doorLoc;

//	These C-array pointers mirror the vectors above so gl_frontEnd can draw them.
int (*robotLocArr)[2] = nullptr;
int (*boxLocArr)[2]   = nullptr;
int* doorAssignArr    = nullptr;
int (*doorLocArr)[2]  = nullptr;

//	Output file mutex -- protects writes to the output file (all versions)
mutex fileMutex;
ofstream outFile;

#if VERSION == 2
//	V2: one global grid mutex -- only one robot can check/move at a time
mutex gridLock;
#endif

#if VERSION == 3
//	V3: one mutex per grid square -- robots only block each other on the same square
mutex** lockGrid = nullptr;
#endif

//	Robot threads
vector<thread> robotThreads;

//	For extra credit section
random_device randDev;
default_random_engine engine(randDev());
vector<SlidingPartition> partitionList;
//	Change argument to 0.5 for equal probability of vertical and horizontal partitions
//	0 for only horizontal, and 1 for only vertical
bernoulli_distribution headsOrTails(1.0);

#if 0
//=================================================================
#pragma mark -
#pragma mark Helper: collision-free random placement
//=================================================================
#endif

//	Returns true if (row, col) is free from all doors, boxes, and robots.
//	avoidEdge = true means boxes cannot be placed on the grid border.
static bool isFree(int row, int col, bool avoidEdge)
{
	if (avoidEdge && (row == 0 || row == numRows-1 || col == 0 || col == numCols-1))
		return false;
	for (auto& d : doorLoc)
		if (d.row == row && d.col == col) return false;
	for (auto& b : boxLoc)
		if (b.row == row && b.col == col) return false;
	for (auto& r : robotLoc)
		if (r.row == row && r.col == col) return false;
	return true;
}

#if 0
//=================================================================
#pragma mark -
#pragma mark Path planning helpers
//=================================================================
#endif

//	To push a box in direction dir, the robot must stand on the opposite side.
//	push E --> robot at (boxRow, boxCol-1)
//	push W --> robot at (boxRow, boxCol+1)
//	push N --> robot at (boxRow+1, boxCol)
//	push S --> robot at (boxRow-1, boxCol)
static pair<int,int> pushSideOffset(Direction dir)
{
	switch (dir)
	{
		case EAST:  return { 0, -1};
		case WEST:  return { 0, +1};
		case NORTH: return {+1,  0};
		case SOUTH: return {-1,  0};
		default:    return { 0,  0};
	}
}

//	How the box moves when pushed in direction dir
static pair<int,int> pushDelta(Direction dir)
{
	switch (dir)
	{
		case EAST:  return { 0, +1};
		case WEST:  return { 0, -1};
		case NORTH: return {-1,  0};
		case SOUTH: return {+1,  0};
		default:    return { 0,  0};
	}
}

static string dirStr(Direction d)
{
	switch (d)
	{
		case NORTH: return "N";
		case SOUTH: return "S";
		case EAST:  return "E";
		case WEST:  return "W";
		default:    return "?";
	}
}

#if 0
//=================================================================
#pragma mark -
#pragma mark Robot thread function
//=================================================================
#endif

//	V2/V3: try to claim a square for movement.
//	Returns true on success, false if occupied (caller should retry).
static bool acquireSquare(int row, int col)
{
#if VERSION == 2
	//	V2: lock the whole grid, check the one square
	lock_guard<mutex> lk(gridLock);
	if (grid[row][col] == SquareType::FREE_SQUARE)
	{
		grid[row][col] = SquareType::ROBOT;
		return true;
	}
	return false;
#elif VERSION == 3
	//	V3: lock only that square
	lock_guard<mutex> lk(lockGrid[row][col]);
	if (grid[row][col] == SquareType::FREE_SQUARE)
	{
		grid[row][col] = SquareType::ROBOT;
		return true;
	}
	return false;
#else
	//	V1: no grid locking
	(void)row; (void)col;
	return true;
#endif
}

//	Each robot runs this function in its own thread.
//	V1: only fileMutex (output file). No grid locking.
//	V2: gridLock (one global mutex) protects grid square access.
//	V3: lockGrid[row][col] (per-square mutex) protects each square independently.
void robotFunc(int id)
{
	//	--------------------------------------------------------------
	//	1.  Build the command list (path planning)
	//	--------------------------------------------------------------
	//	Strategy: first align box column with door column (E/W pushes),
	//	then align box row with door row (N/S pushes).

	vector<pair<string,string>> commands;	//	{ "robot N", "move E" } etc.

	int boxRow = boxLoc[id].row;
	int boxCol = boxLoc[id].col;
	int robRow = robotLoc[id].row;
	int robCol = robotLoc[id].col;
	int dRow   = doorLoc[doorAssign[id]].row;
	int dCol   = doorLoc[doorAssign[id]].col;

	//	Build sequence of push directions
	vector<Direction> pushSeq;

	//	Horizontal alignment first
	int dColDiff = dCol - boxCol;
	Direction horizDir = (dColDiff > 0) ? EAST : WEST;
	for (int k = 0; k < abs(dColDiff); ++k)
		pushSeq.push_back(horizDir);

	//	Vertical alignment second
	int dRowDiff = dRow - boxRow;
	Direction vertDir = (dRowDiff > 0) ? SOUTH : NORTH;
	for (int k = 0; k < abs(dRowDiff); ++k)
		pushSeq.push_back(vertDir);

	//	For each push, move robot to the correct side, then push.
	for (Direction pushDir : pushSeq)
	{
		auto [dr, dc] = pushSideOffset(pushDir);
		int targetRobRow = boxRow + dr;
		int targetRobCol = boxCol + dc;

		//	Move robot to target side: rows first, then columns
		int rDiff = targetRobRow - robRow;
		int cDiff = targetRobCol - robCol;

		Direction rowDir = (rDiff > 0) ? SOUTH : NORTH;
		Direction colDir = (cDiff > 0) ? EAST  : WEST;

		for (int k = 0; k < abs(rDiff); ++k)
			commands.push_back({"robot " + to_string(id), "move " + dirStr(rowDir)});
		for (int k = 0; k < abs(cDiff); ++k)
			commands.push_back({"robot " + to_string(id), "move " + dirStr(colDir)});

		robRow = targetRobRow;
		robCol = targetRobCol;

		//	Push the box
		commands.push_back({"robot " + to_string(id), "push " + dirStr(pushDir)});

		//	After push, robot and box both advance one square
		auto [br, bc] = pushDelta(pushDir);
		boxRow += br;  boxCol += bc;
		robRow += br;  robCol += bc;
	}

	commands.push_back({"robot " + to_string(id), "end"});

	//	--------------------------------------------------------------
	//	2.  Execute the commands
	//	--------------------------------------------------------------
	int curRobRow = robotLoc[id].row;
	int curRobCol = robotLoc[id].col;
	int curBoxRow = boxLoc[id].row;
	int curBoxCol = boxLoc[id].col;

	for (auto& [prefix, cmd] : commands)
	{
		this_thread::sleep_for(chrono::microseconds(robotSleepTime));

		bool isMove = (cmd.substr(0, 4) == "move");
		bool isPush = (cmd.substr(0, 4) == "push");
		bool isEnd  = (cmd == "end");

		if (isMove)
		{
			char dirC = cmd.back();
			Direction dir = (dirC=='N') ? NORTH : (dirC=='S') ? SOUTH :
			                (dirC=='E') ? EAST  : WEST;
			auto [dr, dc] = pushDelta(dir);
			int nextRow = curRobRow + dr;
			int nextCol = curRobCol + dc;

			//	V2: busy-wait until the target square is free
			while (!acquireSquare(nextRow, nextCol))
				this_thread::sleep_for(chrono::microseconds(robotSleepTime));

			//	Release the square we are leaving
#if VERSION == 2
			{
				lock_guard<mutex> lk(gridLock);
				grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
			}
#elif VERSION == 3
			{
				lock_guard<mutex> lk(lockGrid[curRobRow][curRobCol]);
				grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
			}
#else
			grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
#endif

			curRobRow = nextRow;
			curRobCol = nextCol;

			//	Update shared location arrays for the renderer
			robotLocArr[id][0] = curRobRow;
			robotLocArr[id][1] = curRobCol;
		}
		else if (isPush)
		{
			char dirC = cmd.back();
			Direction dir = (dirC=='N') ? NORTH : (dirC=='S') ? SOUTH :
			                (dirC=='E') ? EAST  : WEST;
			auto [dr, dc] = pushDelta(dir);
			int nextRobRow = curRobRow + dr;
			int nextRobCol = curRobCol + dc;
			int nextBoxRow = curBoxRow + dr;
			int nextBoxCol = curBoxCol + dc;

			//	V2/V3: busy-wait until the box's target square is free
			while (!acquireSquare(nextBoxRow, nextBoxCol))
				this_thread::sleep_for(chrono::microseconds(robotSleepTime));

			//	Release the old robot square; box square becomes robot square
#if VERSION == 2
			{
				lock_guard<mutex> lk(gridLock);
				grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
				grid[curBoxRow][curBoxCol] = SquareType::ROBOT;
				grid[nextBoxRow][nextBoxCol] = SquareType::BOX;
			}
#elif VERSION == 3
			{
				lock_guard<mutex> lk(lockGrid[curRobRow][curRobCol]);
				grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
			}
			{
				lock_guard<mutex> lk(lockGrid[curBoxRow][curBoxCol]);
				grid[curBoxRow][curBoxCol] = SquareType::ROBOT;
			}
			{
				lock_guard<mutex> lk(lockGrid[nextBoxRow][nextBoxCol]);
				grid[nextBoxRow][nextBoxCol] = SquareType::BOX;
			}
#else
			grid[curRobRow][curRobCol] = SquareType::FREE_SQUARE;
			grid[curBoxRow][curBoxCol] = SquareType::ROBOT;
			grid[nextBoxRow][nextBoxCol] = SquareType::BOX;
#endif

			curRobRow = nextRobRow;  curRobCol = nextRobCol;
			curBoxRow = nextBoxRow;  curBoxCol = nextBoxCol;

			//	Update shared location arrays for the renderer
			robotLocArr[id][0] = curRobRow;
			robotLocArr[id][1] = curRobCol;
			boxLocArr[id][0]   = curBoxRow;
			boxLocArr[id][1]   = curBoxCol;
		}

		//	Write to output file -- protected by fileMutex (V1 requirement)
		{
			lock_guard<mutex> lk(fileMutex);
			outFile << prefix << " " << cmd << "\n";
		}

		if (isEnd) break;
	}

	//	This robot thread is done
	--numLiveThreads;
}

#if 0
//=================================================================
#pragma mark -
#pragma mark Main
//=================================================================
#endif

//	You shouldn't have to change much in the main function besides
//	the initialization of numRows, numCols, numDoors, numBoxes.
int main(int argc, char** argv)
{
	//	We know the arguments are: numCols numRows numBoxes numDoors
	if (argc != 5)
	{
		cerr << "Usage: " << argv[0] << " <numCols> <numRows> <numBoxes> <numDoors>\n";
		cerr << "numDoors must be 1-3\n";
		exit(1);
	}

	numCols  = atoi(argv[1]);
	numRows  = atoi(argv[2]);
	numBoxes = atoi(argv[3]);
	numDoors = atoi(argv[4]);

	if (numRows < 5 || numCols < 5 || numBoxes < 1 || numDoors < 1 || numDoors > 3)
	{
		cerr << "Invalid arguments. numRows/numCols >= 5, numBoxes >= 1, numDoors in 1-3\n";
		exit(1);
	}

	//	Even though we extracted the relevant information from the argument
	//	list, I still need to pass argc and argv to the front-end init
	//	function because that function passes them to glutInit, the required call
	//	to the initialization of the glut library.
	initializeFrontEnd(argc, argv, displayGridPane, displayStatePane);

	//	Now we can do application-level initialization
	initializeApplication();

	string outStr = printGrid();
	cout << outStr << endl;

	//	Now we enter the main loop of the program and to a large extent
	//	"lose control" over its execution.  The callback functions that
	//	we set up earlier will be called when the corresponding event occurs.
	glutMainLoop();

	cleanupAndQuit();

	//	This will probably never be executed (the exit point will be in one of the
	//	callback functions).
	return 0;
}

void cleanupAndQuit(void)
{
	//	Free allocated resources before leaving (not absolutely needed, but
	//	just nicer.  Also, if you crash there, you know something is wrong
	//	in your code.
	if (outFile.is_open())
		outFile.close();

	for (int i = 0; i < numRows; i++)
		delete[] grid[i];
	delete[] grid;

	for (int k = 0; k < MAX_NUM_MESSAGES; k++)
		delete[] message[k];
	delete[] message;

	delete[] robotLocArr;
	delete[] boxLocArr;
	delete[] doorAssignArr;
	delete[] doorLocArr;

#if VERSION == 3
	for (int i = 0; i < numRows; i++)
		delete[] lockGrid[i];
	delete[] lockGrid;
#endif

	exit(0);
}

void initializeApplication(void)
{
	//	Allocate the grid
	grid = new SquareType*[numRows];
	for (int i = 0; i < numRows; i++)
	{
		grid[i] = new SquareType[numCols];
		for (int j = 0; j < numCols; j++)
			grid[i][j] = SquareType::FREE_SQUARE;
	}

	//	V3: allocate per-square mutex grid
#if VERSION == 3
	lockGrid = new mutex*[numRows];
	for (int i = 0; i < numRows; i++)
		lockGrid[i] = new mutex[numCols];
#endif

	message = new char*[MAX_NUM_MESSAGES];
	for (int k = 0; k < MAX_NUM_MESSAGES; k++)
		message[k] = new char[MAX_LENGTH_MESSAGE + 1];

	//---------------------------------------------------------------
	//	Initialize the location of doors, boxes, and robots randomly.
	//	Then create robot threads.
	//---------------------------------------------------------------
	uniform_int_distribution<int> rowDist(0, numRows - 1);
	uniform_int_distribution<int> colDist(0, numCols - 1);

	//	Place doors (anywhere on the grid)
	doorLoc.reserve(numDoors);
	for (int k = 0; k < numDoors; k++)
	{
		int r, c;
		do {
			r = rowDist(engine);
			c = colDist(engine);
		} while (!isFree(r, c, false));
		doorLoc.push_back({r, c});
		grid[r][c] = SquareType::DOOR;
	}

	//	Place boxes (not on the grid edge, not on doors)
	boxLoc.reserve(numBoxes);
	for (int k = 0; k < numBoxes; k++)
	{
		int r, c;
		do {
			r = rowDist(engine);
			c = colDist(engine);
		} while (!isFree(r, c, true));
		boxLoc.push_back({r, c});
		grid[r][c] = SquareType::BOX;
	}

	//	Place robots (not on doors, boxes, or other robots)
	robotLoc.reserve(numBoxes);
	for (int k = 0; k < numBoxes; k++)
	{
		int r, c;
		do {
			r = rowDist(engine);
			c = colDist(engine);
		} while (!isFree(r, c, false));
		robotLoc.push_back({r, c});
		grid[r][c] = SquareType::ROBOT;
	}

	//	Randomly assign each robot-box pair to a door
	uniform_int_distribution<int> doorDist(0, numDoors - 1);
	doorAssign.reserve(numBoxes);
	for (int k = 0; k < numBoxes; k++)
		doorAssign.push_back(doorDist(engine));

	//	Build C-array views so gl_frontEnd.cpp can draw robots, boxes, and doors
	robotLocArr   = new int[numBoxes][2];
	boxLocArr     = new int[numBoxes][2];
	doorAssignArr = new int[numBoxes];
	doorLocArr    = new int[numDoors][2];

	for (int k = 0; k < numBoxes; k++)
	{
		robotLocArr[k][0]  = robotLoc[k].row;
		robotLocArr[k][1]  = robotLoc[k].col;
		boxLocArr[k][0]    = boxLoc[k].row;
		boxLocArr[k][1]    = boxLoc[k].col;
		doorAssignArr[k]   = doorAssign[k];
	}
	for (int k = 0; k < numDoors; k++)
	{
		doorLocArr[k][0] = doorLoc[k].row;
		doorLocArr[k][1] = doorLoc[k].col;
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

	//	Launch one thread per robot and detach them all.
	//	We detach because we cannot join inside glutMainLoop (it would freeze the GUI).
	numLiveThreads = numBoxes;
	robotThreads.reserve(numBoxes);
	for (int k = 0; k < numBoxes; k++)
		robotThreads.emplace_back(robotFunc, k);
	for (auto& t : robotThreads)
		t.detach();

	//	For extra credit: generatePartitions();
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

	for (int i = 0; i < numBoxes; i++)
	{
		drawRobotAndBox(i,
		                robotLocArr[i][0], robotLocArr[i][1],
		                boxLocArr[i][0],   boxLocArr[i][1],
		                doorAssignArr[i]);
	}
	for (int i = 0; i < numDoors; i++)
	{
		drawDoor(i, doorLocArr[i][0], doorLocArr[i][1]);
	}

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

	//	Here I hard-code a few messages that I want to see displayed
	//	in my state pane.  The number of live robot threads will
	//	always get displayed.  No need to pass a message about it.
	int numMessages = 3;
	snprintf(message[0], MAX_LENGTH_MESSAGE, "Boxes:  %d", numBoxes);
	snprintf(message[1], MAX_LENGTH_MESSAGE, "Doors:  %d", numDoors);
	snprintf(message[2], MAX_LENGTH_MESSAGE, "Grid:   %dx%d", numCols, numRows);

	//	This is the call that makes OpenGL render information
	//	about the state of the simulation.
	//	You *must* synchronize this call in V2/V3.
	drawState(numMessages, message);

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
