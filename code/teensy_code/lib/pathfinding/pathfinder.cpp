#include "pathfinder.h"

extern uint8_t field[pathfinder::kFieldWidth][pathfinder::kFieldHeight];
extern uint8_t Ball[32][32];
extern uint8_t robot[32][32];

namespace pathfinder
{
namespace
{
// ---- Suchraster mit 1 Zelle Rand: Nachbarn muessen nie auf Grenzen geprueft werden ----
constexpr int kSY = kFieldHeight + 2; // Schrittweite in y
constexpr int kSX = kFieldWidth + 2;
constexpr int kCells = kSX * kSY;
constexpr uint16_t kHeapCap = 6000;
constexpr uint8_t kClosedBit = 0x80;

struct Cell
{
	uint16_t g;		// bester bekannter Weg (gueltig, wenn stamp == searchStamp)
	uint16_t stamp; // Suchnummer, in der g gesetzt wurde
	uint8_t flags;	// Bits 0..2: Richtung, aus der die Zelle erreicht wurde; Bit 7: geschlossen
};

struct HeapNode
{
	uint32_t f;
	uint16_t g;
	uint16_t idx;
};

uint8_t fieldCopy[kFieldWidth][kFieldHeight] = {{0}};
bool fieldCopyInitialized = false;

Cell cells[kCells];		  // Nullstart: stamp 0 = unbesucht
uint8_t cost[kCells];	  // Gewichte inkl. Masken, Rand = 255 (gesperrt)
bool costInitialized = false;
HeapNode heap[kHeapCap];
uint16_t heapSize = 0;
uint16_t searchStamp = 1;

// Nachbarn: gleiche Reihenfolge wie im urspruenglichen Code (Gleichstand -> gleicher Pfad)
const int8_t dxs[8] = {1, 1, 0, -1, -1, -1, 0, 1};
const int8_t dys[8] = {0, 1, 1, 1, 0, -1, -1, -1};
const int16_t doff[8] = {kSY, kSY + 1, 1, -kSY + 1, -kSY, -kSY - 1, -1, kSY - 1}; // dxs*kSY + dys
const uint8_t step[8] = {10, 14, 10, 14, 10, 14, 10, 14};

// ---- Zustand der laufenden Suche ----
Status state = Status::Idle;
SearchInfo info = {0, 0, 0, false, false, 0, 0};
int startIdx = 0, targetIdx = 0;
int tx = 0, ty = 0;			   // Zielzelle (Rasterkoordinaten)
int curIdx = 0, curX = 0, curY = 0; // aktuell geoeffnete Zelle
uint16_t curG = 0;

inline int toIdx(int x, int y) { return (x + 1) * kSY + (y + 1); }

inline uint16_t targetDistance(int x, int y)
{
	int xd = x - tx;
	int yd = y - ty;
	if (xd < 0)
		xd = -xd;
	if (yd < 0)
		yd = -yd;
	const int diag = (xd < yd) ? xd : yd;
	const int straight = (xd > yd) ? (xd - yd) : (yd - xd);
	return (uint16_t)(diag * 14 + straight * 10);
}

void ensureInitialized()
{
	if (!fieldCopyInitialized)
	{
		for (uint16_t x = 0; x < kFieldWidth; x++)
			for (uint16_t y = 0; y < kFieldHeight; y++)
				fieldCopy[x][y] = field[x][y];
		fieldCopyInitialized = true;
	}
	if (!costInitialized)
	{
		for (int i = 0; i < kCells; i++)
			cost[i] = 255; // Rand bleibt fuer immer gesperrt
		costInitialized = true;
	}
}

void restoreField()
{
	for (uint16_t x = 0; x < kFieldWidth; x++)
		for (uint16_t y = 0; y < kFieldHeight; y++)
			field[x][y] = fieldCopy[x][y];
}

template <size_t Size>
void placeCenteredMask(uint8_t (&mask)[Size][Size], uint8_t centerX, uint8_t centerY)
{
	const int halfSize = int(Size / 2);

	for (int maskX = 0; maskX < int(Size); maskX++)
	{
		for (int maskY = 0; maskY < int(Size); maskY++)
		{
			int fieldX = int(centerX) + maskX - halfSize;
			int fieldY = int(centerY) + maskY - halfSize;

			if (fieldX < 0 || fieldX >= kFieldWidth || fieldY < 0 || fieldY >= kFieldHeight)
				continue;

			field[fieldX][fieldY] = mask[maskX][maskY];
		}
	}
}

inline void pushHeap(uint16_t idx, uint16_t g, uint32_t f)
{
	if (heapSize >= kHeapCap)
	{
		info.heapDrops++; // lieber einen Knoten verlieren als fremden Speicher ueberschreiben
		return;
	}

	int i = heapSize++;
	if (heapSize > info.heapPeak)
		info.heapPeak = heapSize;

	while (i > 0)
	{
		const int parent = (i - 1) >> 1;
		if (heap[parent].f <= f)
			break;
		heap[i] = heap[parent];
		i = parent;
	}
	heap[i].f = f;
	heap[i].g = g;
	heap[i].idx = idx;
}

/// Naechsten gueltigen Knoten aus dem Heap holen -> cur*
bool popHeapToCurrent()
{
	while (heapSize > 0)
	{
		const HeapNode top = heap[0];
		heapSize--;

		if (heapSize > 0)
		{
			const HeapNode e = heap[heapSize]; // Ersatz fuer die Wurzel, sinkt ab
			int i = 0;
			while (true)
			{
				const int l = 2 * i + 1;
				if (l >= heapSize)
					break;
				int c = l;
				if (l + 1 < heapSize && heap[l + 1].f < heap[l].f)
					c = l + 1;
				if (!(heap[c].f < e.f))
					break;
				heap[i] = heap[c];
				i = c;
			}
			heap[i] = e;
		}

		const Cell &cl = cells[top.idx];
		if (cl.flags & kClosedBit)
			continue; // schon geoeffnet (stamp == searchStamp ist hier immer erfuellt)
		if (cl.g != top.g)
			continue; // veralteter Eintrag, es gibt einen besseren

		curIdx = top.idx;
		curX = curIdx / kSY - 1;
		curY = curIdx % kSY - 1;
		curG = top.g;
		return true;
	}

	return false;
}

inline void exploreNode()
{
	for (int i = 0; i < 8; i++)
	{
		const int nIdx = curIdx + doff[i];
		const uint8_t w = cost[nIdx];
		if (w == 255)
			continue;

		Cell &cl = cells[nIdx];
		const bool known = (cl.stamp == searchStamp);
		if (known && (cl.flags & kClosedBit))
			continue;

		const uint16_t moveG = curG + step[i];
		if (moveG < (known ? cl.g : (uint16_t)0xFFFF))
		{
			cl.stamp = searchStamp;
			cl.g = moveG;
			cl.flags = (uint8_t)i;
			const uint32_t f = (uint32_t)targetDistance(curX + dxs[i], curY + dys[i]) + (uint32_t)moveG + (uint32_t)w;
			pushHeap((uint16_t)nIdx, moveG, f);
		}
	}
}

inline int freeNeighbors(int idx)
{
	int n = 0;
	for (int i = 0; i < 8; i++)
		if (cost[idx + doff[i]] != 255)
			n++;
	return n;
}

/// Naechste freie Zelle um (x, y) im Chebyshev-Radius <= radius (Abstand zaehlt euklidisch)
bool snapToFree(int &x, int &y, int radius)
{
	for (int r = 1; r <= radius; r++)
	{
		int bestD = 0x7FFFFFFF, bx = -1, by = -1;
		for (int dx = -r; dx <= r; dx++)
		{
			for (int dy = -r; dy <= r; dy++)
			{
				if ((dx < 0 ? -dx : dx) != r && (dy < 0 ? -dy : dy) != r)
					continue; // nur der Ring
				const int nx = x + dx;
				const int ny = y + dy;
				if (nx < 0 || nx >= kFieldWidth || ny < 0 || ny >= kFieldHeight)
					continue;
				const int idx = toIdx(nx, ny);
				if (cost[idx] == 255 || freeNeighbors(idx) == 0)
					continue;
				const int d = dx * dx + dy * dy;
				if (d < bestD)
				{
					bestD = d;
					bx = nx;
					by = ny;
				}
			}
		}
		if (bx >= 0)
		{
			x = bx;
			y = by;
			return true;
		}
	}
	return false;
}
} // namespace

bool beginSearch(uint8_t startX, uint8_t startY,
				 uint8_t targetX, uint8_t targetY,
				 uint8_t ballX, uint8_t ballY,
				 uint8_t robotX, uint8_t robotY,
				 uint8_t snapRadius)
{
	ensureInitialized();
	restoreField();

	placeCenteredMask(Ball, ballX, ballY);
	placeCenteredMask(robot, robotX, robotY);

	// Suchkarte aus `field` (inkl. Masken) fuellen. `field` selbst bleibt unveraendert,
	// damit Aufrufer (Wegvereinfachung) die Karte mit Masken sehen.
	for (int x = 0; x < kFieldWidth; x++)
		memcpy(&cost[toIdx(x, 0)], field[x], kFieldHeight);

	info = {0, 0, 0, false, false, 0, 0};
	heapSize = 0;
	state = Status::NotFound;

	int sx = (startX < kFieldWidth) ? startX : kFieldWidth - 1;
	int sy = (startY < kFieldHeight) ? startY : kFieldHeight - 1;
	tx = (targetX < kFieldWidth) ? targetX : kFieldWidth - 1;
	ty = (targetY < kFieldHeight) ? targetY : kFieldHeight - 1;

	// Das Ziel selbst ist immer betretbar (wie bisher). Ist es aber von gesperrten Zellen
	// umgeben, gibt es keinen Weg hinein -> frueh entscheiden statt ~10 000 Zellen zu fluten.
	const bool startIsTarget = (sx == tx && sy == ty);
	if (!startIsTarget && freeNeighbors(toIdx(tx, ty)) == 0)
	{
		if (snapRadius == 0)
			return false;
		int nx = tx, ny = ty;
		if (!snapToFree(nx, ny, snapRadius))
			return false;
		tx = nx;
		ty = ny;
		info.targetSnapped = true;
	}

	startIdx = toIdx(sx, sy);
	targetIdx = toIdx(tx, ty);
	cost[targetIdx] = 0;
	info.targetX = (uint8_t)tx;
	info.targetY = (uint8_t)ty;

	if (startIdx != targetIdx && freeNeighbors(startIdx) == 0)
		return false; // Roboter steht eingemauert

	if (++searchStamp == 0)
	{
		searchStamp = 1;
		for (int i = 0; i < kCells; i++)
			cells[i].stamp = 0;
	}

	curIdx = startIdx;
	curX = sx;
	curY = sy;
	curG = 0;
	cells[startIdx].stamp = searchStamp;
	cells[startIdx].g = 0;
	cells[startIdx].flags = 0;

	state = Status::Running;
	return true;
}

Status stepSearch(uint32_t budgetUs)
{
	if (state != Status::Running)
		return state;

	const uint32_t t0 = (budgetUs != 0) ? micros() : 0;
	uint8_t n = 0;

	while (true)
	{
		if (curIdx == targetIdx)
		{
			state = Status::Found;
			return state;
		}

		exploreNode();
		if (!popHeapToCurrent())
		{
			state = Status::NotFound;
			return state;
		}
		cells[curIdx].flags |= kClosedBit;

		if (++info.expanded >= PF_MAX_EXPANSIONS && curIdx != targetIdx)
		{
			info.budgetHit = true;
			state = Status::NotFound;
			return state;
		}

		if (budgetUs != 0 && ((++n & 7) == 0) && (uint32_t)(micros() - t0) >= budgetUs)
			return Status::Running; // Zeitscheibe verbraucht, beim naechsten Aufruf weiter
	}
}

bool takePath(uint8_t (&path)[kPathMaxLength][2], uint16_t &pathLength)
{
	pathLength = 0;
	if (state != Status::Found)
		return false;

	uint8_t reversed[kPathMaxLength][2];
	uint16_t len = 0;

	int idx = curIdx; // == targetIdx
	reversed[len][0] = (uint8_t)(idx / kSY - 1);
	reversed[len][1] = (uint8_t)(idx % kSY - 1);
	len++;

	while (idx != startIdx)
	{
		idx -= doff[cells[idx].flags & 0x07];

		if (len >= kPathMaxLength)
			return false;

		reversed[len][0] = (uint8_t)(idx / kSY - 1);
		reversed[len][1] = (uint8_t)(idx % kSY - 1);
		len++;
	}

	for (uint16_t i = 0; i < len; i++)
	{
		path[i][0] = reversed[len - 1 - i][0];
		path[i][1] = reversed[len - 1 - i][1];
	}
	pathLength = len;
	return len > 0;
}

void abortSearch() { state = Status::Idle; }
Status searchStatus() { return state; }
SearchInfo searchInfo() { return info; }

bool findPath(uint8_t startX, uint8_t startY,
			  uint8_t targetX, uint8_t targetY,
			  uint8_t ballX, uint8_t ballY,
			  uint8_t robotX, uint8_t robotY,
			  uint8_t (&path)[kPathMaxLength][2],
			  uint16_t &pathLength)
{
	pathLength = 0;
	if (!beginSearch(startX, startY, targetX, targetY, ballX, ballY, robotX, robotY, 0))
		return false;
	if (stepSearch(0) != Status::Found)
		return false;
	return takePath(path, pathLength);
}
} // namespace pathfinder
