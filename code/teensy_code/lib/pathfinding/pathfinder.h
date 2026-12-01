#ifndef PATHFINDER_H
#define PATHFINDER_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
// A*-Pathfinder, Version 2 (zeitscheibenfaehig)
//
// Gleiche Suche wie vorher (gleiche Kosten, gleiche Nachbarreihenfolge, gleiches
// Heap-Verhalten -> bei gleichen Eingaben kommt exakt derselbe Pfad heraus),
// aber:
//   * die Suche laeuft in Zeitscheiben: beginSearch() + mehrfach stepSearch(),
//     jeweils mit festem Zeitbudget. Eine Planung blockiert den Zyklus damit nie
//     laenger als das Budget, egal wie viele Zellen die Suche braucht.
//   * Raster mit Rand (92 x 122), also keine Grenzpruefung je Nachbar.
//   * Heap als Array of Structs mit "Loch"-Sift (ein Schreibzugriff je Ebene
//     statt vier Tauschvorgaenge) und mit Kapazitaetspruefung (vorher: stiller
//     Speicherueberlauf bei > 6000 Eintraegen).
//   * Sofortiger Abbruch, wenn das Ziel von blockierten Zellen umgeben ist
//     (vorher: komplettes Durchfluten von ~10 000 Zellen ohne Ergebnis).
//   * Optional: liegt das Ziel in einer gesperrten Zone (Ball an der Wand,
//     Ziel im Partner-Hindernis), wird die naechste freie Zelle angesteuert.
//   * Obergrenze PF_MAX_EXPANSIONS gegen Fluten in abgeschlossene Bereiche.
//
// findPath() bleibt als blockierende Variante mit unveraenderter Signatur
// erhalten.
// ---------------------------------------------------------------------------

#ifndef PF_MAX_EXPANSIONS
#define PF_MAX_EXPANSIONS 9000 // mehr Zellen werden je Suche nicht mehr geoeffnet (Raster hat 10 800)
#endif

namespace pathfinder
{
constexpr uint8_t kFieldWidth = 90;
constexpr uint8_t kFieldHeight = 120;
constexpr uint16_t kPathMaxLength = 600;

enum class Status : uint8_t
{
	Idle,	  // keine Suche aktiv
	Running,  // beginSearch() lief, stepSearch() muss weiter aufgerufen werden
	Found,	  // Weg gefunden -> takePath()
	NotFound, // kein Weg (blockiert, abgeschlossen oder Budget PF_MAX_EXPANSIONS erreicht)
};

struct SearchInfo
{
	uint16_t expanded;	 // geoeffnete Zellen
	uint16_t heapPeak;	 // groesste Heap-Fuellung
	uint16_t heapDrops;	 // verworfene Eintraege wegen vollem Heap (sollte 0 sein)
	bool budgetHit;		 // Suche wegen PF_MAX_EXPANSIONS abgebrochen
	bool targetSnapped;	 // Ziel lag in gesperrter Zone und wurde verschoben
	uint8_t targetX;	 // tatsaechlich angesteuerte Zielzelle
	uint8_t targetY;
};

/**
 * Startet eine Suche (setzt Hindernismasken in `field`, baut die Suchkarte).
 * Ball-/Roboterposition 255 = kein Hindernis.
 * @param snapRadius  > 0: liegt das Ziel in gesperrter Zone, die naechste freie Zelle
 *                    innerhalb dieses Radius (Zellen) ansteuern. 0 = wie bisher.
 * @return false, wenn von vornherein kein Weg existiert (Status = NotFound)
 */
bool beginSearch(uint8_t startX, uint8_t startY,
				 uint8_t targetX, uint8_t targetY,
				 uint8_t ballX, uint8_t ballY,
				 uint8_t robotX, uint8_t robotY,
				 uint8_t snapRadius = 0);

/**
 * Setzt die Suche fort, bis sie fertig ist oder budgetUs abgelaufen sind.
 * budgetUs = 0: ohne Zeitlimit. Mindestens ein Schritt wird immer gemacht.
 */
Status stepSearch(uint32_t budgetUs);

/// Pfad der fertigen Suche (Status == Found) als Zellfolge Start -> Ziel.
bool takePath(uint8_t (&path)[kPathMaxLength][2], uint16_t &pathLength);

void abortSearch();
Status searchStatus();
SearchInfo searchInfo();

/// Blockierende Variante (wie bisher): gesamte Suche in einem Aufruf.
bool findPath(uint8_t startX, uint8_t startY,
			  uint8_t targetX, uint8_t targetY,
			  uint8_t ballX, uint8_t ballY,
			  uint8_t robotX, uint8_t robotY,
			  uint8_t (&path)[kPathMaxLength][2],
			  uint16_t &pathLength);
}

#endif
