"""Zieht den echten Bewegungscode (moveToPoint ... moveDir, inkl. Punkt-Array und Pfadplanung)
aus lib/systemlib/systemlib.cpp in sim_move_extract.cpp. Wird von build.bat aufgerufen."""
import os
here = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(here, '..', '..', 'lib', 'systemlib', 'systemlib.cpp'), encoding='utf-8').read().replace('\r\n', '\n')
a = src.index('void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel)')
b = src.index('/**\n * Gibt einmal je intervalMs')
head = ('// AUTOMATISCH aus lib/systemlib/systemlib.cpp extrahiert -- nicht bearbeiten\n'
        '#include "systemlib.h"\n#define PF_AVAILABLE 1\n#include <pathfinder.h>\n')
open(os.path.join(here, 'sim_move_extract.cpp'), 'w', encoding='utf-8', newline='\n').write(head + src[a:b])
