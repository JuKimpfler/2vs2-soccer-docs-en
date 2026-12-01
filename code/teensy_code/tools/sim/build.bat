@echo off
rem Aufruf: build.bat <Sketch.cpp> <Ausgabe.exe>     (braucht Visual Studio 2022 mit C++)
setlocal
cd /d "%~dp0"
set R=%~dp0..\..
if not defined VCVARS set VCVARS=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat
call "%VCVARS%" >nul 2>nul
python extract_move.py || exit /b 1
if not exist obj mkdir obj
cl /nologo /O2 /EHsc /std:c++17 /D_USE_MATH_DEFINES /W1 /I. /I"%R%\lib\include" /I"%R%\lib\Utils" /I"%R%\lib\pathfinding" /Fe:%2 /Fo:obj\ %1 sim_main.cpp sim_move_extract.cpp "%R%\lib\Utils\Utils.cpp" "%R%\lib\pathfinding\pathfinder.cpp" "%R%\lib\pathfinding\weights.cpp"
