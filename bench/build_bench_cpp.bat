@echo off
rem build_bench_cpp.bat — Compile le benchmark C++ (bench/bench_cpp.cpp) avec MSVC /O2.
rem
rem Chemins des sources C++ d'origine :
rem   1) relatifs depuis ce script : ..\..\inc et ..\..\src (OctreeRust est dans Octree\) ;
rem   2) repli absolu documente : D:\OwnCloud_LS2N\Programmation\Octree\{inc,src}
rem      (a ajuster si le projet est deplace, ex. sous Programmation\Rust\OctreeRust).
rem
rem Pour lancer le benchmark apres compilation :
rem   bench\bench_cpp.exe            (depuis la racine du projet, ou nimporte ou)
rem Puis cote Rust : cargo run --release --bin bench
setlocal
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvarsall.bat" x64
if errorlevel 1 ( echo Echec vcvarsall. && exit /b 1 )

set BENCH=%~dp0
set ROOT=%BENCH%..\..
if exist "%ROOT%\inc\robot_octree.h" (
    set INC=%ROOT%\inc
    set SRC=%ROOT%\src
) else (
    rem Repli absolu : emplacement actuel des sources C++ d'origine.
    set INC=D:\OwnCloud_LS2N\Programmation\Octree\inc
    set SRC=D:\OwnCloud_LS2N\Programmation\Octree\src
)
if not exist "%INC%\robot_octree.h" (
    echo Sources C++ introuvables : ni "%ROOT%\inc" ni le repli absolu. && exit /b 1
)

cl /EHsc /utf-8 /std:c++17 /O2 /I "%INC%" "%BENCH%bench_cpp.cpp" "%SRC%\robot_octree.cpp" "%SRC%\recherche_octree.cpp" /Fe:"%BENCH%bench_cpp.exe"
if errorlevel 1 ( echo Echec compilation. && exit /b 1 )
echo.
echo Benchmark C++ compile : "%BENCH%bench_cpp.exe"
echo Lancez-le puis, cote Rust : cargo run --release --bin bench
