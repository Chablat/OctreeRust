@echo off
rem build_harness_cpp.bat — Compile le harnais de reference C++ (bench/harness_cpp.cpp)
rem avec MSVC /O2 puis l'execute pour regenerer toutes les sorties de tests/reference/.
rem
rem Chemins des sources C++ d'origine :
rem   1) relatifs depuis ce script : ..\..\inc et ..\..\src (OctreeRust est dans Octree\) ;
rem   2) repli absolu documente : D:\OwnCloud_LS2N\Programmation\Octree\{inc,src}
rem      (a ajuster si le projet est deplace, ex. sous Programmation\Rust\OctreeRust).
rem
rem Compilation : cl /EHsc /utf-8 /std:c++17 /O2 (defaut x64 = SSE2, pas de contraction
rem FMA : les operations flottantes sont dans le meme ordre qu'en Rust).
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

cl /EHsc /utf-8 /std:c++17 /O2 /I "%INC%" "%BENCH%harness_cpp.cpp" "%SRC%\robot_octree.cpp" "%SRC%\recherche_octree.cpp" /Fe:"%BENCH%harness_cpp.exe"
if errorlevel 1 ( echo Echec compilation. && exit /b 1 )

rem Regeneration des references : le harnais ecrit dans le repertoire courant,
rem qui doit etre tests/reference. Ordre important : prof lit les fichiers des
rem modes precedents (t1.oct, t1plus.oct, ref_roundtrip.oct).
pushd "%BENCH%..\tests\reference"
"%BENCH%harness_cpp.exe" insert ref_insert.txt       && echo insert OK
"%BENCH%harness_cpp.exe" plus ref_plus.txt           && echo plus OK
"%BENCH%harness_cpp.exe" ops ref_ops.txt             && echo ops OK
"%BENCH%harness_cpp.exe" boites ref_boites.txt       && echo boites OK
"%BENCH%harness_cpp.exe" coupes ref_coupes.txt       && echo coupes OK
"%BENCH%harness_cpp.exe" stl ref_stl.txt             && echo stl OK
"%BENCH%harness_cpp.exe" roundtrip ref_roundtrip.txt && echo roundtrip OK
"%BENCH%harness_cpp.exe" recherche ref_recherche.txt && echo recherche OK
"%BENCH%harness_cpp.exe" prof ref_profondeur.txt     && echo prof OK
popd
echo References regenerees dans tests\reference.
