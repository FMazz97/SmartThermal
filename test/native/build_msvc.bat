@echo off
rem Build and run the native tests with MSVC (Visual Studio Build Tools).
rem Run from any folder; paths are relative to this script.
setlocal
set "ROOT=%~dp0..\.."
set "OUT=%~dp0out"
if not exist "%OUT%" mkdir "%OUT%"

where cl >nul 2>nul
if not errorlevel 1 goto build
rem "(x86)" cannot appear inside a parenthesised block: keep this outside any if ( ).
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`call "%VSWHERE%" -latest -products * -property installationPath`) do set "VS=%%i"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul

:build
cl /nologo /O2 /W4 /EHsc /DSMART_THERMAL_NATIVE /D_CRT_SECURE_NO_WARNINGS %ST_EXTRA_FLAGS% ^
   /I "%ROOT%\src\core" "%ROOT%\src\core\*.cpp" "%~dp0test_main.cpp" ^
   /Fo"%OUT%\\" /Fe"%OUT%\st_test.exe"
if errorlevel 1 exit /b 1
"%OUT%\st_test.exe"
set "TEST_RESULT=%ERRORLEVEL%"

rem Benchmark reference: the two copies of the scenario must be identical
fc /b "%ROOT%\examples\Benchmark\bench_sim.h" "%ROOT%\examples\benchmark_idf\main\bench_sim.h" >nul
if errorlevel 1 (
  echo FAIL: examples\Benchmark\bench_sim.h and examples\benchmark_idf\main\bench_sim.h differ
  exit /b 1
)
cl /nologo /O2 /W4 /EHsc /DSMART_THERMAL_NATIVE /D_CRT_SECURE_NO_WARNINGS ^
   /I "%ROOT%\src\core" "%ROOT%\src\core\*.cpp" "%~dp0bench_main.cpp" ^
   /Fo"%OUT%\\" /Fe"%OUT%\st_bench.exe" >nul
if errorlevel 1 exit /b 1
"%OUT%\st_bench.exe" > "%OUT%\bench_pc.csv"
echo benchmark reference written to %OUT%\bench_pc.csv
exit /b %TEST_RESULT%
