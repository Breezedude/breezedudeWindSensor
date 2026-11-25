@echo off
REM Host test for src/fmt.cpp and src/atan2_deg.h, see test_fmt.cpp.
REM
REM It compiles the real firmware source natively, no stubs needed. Needs
REM Visual Studio's cl.exe.
REM
REM Usage:  run.bat            (from a normal cmd prompt, finds vcvars itself)
REM         run.bat nosetup    (from a Developer Command Prompt)

setlocal
set HERE=%~dp0
set WORK=%HERE%build

if /I "%~1"=="nosetup" goto :build
for %%V in (
  "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
) do if exist %%V ( call %%V >nul 2>&1 & goto :build )
echo Could not find vcvars64.bat - run this from a Developer Command Prompt
echo and pass "nosetup", or adjust the paths above.
exit /b 1

:build
if not exist "%WORK%" mkdir "%WORK%"

copy /Y "%HERE%..\..\..\src\fmt.cpp"     "%WORK%\fmt.cpp"     >nul
copy /Y "%HERE%..\..\..\src\fmt.h"       "%WORK%\fmt.h"       >nul
copy /Y "%HERE%..\..\..\src\atan2_deg.h" "%WORK%\atan2_deg.h" >nul
copy /Y "%HERE%test_fmt.cpp"             "%WORK%\"            >nul

pushd "%WORK%"
cl /nologo /EHsc /W3 /std:c++17 /utf-8 /I. test_fmt.cpp fmt.cpp /Fe:test_fmt.exe >nul
if errorlevel 1 (
  echo COMPILE FAILED
  cl /nologo /EHsc /W3 /std:c++17 /utf-8 /I. test_fmt.cpp fmt.cpp /Fe:test_fmt.exe
  popd
  exit /b 1
)
REM .\ prefix: some shells set NoDefaultCurrentDirectoryInExePath
.\test_fmt.exe
set RC=%ERRORLEVEL%
popd
exit /b %RC%
