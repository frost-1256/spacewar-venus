@echo off
rem Builds ARM64 user-mode CLI epivenusctl.exe into build\cli.
setlocal
if not defined EWDK set "EWDK=H:"
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "VER=10.0.28000.0"
set "VC="
for /d %%D in ("%EWDK%\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Tools\MSVC\*") do set "VC=%%D"
if not defined VC (
  echo MSVC not found on %EWDK%
  exit /b 1
)
set "CL=" & set "_CL_=" & set "LINK=" & set "_LINK_=" & set "INCLUDE=" & set "LIB="
set "BIN=%VC%\bin\Hostx64\arm64"
set "PATH=%VC%\bin\Hostx64\x64;%PATH%"
set "SRC=%~dp0"
for %%D in ("%~dp0..\..") do set "ROOT=%%~fD"
set "OUT=%ROOT%\build\cli"
set "OBJ=%ROOT%\build\obj\cli"
if not exist "%OUT%" mkdir "%OUT%"
if not exist "%OBJ%" mkdir "%OBJ%"

"%BIN%\cl.exe" /nologo /W4 /WX /O2 /MT /EHsc /std:c++17 /permissive- /utf-8 /external:W0 ^
 /D_ARM64_ /DARM64 /D_WIN64 /DWIN32_LEAN_AND_MEAN ^
 /external:I "%KIT%\Include\%VER%\ucrt" /external:I "%KIT%\Include\%VER%\um" /external:I "%KIT%\Include\%VER%\shared" /external:I "%VC%\include" ^
 /Fo"%OBJ%\\" /Fe"%OUT%\epivenusctl.exe" "%SRC%epivenusctl.cpp" ^
 /link /NOLOGO /MACHINE:ARM64 /INCREMENTAL:NO ^
 /LIBPATH:"%KIT%\Lib\%VER%\ucrt\arm64" /LIBPATH:"%KIT%\Lib\%VER%\um\arm64" /LIBPATH:"%VC%\lib\arm64" || exit /b 1

echo BUILD_CLI_OK
