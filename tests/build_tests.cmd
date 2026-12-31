@echo off
rem Builds and runs x64 AddressSanitizer host unit tests (venus_test.exe).
setlocal
if not defined EWDK set "EWDK=H:"
call "%EWDK%\BuildEnv\SetupBuildEnv.cmd" amd64 >nul 2>&1
@echo off
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "INCLUDE=%INCLUDE%;%KIT%\Include\10.0.28000.0\ucrt;%KIT%\Include\10.0.28000.0\um;%KIT%\Include\10.0.28000.0\shared"
set "LIB=%LIB%;%KIT%\Lib\10.0.28000.0\ucrt\x64;%KIT%\Lib\10.0.28000.0\um\x64"
for %%D in ("%~dp0..") do set "ROOT=%%~fD"
set "OUT=%ROOT%\build\test\venus_test"
if not exist "%OUT%" mkdir "%OUT%"

echo === venus_test (x64 ASan) ===
cl /nologo /EHsc /W4 /WX /O2 /Zi /std:c++17 /permissive- /utf-8 /MT /fsanitize=address ^
 /Fo"%OUT%\\" /Fd"%OUT%\\" /Fe"%OUT%\venus_test.exe" "%ROOT%\tests\venus_test.cxx" /link /INCREMENTAL:NO || exit /b 1
"%OUT%\venus_test.exe" || exit /b 1
echo HOST_TESTS_OK
