@echo off
rem Builds the four camera libraries with the bundled Arm GNU Toolchain.
rem   build_camera_libs.cmd           build into sdk\out
rem   build_camera_libs.cmd install   build, then copy into every sensor folder that ships the library
setlocal
set "SDK=%~dp0"
set "PKG=%SDK%.."
set "TC=arm-gnu-toolchain-13.2.Rel1-mingw-w64-i686-aarch64-none-linux-gnu"
if not defined CV_TOOLCHAIN (
  if exist "%SDK%gcc\bin\aarch64-none-linux-gnu-gcc.exe" set "CV_TOOLCHAIN=%SDK%gcc"
)
if not defined CV_TOOLCHAIN (
  if exist "%SDK%..\build\toolchain\%TC%\bin\aarch64-none-linux-gnu-gcc.exe" set "CV_TOOLCHAIN=%SDK%..\build\toolchain\%TC%"
)
if not defined CV_TOOLCHAIN (
  echo Compiler not found. Expected sdk\gcc\bin\aarch64-none-linux-gnu-gcc.exe
  exit /b 1
)
rem The linker cannot open paths longer than 260 characters; the short 8.3 path keeps deep folders working.
for %%I in ("%CV_TOOLCHAIN%") do set "CV_TOOLCHAIN=%%~sI"
set "GCC=%CV_TOOLCHAIN%\bin\aarch64-none-linux-gnu-gcc.exe"
if not exist "%GCC%" (
  echo Compiler not found at %GCC%
  exit /b 1
)
set "SRC=%SDK%src\camera"
set "OUT=%SDK%out"
if not exist "%OUT%" mkdir "%OUT%"

echo Building libego_stereo.so
"%GCC%" -O3 -shared -fPIC -s -pthread -o "%OUT%\libego_stereo.so" "%SRC%\stereo_native.c" || goto fail
echo Building libego_scale.so
"%GCC%" -O2 -shared -fPIC -o "%OUT%\libego_scale.so" "%SRC%\ego_scale.c" -L"%SDK%lib" -lrga -pthread || goto fail
echo Building libego_trig.so
"%GCC%" -O2 -shared -fPIC -pthread -o "%OUT%\libego_trig.so" "%SRC%\ego_trig.c" || goto fail
echo Building libego_wb.so
"%GCC%" -O2 -shared -fPIC -o "%OUT%\libego_wb.so" "%SRC%\ego_wb.c" || goto fail
echo Built into %OUT%

if /i not "%~1"=="install" goto done
for /d %%S in ("%PKG%\build\Camevision_EGO_V1.1\sensors\*") do (
  for %%L in (libego_scale.so libego_trig.so libego_wb.so) do (
    if exist "%%S\tools\%%L" copy /y "%OUT%\%%L" "%%S\tools\%%L" >nul && echo Installed %%~nxS\tools\%%L
  )
  if exist "%%S\build\libego_stereo.so" copy /y "%OUT%\libego_stereo.so" "%%S\build\libego_stereo.so" >nul && echo Installed %%~nxS\build\libego_stereo.so
)
echo Flash or install the camera from CameVisionFlash.exe to put the new libraries on the camera.

:done
endlocal
exit /b 0

:fail
echo Build failed.
endlocal
exit /b 1
