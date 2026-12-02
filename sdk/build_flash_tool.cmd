@echo off
rem Builds CameVisionFlash.exe with the C# compiler that ships with Windows (.NET Framework 4).
rem   build_flash_tool.cmd           build into sdk\out
rem   build_flash_tool.cmd install   build, then replace CameVisionFlash.exe in the package folder
setlocal
set "SDK=%~dp0"
set "PKG=%SDK%.."
set "CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "%CSC%" set "CSC=%WINDIR%\Microsoft.NET\Framework\v4.0.30319\csc.exe"
if not exist "%CSC%" (
  echo csc.exe not found. Turn on .NET Framework 4 in Windows features.
  exit /b 1
)
set "SRC=%SDK%src\flash-tool\CameVisionFlash.cs"
if not exist "%SRC%" set "SRC=%SDK%..\flash-tool\CameVisionFlash.cs"
set "WV=%PKG%"
if not exist "%WV%\Microsoft.Web.WebView2.Core.dll" set "WV=%SDK%..\flash-tool"
set "OUT=%SDK%out"
if not exist "%OUT%" mkdir "%OUT%"

"%CSC%" /nologo /target:winexe /out:"%OUT%\CameVisionFlash.exe" /reference:System.dll /reference:System.Drawing.dll /reference:System.Windows.Forms.dll /reference:System.Web.Extensions.dll /reference:"%WV%\Microsoft.Web.WebView2.WinForms.dll" /reference:"%WV%\Microsoft.Web.WebView2.Core.dll" "%SRC%" || goto fail
echo Built %OUT%\CameVisionFlash.exe

if /i not "%~1"=="install" goto done
copy /y "%OUT%\CameVisionFlash.exe" "%PKG%\CameVisionFlash.exe" >nul || goto fail
echo Installed CameVisionFlash.exe. Close the flash tool first if the copy fails.

:done
endlocal
exit /b 0

:fail
echo Build failed.
endlocal
exit /b 1
