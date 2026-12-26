@echo off
REM ============================================================
REM  Candle 视觉插件 - Windows 一键编译
REM  注意: 本文件所有 echo 行都不带裸括号/裸&, 避免 bat 解析崩溃
REM ============================================================
setlocal EnableDelayedExpansion
cd /d "%~dp0"

if /i "%~1"=="-clean" (
  if exist build rmdir /s /q build
  echo [..] build 目录已清空
)

REM ---- 1. MSVC ----
if defined VCINSTALLDIR goto msvc_ok
set VCVARS=
for %%P in (
  "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvars64.bat"
  "C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
  "D:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
  "D:\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
) do (
  if exist %%~P set VCVARS=%%~P
)
if not defined VCVARS (
  echo [X] 找不到 vcvars64.bat
  echo     方案1 先运行 VS 的 x64 Native Tools 命令行 再跑本脚本
  echo     方案2 手动 set VCVARS=你的路径\vcvars64.bat
  pause
  exit /b 1
)
call "%VCVARS%" >nul
if errorlevel 1 (
  echo [X] 初始化 MSVC 失败
  pause
  exit /b 1
)
:msvc_ok
echo [OK] MSVC 就绪

REM ---- 2. Qt 逐条显式探测 不用通配符 ----
if not defined QTDIR (
  set QTDIR=
  for %%R in (C D E F) do (
    if exist "%%R:\Qt\5.15.2\msvc2019_64\bin\qmake.exe"  set QTDIR=%%R:\Qt\5.15.2\msvc2019_64
    if exist "%%R:\Qt\5.15.2\msvc2022_64\bin\qmake.exe"  set QTDIR=%%R:\Qt\5.15.2\msvc2022_64
    if exist "%%R:\Qt\5.15.1\msvc2019_64\bin\qmake.exe"  set QTDIR=%%R:\Qt\5.15.1\msvc2019_64
    if exist "%%R:\Qt\5.14.2\msvc2017_64\bin\qmake.exe"  set QTDIR=%%R:\Qt\5.14.2\msvc2017_64
    if exist "%%R:\Qt\5.12.12\msvc2017_64\bin\qmake.exe" set QTDIR=%%R:\Qt\5.12.12\msvc2017_64
    if exist "%%R:\Qt\6.5.3\msvc2019_64\bin\qmake.exe"   set QTDIR=%%R:\Qt\6.5.3\msvc2019_64
    if exist "%%R:\Qt\6.6.1\msvc2022_64\bin\qmake.exe"   set QTDIR=%%R:\Qt\6.6.1\msvc2022_64
  )
)
if not defined QTDIR (
  echo [X] 找不到 Qt
  echo     手动指定:  set QTDIR=C:\Qt\5.15.2\msvc2019_64
  echo     再重跑本脚本
  pause
  exit /b 1
)
set PATH=%QTDIR%\bin;%PATH%
echo [OK] Qt = %QTDIR%

REM ---- 3. CMake ----
if not exist build mkdir build
cd build
cmake .. -A x64 -DCMAKE_PREFIX_PATH="%QTDIR%" -DCMAKE_BUILD_TYPE=Release
if errorlevel 1 (
  echo [X] CMake 配置失败
  pause
  exit /b 1
)
cmake --build . --config Release --parallel
if errorlevel 1 (
  echo [X] 编译失败
  pause
  exit /b 1
)
cd ..

REM ---- 4. 部署 Qt 运行库 ----
if exist build\Release\visionplugin_test.exe (
  windeployqt --release --no-translations --no-system-d3d-compiler --no-opengl-sw build\Release\visionplugin_test.exe >nul 2>&1
  echo [OK] windeployqt 已执行
)

echo.
echo ============================================================
echo  编译完成
echo   测试程序  build\Release\visionplugin_test.exe
echo   插件 DLL  build\Release\CandleVision.dll
echo ============================================================
echo  跑测试   build\Release\visionplugin_test.exe
echo  清缓存   build_release.bat -clean
echo ============================================================
pause
