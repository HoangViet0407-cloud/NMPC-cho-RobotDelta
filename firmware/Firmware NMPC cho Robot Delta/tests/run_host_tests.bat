@echo off
rem Build and run the firmware logic tests on the PC with MSVC (Visual Studio 2022, C++ workload).
rem Usage: double-click, or run tests\run_host_tests.bat from any folder. Exit code 0 = all passed.
setlocal enabledelayedexpansion
set "HERE=%~dp0"
set "OUT=%TEMP%\encoder_txs_host_tests"
if not exist "%OUT%" mkdir "%OUT%"
where cl >nul 2>nul
if errorlevel 1 (
  for %%E in (Community Professional Enterprise BuildTools) do (
    if not defined VCVARS if exist "C:\Program Files\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvars64.bat" set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvars64.bat"
    if not defined VCVARS if exist "C:\Program Files (x86)\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvars64.bat" set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvars64.bat"
  )
  if not defined VCVARS ( echo MSVC not found: install Visual Studio 2022 with C++ tools. & exit /b 2 )
  call "!VCVARS!" >nul 2>nul
)
pushd "%HERE%"
set FAILED=0
for %%T in (nmpc_test home_test nmpc_firmware_test nmpc_lag_test) do (
  cl /nologo /std:c++17 /EHsc /O2 /W3 /I. /I..\App /I..\App\Libs %%T.cpp ..\App\Libs\DeltaNMPC.cpp /Fe"%OUT%\%%T.exe" /Fo"%OUT%\\" >"%OUT%\%%T.build.txt" 2>&1
  if errorlevel 1 (
    echo FAIL build %%T  ^(see %OUT%\%%T.build.txt^)
    set FAILED=1
  ) else (
    "%OUT%\%%T.exe" >"%OUT%\%%T.out.txt" 2>&1
    rem A failed assert aborts with a NEGATIVE code (0xC0000409): test for any non-zero value.
    if !errorlevel! neq 0 ( echo FAIL run %%T  ^(exit !errorlevel!, see %OUT%\%%T.out.txt^) & set FAILED=1 ) else ( echo PASS %%T )
  )
)
popd
if %FAILED%==1 ( echo Some tests FAILED. & exit /b 1 )
echo All firmware host tests passed. Logs: %OUT%
exit /b 0
