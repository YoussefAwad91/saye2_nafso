@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
if not exist "Phase45.zip" goto extraction
set "AMR_MATLAB="
for %%R in (R2024a R2024b R2025b R2025a) do if not defined AMR_MATLAB if exist "%ProgramFiles%\MATLAB\%%R\bin\matlab.exe" set "AMR_MATLAB=%ProgramFiles%\MATLAB\%%R\bin\matlab.exe"
if not defined AMR_MATLAB for /f "delims=" %%F in ('where matlab.exe 2^>nul') do if not defined AMR_MATLAB set "AMR_MATLAB=%%F"
if not defined AMR_MATLAB goto missing
if not exist "runs" mkdir "runs"
set "AMR_RUN_DIR=%CD%\runs\run_%RANDOM%_%RANDOM%"
mkdir "%AMR_RUN_DIR%" || exit /b 1
echo Using "%AMR_MATLAB%"
echo Output "%AMR_RUN_DIR%"
for %%S in (baseline select regression portable) do (
    echo Starting %%S
    "%AMR_MATLAB%" -wait -sd "%CD%" -logfile "%AMR_RUN_DIR%\%%S.log" -batch "runLocalPhase5('%%S')"
    if errorlevel 1 goto failed
)
copy /y "%AMR_RUN_DIR%\*.log" "%AMR_RUN_DIR%\MATLAB_AMR\evidence\" >nul
if errorlevel 1 goto failed
powershell -NoProfile -Command "Compress-Archive -LiteralPath (Join-Path $env:AMR_RUN_DIR 'MATLAB_AMR') -DestinationPath (Join-Path $env:AMR_RUN_DIR 'MATLAB_AMR_Final.zip') -ErrorAction Stop"
if errorlevel 1 goto failed
echo Finished. Open "%AMR_RUN_DIR%\MATLAB_AMR_Final.zip"
pause
exit /b 0
:failed
echo Verification stopped. See the most recent log in "%AMR_RUN_DIR%".
pause
exit /b 1
:missing
echo MATLAB was not found. Open local MATLAB, set its current folder to this extracted package, and run startInDesktop.
pause
exit /b 1
:extraction
echo Extract the complete ZIP before running RUN_LOCAL.cmd.
pause
exit /b 1
