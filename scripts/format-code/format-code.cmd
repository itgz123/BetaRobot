@echo off
setlocal

set "ROOT=%~1"
if not defined ROOT set "ROOT=%~dp0..\.."
cd /d "%ROOT%" || (
    echo ERROR: Cannot find the repository root
    exit /b 1
)

where clang-format >nul 2>&1
if errorlevel 1 (
    echo ERROR: clang-format not found. Install LLVM/clang-format first.
    exit /b 1
)

set RC=0
for /f "delims=" %%f in ('git ls-files "*.c" "*.h" ":(exclude)cubemx/*"') do (
    clang-format -i -- "%%f"
    if errorlevel 1 set RC=1
)

if not "%RC%"=="0" (
    echo.
    echo format-code: some files failed
    exit /b 1
)

echo format-code: done
exit /b 0
