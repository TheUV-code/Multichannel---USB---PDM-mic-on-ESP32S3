@echo off
rem Runs idf.py for this project with ESP-IDF 5.3.5 (no ESP-IDF shell needed).
rem Usage:  tools\build.cmd                         build
rem         tools\build.cmd -p COM12 flash monitor  any idf.py arguments
setlocal
set "ARGS=%*"
if "%ARGS%"=="" set "ARGS=build"

set "T=C:\Espressif\tools"
set "IDF_PATH=C:\esp\v5.3.5\esp-idf"
set "IDF_TOOLS_PATH=%T%"
set "IDF_PYTHON_ENV_PATH=%T%\python\v5.3.5\venv"
set "ESP_ROM_ELF_DIR=%T%\esp-rom-elfs\20240305\"
set "PATH=%T%\cmake\3.30.2\bin;%T%\ninja\1.12.1;%T%\xtensa-esp-elf\esp-13.2.0_20250707\xtensa-esp-elf\bin;%T%\riscv32-esp-elf\esp-13.2.0_20250707\riscv32-esp-elf\bin;%T%\idf-exe\1.0.3;%T%\python\v5.3.5\venv\Scripts;%PATH%"

"%IDF_PYTHON_ENV_PATH%\Scripts\python.exe" "%IDF_PATH%\tools\idf.py" -C "%~dp0.." %ARGS%
endlocal
