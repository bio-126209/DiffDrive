@echo off
rem HttpClient ???????? Keil???????
set GCC=C:\mingw64\bin\gcc.exe
if not exist "%GCC%" set GCC=gcc
cd /d "%~dp0"
"%GCC%" -std=c99 -Wall -Wextra -O1 -o test_http.exe test_http.c ..\HttpClient.c || exit /b 1
test_http.exe