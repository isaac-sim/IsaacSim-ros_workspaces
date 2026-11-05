@echo off
rem SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
rem SPDX-License-Identifier: Apache-2.0
setlocal

where py.exe >nul 2>nul
if errorlevel 1 goto use_python
py -3 "%~dp0tools\format_code.py" %*
exit /b %ERRORLEVEL%

:use_python
where python.exe >nul 2>nul
if errorlevel 1 (
  echo Python 3.10 or newer is required to run the formatters. 1>&2
  exit /b 1
)
python "%~dp0tools\format_code.py" %*
exit /b %ERRORLEVEL%
