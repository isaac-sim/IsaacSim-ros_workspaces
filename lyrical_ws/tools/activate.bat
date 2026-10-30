@echo off
rem SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
rem SPDX-License-Identifier: Apache-2.0

rem Pixi runs activation before a first-time bootstrap or workspace build.
rem Only source managed prefixes after bootstrap recorded a complete underlay.
for %%I in ("%~dp0..") do set "_LYRICAL_WORKSPACE_ROOT=%%~fI"
set "_LYRICAL_UNDERLAY_REDIRECT="
set "_LYRICAL_OVERLAY_REDIRECT="

call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\base"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\base"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\.bootstrap-state.json"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\.bootstrap-state.json"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install\setup.bat"
if errorlevel 1 set "_LYRICAL_UNDERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install\setup.bat"

call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\install"
if errorlevel 1 set "_LYRICAL_OVERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\install"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\install\.workspace-build-complete"
if errorlevel 1 set "_LYRICAL_OVERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\install\.workspace-build-complete"
call :_lyrical_is_reparse_point "%_LYRICAL_WORKSPACE_ROOT%\install\setup.bat"
if errorlevel 1 set "_LYRICAL_OVERLAY_REDIRECT=%_LYRICAL_WORKSPACE_ROOT%\install\setup.bat"

if not defined _LYRICAL_UNDERLAY_REDIRECT goto :_lyrical_warn_overlay_redirect
echo warning: skipping a redirected Lyrical underlay path. 1>&2

:_lyrical_warn_overlay_redirect
if not defined _LYRICAL_OVERLAY_REDIRECT goto :_lyrical_activate_safe_prefixes
echo warning: skipping a redirected Lyrical overlay path. 1>&2

:_lyrical_activate_safe_prefixes
if defined _LYRICAL_UNDERLAY_REDIRECT goto :_lyrical_after_prefix_activation
if not exist "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\.bootstrap-state.json" goto :_lyrical_after_prefix_activation
if exist "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install\setup.bat" call "%_LYRICAL_WORKSPACE_ROOT%\.ros\underlay\install\setup.bat"
if defined _LYRICAL_OVERLAY_REDIRECT goto :_lyrical_after_prefix_activation
if not exist "%_LYRICAL_WORKSPACE_ROOT%\install\.workspace-build-complete" goto :_lyrical_after_prefix_activation
if exist "%_LYRICAL_WORKSPACE_ROOT%\install\setup.bat" call "%_LYRICAL_WORKSPACE_ROOT%\install\setup.bat"

:_lyrical_after_prefix_activation
goto :_lyrical_activation_cleanup

:_lyrical_is_reparse_point
rem The l/L file attribute is the non-admin reparse-point flag.
set "_LYRICAL_PATH_ATTRIBUTES=%~a1"
if not defined _LYRICAL_PATH_ATTRIBUTES exit /b 0
set "_LYRICAL_ATTRIBUTES_WITHOUT_LINK=%_LYRICAL_PATH_ATTRIBUTES:l=%"
set "_LYRICAL_ATTRIBUTES_WITHOUT_LINK=%_LYRICAL_ATTRIBUTES_WITHOUT_LINK:L=%"
if not "%_LYRICAL_ATTRIBUTES_WITHOUT_LINK%"=="%_LYRICAL_PATH_ATTRIBUTES%" exit /b 1
exit /b 0

:_lyrical_activation_cleanup
set "_LYRICAL_WORKSPACE_ROOT="
set "_LYRICAL_UNDERLAY_REDIRECT="
set "_LYRICAL_OVERLAY_REDIRECT="
set "_LYRICAL_PATH_ATTRIBUTES="
set "_LYRICAL_ATTRIBUTES_WITHOUT_LINK="
exit /b 0
