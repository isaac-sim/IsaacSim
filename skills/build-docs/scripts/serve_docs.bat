:: SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
:: SPDX-License-Identifier: Apache-2.0
::
:: Licensed under the Apache License, Version 2.0 (the "License");
:: you may not use this file except in compliance with the License.
:: You may obtain a copy of the License at
::
:: http://www.apache.org/licenses/LICENSE-2.0
::
:: Unless required by applicable law or agreed to in writing, software
:: distributed under the License is distributed on an "AS IS" BASIS,
:: WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
:: See the License for the specific language governing permissions and
:: limitations under the License.

@echo off
setlocal
:: Walk up to the checkout root so the helper also works from a copied or linked skill directory.
set "REPO_ROOT=%~dp0"
:find_root
if exist "%REPO_ROOT%source\libraries\VERSION" goto found_root
for %%P in ("%REPO_ROOT%..") do set "PARENT=%%~fP"
if not "%PARENT:~-1%"=="\" set "PARENT=%PARENT%\"
if /i "%PARENT%"=="%REPO_ROOT%" (
    echo ERROR: Run this helper from inside an Isaac Sim source checkout.
    exit /b 1
)
set "REPO_ROOT=%PARENT%"
goto find_root
:found_root
for /f "delims=" %%D in ('python "%REPO_ROOT%tools\isaacsim_libraries\docs\isaacsim_libraries_versions.py"') do set "DOCS_DIR=%%D"
if not defined DOCS_DIR exit /b 1
if /i "%~1"=="libraries" shift
set "PORT=%~1"
if "%PORT%"=="" set "PORT=8000"
if not "%~2"=="" goto usage
echo(%PORT%| findstr /r "^[0-9][0-9]*$" >nul
if errorlevel 1 goto usage
if not exist "%DOCS_DIR%\index.html" (
    echo ERROR: Library docs not found at %DOCS_DIR%\index.html
    echo Build with tools/build_docs.sh on Linux x86-64, then copy the generated site into "%DOCS_DIR%".
    exit /b 1
)
echo Serving library docs at http://localhost:%PORT%
echo Press Ctrl+C to stop.
python -m http.server %PORT% --directory "%DOCS_DIR%"
exit /b %errorlevel%

:usage
echo Usage: %~nx0 [libraries] [port]
exit /b 2
