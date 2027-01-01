@echo off
@rem ============================================================================
@rem Volvo PassThru CEM - Build Script - by Ayem Kaan Yildirim
@rem Website : https://kaanyildirim.com/
@rem GitHub  : https://github.com/AyemKaan/volvo-passthru-cem
@rem Copyright (C) 2026 Ayem Kaan Yildirim - Licensed under GNU GPL-3.0
@rem SPDX-License-Identifier: GPL-3.0-or-later
@rem GPL-3.0 Sec. 7(b): Mandatory attribution - retain Ayem Kaan Yildirim, https://kaanyildirim.com/ & https://github.com/AyemKaan/volvo-passthru-cem in all copies, UIs & forks.
@rem ============================================================================
setlocal
cd /d "%~dp0"

if defined VCINSTALLDIR goto :build
set "VCVARS="
if exist "%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" (
    pushd "%ProgramFiles(x86)%\Microsoft Visual Studio\Installer"
    for /f "delims=" %%I in ('vswhere.exe -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath') do (
        if exist "%%I\VC\Auxiliary\Build\vcvarsall.bat" set "VCVARS=%%I\VC\Auxiliary\Build\vcvarsall.bat"
    )
    popd
)
if not defined VCVARS (
    for %%E in (BuildTools Community Professional Enterprise) do (
        if exist "C:\Program Files (x86)\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvarsall.bat" (
            set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvarsall.bat"
            goto :found_vs
        )
        if exist "C:\Program Files\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvarsall.bat" (
            set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvarsall.bat"
            goto :found_vs
        )
    )
)
:found_vs
if not defined VCVARS (
    echo [ERROR] Visual Studio x86 build tools not found.
    exit /b 1
)
call "%VCVARS%" x86
if errorlevel 1 exit /b 1

:build
if exist volvo_diag_server.pdb del /q volvo_diag_server.pdb
rc.exe /nologo /fo app_icon.res app_icon.rc
if %ERRORLEVEL% neq 0 (
    echo [ERROR] Resource compilation failed.
    exit /b %ERRORLEVEL%
)
cl.exe /MD /O2 /GL /EHsc /W3 /utf-8 /bigobj /DNDEBUG /D_CRT_SECURE_NO_WARNINGS /D_DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR volvo_diag_server.cpp app_icon.res /link /LTCG /OPT:REF /OPT:ICF /DEBUG:NONE /DYNAMICBASE /NXCOMPAT /MANIFEST:EMBED /MANIFESTUAC:"level='asInvoker' uiAccess='false'" /OUT:volvo_diag_server.exe ws2_32.lib advapi32.lib shell32.lib
if %ERRORLEVEL% equ 0 (
    echo.
    echo ====================================================
    echo [SUCCESS] volvo_diag_server.exe built successfully!
    echo ====================================================
) else (
    echo.
    echo [ERROR] Compilation failed.
    exit /b %ERRORLEVEL%
)
