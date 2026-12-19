@echo off
rem Renders every Graphviz graph in this folder (*.dot) to an SVG next to it.
rem Needs Graphviz's dot on the PATH or in its default install folder.
setlocal
set DOT=dot
where dot >nul 2>nul || set DOT="C:\Program Files\Graphviz\bin\dot.exe"
pushd "%~dp0"
for %%f in (*.dot) do (
    echo %%f
    %DOT% -Tsvg "%%f" -o "%%~nf.svg" || exit /b 1
)
popd
