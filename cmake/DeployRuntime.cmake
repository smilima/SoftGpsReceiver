# Run by the build after each program is linked (see "Runtime DLLs next to the programs" in CMakeLists.txt):
#   cmake -DWINDEPLOYQT=<windeployqt.exe> -DPROGRAM=<program.exe> -DLOCK=<file> [-DPLUGINS=<a,b>] -P DeployRuntime.cmake
# Copies what the program needs to start from its own folder: the Qt DLLs it uses, their plugins (platforms\qwindows.dll
# and the like) and the compiler's runtime (libc++.dll and libunwind.dll with llvm-mingw). windeployqt copies only what
# is missing or older, so once the folder has everything this takes about half a second. PLUGINS adds plugins the
# program does not show that it needs, such as qoffscreen for test_gui. Programs linked at the same time share one
# folder, so the lock lets one of them copy at a time.
cmake_minimum_required(VERSION 3.21)

file(LOCK "${LOCK}" GUARD PROCESS TIMEOUT 600)

# Left out: translations (the program has none), the software OpenGL renderer and the Direct3D shader compilers (the
# widgets need none of them), and the PDF image plugin, which would bring Qt6Pdf.dll
set(args --verbose 0 --compiler-runtime --no-translations --no-opengl-sw --no-system-d3d-compiler
         --no-system-dxc-compiler --exclude-plugins qpdf)
if(PLUGINS)
    list(APPEND args --include-plugins "${PLUGINS}")
endif()
execute_process(COMMAND "${WINDEPLOYQT}" ${args} "${PROGRAM}"
                RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "windeployqt could not copy the DLLs that ${PROGRAM} needs:\n${output}")
endif()
