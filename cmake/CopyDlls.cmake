# Run by the build: cmake -DSRC=<folder> -DDEST=<folder> -P CopyDlls.cmake
# Copies every DLL in SRC into DEST, leaving those that are already the same alone. SRC may be missing or empty, as the
# drivers are optional (see gnss_copy_dlls in CMakeLists.txt).
cmake_minimum_required(VERSION 3.21)

file(GLOB dlls "${SRC}/*.dll")
if(dlls)
    file(MAKE_DIRECTORY "${DEST}")
endif()
foreach(dll IN LISTS dlls)
    get_filename_component(name "${dll}" NAME)
    file(COPY_FILE "${dll}" "${DEST}/${name}" ONLY_IF_DIFFERENT)
endforeach()
