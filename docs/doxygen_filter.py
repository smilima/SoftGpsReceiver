"""Doxygen input filter (docs/Doxyfile, FILTER_PATTERNS): gives each program's main() a name of its own.

The project has one main() per program: the GUI (src/main.cpp), gnss_cli and each test program. Doxygen records a
function's calls by its name, so it would merge every main()'s calls into one call graph. This filter renames main()
in the copy of a file that Doxygen reads (the file itself is not changed): src/cli/main_cli.cpp's becomes
main_gnss_cli(), tests/test_gui.cpp's becomes main_test_gui(), and so on. src/main.cpp keeps main().

usage (by Doxygen): python doxygen_filter.py <source file>   -> the filtered text on standard output
"""
import pathlib
import re
import sys

path = pathlib.Path(sys.argv[1])
data = path.read_bytes()
if path.name != "main.cpp":
    program = {"main_cli": "gnss_cli"}.get(path.stem, path.stem)
    data = re.sub(rb"\bint main\(", b"int main_" + program.encode() + b"(", data)
sys.stdout.buffer.write(data)
