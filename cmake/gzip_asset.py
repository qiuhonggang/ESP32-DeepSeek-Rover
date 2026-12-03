"""Create the gzip representation served by the embedded HTTP server."""

import gzip
import sys
from pathlib import Path

source, output = map(Path, sys.argv[1:])
output.write_bytes(gzip.compress(source.read_bytes(), compresslevel=9, mtime=0))
