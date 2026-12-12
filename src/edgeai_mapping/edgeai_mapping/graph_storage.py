"""Short-lived local storage for SLAM Toolbox's binary graph reader."""
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory


def stage_graph(source):
    # C++ filebuf may issue large reads on a Windows/9p mount. Copy in small
    # chunks, then deserialize from native temporary storage on the robot host.
    temporary=TemporaryDirectory(prefix='edgeai-slam-graph-')
    destination=Path(temporary.name)/'graph'
    try:
        for suffix in ('.posegraph','.data'):
            with Path(str(source)+suffix).open('rb') as incoming, Path(str(destination)+suffix).open('wb') as output:
                shutil.copyfileobj(incoming,output,length=16*1024)
    except Exception:
        temporary.cleanup()
        raise
    return temporary,destination
