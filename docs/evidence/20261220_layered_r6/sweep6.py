"""Use the inherited scalar / batch / normal cross-check with only the fixture config changed."""
from pathlib import Path
import sys
import sweeps
from unittest.mock import patch

def load_variant(path):
    return original(path.with_name('layered-r6.json'))

original=sweeps.load
if __name__=='__main__':
    with patch.object(sweeps,'load',load_variant):
        sweeps.main(Path(sys.argv[1]))
