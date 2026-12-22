"""Compatibility CLI for the library-owned CAD worker."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src'))
from thesis.simulation.case2.cad_worker import cad_inputs, digest, main, ROOT, CAD
if __name__ == '__main__':
    main()
