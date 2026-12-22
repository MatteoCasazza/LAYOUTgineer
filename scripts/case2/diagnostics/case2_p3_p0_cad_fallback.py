"""Compatibility CLI; operational implementation is library owned."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src'))
from thesis.simulation.case2.p3_fallback import *
if __name__ == '__main__':
    worker_main()
