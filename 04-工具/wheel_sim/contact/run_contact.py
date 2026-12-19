"""Run and verify the offline model. No firmware, serial or CAN access."""
from pathlib import Path
from runtime import use_project_env
import runpy

ROOT=Path(__file__).resolve().parent
if __name__=='__main__':
    use_project_env()
    try:
        import mujoco
        import numpy
        import matplotlib
    except ImportError as exc:
        raise SystemExit(f'{exc}\nInstall requirements with python -m pip install --index-url https://pypi.org/simple/ -r "{ROOT / "requirements.txt"}"')
    print(f'MuJoCo {mujoco.__version__}, NumPy {numpy.__version__}',flush=True)
    for stage in ['bench.py','verify.py','plot.py']:
        runpy.run_path(str(ROOT/stage),run_name='__main__')
