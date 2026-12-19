"""Host test. No access to the robot."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

here=Path(__file__).resolve().parent
fw=here.parents[1]/"03-固件工程"
gcc=os.environ.get("CC") or shutil.which("gcc") or r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe"
with tempfile.TemporaryDirectory() as tmp:
    env=os.environ.copy()
    env.update(TMP=tmp,TEMP=tmp,TMPDIR=tmp)
    env["PATH"]=str(Path(gcc).parent)+os.pathsep+env["PATH"]
    for f in [*(fw/"Leg_Readback"/"User").glob("*.[ch]"),*here.glob("*.h"),
              here/"readback_mock.c",fw/"Stand_Balance"/"User"/"main.h"]:
        shutil.copy(f,tmp)
    for f in ("Bsp/ws2812.c","Bsp/ws2812.h","Core/Inc/demo_config.h"):
        shutil.copy(fw/"battery-ws2812-demo"/f,tmp)
    subprocess.run([gcc,"-std=c99","-Wall","-Wextra","-Werror","-O2","-I.",
                    "readback_mock.c","-o","verify.exe","-lm"],cwd=tmp,check=True,env=env)
    subprocess.run([str(Path(tmp)/"verify.exe")],cwd=tmp,check=True,env=env)
