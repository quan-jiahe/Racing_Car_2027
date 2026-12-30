"""核对 IAR 文件引用，以 ARM GCC 编译两个核的用户代码，不代替 IAR 链接。"""
from pathlib import Path
import subprocess
import tempfile
from xml.etree import ElementTree as ET

BOARD = Path(__file__).resolve().parent
PROJECT = BOARD / "project"


def check(core, out):
    name = f"cyt4bb7_cm_7_{core}"
    project = PROJECT / "iar/project_config" / (name + ".ewp")
    tree = ET.parse(project)

    def path(ref):
        return (project.parent / ref.replace("\\", "/").removeprefix("$PROJ_DIR$/")).resolve()

    def values(key):
        return [x.text for x in tree.findall(f'.//option[name="{key}"]/state')]

    files = {path(x.text) for x in tree.findall(".//file/name")}
    for file in files:
        if not file.is_file():
            raise FileNotFoundError(file)
    if core == 0:
        for directory in [BOARD.parent / "algorithm", PROJECT / "code"]:
            for file in directory.glob("*.c"):
                if file not in files:
                    raise ValueError(f"IAR 主核工程没有包含 {file.name}")
    flags = ["-std=c99", "-O2", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16",
             "-mfloat-abi=hard", "-Werror=implicit-function-declaration"]
    flags.extend("-D"+v for v in values("CCDefines"))
    flags.extend("-I"+str(path(v)) for v in values("CCIncludePath2") if v.startswith("$PROJ_DIR$"))
    sources = [p for p in files if p.suffix == ".c" and p.parent == PROJECT/"user"]
    subprocess.run(["arm-none-eabi-gcc", *flags, "-c", *sources], cwd=out, check=True)
    if core == 0:
        subprocess.run(["arm-none-eabi-gcc", *flags, "-DCAR_DRIVE_ENABLED=1", "-DCAR_USE_IMU660RA=1",
                        "-DCAR_USE_MT9V03X=1", "-c", PROJECT/"user/car_board.c",
                        "-o", "peripheral_check.o"], cwd=out, check=True)
    print(f"{name} OK ({len(files)} files)")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as out:
        check(0, out)
        check(1, out)
