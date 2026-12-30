"""仅供电脑仿真使用。在临时目录编译，旧 DLL 可继续服务正在运行的会话。"""

from functools import lru_cache
import ctypes
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

CORE = Path(__file__).resolve().parents[1] / "algorithm"
APP = CORE.parent / "board" / "project" / "code"
SOURCES = sorted(p for root in (CORE, APP) for p in root.glob("*.[ch]"))
EXPORTS = ["car_defaults", "qj_init", "qj_reset", "qj_step", "qj_context_bytes", "qj_output_bytes"]


def run(command, directory):
    process = subprocess.run(
        command, cwd=directory, stdout=subprocess.PIPE, stderr=subprocess.STDOUT
    )
    if process.returncode:
        raise RuntimeError(process.stdout.decode(errors="replace")[:3000])


def build_windows_clang(directory, sources, output):
    # 本机嵌入式工具附带的 Clang 没有 Windows SDK，直接链接系统 UCRT。
    clang = shutil.which("clang") or next(
        Path("C:/Infineon").glob("AURIX-Studio-*/winIDEA/clang.exe"), None
    )
    linker = shutil.which("lld-link")
    if not clang or not linker:
        raise RuntimeError("请将 MinGW-w64 gcc 或 x64 Clang 与 lld-link 加入 PATH")
    functions = ["sinf", "cosf", "atanf", "tanf", "sqrtf"]
    headers = "".join(f"float {name}(float);\n" for name in functions)
    (directory / "math.h").write_text(
        headers + "#define fabsf __builtin_fabsf\nfloat atan2f(float,float);\n"
    )
    (directory / "stdlib.h").write_text("int abs(int);\n")
    imports = functions + ["atan2f", "abs", "memcpy", "memset"]
    (directory / "ucrt.def").write_text("LIBRARY ucrtbase.dll\nEXPORTS\n" + "\n".join(imports))
    run([linker, "/lib", "/def:ucrt.def", "/machine:x64", "/out:ucrt.lib"], directory)
    run(
        [
            clang,
            "--target=x86_64-pc-windows-msvc",
            "-ffreestanding",
            "-std=c99",
            "-O2",
            "-I.",
            "-c",
            *sources,
        ],
        directory,
    )
    objects = [p.name for p in directory.iterdir() if p.suffix in (".obj", ".o")]
    run(
        [
            linker,
            "/dll",
            "/noentry",
            "/machine:x64",
            "/out:" + output,
            *("/export:" + name for name in EXPORTS),
            *objects,
            "ucrt.lib",
        ],
        directory,
    )


@lru_cache(maxsize=1)
def load_library():
    # 每次点击更新都会重新导入本模块。会话重置只新建控制状态。
    directory = Path(tempfile.mkdtemp(prefix="qj27-"))
    if len({p.name.lower() for p in SOURCES}) != len(SOURCES):
        raise ValueError("algorithm 和 project/code 中有同名源文件")
    for path in SOURCES:
        shutil.copyfile(path, directory / path.name)
    sources = [p.name for p in SOURCES if p.suffix == ".c"] + ["host.c"]
    windows = sys.platform == "win32"
    output = "qj.dll" if windows else "libqj.so"
    compiler = shutil.which("gcc") if windows else shutil.which("cc")
    shim = '#include "qj.h"\nint qj_context_bytes(void){return sizeof(QjCar);}\n'
    shim += "int qj_output_bytes(void){return sizeof(QjOutput);}\n"
    if windows and not compiler:
        shim += "int _fltused = 0;\n"
    (directory / "host.c").write_text(shim)
    try:
        if windows and not compiler:
            build_windows_clang(directory, sources, output)
        else:
            run(
                [
                    compiler,
                    "-std=c99",
                    "-O2",
                    "-shared",
                    "-fPIC",
                    *sources,
                    "-lm",
                    "-o",
                    output,
                ],
                directory,
            )
        return ctypes.CDLL(str(directory / output))
    finally:
        # Windows 在进程退出前锁住已加载的 DLL。
        shutil.rmtree(directory, ignore_errors=True)
