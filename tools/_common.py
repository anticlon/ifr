import os
import subprocess
from typing import Iterable, TypeVar
from colorama import Fore, Style, init as colorama_init
colorama_init(autoreset=True)
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
print("Work In:", ROOT_DIR)
T = TypeVar("T")
K = TypeVar("K")
V = TypeVar("V")


def show_table(datas: "list[tuple]", header: "list[str]"):
    for data in datas:
        assert len(data) == len(header), f"{len(data)} != {len(header)}"
    max_name_length = max(len(item[0]) for item in datas)

    header_format = "{:<" + str(max_name_length + 2) + "}"
    print(header_format.format(header[0]), " / ".join(header[1:]))
    for item in datas:
        name = item[0]
        cols = [
            Fore.GREEN + "√" + Style.RESET_ALL if val else Fore.RED + "×" + Style.RESET_ALL for val in item[1:]
        ]
        row_format = "{:<" + str(max_name_length + 2) + "}"
        print(row_format.format(name), "", "\t".join(cols))


def ui_select(title: str, options: "dict[K,V]", allow_none: "K|None" = None):
    """
    展示一个选择ui, 可以选择一个选项

    Args:
    allow_none: 是否允许没有选择, 如果此参数为非None，则代表允许, 并且在没选择时返回此值

    Returns:
    [K,V]
    """
    keys = {str(k): k for k in options.keys()}
    opt = {str(k): v for k, v in options.items()}

    def try_get():
        print(f"\n{title}\n")
        if allow_none is not None:
            print(f"  {allow_none}) 跳过")
        for key, desc in opt.items():
            print(f"  {key}) {desc}")
        return input("> ")
    while True:
        select = try_get()
        if allow_none is not None and select == str(allow_none):
            return allow_none, None
        if select in opt:
            return keys[select], opt[select]
        print("\n\n选择有误! 如需退出请按Ctrl+C")


def ui_select_multi(title: str, options: "Iterable[T]", ans: "str" = None):
    """
    展示一个选择ui, 可以选择多个选项

    Args:
    options: 所有选项集合

    Returns:
    被选中的选项
    """
    options = list(options)

    def try_get():
        print(f"\n{title} (以空格分割)\n")
        print(f"  0) all")
        for key, desc in enumerate(options):
            print(f"  {key+1}) {desc}")
        if ans:
            print("> ", ans)
            return ans
        return input("> ")
    while True:
        select = try_get()
        try:
            data = [int(v.strip())for v in select.split(" ") if v.strip()]
        except ValueError as e:
            print("无效选项:", e)
            if ans:
                raise RuntimeError(e)
            continue
        is_ok, is_all = True, False
        for d in data:
            if d == 0:
                is_all = True
            if not 0 <= d <= len(options):
                print("无效选项:", d)
                if ans:
                    raise RuntimeError(e)
                is_ok = False
                break
        if is_ok:
            if is_all:
                return options
            return [options[i - 1] for i in data]


def exec_cmd(*cmds: "list[str]", show=None, shell=False, mute=False):
    if not mute:
        if show is None:
            show = " ".join(str(c) for c in cmds)
        print("-" * 20, "执行命令:", show, "-" * 20)
    process = subprocess.Popen(
        " ".join(cmds) if shell else cmds,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        shell=shell)
    while True:
        output = process.stdout.readline()
        if output == '' and process.poll() is not None:
            break
        if output and not mute:
            print(output.strip())
