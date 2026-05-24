import subprocess
import inspect
import os
import re
import sys
import shutil
from typing import Callable

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def color_print(*args, color=None, **kwargs):
    COLOR_CODES = {
        'red': '\033[91m',
        'green': '\033[92m',
        'blue': '\033[94m',
        'reset': '\033[0m'
    }
    if sys.stdout.isatty() and color in COLOR_CODES:
        # 打印带颜色的文本
        print(f"{COLOR_CODES[color]}{' '.join(map(str, args))}{COLOR_CODES['reset']}", **kwargs)
    else:
        # 打印普通文本
        print(*args, **kwargs)


def findWs(work):
    _work = os.path.abspath(work)
    assert os.path.exists(_work), "未找到路径: " + work
    path_parts = os.path.relpath(_work, ROOT).split(os.sep)
    # 确保第一级目录是符合ws-.*?模式
    assert len(path_parts) > 0 and re.match(r'^ws-.*?$', path_parts[0]), "非工作目录: " + sys.argv[1]
    # 构造root/ws-.*?的绝对路径
    ws = os.path.join(ROOT, path_parts[0])
    assert os.path.isdir(ws), "工作目录不存在: " + ws
    return ws


class Works:
    ACT_CONTINUE = 0
    ACT_STOP = 1

    def run_cmd(self, *args: str):
        """运行shell命令, 并将内容直接输出到stderr和stdout上, 返回命令的返回码"""
        args = ' '.join(args)
        color_print("$", args, color="green")
        result = subprocess.run(args, shell=True, cwd=self.ws)
        return result.returncode

    def __init__(self, ws, args: "list[str]") -> None:
        self.shared = {}
        self.ws = ws
        self.work: "list[tuple[int,Callable]]" = []
        self.funcs: "list[tuple[int,str,Callable,list[tuple[str,bool]],list[str],str]]" = []
        self.register(999, "help", self.help, ["h", "?"], desc="显示此帮助")
        self.register(100, "graph", self.graph, desc="生成包的依赖拓扑图")
        self.register(3, "clear", self.clear, desc="清除构建缓存")
        self.register(1.9, "workers", self.workers, desc="构建线程, 默认16")
        self.register(1.9, "no_build", self.no_build, desc="跳过构建步骤")
        self.register(1.9, "DEBUG", self.debug, desc="debug模式构建")
        self.register(1.9, "no_detail", self.no_detail, desc="不显示详细日志")
        self.register(1.9, "BUILD_TYPE", self.build_type, ["t"], desc="指定构建模式")
        self.register(1.2, "pSkip", self.pskip, desc="跳过指定包, 可以使用逗号分割")
        self.register(1.3, "pSelect", self.pselect, desc="选定指定包, 可以使用逗号分割")
        self.register(1.2, "pSkipRe", self.pskip_regex, desc="跳过指定包, 正则表达式")
        self.register(1.3, "pSelectRe", self.pselect_regex, desc="选定指定包, 正则表达式")
        self.register(1.1, "pStart", self.pstart, desc="拓扑排序后从此包开始构建\n例如: 设定ifr_common, 则构建其本身及依赖他的所有")
        self.register(1.1, "pEnd", self.pend, desc="拓扑排序后构建到此包为止\n例如: 设定rm_aim_launch, 则构建他所需的所有及其本身")
        self.register(-1, "test", self.test, "ut", desc="构建后执行单元测试")

        self.parse(args)
        self.work.append((0, self.build))

        for _, w in sorted(self.work, key=lambda x: -x[0]):
            if w() == self.ACT_STOP:
                break

    def build(self):
        if not self.shared.get("build", True):
            return
        workers = self.shared.get("workers", 9)
        cmds = ["colcon", "build", '--symlink-install']
        log_lvl = self.shared.get("log_lvl", "--event-handlers console_direct+")
        if log_lvl:
            cmds.append(log_lvl)
        build_type = self.shared.get("BUILD_TYPE", "Release")
        cmds.append('--cmake-args')
        cmds.append('-DCMAKE_BUILD_TYPE=' + build_type)
        cmds.append(f'-DCMAKE_CXX_FLAGS_RELEASE="-flto={workers} -O3"')
        cmds.append(f'-DCMAKE_C_FLAGS_RELEASE="-flto={workers} -O3"')
        cmds.append('-DCMAKE_CXX_FLAGS_DEBUG="-O0"')
        cmds.append('-DCMAKE_C_FLAGS_DEBUG="-O0"')
        cmds.append('-DCMAKE_EXPORT_COMPILE_COMMANDS=ON')

        for f, t in [
            ("pskip", "--packages-skip"),
            ("pselect", "--packages-select"),
            ("pskip_regex", "--packages-skip-regex"),
            ("pselect_regex", "--packages-select-regex"),
            ("pstart", "--packages-start"),
            ("pend", "--packages-up-to"),
        ]:
            f = self.shared.get(f, None)
            if isinstance(f, (list, tuple, set)):
                f = " ".join(f'"{x}"'for x in f)
            elif isinstance(f, str):
                f = f'"{f}"'
            if f is not None:
                cmds.append(f'{t} {f}')
        cmds.append(f"--parallel-workers {workers}")
        self.run_cmd(*cmds)

    def help(self):
        funcs = sorted(self.funcs, key=lambda x: (-x[0], x[1]))
        s = f"{sys.executable} {__file__} {self.ws} "
        s += " ".join(
            " ".join([f"[--{name}"] + [
                f"({n})" if d else f"<{n}>"
                for n, d in args
            ]) + ']'
            for _, name, _, args, _, _ in funcs
        )
        s += '\n'
        max_len_name = max(len(s[1]) for s in self.funcs) + 2
        lst_lvl = None
        for lvl, name, _, _, alias, desc in funcs:
            if int(lvl) != lst_lvl:
                lst_lvl = int(lvl)
                s += '\n'
            name = name + ' ' * (max_len_name - len(name))
            desc = desc.split('\n')
            s += f"  --{name}{desc[0]}\n"
            for d in desc[1:]:
                s += ' ' * (4 + max_len_name) + d + '\n'
            if alias:
                alias = ", ".join(f"-{a}" for a in alias)
                s += f"   {alias}\n"
        print(s)
        return self.ACT_STOP

    def clear(self,):
        color_print('!' * 10, "正在删除缓存", '!' * 10, color="red")
        for dir in ("build", "install", "log"):
            dir = os.path.join(self.ws, dir)
            if not os.path.exists(dir):
                continue
            print("rm", dir)
            shutil.rmtree(dir)

    def workers(self, n): self.shared["workers"] = int(n)

    def test(self,):
        color_print("Start Unit Test", color="blue")
        self.run_cmd("colcon", "test")
        self.run_cmd("colcon", "test-result", "--verbose")

    def no_build(self,): self.shared["build"] = False
    def debug(self,): self.build_type("debug")
    def no_detail(self,): self.shared["log_lvl"] = ""

    def build_type(self, type: "str"):
        type = type.lower()
        types = ["Release", "Debug", "MinSizeRel", "RelWithDebInfo"]
        for t in types:
            if type == t.lower():
                type = t
        assert type in types, f"未知的构件类型 {type}, 需要: {types}"
        self.shared["BUILD_TYPE"] = type

    def pskip(self, pkgs: "str"):
        skips: "list[str]" = self.shared.get("pskip", [])
        skips += pkgs.split(",")
        self.shared["pskip"] = skips

    def pselect(self, pkgs: "str"):
        skips: "list[str]" = self.shared.get("pselect", [])
        skips += pkgs.split(",")
        self.shared["pselect"] = skips

    def pskip_regex(self, regex: "str"):
        self.shared["pskip_regex"] = regex

    def pselect_regex(self, regex: "str"):
        self.shared["pselect_regex"] = regex

    def pstart(self, pkg: "str"):
        self.shared["pstart"] = pkg

    def pend(self, pkg: "str"):
        self.shared["pend"] = pkg

    def graph(self, name=None):
        if not name:
            name = os.path.join(self.ws, "pkg-topo-graph.png")
        name = os.path.abspath(name)
        self.run_cmd("colcon graph --dot | dot -Tpng -o", name)
        return self.ACT_STOP

    def register(self, lvl: "int", name: "str", func: "Callable",
                 alias: "None|str|list[str]" = None, desc: "None|str" = None):
        """
        注册方法
        :Args:
            lvl: 执行优先级, 0为build阶段
            name: 方法名称
            func: 方法函数
            alias: 方法别称
            desc: 方法描述
        """
        sig = inspect.signature(func)
        args = [(param.name, param.default is not inspect.Parameter.empty) for param in sig.parameters.values()]

        self.funcs.append((
            lvl, name.lower(), func, args, [a.lower() for a in alias] if alias else tuple(), desc if desc else name
        ))

    def parse(self, args: "list[str]"):
        while len(args):
            func = args.pop(0)
            ftype = 2 if func.startswith("--") else (1 if func.startswith("-") else 0)
            assert ftype, f"Invalid function identifier: {func}"

            func_name = func[ftype:].lower()

            matched_func = None
            for lvl, name, func_callable, func_args, alias, desc in self.funcs:
                if (ftype == 2 and func_name == name) or (ftype == 1 and func_name in alias):
                    matched_func = (name, func_callable, func_args, lvl)
                    break
            assert matched_func, f"Function '{func}' not found."

            func_name, func_callable, func_args, lvl = matched_func
            named_args: "dict[str,str]" = {}

            for arg_name, _ in func_args:
                if len(args) == 0:
                    break
                if '=' in args[0]:
                    break
                named_args[arg_name] = args.pop(0)
            while len(args) > 0 and '=' in args[0]:
                key, value = args.pop(0).split('=', 1)
                named_args[key] = value
            for arg_name, has_default in func_args:
                assert has_default or arg_name in named_args, f"Missing required argument: '{arg_name}' for Function '{func}"

            self.work.append((lvl, lambda f=func_callable, kwargs=named_args: f(**kwargs)))


def main():
    try:
        ws = findWs(sys.argv[1])
    except BaseException:
        ws = findWs(os.getcwd())
    print("WorkSpace:", ws)

    args = Works(ws, sys.argv[2:])


assert __name__ == "__main__", f"import {__file__} are nto allowed"
main()
