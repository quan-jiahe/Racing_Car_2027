"""Reload trusted local driving code while the bridge holds its session lock."""
import copy
import importlib
import importlib.machinery as loaders
import importlib.util
import json
from pathlib import Path
import sys
import traceback

SIM = Path(__file__).resolve().parent
ROOT = SIM.parent


class FreshSource(loaders.SourceFileLoader):
    def get_code(self, fullname):
        # An equal-length edit in the same second can otherwise reuse stale bytecode.
        return self.source_to_code(self.get_data(self.path), self.path)


class PolicyRuntime:
    def __init__(self, entry, config=None):
        self.entry = Path(entry).resolve()
        self.config_path = Path(config).resolve() if config else None
        self.version = 0
        self.modules = set()
        self.info = {}
        self.factory = None
        if str(self.entry.parent) not in sys.path:
            sys.path.insert(0, str(self.entry.parent))

    def local(self, path):
        return (path.parent in (self.entry.parent, ROOT)
                or path.is_relative_to(SIM)
                or (self.entry.parent != ROOT and path.is_relative_to(self.entry.parent)))

    def find_spec(self, fullname, path=None, target=None):
        spec = loaders.PathFinder.find_spec(fullname, path)
        if spec and isinstance(spec.loader, loaders.SourceFileLoader) and self.local(Path(spec.origin)):
            spec.loader = FreshSource(fullname, spec.origin)
            self.modules.add(fullname)
            return spec
        return None

    def _candidate(self, check):
        name = 'qj_local_policy'
        spec = importlib.util.spec_from_file_location(name, self.entry,
                                                      loader=FreshSource(name, str(self.entry)))
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        self.modules.add(name)
        spec.loader.exec_module(module)
        cls = module.Policy
        path = self.config_path
        if path is None and cls.__module__ == 'simulator.native':
            path = SIM / 'calibration.json'
        config = None
        if path:
            try:
                config = json.loads(path.read_text(encoding='utf-8-sig'))
            except ValueError as e:
                raise ValueError(f'{path.name} · {e}') from e
            if not isinstance(config, dict):
                raise ValueError(f'{path.name} 需要 JSON 对象')

        def create():
            return cls(config=copy.deepcopy(config)) if config is not None else cls()

        candidate = create()
        if not callable(getattr(candidate, 'step', None)):
            raise TypeError('Policy.step 未定义')
        calibration = getattr(candidate, 'config', config)
        if check:
            check(candidate, calibration or {})
            candidate = create()  # Never carry smoke-test state into a run.
        files = {Path(sys.modules[n].__file__).resolve() for n in self.modules}
        files.update(getattr(candidate, 'sources', ()))
        if path:
            files.add(path)
        info = dict(status='ok', input='pixels + relative sensors only',
                    policy=cls.__module__+'.'+cls.__name__, calibration=calibration,
                    version=self.version+1, entry=self.entry.name,
                    directory=str(ROOT if self.entry.parent == SIM else self.entry.parent),
                    files=sorted(str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p) for p in files))
        if cls.__module__ == "simulator.native":
            info["board"] = candidate.board
        json.dumps(info, allow_nan=False)
        return create, candidate, info

    def reload(self, check=None):
        # 每次更新都重载编译器模块，重新枚举源文件并清除上次的动态库缓存。
        self.modules.update(n for n in ('simulator.native', 'simulator.build_native') if n in sys.modules)
        old = {n: sys.modules.pop(n) for n in self.modules if n in sys.modules}
        self.modules = set()
        importlib.invalidate_caches()
        sys.meta_path.insert(0, self)
        try:
            create, candidate, info = self._candidate(check)
        except (Exception, SystemExit) as e:
            for n in self.modules:
                sys.modules.pop(n, None)
            sys.modules.update(old)
            self.modules = set(old)
            frames = traceback.extract_tb(e.__traceback__)
            location = next((f'{Path(f.filename).name}:{f.lineno} · ' for f in reversed(frames)
                             if self.local(Path(f.filename)) and f.filename != __file__), '')
            if isinstance(e, SyntaxError):
                location = ''
            raise ValueError(f'{location}{type(e).__name__} · {e}') from e
        finally:
            sys.meta_path.remove(self)
        self.factory, self.info, self.version = create, info, info['version']
        return candidate
