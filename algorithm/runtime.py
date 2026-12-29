"""Portable, simulator-independent policy loader."""
import importlib.util
from pathlib import Path
def load_policy(path, config=None):
    spec = importlib.util.spec_from_file_location("qj_local_policy", Path(path).resolve())
    if spec is None or spec.loader is None:
        raise ValueError("Policy path invalid")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Policy(config=config) if config is not None else module.Policy()
