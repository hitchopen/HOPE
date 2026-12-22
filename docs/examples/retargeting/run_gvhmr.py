"""Launcher: patch torch.load default weights_only=False (trusted local ckpts),
then run tools/demo/demo.py from the GVHMR checkout with forwarded argv."""
import sys, runpy, torch

_orig_load = torch.load
def _patched_load(*a, **k):
    k.setdefault("weights_only", False)
    return _orig_load(*a, **k)
torch.load = _patched_load

# argv[1:] forwarded to demo.py
sys.argv = ["tools/demo/demo.py"] + sys.argv[1:]
runpy.run_path("tools/demo/demo.py", run_name="__main__")
