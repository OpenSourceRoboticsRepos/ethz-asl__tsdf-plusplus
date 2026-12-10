#!/usr/bin/env python3
"""Python-3 / modern-SciPy fixes for the cloned mask_rcnn_ros (applied in the image only).

* implicit relative imports (Python 2) -> absolute `mask_rcnn_ros.*` imports
* scipy.misc.imresize (removed in SciPy 1.3) -> PIL-based drop-in with the same bytescale semantics
* np.asscalar (removed in NumPy 1.23) -> .item()
* `#!/usr/bin/env python` -> python3 (Noetic has no `python`)
"""
import re
import sys
from pathlib import Path

root = Path(sys.argv[1])
pkg = root / "src" / "mask_rcnn_ros"

IMRESIZE = '''
# --- OSRR replication: scipy.misc.imresize was removed in SciPy 1.3 ---
def _osrr_imresize(arr, size, interp='bilinear', mode=None):
    from PIL import Image
    a = np.asarray(arr)
    if a.dtype != np.uint8:  # scipy.misc.bytescale semantics
        lo, hi = float(a.min()), float(a.max())
        rng = (hi - lo) if hi > lo else 1.0
        a = ((a.astype(np.float64) - lo) * 255.0 / rng + 0.4999).clip(0, 255).astype(np.uint8)
    if np.isscalar(size):
        size = (int(a.shape[0] * size), int(a.shape[1] * size)) if isinstance(size, float) \\
            else (int(a.shape[0] * size / 100.0), int(a.shape[1] * size / 100.0))
    resample = {'nearest': Image.NEAREST, 'bilinear': Image.BILINEAR,
                'bicubic': Image.BICUBIC, 'cubic': Image.BICUBIC}[interp]
    im = Image.fromarray(a).resize((int(size[1]), int(size[0])), resample=resample)
    return np.array(im)
scipy.misc.imresize = _osrr_imresize
'''

for f in pkg.glob("*.py"):
    s = f.read_text()
    s0 = s
    s = re.sub(r"^from config import Config", "from mask_rcnn_ros.config import Config", s, flags=re.M)
    s = re.sub(r"^import utils$", "from mask_rcnn_ros import utils", s, flags=re.M)
    s = re.sub(r"^import model as modellib$", "from mask_rcnn_ros import model as modellib", s, flags=re.M)
    if f.name == "utils.py":
        s = s.replace("import scipy.misc\n", "import scipy.misc\n" + IMRESIZE, 1)
    if s != s0:
        f.write_text(s)
        print("patched", f)

node = root / "scripts" / "mask_rcnn_node.py"
s = node.read_text()
s = s.replace("#!/usr/bin/env python\n", "#!/usr/bin/env python3\n", 1)
s = re.sub(r"np\.asscalar\(([^)]*)\)", r"int(\1)", s)
node.write_text(s)
print("patched", node)
