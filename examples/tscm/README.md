# TSCM camera layouts

`TSCM_Calib` and `hscalib_core.tscm.calibrate` have no built-in camera layout: the caller passes
the cameras, the camera pairs that see the board together and the reference camera.

| File | Layout |
| --- | --- |
| `four-camera-ring.json` | Four outward-looking cameras `front`, `right`, `rear`, `left`; each sees the board together with its two neighbours; `front` is the rig frame |

```python
import json
from hscalib_core import tscm
layout = json.load(open('examples/tscm/four-camera-ring.json'))
tscm.calibrate('TSCM_Calib', 'dataset', 'out', **layout, columns=11, rows=8, square_mm=50)
```

The command line equivalent is
`--cameras front,right,rear,left --pairs front:right,right:rear,rear:left,left:front --reference front`.
