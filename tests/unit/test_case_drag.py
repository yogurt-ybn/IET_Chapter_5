import json

import numpy as np
import pytest

from iet_ch5.controllers.nmpc.drag import Drag
from iet_ch5.learning.gp import sha256


def test_drag_is_passive_and_hash_checked(tmp_path):
    path = tmp_path / "drag.json"
    path.write_text(json.dumps(dict(schema="iet-ch5/drag-v1", D=[0.02, 0.03, 0.0])))
    model = Drag.load(path, sha256(path))
    x = np.array([[1.0, -2.0, 3.0, 10.0], [-2.0, 1.0, 2.0, 12.0]])
    assert np.all(np.sum(model.predict(x) * x[:, :3], axis=1) <= 0.0)
    with pytest.raises(ValueError):
        Drag.load(path, "0" * 64)
    with pytest.raises(ValueError):
        Drag(dict(schema="iet-ch5/drag-v1", D=[-1.0, 0.0, 0.0]))
    ca = pytest.importorskip("casadi")
    v = ca.SX.sym("v", 4)
    pred = ca.Function("drag", [v], [model.symbolic(v)])
    np.testing.assert_allclose(np.array(pred(x[0])).ravel(), model.predict(x)[0])
