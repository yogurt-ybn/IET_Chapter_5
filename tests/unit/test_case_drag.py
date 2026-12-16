import json

import numpy as np
import pytest

from iet_ch5.learning.drag import Drag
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


def test_symbolic_drag():
    model = Drag(dict(schema="iet-ch5/drag-v1", D=[0.02, 0.03, 0.0]))
    x = np.array([[1.0, -2.0, 3.0, 10.0]])
    ca = pytest.importorskip("casadi")
    v = ca.SX.sym("v", 4)
    pred = ca.Function("drag", [v], [model.symbolic(v)])
    np.testing.assert_allclose(np.array(pred(x[0])).ravel(), model.predict(x)[0])


def test_fit_from_frozen_training_flights():
    from pathlib import Path

    root = Path("case_studies")
    reference = json.loads((root / "models/drag.json").read_text())
    context = reference["context"]
    samples = [dict(np.load(root / "data" / (k + ".npz"))) for k in context["training_flights"]]
    x, y = [np.vstack([z[k] for z in samples]) for k in ("features", "lab_B")]
    np.testing.assert_allclose(Drag.fit(x, y, context).d, reference["D"], atol=1e-13)
