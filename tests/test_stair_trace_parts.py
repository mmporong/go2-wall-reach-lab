import hashlib

import numpy as np
import pytest


def test_restore_prefix_preserves_column_order_and_original_bytes(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend("tools")
    from stair_trace_parts import restore_prefix

    source = tmp_path / "full.npz"
    original = tmp_path / "original.npz"
    recovered = tmp_path / "recovered.npz"
    feet = np.asfortranarray(np.arange(24, dtype=float).reshape(6, 4))
    feet[0, 0] = -0.0
    np.savez_compressed(source, time_s=np.arange(6), feet=feet)
    np.savez_compressed(original, time_s=np.arange(3), feet=np.asfortranarray(feet[:3]))
    expected = hashlib.sha256(original.read_bytes()).hexdigest()

    with pytest.raises(ValueError, match="differs from its independent recording"):
        restore_prefix(source, recovered, 3, "0" * 64)
    assert not recovered.exists()
    restore_prefix(source, recovered, 3, expected)
    assert original.read_bytes() == recovered.read_bytes()
    with pytest.raises(FileExistsError):
        restore_prefix(source, recovered, 3, expected)
