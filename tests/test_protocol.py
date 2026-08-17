import importlib.util
from pathlib import Path


MODULE_PATH = Path(__file__).parents[1] / "bridge" / "vr_bridge.py"
spec = importlib.util.spec_from_file_location("vr_bridge", MODULE_PATH)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_mit_frame_has_eight_bytes_and_valid_range():
    frame = module.pack_mit(0.0, 0.0, 50.0, 1.0, 0.0, joint_idx=0)
    assert len(frame) == 8
    assert all(0 <= byte <= 255 for byte in frame)


def test_mit_frame_clamps_out_of_range_values():
    frame = module.pack_mit(100.0, -100.0, 999.0, -1.0, 999.0, joint_idx=0)
    assert len(frame) == 8
    assert all(0 <= byte <= 255 for byte in frame)
