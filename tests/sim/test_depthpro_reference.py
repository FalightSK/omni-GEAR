"""Compare calibrated Z samples with independent T701 renders, never sent to the policy."""
import json
import time

import pytest

from control import depthpro
from environments.registry import load_episode

pytestmark = [pytest.mark.sim, pytest.mark.skipif(not depthpro.enabled(), reason="local DepthPro2-B")]


@pytest.mark.parametrize("state", [40, 41])
def test_depthpro_reference_guard(state):
    # Manually selected interior points, exclusively for offline evaluation.
    sim = load_episode("t701", "t701_sort_pads", seed=1, init_state_index=state, depth_images=True).backend
    try:
        obs = sim.observe()
        cameras = sim.camera_parameters()
        for camera, target, surface in [
            ("robot1_eye_in_hand", [300, 290], [410, 290]),
            ("birdview", [320, 285], [320, 350]),
        ]:
            start = time.monotonic()
            prediction = depthpro.predict(obs.frames[camera], cameras[camera])
            duration = time.monotonic() - start
            args = obs, cameras, "robot1", camera, target, surface
            estimate = depthpro.sample_gap(*args)
            # Only the independent test reads the depth buffer, after making the prediction.
            sim._ensure_depth_seg(camera)
            reference = sim._last_depth[camera]
            with pytest.MonkeyPatch.context() as override:
                override.setattr(depthpro, "predict", lambda *_, ref=reference: ref)
                expected = depthpro.sample_gap(*args)
            assert expected["kind"] == "estimated_z_gap", expected
            x, y = target
            print(json.dumps(dict(state=state, camera=camera, seconds=round(duration, 3),
                                  raw_mm=round(float(prediction[y, x])*1000, 1),
                                  reference_mm=round(float(reference[y, x])*1000, 1),
                                  expected=expected["gap_mm"], result=estimate)))
            if estimate["kind"] == "unavailable":
                assert estimate["reason"] in ("surface_depth_mismatch", "unstable_depth")
            else:
                assert estimate["gap_mm"] == pytest.approx(expected["gap_mm"], abs=10)
    finally:
        sim.close()
