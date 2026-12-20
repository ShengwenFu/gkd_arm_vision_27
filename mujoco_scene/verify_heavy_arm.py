"""Compare both assembly engines on identical head-camera pixels and commanded paths."""

from itertools import product

import numpy as np

from arm_scene import ArmScene, scene_options
from assembly import Assembly
from heavy_backend import NativeAssembly, NativeVision, assembly_task
from simulation import Vision


def compare():
    game = ArmScene()
    with NativeVision(game) as vision:
        native = assembly_task(vision)
        assert isinstance(native, NativeAssembly)
        reference = Assembly(game, vision.K)
        assert game.arm.advance_reference is None
        options = scene_options()
        errors = []
        for placement in [(0, 0, 0), *product((-50, 50), (-16, 14), (-9, 9))]:
            native.reset(placement)
            assert game.arm.advance_reference == native.backend.advance_reference
            rgb = vision.render(options=options)
            pose = native.measure(vision.detect(rgb))
            other = reference.measure(Vision.detect(vision, rgb))
            distance = np.linalg.norm(pose[0] - other[0]) * 1000
            angle = abs(np.rad2deg(pose[1] - other[1]))
            # The Python wheel and system C++ OpenCV may use different corner refinements.
            assert distance < 0.25 and angle < 0.1, (placement, distance, angle)
            durations = native.backend.plan(*pose)
            reference.plan(*pose)
            np.testing.assert_allclose(durations, reference.durations)
            worst = 0.0
            for stage, u in product(range(2, 9), np.linspace(0, 1, 21)):
                q = native.backend.sample(stage, u, pose)
                other_q = reference.command(stage, u)
                worst = max(worst, np.max(np.abs(q - other_q)))
            assert worst < 1e-10, (placement, worst)
            errors.append([distance, angle, worst])
        print("9 poses, 1323 samples. Peak difference (mm, deg, rad)", np.max(errors, axis=0))


if __name__ == "__main__":
    compare()
