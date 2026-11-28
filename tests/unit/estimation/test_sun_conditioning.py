import numpy as np

from cloversat.config.estimation_params import EstimationParams
from cloversat.datatypes.sample_types import Sample
from cloversat.estimation.sun_conditioning import condition_sun


def test_condition_sun_normalizes_valid_sample() -> None:
    conditioned = condition_sun(
        Sample(value=np.array([2.0, 0.0, 0.0]), t=4.0, valid=True),
        intensity=1.0,
        in_eclipse=False,
        params=EstimationParams(sun_min_intensity=0.5),
    )

    assert conditioned.valid
    assert np.allclose(conditioned.value, [1.0, 0.0, 0.0])
    assert conditioned.t == 4.0


def test_condition_sun_rejects_eclipse() -> None:
    conditioned = condition_sun(
        Sample(value=np.array([1.0, 0.0, 0.0]), t=4.0, valid=True),
        intensity=1.0,
        in_eclipse=True,
        params=EstimationParams(),
    )

    assert not conditioned.valid
