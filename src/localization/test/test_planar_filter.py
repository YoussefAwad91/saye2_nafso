import math
import numpy as np
from localization.planar_filter import PlanarFilter


def test_straight_arc_covariance_and_wrap():
    f=PlanarFilter(.15,-.2,0)
    f.predict_to(0)
    f.speed=.25
    f.speed_var=.001
    for i in range(1,101):
        assert f.predict_to(i*.02)
        f.rate_update(.2,1e-5)
    assert f.state[0] > .6 and f.state[1] > -.15
    assert np.allclose(f.P,f.P.T)
    assert np.linalg.eigvalsh(f.P).min() >= -1e-12
    f.state[2]=math.pi-.001
    f.predict_to(2.02)
    assert -math.pi <= f.state[2] <= math.pi


def test_held_speed_covariance_does_not_resample_at_gyro_rate():
    a,b=PlanarFilter(),PlanarFilter()
    for f in (a,b):
        f.predict_to(0)
        f.speed=.25
        f.speed_var=.04
    a.predict_to(.1)
    for i in range(1,11):
        b.predict_to(i*.01)
    assert abs(a.P[0,0]-b.P[0,0]) < 1e-12
    assert abs(a.P[2,2]-b.P[2,2]) < 1e-12


def test_reject_time_bounds_and_bad_updates_without_mutation():
    import pytest
    f=PlanarFilter()
    f.predict_to(0)
    before=f.state.copy()
    assert not f.predict_to(-.01)
    assert not f.predict_to(.6)
    assert f.time==0 and np.array_equal(before,f.state)
    for rate,var in [(float('nan'),1),(1,0),(1,float('inf'))]:
        with pytest.raises(ValueError):
            f.rate_update(rate,var)
