"""
Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License. All rights reserved.
"""

import pytest

from projectairsim.utils import geo_to_ned_coordinates

pytestmark = pytest.mark.offline


# The expected north and east are from another library, pymap3d. The world of the
# simulator is flat, so its heights are the same everywhere.
@pytest.mark.parametrize(
    "home, place, expected",
    [
        ((53.46, 9.97, 30), (53.46, 9.97, 130), (0, 0, -100)),
        ((53.46, 9.97, 30), (53.53, 10.05, 130), (7793.822, 5305.082, -100)),
        ((-33.0, 151.0, 20), (-33.02, 151.03, 500), (-2218.667, 2803.183, -480)),
    ],
)
def test_geo_to_ned_coordinates(home, place, expected):
    home_geo_point = dict(zip(("latitude", "longitude", "altitude"), home))
    assert geo_to_ned_coordinates(home_geo_point, place) == pytest.approx(
        expected, abs=0.01
    )
