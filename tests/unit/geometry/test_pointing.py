
import numpy as np

from cloversat.geometry.pointing import align
from cloversat.geometry.quaternion import to_rotation_matrix

# Unit vectors along the standard X, Y, and Z axes.
X = np.array([1.0, 0.0, 0.0])
Y = np.array([0.0, 1.0, 0.0])


def test_align(pb, pr, sb, sr, check_secondary=True):
    """
    pb = primary_body: direction attached to satellite
    pr = primary_ref: desired direction in inertial frame
    sb = secondary_body: second satellite direction
    sr = secondary_ref: second desired inertial direction
    """

    # STEP 1: Calculate desired orientation using our align() function.
    # Output q is a quaternion, not a rotation matrix.
    q = align(pb, pr, sb, sr)

    # STEP 2: Convert q back into a rotation matrix.
    # This makes testing easier because we can directly multiply
    # the matrix by vectors to check their alignment.
    C = to_rotation_matrix(q)

    # STEP 3: Verify PRIMARY alignment.
    # C converts inertial coordinates into body coordinates.
    # Therefore, applying C to the desired inertial direction
    # should give the antenna's corresponding body direction.
    assert np.allclose(C @ pr, pb, atol=1e-6)

    # STEP 4: Verify C is a legitimate 3D rotation.
    # A valid rotation preserves lengths and angles.
    # Its transpose multiplied by itself must be identity.
    assert np.allclose(C.T @ C, np.eye(3), atol=1e-6)

    # The determinant must be +1, ruling out reflections.
    assert np.isclose(np.linalg.det(C), 1.0)

    # STEP 5: Verify SECONDARY alignment.
    # Only check when the two pairs of vectors permit
    # exact alignment of both primary and secondary.
    #
    # Degenerate secondary vectors don't define a useful
    # second pointing constraint, so we skip this check.
    if check_secondary:
        assert np.allclose(C @ sr, sb, atol=1e-6)


# TEST 1: IDENTITY (no rotation necessary)
# Both body axes already correspond to the reference axes.
# Expected: The resulting orientation does not change anything.
test_align(X, X, Y, Y)
print("Test 1 passed: Identity")


# TEST 2: 90-DEGREE ROTATION
# Satellite's +X antenna should point toward inertial +Y.
# Satellite's +Y secondary axis should point toward inertial -X.
#
# Both directions can be aligned by one rigid rotation.
# This verifies that align() calculates nontrivial orientations.
test_align(X, Y, Y, -X)
print("Test 2 passed: 90-degree rotation")


# TEST 3: DEGENERATE SECONDARY
# Body primary and secondary are both +X.
# Reference primary and secondary are both +Y.
#
# These secondary vectors provide no additional information.
# Our fallback_secondary() should prevent a failure.
# We only require the primary constraint to remain satisfied.
test_align(X, Y, X, Y, check_secondary=False)
print("Test 3 passed: Degenerate case")


print("All 3 tests passed!")
