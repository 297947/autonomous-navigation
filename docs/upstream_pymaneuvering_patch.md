# Audited pymaneuvering MMG wake-fraction correction

## Scope

This project pins nikpau/pymaneuvering v2.0.1 at commit
`fa732c558b6d2cbfced5583c60969140bfe4a630`. A source comparison against
Yasukawa & Yoshimura (2015), Eq. (16), found a parenthesis mismatch in the
C1/C2 wake-fraction expression in `pymaneuvering/mmg/dynamics.py`.

Reference:
- Yasukawa, H. and Yoshimura, Y. (2015), *Introduction of MMG standard method for ship maneuvering predictions*, Journal of Marine Science and Technology 20, 37–52. https://doi.org/10.1007/s00773-014-0293-y
- The same equation is reproduced in the open-access KVLCC2 study: https://www.mdpi.com/2077-1312/10/7/993/xml

## Equation

The published expression is:

[
\frac{1-w_P}{1-w_{P0}}
=
1+\left(1-e^{-C_1|\beta_P|}\right)(C_2-1)
]

Therefore:

[
w_P =
1-(1-w_{P0})
\left[
1+\left(1-e^{-C_1|\beta_P|}\right)(C_2-1)
\right]
]

The upstream v2.0.1 expression was:

`tmp = 1 - exp(-C1 * abs(beta_P)) * (C2 - 1)`

It should be:

`tmp = (1 - exp(-C1 * abs(beta_P))) * (C2 - 1)`

## Why the parentheses matter

At straight-ahead motion, `beta_P=0`, so the published equation requires
`w_P=w_P0`. For the KVLCC2 preset `w_P0=0.35):

| C2 | Published equation at beta_P=0 | Upstream v2.0.1 expression |
|---:|---:|---:|
| 1.6 | 0.35 | 0.09 |
| 1.1 | 0.35 | -0.235 |

The upstream expression therefore violates the straight-ahead wake-fraction invariant and can produce a negative wake fraction for the negative-beta branch. This affects propeller advance ratio, thrust coefficient and surge force, and can contaminate the initial self-propulsion balance and subsequent turning/zig-zag response.

## Patch implementation

The repository does not modify the public upstream Git repository. Instead, it carries an exact, version-pinned local patch:

- Patch ID: `pymaneuvering-2.0.1-mmg-wake-fraction-parentheses-fix`
- Unified diff: `patches/pymaneuvering/0001-fix-wake-fraction-parentheses.patch`
- Implementation: `src/shipnav/ship_model/upstream_patches.py`
- Manual command: `python scripts/apply_upstream_patches.py`

The Pymaneuvering adapter applies the patch before importing the upstream MMG module. Both real-backend GitHub Actions workflows also apply it explicitly before running tests or simulations. The patch is idempotent and fails closed if the package version or exact source expression differs from the audited v2.0.1 source.

All benchmark results generated before this patch are historical pre-patch results. They must not be mixed with post-patch results in the same validation table.
