#pragma once

#include <cmath>

namespace edgeneuro {

// Decodes an accelerometer reading relative to wherever the sensor's REST
// reading actually is, instead of with a fixed-frame Euler formula such as
// pitch = atan2(-accel_x, sqrt(accel_y^2+accel_z^2)), which folds back past
// +-90deg (two different poses give the same pitch). A 2D coordinate chart
// on a sphere always has some unavoidable singularity (the direction of an
// accelerometer's gravity reading lies on a sphere) -- the point of
// centering on the rest reading isn't to eliminate that singularity, it's
// to PLACE it opposite rest (with REST hanging down: the upper arm
// straight overhead, at the end of a shoulder's range) instead of
// wherever a fixed-frame formula happens to land, which a real mount can
// sit uncomfortably close to.
//
// tilt: angle between the current accel reading and the reference
// (rest) accel reading, in [0, pi] radians. 0 = exactly at rest;
// increases moving away from rest in ANY direction. Reaches pi only
// opposite rest (with REST hanging down: the upper arm straight overhead,
// at the end of a shoulder's range).
//
// azimuth: which direction (around the reference vector) the tilt is
// toward, in [-pi, pi] (std::atan2's range). 0 = toward basis_u; +pi/2 =
// toward basis_v. Like a compass bearing at a pole, it is undefined at
// tilt=0 and at tilt=pi: there the reading's components along basis_u and
// basis_v are only rounding error, so atan2 returns an arbitrary angle
// (never NaN), and close to either point a small change in the reading
// can swing it by up to pi.
//
// All inputs must be pre-normalized (unit length) by the caller.
// basis_u/basis_v must be perpendicular to `ref` and to each other (see
// orthonormal_basis_perpendicular_to below to construct them from `ref`
// alone) -- not verified here (hot-path: no allocation/exception budget
// for a runtime check); construct them once at calibration time from the
// same reading used as `ref`, not per-sample.
template <typename ValueType>
struct TiltAzimuth {
    ValueType tilt;
    ValueType azimuth;
};

template <typename ValueType>
TiltAzimuth<ValueType> tilt_azimuth(
    ValueType accel_x, ValueType accel_y, ValueType accel_z,
    ValueType ref_x, ValueType ref_y, ValueType ref_z,
    ValueType u_x, ValueType u_y, ValueType u_z,
    ValueType v_x, ValueType v_y, ValueType v_z) noexcept {
    ValueType dot_ref = accel_x * ref_x + accel_y * ref_y + accel_z * ref_z;
    // Clamp before acos: the dot-product identity can round to just past
    // +-1 in floating point even for exactly-aligned vectors (same
    // reasoning as phase3_control_loop_main.cpp's elbow_bend clamp), and
    // acos() of anything outside [-1,1] is NaN, not a clamped boundary
    // value.
    if (dot_ref > ValueType{1}) dot_ref = ValueType{1};
    if (dot_ref < ValueType{-1}) dot_ref = ValueType{-1};
    const ValueType tilt = std::acos(dot_ref);

    const ValueType proj_u = accel_x * u_x + accel_y * u_y + accel_z * u_z;
    const ValueType proj_v = accel_x * v_x + accel_y * v_y + accel_z * v_z;
    const ValueType azimuth = std::atan2(proj_v, proj_u);

    return TiltAzimuth<ValueType>{tilt, azimuth};
}

// Builds an orthonormal basis (out_u, out_v) spanning the plane
// perpendicular to a unit reference vector `ref`, so tilt_azimuth above can
// be called with nothing more than the rest-pose reading itself -- no
// extra calibration motion needed. Picks (0,0,1) as the seed to cross
// against, unless `ref` is too close to parallel to that (within ~8deg,
// where the cross product would be too small to normalize reliably), in
// which case falls back to (1,0,0) -- `ref` can't be close to parallel to
// BOTH, since they're themselves perpendicular.
template <typename ValueType>
void orthonormal_basis_perpendicular_to(
    ValueType ref_x, ValueType ref_y, ValueType ref_z,
    ValueType& out_ux, ValueType& out_uy, ValueType& out_uz,
    ValueType& out_vx, ValueType& out_vy, ValueType& out_vz) noexcept {
    ValueType seed_x = ValueType{0}, seed_y = ValueType{0}, seed_z = ValueType{1};
    // |ref_z| close to 1 means ref is nearly parallel to the (0,0,1) seed.
    if (ref_z > static_cast<ValueType>(0.99) || ref_z < static_cast<ValueType>(-0.99)) {
        seed_x = ValueType{1};
        seed_y = ValueType{0};
        seed_z = ValueType{0};
    }

    // out_u = normalize(ref x seed)
    ValueType ux = ref_y * seed_z - ref_z * seed_y;
    ValueType uy = ref_z * seed_x - ref_x * seed_z;
    ValueType uz = ref_x * seed_y - ref_y * seed_x;
    const ValueType u_mag = std::sqrt(ux * ux + uy * uy + uz * uz);
    ux /= u_mag; uy /= u_mag; uz /= u_mag;

    // out_v = ref x out_u -- already unit length since ref and out_u are
    // unit and perpendicular.
    const ValueType vx = ref_y * uz - ref_z * uy;
    const ValueType vy = ref_z * ux - ref_x * uz;
    const ValueType vz = ref_x * uy - ref_y * ux;

    out_ux = ux; out_uy = uy; out_uz = uz;
    out_vx = vx; out_vy = vy; out_vz = vz;
}

// tilt_azimuth()'s azimuth assumes whatever two directions the caller cares
// about are perpendicular (basis_u/basis_v built via
// orthonormal_basis_perpendicular_to). On a real arm the two calibration
// directions are far from perpendicular: around REST, FORWARD_RAISE and
// ABDUCTION_LEFT in tools/mujoco_bridge/test_imu_to_mujoco.py's POSES are
// 36deg apart, and around BASELINE, FORWARD and LEFT_TWIST in
// data/shoulder_calibration_golden_2026-09-13.json are 28deg apart.
//
// ObliqueBasis/oblique_decompose sidestep that assumption entirely: instead
// of projecting onto an idealized perpendicular pair, they solve against
// the two REAL calibration directions actually measured, whatever the true
// angle between them is. fwd/abd are the coordinates of the reading's
// tangent-plane projection in that oblique basis (a Gram-matrix
// least-squares solve, exact here since the projection lies in
// span{pf, pa}): (1, 0) at the fwd calibration reading, (0, 1) at the abd
// one, (0, 0) at ref.
template <typename ValueType>
struct ObliqueBasis {
    ValueType ref_x, ref_y, ref_z;
    ValueType pf_x, pf_y, pf_z; // fwd calibration reading, projected onto the tangent plane at ref
    ValueType pa_x, pa_y, pa_z; // abd calibration reading, projected onto the tangent plane at ref
    ValueType a11, a12, a22;    // Gram matrix of {pf, pa}: a11=pf.pf, a12=pf.pa, a22=pa.pa
    ValueType inv_det;          // 1/(a11*a22 - a12*a12), precomputed once since this basis is reused every sample
    ValueType tilt_fwd, tilt_abd; // each calibration pose's own tilt (radians) from ref; fwd*tilt_fwd is
                                  // the real angle at that pose but can overstate it elsewhere (see the
                                  // comment above oblique_decompose_scaled)
};

// ref/fwd/abd must all be unit vectors (pre-normalized by the caller, same
// convention as tilt_azimuth above) and fwd/abd must each differ from ref
// and from each other (any two distinct real calibration poses satisfy
// this in practice -- degenerate only if fwd and abd project to the exact
// same or exactly opposite tangent direction, which a real capture won't).
template <typename ValueType>
ObliqueBasis<ValueType> make_oblique_basis(
    ValueType ref_x, ValueType ref_y, ValueType ref_z,
    ValueType fwd_x, ValueType fwd_y, ValueType fwd_z,
    ValueType abd_x, ValueType abd_y, ValueType abd_z) noexcept {
    ObliqueBasis<ValueType> basis{};
    basis.ref_x = ref_x; basis.ref_y = ref_y; basis.ref_z = ref_z;

    const ValueType fwd_dot_ref = fwd_x * ref_x + fwd_y * ref_y + fwd_z * ref_z;
    basis.pf_x = fwd_x - fwd_dot_ref * ref_x;
    basis.pf_y = fwd_y - fwd_dot_ref * ref_y;
    basis.pf_z = fwd_z - fwd_dot_ref * ref_z;

    const ValueType abd_dot_ref = abd_x * ref_x + abd_y * ref_y + abd_z * ref_z;
    basis.pa_x = abd_x - abd_dot_ref * ref_x;
    basis.pa_y = abd_y - abd_dot_ref * ref_y;
    basis.pa_z = abd_z - abd_dot_ref * ref_z;

    basis.a11 = basis.pf_x * basis.pf_x + basis.pf_y * basis.pf_y + basis.pf_z * basis.pf_z;
    basis.a12 = basis.pf_x * basis.pa_x + basis.pf_y * basis.pa_y + basis.pf_z * basis.pa_z;
    basis.a22 = basis.pa_x * basis.pa_x + basis.pa_y * basis.pa_y + basis.pa_z * basis.pa_z;
    const ValueType det = basis.a11 * basis.a22 - basis.a12 * basis.a12;
    basis.inv_det = ValueType{1} / det;

    ValueType fwd_dot_ref_clamped = fwd_dot_ref;
    if (fwd_dot_ref_clamped > ValueType{1}) fwd_dot_ref_clamped = ValueType{1};
    if (fwd_dot_ref_clamped < ValueType{-1}) fwd_dot_ref_clamped = ValueType{-1};
    basis.tilt_fwd = std::acos(fwd_dot_ref_clamped);
    ValueType abd_dot_ref_clamped = abd_dot_ref;
    if (abd_dot_ref_clamped > ValueType{1}) abd_dot_ref_clamped = ValueType{1};
    if (abd_dot_ref_clamped < ValueType{-1}) abd_dot_ref_clamped = ValueType{-1};
    basis.tilt_abd = std::acos(abd_dot_ref_clamped);
    return basis;
}

template <typename ValueType>
struct ObliqueCoeffs {
    ValueType fwd;
    ValueType abd;
};

// accel_x/y/z must be a unit vector (pre-normalized by the caller).
template <typename ValueType>
ObliqueCoeffs<ValueType> oblique_decompose(
    const ObliqueBasis<ValueType>& basis,
    ValueType accel_x, ValueType accel_y, ValueType accel_z) noexcept {
    const ValueType dot_ref = accel_x * basis.ref_x + accel_y * basis.ref_y + accel_z * basis.ref_z;
    const ValueType px = accel_x - dot_ref * basis.ref_x;
    const ValueType py = accel_y - dot_ref * basis.ref_y;
    const ValueType pz = accel_z - dot_ref * basis.ref_z;

    const ValueType b1 = px * basis.pf_x + py * basis.pf_y + pz * basis.pf_z;
    const ValueType b2 = px * basis.pa_x + py * basis.pa_y + pz * basis.pa_z;

    const ValueType fwd = (b1 * basis.a22 - b2 * basis.a12) * basis.inv_det;
    const ValueType abd = (b2 * basis.a11 - b1 * basis.a12) * basis.inv_det;
    return ObliqueCoeffs<ValueType>{fwd, abd};
}

// oblique_decompose()'s fwd/abd scaled by each calibration pose's own tilt
// (fwd * tilt_fwd, abd * tilt_abd) give the real angle AT the two
// calibration poses (see make_oblique_basis), but can overstate it
// elsewhere. On the ELBOW_FLEXION reading in
// tools/mujoco_bridge/test_imu_to_mujoco.py's POSES (a pose that plays no
// part in building the basis), the upper arm is 0.111 rad (6.4deg) from
// REST, yet its coefficients (+0.038, -0.145) scaled this way give
// 0.189 rad (10.8deg); tests/test_tilt_azimuth.cpp checks this reading.
// On this reading two effects multiply: the coefficients grow with
// sin(tilt), not tilt, so scaling a small tilt by the 72deg calibration
// tilts overstates it by a factor of 1.32; and the two calibration
// directions are 36deg apart, not 90deg, so this reading's coefficients,
// of opposite sign, come out 1.29 times longer than in a perpendicular
// basis.
//
// oblique_decompose_scaled fixes this by keeping the OBLIQUE decomposition
// for DIRECTION only, and substituting the real, independently-measured
// tilt (acos-based, same as tilt_azimuth()'s tilt -- physically exact,
// never amplified) for MAGNITUDE: normalize (fwd, abd) to a unit direction,
// then scale by the real tilt. Exact at both calibration poses (fwd/abd
// there are already (1,0)/(0,1), unit vectors, so this is a no-op beyond
// confirming tilt==tilt_fwd/tilt_abd), and bounded by the real tilt
// everywhere else, unlike the coefficient scaling above.
//
// Unlike oblique_decompose/tilt_azimuth above, accel_x/y/z here need NOT be
// pre-normalized -- normalized internally, since tilt = acos(dot_ref) is
// only correct for a unit vector and a real accelerometer reading is
// rarely exactly unit magnitude (the upper-arm readings in
// tools/mujoco_bridge/test_imu_to_mujoco.py's POSES are 0.998 to 1.023 g).
// Left unnormalized, the ELBOW_FLEXION reading there (|v| = 1.009) would
// give dot_ref = 1.0028, which clamps to 1: a tilt of 0 instead of
// 0.111 rad.
template <typename ValueType>
ObliqueCoeffs<ValueType> oblique_decompose_scaled(
    const ObliqueBasis<ValueType>& basis,
    ValueType accel_x, ValueType accel_y, ValueType accel_z) noexcept {
    const ValueType mag_in = std::sqrt(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
    const ValueType nx = accel_x / mag_in;
    const ValueType ny = accel_y / mag_in;
    const ValueType nz = accel_z / mag_in;

    ValueType dot_ref = nx * basis.ref_x + ny * basis.ref_y + nz * basis.ref_z;
    if (dot_ref > ValueType{1}) dot_ref = ValueType{1};
    if (dot_ref < ValueType{-1}) dot_ref = ValueType{-1};
    const ValueType tilt = std::acos(dot_ref);

    const auto raw = oblique_decompose(basis, nx, ny, nz);
    const ValueType mag = std::sqrt(raw.fwd * raw.fwd + raw.abd * raw.abd);
    // The direction is undefined where the reading's tangent-plane
    // projection vanishes: at tilt=0 and at tilt=pi (opposite ref). There
    // mag falls below 1e-6 and this returns (0, 0) rather than a 0/0 NaN:
    // the right answer at tilt=0, but at tilt=pi the real tilt is pi.
    if (mag < static_cast<ValueType>(1e-6)) {
        return ObliqueCoeffs<ValueType>{ValueType{0}, ValueType{0}};
    }
    return ObliqueCoeffs<ValueType>{tilt * raw.fwd / mag, tilt * raw.abd / mag};
}

} // namespace edgeneuro
