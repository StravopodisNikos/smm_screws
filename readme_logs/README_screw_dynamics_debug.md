# SMM Screw Kinematics and Dynamics — Debugging and Validation

**Date:** 2026-12-10  
**Framework:** ROS 2 Kilted / Serial Metamorphic Manipulator (SMM)  
**Packages:** `smm_synthesis`, `smm_screws`, `smm_controllers`  
**Validation status:** All 51 reported checks passed; all 6 generalized mass-matrix eigenvalue checks were positive for the tested 3-DoF anatomy.

## 1. Purpose and scope

This document records four mathematical implementation corrections made to the N-DoF screw-theory kinematics and dynamics pipeline during free-space testing of the Cartesian Robust Impedance Controller (RIC).

The initial simulation exhibited poor Cartesian tracking and, in some configurations, large commanded torques. The investigation identified errors in the synthesized spatial inertia matrices, the transformation to body-fixed inertias, the body-form Coriolis calculation, and the hybrid TCP Jacobian time derivative.

The corrections were validated using regenerated synthesis data, body/spatial formulation comparisons, finite differences and an offline C++ executable linked to the actual dynamics adapter. The purpose was to establish a mathematically consistent baseline before further controller tuning and interaction experiments.

## 2. Summary of changes

| ID | Package / source file | Function or operation | Correction |
| --- | --- | --- | --- |
| D1 | `smm_synthesis` / `inertia_extractor_kdl_ndof.cpp` | Aggregated spatial inertia construction | Multiply the off-diagonal inertia blocks by the aggregated body mass. |
| D2 | `smm_screws` / `ScrewsDynamicsNdof.cpp` | `computeBodyInertiaFromSpatial()` | Transform the reference spatial inertia using the **home** frame, not the current configuration-dependent frame. |
| D3 | `smm_screws` / `ScrewsKinematicsNdof.cpp` | `computeAbMatrix()` | Initialize the body propagation matrix as unit lower block triangular. |
| D4 | `smm_screws` / `ScrewsKinematicsNdof.cpp` | `computeDtHybridJacobianTCP()` | Include all upstream angular velocity contributions to the analytical hybrid Jacobian derivative. |
| V1 | `smm_controllers` / `test/smm_dynamics_validation.cpp` | Offline regression executable | Check the joint-space and exact operational-space dynamics independently of Gazebo. |

## 3. Mathematical conventions

The library uses linear-first screw coordinates:

$$
V=\begin{bmatrix}v\\\omega\end{bmatrix},\qquad
\operatorname{Ad}_g=\begin{bmatrix}R&[p]_\times R\\0&R\end{bmatrix},\qquad g=\begin{bmatrix}R&p\\0&1\end{bmatrix}.
$$

Here $[p]_\times x=p\times x$. The lower-case `ad()` transformation in the SMM library follows this convention. When using references with angular-first screw coordinates, the corresponding six-dimensional vectors and matrices must be permuted consistently.

For a fixed SMM anatomy, pseudojoint angles are treated as constant. The home transformations, reference active screws, and reference inertias are synthesized for that anatomy; the active coordinates $q$ then describe its motion. A change of anatomy requires updated reference data.

## 4. D1 — Correct mass weighting of spatial inertia coupling

**File:** `inertia_extractor_kdl_ndof.cpp`

### Problem

The inertia extractor aggregates the masses, centers of mass and inertia tensors of the rigid components belonging to each moving body. The synthesized spatial inertia is expressed relative to the reference spatial origin. However, the original off-diagonal blocks contained the skew matrix of the aggregated CoM without multiplying it by the mass.

```cpp
// Before
M.block<3,3>(0,0) = current_agg.mass * Eigen::Matrix3d::Identity();
M.block<3,3>(0,3) = -skew;
M.block<3,3>(3,0) =  skew;
M.block<3,3>(3,3) = current_agg.inertia_world;
```

This produces physically inconsistent translation–rotation coupling and can make the spatial inertia indefinite.

### Correction

For mass $m$, reference CoM position $c$ and rotational inertia $I_O$ about the reference origin, the correct linear-first representation is

$$
M^s(0)=\begin{bmatrix}mI_3&-m[c]_\times\\m[c]_\times&I_O\end{bmatrix},
\qquad I_O=I_C+m[c]_\times^T[c]_\times.
$$

The CoM inertia $I_C$ is expressed in the reference spatial orientation. The extractor already applies the parallel-axis shift to the rotational inertia block, so that block must not be shifted a second time.

```cpp
// After
M.block<3,3>(0,0) = current_agg.mass * Eigen::Matrix3d::Identity();
M.block<3,3>(0,3) = -current_agg.mass * skew;
M.block<3,3>(3,0) =  current_agg.mass * skew;
M.block<3,3>(3,3) = current_agg.inertia_world;
```

**Regenerate `Mscomi0.yaml` after rebuilding the synthesis package.** Existing YAML files produced by the old extractor are not corrected by recompilation alone.

### Numerical evidence

The old and regenerated YAML matrices were compared directly. Their mass and rotational inertia blocks were unchanged; the coupling blocks were corrected.

| YAML key | Mass (kg) | Minimum eigenvalue before | Minimum eigenvalue after |
| --- | ---: | ---: | ---: |
| `Mscom00` | 4.0406566 | 2.303287e-3 | 2.241637e-3 |
| `Mscom10` | 6.2913132 | 7.346099e-2 | 3.237560e-2 |
| `Mscom20` | 0.4290000 | -3.320922e-1 | 3.327542e-4 |

All three regenerated matrices are symmetric positive definite. The maximum Frobenius residual between their upper-right blocks and the expected mass-weighted CoM skew blocks is approximately `8.11e-8`, using `gsli0.yaml` as the CoM reference. The recovered CoM inertia tensors have positive principal moments and satisfy the principal inertia triangle inequalities.

## 5. D2 — Use constant body-fixed inertias

**File:** `ScrewsDynamicsNdof.cpp`  
**Function:** `computeBodyInertiaFromSpatial(BodyFrameSelection body_frame)`

### Problem

The values loaded into `_Mis[i]` from `Mscomi0.yaml` are **reference** spatial inertias $M_i^s(0)$. They are not updated with the current joint configuration.

The original implementation incorrectly combined these constant reference matrices with current transforms `_g[i]` or `_gl[i]`:

```cpp
// Before
const Eigen::Isometry3f& C_i =
    (body_frame == BodyFrameSelection::JOINT) ? _g[i] : _gl[i];
```

This made the computed body inertia configuration dependent, even though the body frame is rigidly attached to the same body for the fixed anatomy. It also violated the constant-body-inertia assumption used by the body Coriolis formulation.

### Correction

The general transformation is

$$
M_i^s(q)=\operatorname{Ad}_{C_i(q)}^{-T}M_i^b\operatorname{Ad}_{C_i(q)}^{-1}.
$$

For a reference spatial inertia, evaluate its inverse relation at the same reference configuration:

$$
M_i^b=\operatorname{Ad}_{C_i(0)}^T M_i^s(0)\operatorname{Ad}_{C_i(0)}.
$$

Use the synthesized home transforms already exposed by `RobotAbstractBaseNdof`:

```cpp
// After
const Eigen::Isometry3f& C_i =
    (body_frame == BodyFrameSelection::JOINT)
        ? *(_ptr2abstract_ndof->gsai_test_ptr[i])
        : *(_ptr2abstract_ndof->gsli_test_ptr[i]);

const Eigen::Matrix<float, 6, 6>& M_s_i = _Mis[i];
ad(_ad, C_i);
Eigen::Matrix<float, 6, 6> M_b_i =
    _ad.transpose() * M_s_i * _ad;
```

The home joint frames come from `gsai0.yaml`; the home CoM frames use the translations in `gsli0.yaml` and the corresponding home joint orientations. The matrix calculation and existing storage/pointer assignments remain unchanged.

The resulting constant body inertias are consistent with the stacked body Jacobian mass relation $M=J_b^T\mathcal M_bJ_b$, where $\mathcal M_b$ is the block-diagonal matrix of rigid-body inertias.

**Validation:** after D1 and D2, the generalized body and spatial mass matrices agreed within `1.32e-7` in Frobenius norm across all three offline test states. Both formulations were symmetric and positive definite.

## 6. D3 — Correct the body propagation matrix in the Coriolis formulation

**File:** `ScrewsKinematicsNdof.cpp`  
**Function:** `computeAbMatrix()`

### Problem

The original matrix initialization was

```cpp
Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic> Ab(6 * _dof, 6 * _dof);
Ab.setZero();
```

Only blocks strictly below the diagonal were then populated with relative-frame adjoints. However, the propagation matrix $A^b$ used in the implemented Müller Coriolis equation must contain identity blocks on the diagonal, representing each body's self-propagation.

For zero-based indices,

$$
A^b_{ij}=\begin{cases}
\operatorname{Ad}_{g_i^{-1}g_j}, & j<i,\\
I_6, & j=i,\\
0, & j>i.
\end{cases}
$$

The missing identity blocks caused incorrect body Coriolis torques and failure of the scalar energy consistency identity. The spatial (Murray) formulation was unaffected and served as a cross-check.

### Correction

```diff
- Ab.setZero();
+ Ab.setIdentity();
```

Keep the original lower-block filling loop and the `CoriolisMatrix_b()` expression unchanged:

$$
C_b=-J_b^T\left(\mathcal M_b A^b a^b+(b^b)^T\mathcal M_b\right)J_b.
$$

The header comment for `computeAbMatrix()` should also describe a **unit lower-triangular** block matrix, not a strictly lower-triangular one.

### Numerical evidence

Residual $\epsilon_C=\|C_b\dot q-C_{\mathrm{FD}}\dot q\|_2$ (Nm):

| State | Before D3 | After D3 |
| --- | ---: | ---: |
| 0 | 3.2468069e-3 | 1.7701505e-6 |
| 1 | 6.3626844e-3 | 2.2385816e-6 |
| 2 | 5.4999204e-3 | 3.6268128e-6 |

All body Coriolis, body/spatial Coriolis equivalence and scalar energy tests passed after this change. The body/spatial torque disagreement was reduced to between `1.11e-9` and `2.23e-8` Nm. The failed-check count decreased from **15 to 6**.

## 7. D4 — Correct the analytical TCP hybrid Jacobian derivative

**File:** `ScrewsKinematicsNdof.cpp`  
**Function:** `computeDtHybridJacobianTCP()`

### Problem

The previous algorithm applied the Lie bracket to the hybrid Jacobian column and a relative velocity twist from which the angular component had been removed:

```cpp
Eigen::Matrix<float, 6, 1> Vtilde_v =
    Eigen::Matrix<float, 6, 1>::Zero();
Vtilde_v.block<3,1>(0,0) = Vtilde.block<3,1>(0,0);

Eigen::Matrix<float, 6, 6> adJh;
adTwistVW(adJh, _Jh_tcp.col(j));
_dJh_tcp.col(j) = adJh * Vtilde_v;
```

This omits the rotation of joint screw axes by upstream joints, producing an incomplete translational derivative and a zero angular derivative.

### Correction

The hybrid TCP Jacobian maps joint velocities to the linear and angular velocity at the TCP, both expressed in the base orientation. Let

$$
J_j^h=\begin{bmatrix}v_j\\\omega_j\end{bmatrix},\qquad
V_{<j}^h=\sum_{k<j}J_k^h\dot q_k=\begin{bmatrix}v_{<j}\\\omega_{<j}\end{bmatrix},\qquad
\dot p_{tcp}=(J_h\dot q)_{1:3}.
$$

The complete column derivative is

$$
\dot J_j^h=\begin{bmatrix}
\omega_{<j}\times v_j+\omega_j\times(\dot p_{tcp}-v_{<j})\\
\omega_{<j}\times\omega_j
\end{bmatrix}.
$$

The corrected implementation computes the full TCP velocity first, then accumulates the preceding-joint contribution in a single forward pass. It requires no additional intermediate body Jacobians or adjoint transformations.

```cpp
// Core of the corrected implementation; retain DOF/model/validity guards.
_dJh_tcp.setZero();
dJop.setZero();
_is_dt_operational_jacobian_valid = false;

// After the input guards have passed:
Eigen::Matrix<float, 6, 1> Vh_tcp =
    Eigen::Matrix<float, 6, 1>::Zero();
for (int j = 0; j < _dof; ++j) {
    Vh_tcp += _Jh_tcp.col(j) * _joint_vel[j];
}
const Eigen::Vector3f p_dot_tcp = Vh_tcp.head<3>();
Eigen::Matrix<float, 6, 1> Vh_prev =
    Eigen::Matrix<float, 6, 1>::Zero();

for (int j = 0; j < _dof; ++j) {
    const Eigen::Vector3f v_j = _Jh_tcp.col(j).head<3>();
    const Eigen::Vector3f w_j = _Jh_tcp.col(j).tail<3>();
    const Eigen::Vector3f v_prev = Vh_prev.head<3>();
    const Eigen::Vector3f w_prev = Vh_prev.tail<3>();

    _dJh_tcp.col(j).head<3>() =
        w_prev.cross(v_j) + w_j.cross(p_dot_tcp - v_prev);
    _dJh_tcp.col(j).tail<3>() = w_prev.cross(w_j);
    dJop.col(j) = _dJh_tcp.col(j);

    Vh_prev += _Jh_tcp.col(j) * _joint_vel[j];
}
_is_dt_operational_jacobian_valid = true;
```

Prerequisites: updated joint velocities, current forward kinematics, body Jacobians and valid hybrid Jacobian. The new implementation has linear complexity in the number of active joints and uses fixed-size temporary vectors.

### Effect on operational dynamics

For the square, nonsingular task Jacobian $J_x$ and exact operational dynamics, let $c_q=C_q\dot q$. Then

$$
M_x=J_x^{-T}M_qJ_x^{-1},\qquad
c_x=J_x^{-T}c_q-M_x\dot J_x\dot q,\qquad
G_x=J_x^{-T}G_q.
$$

An incorrect $\dot J_x$ therefore leads directly to incorrect operational Coriolis/centrifugal compensation even when the joint-space dynamics are correct.

### Numerical evidence

| State | Translational derivative residual before (m/s²) | After D4 (m/s²) | Operational torque residual before (Nm) | After D4 (Nm) |
| --- | ---: | ---: | ---: | ---: |
| 0 | 2.2468551e-2 | 4.9969905e-6 | 8.0941727e-2 | 9.8390255e-6 |
| 1 | 1.6414477e-2 | 2.1790619e-5 | 2.0245408e-2 | 3.9645485e-5 |
| 2 | 2.3911162e-2 | 1.3236824e-5 | 1.4532178e-1 | 1.1722561e-4 |

The torque residual compares exact operational dynamics reconstructed with an independently finite-differenced Jacobian derivative against the generalized body Coriolis torque. After D4 all six remaining checks passed.

## 8. Offline validation procedure

### Test model

The test uses the synthesized 3-DoF anatomy with the structure parameters `s1..s9 = [0, 21, 9, 0, 21, 31, 0, 9, 9]` and three fixed pseudojoints (angles approximately `[0, +π/2, -π/2]` rad). Both adapter instances load the same synthesized anatomy, with the `body` and `spatial` options and **exact** operational dynamics. The executable currently requires exactly three active joints.

| State | $q$ (rad) | $\dot q$ (rad/s) |
| --- | --- | --- |
| 0 | `[0.0, 0.0, 0.0]` | `[0.2, -0.3, 0.4]` |
| 1 | `[0.2, -0.3, 0.4]` | `[0.4, 0.2, -0.3]` |
| 2 | `[-0.3, 0.2, -0.1]` | `[0.5, -0.4, 0.3]` |

### Checks

The executable evaluates 17 reported PASS/FAIL checks per state, plus positive-definiteness checks for both generalized mass matrices.

- Mass symmetry, positive definiteness, body/spatial mass equivalence.
- Body/spatial gravity equivalence.
- Coriolis torque versus central finite differences of the mass matrix, with step-size sensitivity tests.
- Body/spatial Coriolis torque equivalence and zero-velocity Coriolis matrices.
- Scalar energy consistency $\dot q^T(\dot M-2C)\dot q=0$.
- Operational Jacobian derivative versus central finite differences along $\dot q$.
- Exact operational mass, gravity and Coriolis reconstruction.

The Christoffel reference is formed from finite differences of each formulation's own generalized mass matrix:

$$
C^{FD}_{ij}=\frac12\sum_k\left(\frac{\partial M_{ij}}{\partial q_k}+\frac{\partial M_{ik}}{\partial q_j}-\frac{\partial M_{jk}}{\partial q_i}\right)\dot q_k.
$$

For the Jacobian derivative,

$$
\dot J_x^{FD}=\frac{J_x(q+h\dot q)-J_x(q-h\dot q)}{2h}.
$$

The operational reconstruction checks are

$$
J_x^TM_xJ_x=M_q,\qquad J_x^TG_x=G_q,
$$

$$
J_x^T(c_x+M_x\dot J_x^{FD}\dot q)=c_q.
$$

The mass-matrix differentiation uses `h = 1e-3` rad and a sensitivity comparison at `h/2`; the directional Jacobian derivative uses a time perturbation of `1e-3` s. Tolerances account for the library's single-precision internal calculations and finite-difference errors. Coriolis **torques**, rather than individual matrix entries, are compared because the Coriolis matrix representation is not unique.

### Build and run

Place `smm_dynamics_validation.cpp` in `smm_controllers/test/` and ensure the following target is present in `smm_controllers/CMakeLists.txt` before `ament_package()`:

```cmake
add_executable(smm_dynamics_validation
  test/smm_dynamics_validation.cpp
)
target_include_directories(smm_dynamics_validation PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(smm_dynamics_validation PRIVATE
  smm_controller_core
  Eigen3::Eigen
)
install(TARGETS smm_dynamics_validation
  DESTINATION lib/${PROJECT_NAME}
)
```

Use a fresh terminal with the ROS 2 underlay sourced, and retain the workspace's existing installation mode. For the tested workspace:

```bash
source /opt/ros/kilted/setup.bash
cd ~/ros2_ws
colcon build \
  --packages-select smm_screws smm_synthesis smm_controllers \
  --event-handlers console_direct+
source install/setup.bash
```

If D1 has changed, rerun the existing synthesis workflow for the selected anatomy to regenerate the inertia and other YAML files. No synthesis rerun is necessary solely for D2–D4 if the YAML data are already correct and the anatomy has not changed.

Stop Gazebo before the offline test; no running simulator or controller is required.

```bash
set -o pipefail
ros2 run smm_controllers smm_dynamics_validation \
  "$HOME/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml" \
  2>&1 | tee ~/smm_dynamics_validation_final.log

grep -E '^=== State|^PASS|^FAIL|^TOTAL' \
  ~/smm_dynamics_validation_final.log
```

Expected final output for the tested anatomy:

```text
TOTAL FAILED CHECKS: 0
```

The executable returns `0` on success, `1` for failed numerical checks and `2` for usage/initialization errors.

## 9. Final results

| Validation stage | Failed checks |
| --- | ---: |
| After D1 and D2, before D3 | 15 |
| After D3, before D4 | 6 |
| After D4 | **0** |

Reference generalized mass matrix at the home configuration, from the actual C++ body implementation (rounded):

```text
 0.19421653  -0.11982607  -0.02042645
-0.11982606   0.22612315   0.00806549
-0.02042645   0.00806549   0.00735130
```

| Final numerical check | Largest residual across the three states |
| --- | ---: |
| Mass symmetry (Frobenius norm, both formulations) | 1.6291491e-8 |
| Body/spatial mass equivalence (Frobenius norm) | 1.3195398e-7 |
| Body/spatial gravity equivalence (Nm) | 9.5472148e-7 |
| Body Coriolis torque versus FD (Nm) | 3.6268128e-6 |
| Spatial Coriolis torque versus FD (Nm) | 5.4417555e-6 |
| Body/spatial Coriolis torque equivalence (Nm) | 2.2349753e-8 |
| Body scalar energy residual (W) | 4.6172726e-6 |
| Spatial scalar energy residual (W) | 3.3009477e-6 |
| Operational Jacobian derivative residual (m/s²) | 2.1790619e-5 |
| Exact operational mass reconstruction (Frobenius norm) | 4.5919801e-7 |
| Exact operational gravity reconstruction (Nm) | 6.1179230e-7 |
| Exact operational Coriolis reconstruction (Nm) | 1.1722561e-4 |

The smallest generalized mass eigenvalue across both formulations and all tested states was approximately `4.98321e-3`. All reported residuals were within their configured tolerances.

## 10. Simulation context and remaining work

Free-space Gazebo experiments established stable Cartesian motion after D1–D2 and after reducing the simulated mechanical damping/friction. The subsequent D3–D4 corrections passed the offline test suite. A local 5 mm Cartesian reference was also completed successfully after all four corrections using virtual stiffness of 900 N/m, with a final error of 0.701 mm.

Mechanical joint damping/friction adjustments and impedance gain changes are **separate controller/simulation calibration changes**, not mathematical screw-theory fixes. They should be tracked separately from this dynamics correction commit.

### Validation limits / follow-up

- Extend the offline regression tests to other anatomies, 4–6 active DoFs, more configurations and higher joint velocities.
- Validate the full six-row hybrid Jacobian derivative, not only its translational operational projection tested by the current executable.
- Audit `computeDtHybridVelocityTwistTCP()` separately and enforce $\dot V_h=J_h\ddot q+\dot J_h\dot q$.
- Validate gravity independently against the numerical gradient of gravitational potential energy; agreement between the two gravity formulations alone cannot exclude a shared modeling error.
- Validate damped operational dynamics and behavior near kinematic singularities separately. The current exact-reconstruction tests assume a nonsingular square Jacobian.
- Compare model torques against an independent simulator or rigid-body dynamics reference; the finite-difference tests establish internal mathematical consistency, not physical parameter identification.
- Check the handling of nonzero URDF inertial-origin rotations in the extractor when applicable; this was not covered by the current test suite.
- Continue nominal RIC gain tuning, robustness tests and force interaction calibration after preserving this validated revision.

## 11. References

1. A. Müller, *Screw and Lie group theory in multibody dynamics: Recursive algorithms and equations of motion of tree-topology systems*, Multibody System Dynamics, 42, 219–248 (2018). DOI: [10.1007/s11044-017-9583-6](https://doi.org/10.1007/s11044-017-9583-6). In particular, the spatial/body inertia transformation and the stacked body mass and Coriolis formulations (Eqs. 35, 82 and 85).
2. R. M. Murray, Z. Li and S. S. Sastry, *A Mathematical Introduction to Robotic Manipulation*, CRC Press (1994), Chapter 4 — manipulator dynamics and reference spatial inertia formulation.
3. SMM project numerical regression logs, 2026-12-10: `smm_dynamics_validation_before.log`, `smm_dynamics_validation_after_Ab.log`, and `smm_dynamics_validation_after_dJ.log`.
