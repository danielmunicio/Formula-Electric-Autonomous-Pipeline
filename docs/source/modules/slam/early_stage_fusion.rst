Early Stage Fusion based SLAM
==============================

Early stage fusion receives pre-fused cone observations from the perception module and performs GraphSLAM optimization to estimate vehicle state and build a map.

Architecture
------------

.. code-block:: text

   ┌─────────────┐
   │  Perception │ (Camera + LiDAR fusion)
   └──────┬──────┘
          │ /fusion/cones
          │
   ┌──────▼──────────────────────────┐
   │  GraphSLAM_Global Node          │
   │                                  │
   │  ┌────────────────────────┐     │
   │  │  Odometry Integration  │     │
   │  │  (IMU + Wheelspeeds)   │     │
   │  └──────────┬─────────────┘     │
   │             │                    │
   │  ┌──────────▼─────────────┐     │
   │  │  Data Association      │     │
   │  │  (Nearest Neighbor)    │     │
   │  └──────────┬─────────────┘     │
   │             │                    │
   │  ┌──────────▼─────────────┐     │
   │  │  GraphSLAM Backend     │     │
   │  │  (Sparse Optimization) │     │
   │  └──────────┬─────────────┘     │
   │             │                    │
   └─────────────┼─────────────────────┘
                 │
                 ├──> /slam/state
                 ├──> /slam/map/local
                 └──> /slam/map/global (after lap 1)

Implementation Details
----------------------

Node: ``GraphSLAM_Global``
~~~~~~~~~~~~~~~~~~~~~~~~~~~

**File:** ``slam_ws/graphslam_global/graphslam_global/graphslam_global.py``

Main Components
~~~~~~~~~~~~~~~

1. **State Propagation** (``imu_callback``)

   Between SLAM updates, vehicle state is propagated using:

   - **Heading**: From IMU orientation (quaternion converted to Euler angles)
   - **Velocity**: From wheel speed encoders or IMU acceleration integration
   - **Position**: Dead reckoning using velocity and heading

   .. code-block:: python

      # Position update
      dx = velocity * dt * np.array([cos(heading), sin(heading)])
      x_new = x_old + dx

2. **Cone Observation Processing** (``cones_callback``)

   Triggered when new fused cone observations arrive:

   **Coordinate Transform Pipeline:**

   a. Cones arrive in sensor frame (relative to LiDAR)
   b. Transform to vehicle frame using rotation and translation:

      .. code-block:: python

         # Rotation matrix
         R = [[cos(heading), -sin(heading)],
              [sin(heading),  cos(heading)]]

         # LiDAR to CoG translation
         T = [-0.9652, 0]  # Forward offset

         cones_vehicle = (R @ cones_sensor.T).T + T

   c. Adjust for latency using historical poses (``adjust_cone_poses_to_previous_pose``)
   d. Transform to global frame

   **Update Conditions:**

   SLAM graph is updated when either condition is met:

   - **Time-based**: ``time.time() - last_update > solve_frequency``
   - **Distance-based**: ``||current_pos - last_update_pos|| > solve_distance``

3. **Data Association**

   Matches observed cones to existing landmarks:

   .. code-block:: python

      for each color c:
          # Find distances to all landmarks of same color
          dists = ||z_observed - landmarks_of_color_c||
          closest_idx = argmin(dists)

          if min(dists) > max_landmark_distance:
              # Create new landmark
              add_landmark(z_observed)
          else:
              # Associate with existing landmark
              add_observation(closest_idx, z_observed)

   **Color Codes:**

   - Yellow cones: 1
   - Blue cones: 2 (converted from 3 in perception output)
   - Large orange cones: 0

4. **Graph Construction** (``GraphSLAMSolve.update_graph``)

   Builds sparse constraint system:

   **Odometry Constraints:**

   .. math::

      w_{dx} \cdot (\mathbf{x}_t - \mathbf{x}_{t-1} - \Delta\mathbf{x}_t) = 0

   **Observation Constraints:**

   .. math::

      w_z \cdot (\mathbf{l}_i - \mathbf{x}_t - \mathbf{z}_{i,t}) = 0

   These are stacked into a sparse matrix :math:`A` and vector :math:`\mathbf{b}`.

5. **Optimization** (``GraphSLAMSolve.solve_graph``)

   Solves the least squares system:

   .. code-block:: python

      A_csr = A.tocsr()[:neqns, :nvars]  # Convert LIL to CSR
      soln = spsolve(A.T @ A, A.T @ b, permc_spec="NATURAL")

      # Extract poses and landmarks
      xhat = soln[pose_indices]
      lhat = soln[landmark_indices]

   **Performance:** ~630 microseconds per solve

6. **Map Publishing**

   - **Local Map**: Published every update, contains all visible cones
   - **Global Map**: Published only after first lap completion

   Maps separate cones by color for path planning:

   .. code-block:: python

      left_cones = landmarks[colors == 2]   # Blue
      right_cones = landmarks[colors == 1]  # Yellow

Configuration Parameters
-------------------------

Key Settings (in ``all_settings/GraphSLAMSettings``):

+------------------------------+-------------+-------------------------------------------------------+
| **Parameter**                | **Default** | **Description**                                       |
+==============================+=============+=======================================================+
| ``solve_by_time``            | True        | Use time-based (True) or distance-based (False) solve |
+------------------------------+-------------+-------------------------------------------------------+
| ``solve_frequency``          | 0.1 s       | Time between solves (if time-based)                   |
+------------------------------+-------------+-------------------------------------------------------+
| ``solve_distance``           | 0.5 m       | Distance threshold for solve (if distance-based)      |
+------------------------------+-------------+-------------------------------------------------------+
| ``using_wheelspeeds``        | True        | Use wheel encoders for velocity                       |
+------------------------------+-------------+-------------------------------------------------------+
| ``forward_imu_direction``    | [1, 0, 0]   | IMU acceleration axis aligned with forward            |
+------------------------------+-------------+-------------------------------------------------------+
| ``local_radius``             | 15 m        | Radius for local map cone filtering                   |
+------------------------------+-------------+-------------------------------------------------------+
| ``publish_to_rviz``          | True        | Enable visualization publishers                       |
+------------------------------+-------------+-------------------------------------------------------+

Solver Settings (in ``all_settings/GraphSLAMSolverSettings``):

+------------------------------+-------------+-------------------------------------------------------+
| **Parameter**                | **Default** | **Description**                                       |
+==============================+=============+=======================================================+
| ``max_landmark_distance``    | 1.0 m       | Threshold for creating new vs matching existing cone  |
+------------------------------+-------------+-------------------------------------------------------+
| ``dx_weight``                | 2.0         | Confidence in odometry measurements                   |
+------------------------------+-------------+-------------------------------------------------------+
| ``z_weight``                 | 1.0         | Confidence in cone observations                       |
+------------------------------+-------------+-------------------------------------------------------+
| ``dclip``                    | 2.0 m       | Distance clipping for ICP cost function               |
+------------------------------+-------------+-------------------------------------------------------+
| ``initial_rows``             | 100         | Initial constraint matrix size                        |
+------------------------------+-------------+-------------------------------------------------------+
| ``initial_cols``             | 100         | Initial variable vector size                          |
+------------------------------+-------------+-------------------------------------------------------+
| ``expansion_ratio``          | 1.5         | Growth factor when matrices need resizing             |
+------------------------------+-------------+-------------------------------------------------------+

Code Reference
--------------

**Main Entry Point:**

.. code-block:: python

   slam_ws/graphslam_global/graphslam_global/graphslam_global.py:26
   class GraphSLAM_Global(Node)

**Key Methods:**

- ``imu_callback()`` - Line 230: State propagation
- ``cones_callback()`` - Line 299: Observation processing and graph update
- ``update_graph()`` - GraphSLAMSolve.py:128: Constraint construction
- ``solve_graph()`` - GraphSLAMSolve.py:225: Sparse optimization
- ``localCones()`` - Line 468: Filter cones by radius and heading
