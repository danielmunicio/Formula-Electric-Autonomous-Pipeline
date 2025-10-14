Late Stage Fusion based SLAM (MWEKF)
=====================================

Late stage fusion uses a Moving Window Extended Kalman Filter (MWEKF) combined with GraphSLAM to fuse camera and LiDAR observations at their native rates while maintaining continuous high-frequency state estimates.

Architecture
------------

.. code-block:: text

   ┌───────────┐       ┌──────────┐
   │  Camera   │       │  LiDAR   │
   └─────┬─────┘       └────┬─────┘
         │ 30 Hz            │ 10 Hz
         │                  │
   ┌─────▼──────────────────▼─────────────────┐
   │  GraphSLAM_MWEKF Node                    │
   │                                           │
   │  ┌────────────────────────────────┐      │
   │  │  Data Association              │      │
   │  │  - Camera: color-aware         │      │
   │  │  - LiDAR: position refinement  │      │
   │  └──────┬───────────────┬─────────┘      │
   │         │ matched       │ new             │
   │         │               │                 │
   │  ┌──────▼───────────────▼─────────┐      │
   │  │  MWEKF Backend                 │      │
   │  │  - State: [x,y,v,θ] + cones    │      │
   │  │  - Dynamics: MPC bicycle model │      │
   │  │  - Measurements: Camera, LiDAR │      │
   │  └──────┬─────────────────────────┘      │
   │         │ 4 Hz (timer)                    │
   │  ┌──────▼─────────────────────────┐      │
   │  │  GraphSLAM Backend             │      │
   │  │  - Global optimization         │      │
   │  │  - Loop closure                │      │
   │  └──────┬─────────────────────────┘      │
   │         │                                 │
   └─────────┼─────────────────────────────────┘
             │
             ├──> /slam/state (continuous)
             ├──> /slam/map/local
             └──> /slam/map/global

Key Advantage
~~~~~~~~~~~~~

**Full Sensor Rate Utilization**: Unlike early stage fusion which downsamples all sensors to match the slowest (LiDAR at 10 Hz), late stage fusion processes camera observations at 30 Hz and LiDAR at 10 Hz independently, providing higher update frequency and better temporal resolution.

Implementation Details
----------------------

Two-Stage Architecture
~~~~~~~~~~~~~~~~~~~~~~~

1. **MWEKF (High Frequency)**: Runs at sensor rates (10-30 Hz)

   - Maintains augmented state: vehicle pose + all cone positions
   - Uses Extended Kalman Filter for continuous state estimation
   - Integrates MPC control inputs for prediction
   - Handles camera and LiDAR measurements separately

2. **GraphSLAM (Low Frequency)**: Runs at 4 Hz (250 ms timer)

   - Performs batch optimization over longer time horizon
   - Corrects accumulated EKF drift
   - Updates MWEKF state with optimized values

Node: ``GraphSLAM_MWEKF``
~~~~~~~~~~~~~~~~~~~~~~~~~

**File:** ``slam_ws/graphslam_global/graphslam_global/MWEKF/graphslam_frontend_mwekf.py``

MWEKF Backend
-------------

**File:** ``slam_ws/graphslam_global/graphslam_global/MWEKF/mwekf_backend.py``

State Vector
~~~~~~~~~~~~

The MWEKF maintains an augmented state combining vehicle and map:

.. math::

   \mathbf{x} = \begin{bmatrix}
   x \\ y \\ v \\ \theta \\
   l_{1,x} \\ l_{1,y} \\
   l_{2,x} \\ l_{2,y} \\
   \vdots
   \end{bmatrix}

Where:

- :math:`(x, y)`: Vehicle position in global frame
- :math:`v`: Forward velocity
- :math:`\theta`: Heading angle
- :math:`(l_{i,x}, l_{i,y})`: Position of cone :math:`i`

Dynamics Model
~~~~~~~~~~~~~~

Uses bicycle model with MPC control inputs :math:`\mathbf{u} = [a, \delta]^T`:

.. math::

   \begin{aligned}
   \dot{x} &= v \cos(\theta + \beta) \\
   \dot{y} &= v \sin(\theta + \beta) \\
   \dot{v} &= a \\
   \dot{\theta} &= \frac{v}{l_r} \sin(\beta)
   \end{aligned}

Where slip angle:

.. math::

   \beta = \arctan\left(\frac{l_r \tan(\delta)}{l_f + l_r}\right)

Vehicle parameters: :math:`l_f` (front wheelbase), :math:`l_r` (rear wheelbase)

**Note:** Cone positions are static, so :math:`\dot{l}_i = 0`.

Measurement Models
~~~~~~~~~~~~~~~~~~

1. **Camera Observations** (``update_cones``, type 0)

   Measures cone positions in camera frame:

   .. math::

      \mathbf{z}^{cam}_i = R(-\theta) (\mathbf{l}_i - \mathbf{p})

   Where:

   - :math:`\mathbf{p} = [x, y]^T`: Vehicle position
   - :math:`R(-\theta)`: Inverse rotation to vehicle frame
   - Provides color information for data association

2. **LiDAR Observations** (``update_cones``, type 1)

   Refines cone positions with higher accuracy:

   .. math::

      \mathbf{z}^{lidar}_i = R(-\theta) (\mathbf{l}_i - \mathbf{p})

   - Higher measurement confidence (lower R matrix values)
   - No color information, relies on position matching only

3. **IMU** (``update``, type 2)

   Heading measurement:

   .. math::

      z^{imu} = \theta

4. **Wheel Speeds** (``update``, type 3)

   Velocity measurement:

   .. math::

      z^{ws} = v

5. **GraphSLAM Updates** (``update``, type 4, 5)

   Periodic corrections from batch optimization:

   - Type 4: Vehicle pose :math:`[x, y]^T`
   - Type 5: Full cone map (all landmarks)

Extended Kalman Filter Mathematics
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The MWEKF performs continuous state estimation through a two-step process: prediction (using vehicle dynamics) and update (incorporating sensor measurements).

**Prediction Step:**

Starting with state :math:`\mathbf{x}_k` at time :math:`k`, predict the next state using the nonlinear dynamics model:

.. math::

   \mathbf{x}_{k+1|k} = g(\mathbf{x}_k, \mathbf{u}_k, \Delta t)

Where :math:`g` is the discrete-time dynamics function derived from the bicycle model:

.. math::

   g(\mathbf{x}, \mathbf{u}, \Delta t) = \begin{bmatrix}
   x + v \Delta t \cos(\theta + \beta) \\
   y + v \Delta t \sin(\theta + \beta) \\
   v + a \Delta t \\
   \theta + \frac{v \Delta t}{l_r} \sin(\beta) \\
   l_{1,x} \\
   l_{1,y} \\
   \vdots
   \end{bmatrix}

With slip angle :math:`\beta = \arctan\left(\frac{l_r \tan(\delta)}{l_f + l_r}\right)`

**Covariance Prediction:**

Linearize the dynamics around the current state to compute the Jacobian :math:`F`:

.. math::

   F = \frac{\partial g}{\partial \mathbf{x}}\bigg|_{\mathbf{x}_k, \mathbf{u}_k}

For the vehicle state portion (first 4×4 block):

.. math::

   F_{vehicle} = \begin{bmatrix}
   1 & 0 & \Delta t \cos(\theta + \beta) & -v \Delta t \sin(\theta + \beta) \frac{\partial \beta}{\partial \theta} \\
   0 & 1 & \Delta t \sin(\theta + \beta) & v \Delta t \cos(\theta + \beta) \frac{\partial \beta}{\partial \theta} \\
   0 & 0 & 1 & 0 \\
   0 & 0 & \frac{\Delta t}{l_r} \sin(\beta) & 1 + \frac{v \Delta t}{l_r} \cos(\beta) \frac{\partial \beta}{\partial \theta}
   \end{bmatrix}

The landmark blocks remain identity since landmarks are static:

.. math::

   F_{landmarks} = I_{2N \times 2N}

Propagate the covariance:

.. math::

   P_{k+1|k} = F_k P_k F_k^T + Q

Where :math:`Q` is the process noise covariance (default: 0.3 × I).

**Measurement Update:**

When a measurement :math:`\mathbf{z}` arrives, compute the measurement prediction:

.. math::

   \hat{\mathbf{z}} = h(\mathbf{x}_{k+1|k})

The measurement model depends on sensor type:

*For cone observations (camera or LiDAR):*

.. math::

   h_{cone}(\mathbf{x}) = R(-\theta) \begin{bmatrix} l_i - x \\ l_i - y \end{bmatrix} = \begin{bmatrix}
   \cos(\theta)(l_{i,x} - x) + \sin(\theta)(l_{i,y} - y) \\
   -\sin(\theta)(l_{i,x} - x) + \cos(\theta)(l_{i,y} - y)
   \end{bmatrix}

*For IMU heading:*

.. math::

   h_{imu}(\mathbf{x}) = \theta

*For wheel speeds:*

.. math::

   h_{ws}(\mathbf{x}) = v

**Measurement Jacobian:**

Compute the Jacobian :math:`H` of the measurement function:

.. math::

   H = \frac{\partial h}{\partial \mathbf{x}}\bigg|_{\mathbf{x}_{k+1|k}}

For cone observation of landmark :math:`i`:

.. math::

   H_{cone} = \begin{bmatrix}
   -\cos(\theta) & -\sin(\theta) & 0 & h_{x,\theta} & 0 & \cdots & \cos(\theta) & \sin(\theta) & \cdots & 0 \\
   \sin(\theta) & -\cos(\theta) & 0 & h_{y,\theta} & 0 & \cdots & -\sin(\theta) & \cos(\theta) & \cdots & 0
   \end{bmatrix}

Where:

.. math::

   h_{x,\theta} &= -\sin(\theta)(l_{i,x} - x) + \cos(\theta)(l_{i,y} - y) \\
   h_{y,\theta} &= -\cos(\theta)(l_{i,x} - x) - \sin(\theta)(l_{i,y} - y)

The columns corresponding to landmark :math:`i` are :math:`[\cos(\theta), \sin(\theta)]^T` and :math:`[-\sin(\theta), \cos(\theta)]^T`.

**Kalman Gain:**

Compute the innovation covariance:

.. math::

   S = H P_{k+1|k} H^T + R

Where :math:`R` is the measurement noise covariance (sensor-dependent).

Compute the Kalman gain:

.. math::

   K = P_{k+1|k} H^T S^{-1}

**State Update:**

Compute the innovation (measurement residual):

.. math::

   \mathbf{y} = \mathbf{z} - h(\mathbf{x}_{k+1|k})

Update the state:

.. math::

   \mathbf{x}_{k+1|k+1} = \mathbf{x}_{k+1|k} + K \mathbf{y}

Update the covariance:

.. math::

   P_{k+1|k+1} = (I - K H) P_{k+1|k}

**Measurement Noise Parameters:**

Different sensors have different noise characteristics (configured in ``mwekf_backend.py``):

.. math::

   R_{camera} &= 1.8 \times I_{2 \times 2} \text{ (per cone)} \\
   R_{lidar} &= 1.6 \times I_{2 \times 2} \text{ (per cone)} \\
   R_{imu} &= 2.0 \text{ (heading)} \\
   R_{ws} &= 0.5 \text{ (velocity)} \\
   R_{SLAM} &= 0.25 \times I_{2 \times 2} \text{ (GraphSLAM correction)}

**Multi-Cone Updates:**

When multiple cones are observed simultaneously, they can be processed as a batch measurement:

.. math::

   \mathbf{z}_{batch} = \begin{bmatrix} \mathbf{z}_1 \\ \mathbf{z}_2 \\ \vdots \\ \mathbf{z}_n \end{bmatrix}, \quad
   H_{batch} = \begin{bmatrix} H_1 \\ H_2 \\ \vdots \\ H_n \end{bmatrix}, \quad
   R_{batch} = \begin{bmatrix} R_1 & & \\ & R_2 & \\ & & \ddots \end{bmatrix}

This allows the filter to incorporate multiple landmark observations in a single update step, maintaining correlation between measurements.

Measurement Jacobians
~~~~~~~~~~~~~~~~~~~~~

**Cone Observations:**

For cone :math:`i` observed from pose :math:`(x, y, \theta)`:

.. math::

   \frac{\partial h_i}{\partial x} = \begin{bmatrix} -\cos\theta & -\sin\theta \end{bmatrix}

   \frac{\partial h_i}{\partial y} = \begin{bmatrix} \sin\theta & -\cos\theta \end{bmatrix}

   \frac{\partial h_i}{\partial \theta} = \begin{bmatrix}
   -\sin\theta \cdot dx + \cos\theta \cdot dy \\
   -\cos\theta \cdot dx - \sin\theta \cdot dy
   \end{bmatrix}

   \frac{\partial h_i}{\partial l_i} = R(\theta)

Where :math:`dx = l_{i,x} - x`, :math:`dy = l_{i,y} - y`.

Data Association
----------------

Camera-Based Initialization
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Camera observations can initialize new cones because they provide color information:

.. code-block:: python

   def data_association(msg: ConesCartesian, color: bool):
       for cone in camera_observations:
           # Transform to global frame
           cone_global = rotate_and_translate(cone, vehicle_pose)

           # Match based on position AND color
           matches = slam_map[
               (distance < threshold) &
               (color == cone.color)
           ]

           if no_match:
               new_cones.append(cone)  # Initialize new landmark
           else:
               matched_cones.append((map_idx, cone))

**Matching Thresholds:**

- Camera: ``max_landmark_distance_camera`` (typically ~1.5-2.0m)
- LiDAR: ``max_landmark_distance_lidar`` (typically ~1.0-1.5m)

LiDAR-Based Refinement
~~~~~~~~~~~~~~~~~~~~~~~

LiDAR observations only match existing cones (cannot initialize new ones):

.. code-block:: python

   def data_association(msg: ConesCartesian, color: False):
       for cone in lidar_observations:
           cone_global = rotate_and_translate(cone, vehicle_pose)

           # Match based on position only (no color)
           matches = slam_map[distance < threshold]

           if no_match:
               # Ignore unmatched LiDAR points
               pass
           else:
               # Refine existing cone position
               matched_cones.append((map_idx, cone))

This prevents LiDAR noise from creating spurious landmarks while allowing high-precision position updates.

Periodic GraphSLAM Sync
------------------------

Timer Callback (4 Hz)
~~~~~~~~~~~~~~~~~~~~~

**File:** ``graphslam_frontend_mwekf.py:52``

.. code-block:: python

   def load_mwekf_to_slam():
       # 1. Get current MWEKF estimates
       pos = mwekf.state[0:2]
       cones = mwekf.get_cones()  # All cones with colors

       # 2. Transform to local frame for GraphSLAM
       local_cones = local_cones(cones, return_local_frame=True,
                                  return_indices=True)

       # 3. Update GraphSLAM graph
       slam.update_graph(dx=pos-last_pos,
                          matched_cones=local_cones)
       slam.solve_graph()

       # 4. Get optimized estimates
       optimized_pose = slam.get_positions()[-1]
       optimized_cones = slam.get_cones()

       # 5. Feed back to MWEKF
       mwekf.update(optimized_pose, measurement_type=4)
       mwekf.update_cones(optimized_cones, measurement_type=5)

**Benefits:**

- Corrects EKF drift using global optimization
- Maintains consistency between local EKF and global map
- Enables loop closure detection
- Smooths trajectory estimates

Configuration Parameters
-------------------------

MWEKF Settings (in ``all_settings/MWEKFSettings``):

+----------------------------------+-------------+-------------------------------------------------------+
| **Parameter**                    | **Default** | **Description**                                       |
+==================================+=============+=======================================================+
| ``max_landmark_distance_camera`` | 2.0 m       | Matching threshold for camera observations            |
+----------------------------------+-------------+-------------------------------------------------------+
| ``max_landmark_distance_lidar``  | 1.5 m       | Matching threshold for LiDAR observations             |
+----------------------------------+-------------+-------------------------------------------------------+

Process/Measurement Noise (in ``mwekf_backend.py``):

+------------------+-------------+-------------------------------------------------------+
| **Parameter**    | **Default** | **Description**                                       |
+==================+=============+=======================================================+
| ``Q``            | 0.3 * I     | Process noise covariance (vehicle state)              |
+------------------+-------------+-------------------------------------------------------+
| ``R_camera``     | 1.8 * I     | Camera measurement noise (per cone)                   |
+------------------+-------------+-------------------------------------------------------+
| ``R_lidar``      | 1.6 * I     | LiDAR measurement noise (per cone)                    |
+------------------+-------------+-------------------------------------------------------+
| ``R_imu``        | 2.0 * I     | IMU heading noise                                     |
+------------------+-------------+-------------------------------------------------------+
| ``R_wheelspeeds``| 0.5 * I     | Wheel speed velocity noise                            |
+------------------+-------------+-------------------------------------------------------+
| ``R_SLAM``       | 0.25 * I    | GraphSLAM pose correction noise                       |
+------------------+-------------+-------------------------------------------------------+

Comparison to Early Stage
--------------------------

+-------------------------+----------------------+-------------------------+
| **Aspect**              | **Early Stage**      | **Late Stage (MWEKF)**  |
+=========================+======================+=========================+
| Camera update rate      | 10 Hz (downsampled)  | 30 Hz (native)          |
+-------------------------+----------------------+-------------------------+
| LiDAR update rate       | 10 Hz                | 10 Hz                   |
+-------------------------+----------------------+-------------------------+
| State update rate       | 10 Hz (at solve)     | 30 Hz (continuous)      |
+-------------------------+----------------------+-------------------------+
| New cone initialization | Perception           | Camera in SLAM          |
+-------------------------+----------------------+-------------------------+
| Cone refinement         | Perception           | LiDAR in SLAM           |
+-------------------------+----------------------+-------------------------+
| Control integration     | None                 | MPC commands in EKF     |
+-------------------------+----------------------+-------------------------+

Code Reference
--------------

**Main Entry Points:**

.. code-block:: python

   # Frontend
   slam_ws/graphslam_global/graphslam_global/MWEKF/graphslam_frontend_mwekf.py:27
   class GraphSLAM_MWEKF(Node)

   # Backend
   slam_ws/graphslam_global/graphslam_global/MWEKF/mwekf_backend.py:20
   class MWEKF_Backend()

**Key Methods:**

- ``camera_callback()`` - Line 93: Camera observation processing
- ``lidar_callback()`` - Line 117: LiDAR observation processing
- ``data_association()`` - Line 129: Match cones to map
- ``load_mwekf_to_slam()`` - Line 190: Periodic GraphSLAM sync
- ``update()`` - mwekf_backend.py:275: EKF update (scalar measurements)
- ``update_cones()`` - mwekf_backend.py:304: EKF update (cone observations)
- ``h_cones()`` - mwekf_backend.py:55: Measurement model
- ``jac_cones()`` - mwekf_backend.py:84: Measurement Jacobian
