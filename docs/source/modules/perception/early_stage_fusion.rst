Early Stage Fusion
==================

Overview
--------

The Early Stage Fusion perception system combines camera-based object detection with LiDAR point cloud data to achieve robust 3D cone localization. By projecting LiDAR points onto camera images and extracting depth information from segmented cone regions, this approach leverages the strengths of both sensors: the semantic understanding of cameras and the precise 3D measurements of LiDAR.

**Key Concept:** LiDAR points are projected onto camera image planes, then YOLO segmentation masks are used to identify which 3D points correspond to detected cones, providing accurate distance and position measurements.

System Architecture
-------------------

The early stage fusion system integrates:

- **Two Intel RealSense Cameras**: RGB cameras for visual cone detection

  - **Left Camera (D435i)**: Left side of vehicle, mounted upside down (images flipped 180°)
  - **Right Camera (D435)**: Right side of vehicle

- **LiDAR Sensor**: Robosense LiDAR providing 3D point cloud data (subscribes to ``rslidar_points`` topic)

The system processes each camera independently with synchronized LiDAR data, performing:

1. Camera image acquisition and YOLO-based cone detection
2. LiDAR point cloud filtering and projection onto camera frames
3. 3D position extraction using segmentation masks and projected points
4. Cone position publishing with color classification

Early Stage Fusion Node
------------------------

The ``EarlyStageFusionNode`` class manages the sensor fusion pipeline.

Key Features
~~~~~~~~~~~~

- **Multi-Sensor Fusion**: Combines camera RGB with LiDAR 3D measurements
- **Extrinsic Calibration**: Uses calibrated rotation and translation matrices to transform LiDAR points to camera frames
- **Ground Plane Filtering**: Removes ground points using fitted plane equation
- **Temporal Synchronization**: Only processes when camera and LiDAR timestamps are within threshold (``max_dt``)
- **Dual Camera Processing**: Independently processes left and right camera streams
- **YOLO Segmentation**: Instance segmentation provides precise cone boundaries
- **Robust Position Estimation**: Uses median of multiple LiDAR points within segmentation masks
- **Duplicate Removal**: Filters overlapping detections based on centroid proximity

ROS Topics
~~~~~~~~~~

**Subscribed Topics:**

.. list-table::
   :widths: 40 30 30
   :header-rows: 1

   * - Topic
     - Type
     - Description
   * - ``/camera/realsense_imu/color/image_raw``
     - sensor_msgs/Image
     - Left camera RGB image
   * - ``/camera/realsense2/color/image_raw``
     - sensor_msgs/Image
     - Right camera RGB image
   * - ``rslidar_points``
     - sensor_msgs/PointCloud2
     - LiDAR point cloud data

**Published Topics:**

.. list-table::
   :widths: 40 30 30
   :header-rows: 1

   * - Topic
     - Type
     - Description
   * - ``/perception_cones``
     - ConesCartesian
     - Detected cone positions (x, y, color)
   * - ``/perception_cones_viz``
     - PointCloud2
     - Visualization of detected cones
   * - ``/yolo_pub_1``
     - sensor_msgs/Image
     - Left camera YOLO annotated image
   * - ``/yolo_pub_2``
     - sensor_msgs/Image
     - Right camera YOLO annotated image

Processing Pipeline
-------------------

The fusion pipeline processes each camera frame when synchronized with LiDAR data:

1. **Temporal Synchronization**

   Processing is triggered only when the time difference between camera and LiDAR messages is below ``max_dt`` threshold:

   .. code-block:: python

      if abs(last_left_time - last_lidar_time) < settings.max_dt:
          process(left=True)

2. **Point Cloud Preprocessing**

   LiDAR points are filtered to remove ground plane and distant points:

   .. code-block:: python

      # Remove NaN values
      points3D = points3D[~np.isnan(points3D).any(axis=1)]

      # Filter by ground plane distance and range
      points3D = filter_points_by_plane_and_distance(points3D)

   The ground plane filter uses a fitted plane equation:

   .. math::

      ax + by + cz + d = 0

   Points are kept if:

   - Distance from plane: ``0.02 < distance < 5.0`` meters
   - Distance from origin: ``distance ≤ 20.0`` meters

3. **LiDAR-to-Camera Projection**

   3D LiDAR points are projected onto the 2D camera image using calibrated extrinsic parameters. This involves transforming points from the LiDAR coordinate frame to the camera coordinate frame, then projecting them onto the 2D image plane.

   **Mathematical Formulation**

   Given a 3D point in LiDAR coordinates :math:`\mathbf{P}_L = [x_L, y_L, z_L]^T`, we first transform it to camera coordinates using the extrinsic parameters:

   .. math::

      \mathbf{P}_C = R \mathbf{P}_L + \mathbf{T}

   where:

   - :math:`R \in \mathbb{R}^{3 \times 3}` is the rotation matrix transforming from LiDAR frame to camera frame
   - :math:`\mathbf{T} \in \mathbb{R}^{3 \times 1}` is the translation vector from LiDAR origin to camera origin
   - :math:`\mathbf{P}_C = [x_C, y_C, z_C]^T` is the point in camera coordinates

   **Rotation Matrix Application**

   The rotation matrix :math:`R` consists of three orthonormal column vectors representing the camera frame axes expressed in LiDAR coordinates:

   .. math::

      R = \begin{bmatrix} r_{11} & r_{12} & r_{13} \\ r_{21} & r_{22} & r_{23} \\ r_{31} & r_{32} & r_{33} \end{bmatrix}

   The matrix multiplication :math:`R \mathbf{P}_L` rotates the LiDAR point to align with the camera's orientation. This is essential because the LiDAR and camera sensors are mounted at different angles on the vehicle.

   **Homogeneous Coordinates Formulation**

   For computational efficiency, we use homogeneous coordinates to combine rotation and translation into a single transformation:

   .. math::

      \tilde{\mathbf{P}}_C = \begin{bmatrix} x_C \\ y_C \\ z_C \\ 1 \end{bmatrix} =
      \begin{bmatrix} R & \mathbf{T} \\ \mathbf{0}^T & 1 \end{bmatrix}
      \begin{bmatrix} x_L \\ y_L \\ z_L \\ 1 \end{bmatrix} =
      \begin{bmatrix} R & \mathbf{T} \end{bmatrix}
      \begin{bmatrix} \mathbf{P}_L \\ 1 \end{bmatrix}

   This 3×4 extrinsic matrix :math:`[R | \mathbf{T}]` transforms homogeneous LiDAR points to camera coordinates.

   **Projection to Image Plane**

   Once in camera coordinates, points are projected to the 2D image plane using the camera intrinsic matrix:

   .. math::

      \mathbf{p}_{img} = K \mathbf{P}_C =
      \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}
      \begin{bmatrix} x_C \\ y_C \\ z_C \end{bmatrix} =
      \begin{bmatrix} f_x x_C + c_x z_C \\ f_y y_C + c_y z_C \\ z_C \end{bmatrix}

   **Full Projection Pipeline**

   Combining the extrinsic and intrinsic transformations into a single projection matrix:

   .. math::

      P = K [R | \mathbf{T}]

   The complete projection from 3D LiDAR point to 2D image coordinates is:

   .. math::

      s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} =
      K [R | \mathbf{T}]
      \begin{bmatrix} x_L \\ y_L \\ z_L \\ 1 \end{bmatrix} =
      P \begin{bmatrix} \mathbf{P}_L \\ 1 \end{bmatrix}

   where:

   - :math:`s = z_C` is the depth (scale factor) in camera coordinates
   - :math:`(u, v)` are the pixel coordinates in the image
   - :math:`P \in \mathbb{R}^{3 \times 4}` is the full projection matrix

   **Normalization to Pixel Coordinates**

   The final pixel coordinates are obtained by dividing by the depth:

   .. math::

      u = \frac{f_x x_C + c_x z_C}{z_C} = \frac{f_x x_C}{z_C} + c_x

      v = \frac{f_y y_C + c_y z_C}{z_C} = \frac{f_y y_C}{z_C} + c_y

   This perspective division converts from homogeneous to Euclidean coordinates, mapping 3D points to 2D pixel locations.

   **Implementation**

   .. code-block:: python

      # Create projection matrix: P = K @ [R | T]
      RT = np.hstack((R, T.T))  # 3x4 extrinsic matrix
      P = camera_matrix @ RT     # 3x4 projection matrix

      # Project 3D points to 2D image plane
      points2D_homogeneous = P @ points3D_homogeneous.T
      points2D = (points2D_homogeneous[:2, :] / points2D_homogeneous[2, :]).T

      # Keep only points within image bounds
      inrange = (points2D[:, 0] >= 0) & (points2D[:, 1] >= 0) &
                (points2D[:, 0] < w-1) & (points2D[:, 1] < h-1)

   Where:

   - ``K``: 3×3 camera intrinsic matrix
   - ``R``: 3×3 rotation matrix (LiDAR to camera)
   - ``T``: 3×1 translation vector (LiDAR to camera)

4. **YOLO Detection**

   Color images are processed through YOLO model for cone segmentation:

   .. code-block:: python

      segmentation_outputs, classes, conf, annotated_img = model_operator.predict(img)

   Returns:

   - Segmentation masks (polygons) for each detected cone
   - Class predictions
   - Confidence scores
   - Annotated visualization image

5. **3D Position Extraction**

   For each detected cone above confidence threshold:

   .. code-block:: python

      # Create binary mask from segmentation polygon
      mask = np.zeros((h, w), dtype=np.uint8)
      vertices = np.array(segmentation_output, np.int32)

      # Shrink polygon toward centroid to reduce boundary noise
      centroid = np.average(vertices, axis=0)
      vertices = centroid + 0.9 * (vertices - centroid)
      vertices = centroid + 0.5 * (vertices - centroid)

      cv2.fillPoly(mask, [vertices], 1)

      # Find projected LiDAR points inside mask
      in_polygon = mask[points2D[:, 1], points2D[:, 0]] == 1
      points_in_polygon = points3D[in_polygon]

      # Compute cone position using median
      if len(points_in_polygon) > 10:
          x_pos = np.median(points_in_polygon[:, 0])
          y_pos = np.median(points_in_polygon[:, 1])

   **Polygon Shrinking**: The segmentation mask is shrunk to 90% and then 50% of its size to avoid including background points near cone edges.

6. **Duplicate Filtering**

   Multiple detections of the same cone (from overlapping masks) are filtered by checking centroid proximity:

   .. code-block:: python

      # Remove detections with centroids closer than 200 pixels
      if np.linalg.norm(prev_centroid - centroid) < 200:
          # Remove previous detection, keep current one

7. **Color Classification**

   YOLO classes are mapped to FEB cone color codes:

   .. code-block:: python

      classesToActual = {0: 0, 1: 1, 2: 7, 3: 8, 4: 9}
      yolo_class_to_feb_class = {8: 2, 1: 1, 0: 0, 7: 0, 9: 0}

   Resulting in:

   - Color 0: Unknown/other cones
   - Color 1: Yellow cones
   - Color 2: Blue cones

8. **Publishing**

   Detected cones are published with timestamp from LiDAR message:

   .. code-block:: python

      cones_msg.header = recieved_header  # Use LiDAR timestamp
      cones_msg.x = cones_x  # List of x positions
      cones_msg.y = cones_y  # List of y positions
      cones_msg.color = cones_color  # List of color codes

Calibration Requirements
------------------------

Intrinsic Calibration
~~~~~~~~~~~~~~~~~~~~~

Each camera requires a calibrated intrinsic matrix:

.. math::

   K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}

Where:

- (fx, fy): Focal lengths in pixels
- (cx, cy): Principal point (optical center)

Configured via ``EarlyStageFusionSettings.left_intrinsic`` and ``right_intrinsic``.

Extrinsic Calibration
~~~~~~~~~~~~~~~~~~~~~

The transformation from LiDAR frame to camera frame requires:

- **Rotation Matrix (R)**: 3×3 matrix defining orientation relationship
- **Translation Vector (T)**: 3×1 vector defining position offset

Configured via:

- ``EarlyStageFusionSettings.left_R``, ``left_T`` for left camera
- ``EarlyStageFusionSettings.right_R``, ``right_T`` for right camera

Ground Plane Calibration
~~~~~~~~~~~~~~~~~~~~~~~~

Ground plane coefficients define the ground surface equation:

.. math::

   ax + by + cz + d = 0

Configured via ``LiDAROnlySettings.ground_plane_coefficients = (a, b, c, d)``.

Configuration Parameters
------------------------

From ``EarlyStageFusionSettings``:

.. list-table::
   :widths: 40 60
   :header-rows: 1

   * - Parameter
     - Description
   * - ``left_intrinsic``
     - 3×3 camera intrinsic matrix for left camera
   * - ``right_intrinsic``
     - 3×3 camera intrinsic matrix for right camera
   * - ``left_R``
     - 3×3 rotation matrix (LiDAR to left camera frame)
   * - ``left_T``
     - 3×1 translation vector (LiDAR to left camera frame)
   * - ``right_R``
     - 3×3 rotation matrix (LiDAR to right camera frame)
   * - ``right_T``
     - 3×1 translation vector (LiDAR to right camera frame)
   * - ``max_dt``
     - Maximum time difference for sensor synchronization (seconds)
   * - ``yolo_min_confidence``
     - Minimum YOLO confidence threshold (e.g., 0.5)

From ``LiDAROnlySettings``:

.. list-table::
   :widths: 40 60
   :header-rows: 1

   * - Parameter
     - Description
   * - ``ground_plane_coefficients``
     - Tuple (a, b, c, d) defining ground plane equation

Image Processing Notes
----------------------

**Left Camera Flipping**

The left camera is mounted upside down, requiring 180° rotation:

.. code-block:: python

   left_img = cv2.flip(left_img, -1)  # Flip both axes

**Image Resolution**

- Left camera: 1280×720 pixels
- Right camera: 640×480 pixels

**Coordinate Frames**

- **LiDAR Frame**: Origin at LiDAR sensor
- **Camera Frame**: Origin at camera optical center, Z-axis pointing forward
- **Vehicle Frame**: Published cone positions in vehicle coordinates (x forward, y left)

Model Operations
----------------

The ``ModelOperations`` class manages YOLO model loading and inference.

Initialization
~~~~~~~~~~~~~~

.. code-block:: python

   model_operator = ModelOperations(root_dir)

Loads the YOLO segmentation model from:

.. code-block:: python

   pkg_path = get_package_share_directory('early_stage_fusion')
   model_path = os.path.join(pkg_path, 'segment_bounding_box_cones.pt')

The model is fused for optimized inference:

.. code-block:: python

   model.fuse()  # Fuses Conv2d + BatchNorm2d layers

Prediction
~~~~~~~~~~

.. code-block:: python

   segmentation_outputs, classes, conf, annotated_img = model_operator.predict(img)

Returns:

- ``segmentation_outputs``: List of polygons (each polygon is list of (x,y) points)
- ``classes``: List of class IDs for each detection
- ``conf``: List of confidence scores for each detection
- ``annotated_img``: BGR image with visualized detections

Advantages of Camera-LiDAR Fusion
----------------------------------

**Semantic Understanding + Precise Depth**

- Cameras provide rich visual features for object detection
- LiDAR provides accurate 3D measurements without depth ambiguity

**Robustness to Lighting**

- LiDAR is unaffected by lighting conditions (works in darkness)
- Camera detection handles texture and color discrimination

**Extended Range**

- LiDAR effective range: ~20-100+ meters
- Camera detection range: ~15 meters
- Fusion provides accurate detection in LiDAR's effective range

**Challenges**

- Requires precise extrinsic calibration between sensors
- Temporal synchronization needed for moving vehicle
- Increased computational complexity
- Sparse LiDAR points may miss small/distant cones

Debugging Tools
---------------

The module includes a debug visualization function:

.. code-block:: python

   x, y, color = get_distances_debug(segmentation_outputs, classes, conf,
                                      h, w, points2D, points3D, img)

This displays:

- Segmentation polygon boundaries (blue lines)
- All projected LiDAR points (green dots)
- LiDAR points inside polygon (red dots)
- Polygon centroid (red circle)

Press any key to advance through detections.

Performance Considerations
--------------------------

- **Processing Rate**: Limited by YOLO inference (~30-60 FPS) and point cloud size
- **Latency**: Includes image acquisition, LiDAR capture, projection, YOLO inference, and position extraction
- **Accuracy**: Depends on calibration quality, LiDAR point density, and cone visibility
- **Range**: Effective up to ~20 meters (configurable via distance filtering)
- **Point Density**: Sparse LiDAR points in distant regions may reduce accuracy

Usage Example
-------------

.. code-block:: python

   import rclpy
   from early_stage_fusion.dual_camera import EarlyStageFusionNode

   rclpy.init()
   node = EarlyStageFusionNode()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()

API Reference
-------------

.. automodule:: perception.early_stage_fusion.early_stage_fusion.dual_camera
   :members:
   :undoc-members:
   :show-inheritance:

.. automodule:: perception.early_stage_fusion.early_stage_fusion.model_operations
   :members:
   :undoc-members:
   :show-inheritance:
