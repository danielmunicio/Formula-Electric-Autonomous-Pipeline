# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = 'FEB System Integration'
copyright = '2025, Daniel Municio'
author = 'Daniel Municio'
release = '1.0.0'

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = [
    'sphinx.ext.autodoc',
    'sphinx.ext.viewcode',
    'sphinx.ext.napoleon',
]

templates_path = ['_templates']
exclude_patterns = []

# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

html_theme = 'sphinx_rtd_theme'
html_static_path = ['_static']

# -- Path setup --------------------------------------------------------------

import os
import sys
sys.path.insert(0, os.path.abspath('../..'))
# Add SLAM workspace paths
sys.path.insert(0, os.path.abspath('../../slam_ws'))
sys.path.insert(0, os.path.abspath('../../slam_ws/graphslam_global'))
sys.path.insert(0, os.path.abspath('../../slam_ws/graphslam_global/graphslam_global'))
sys.path.insert(0, os.path.abspath('../../slam_ws/graphslam_global/graphslam_global/MWEKF'))
# Add MPC paths
sys.path.insert(0, os.path.abspath('../../mpc'))
sys.path.insert(0, os.path.abspath('../../mpc/mpc'))
# Add path planning paths
sys.path.insert(0, os.path.abspath('../../local_path'))
sys.path.insert(0, os.path.abspath('../../local_path/local_path'))
sys.path.insert(0, os.path.abspath('../../global_path'))
sys.path.insert(0, os.path.abspath('../../global_path/global_path'))

# -- Autodoc configuration ---------------------------------------------------

# Configure autodoc behavior
autodoc_default_options = {
    'members': True,
    'undoc-members': True,
    'show-inheritance': True,
    'member-order': 'bysource',
}

# Mock imports for modules that may not be available during doc build
autodoc_mock_imports = [
    'rclpy',
    'sensor_msgs',
    'geometry_msgs',
    'feb_msgs',
    'ros2_numpy',
    'ultralytics',
    'open3d',
    'sklearn',
    'cuml',
    'cupy',
    'cv2',
    'pyrealsense2',
    'all_settings',
    'cv_bridge',
    'std_msgs',
    'eufs_msgs',
    'numpy',
    'matplotlib',
    'transforms3d',
    'tf2_ros',
    'tf2_geometry_msgs',
    'image_geometry',
    'scipy',
    'ackermann_msgs',
    'nav_msgs',
    'casadi',
    'control',
]

# Configure autodoc to be more lenient with import errors
autodoc_inherit_docstrings = False
autodoc_typehints = 'description'

# Workaround for modules with relative imports
# Since the SLAM modules use relative imports and can't be imported directly,
# we'll just document what we can (GraphSLAMSolve and utility_functions work fine)
