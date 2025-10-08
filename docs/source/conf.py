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

# -- Autodoc configuration ---------------------------------------------------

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
]
