from ultralytics import YOLO
import os
from ament_index_python.packages import get_package_share_directory

class ModelOperations:

    def __init__(self, root_dir):
        """
        Initializes the YOLO model
        """
        pkg_path = get_package_share_directory('early_stage_fusion')
        model_path = os.path.join(pkg_path, 'segment_bounding_box_cones.pt')
        self.model_path = model_path
        self.model = YOLO(self.model_path)
        self.model.fuse()
    
    def predict(self, img):
        """
        Runs the YOLO model on a given image
        """
        results = self.model.predict(source=img, save=True, save_txt=True)
        annotated_img = results[0].plot()
        classes = results[0].boxes.cls.tolist()
        conf = results[0].boxes.conf.tolist()
        segmentation_outputs = []
        scale_x, scale_y = img.shape[:2]
        scale_x = 1
        scale_y = 1
        for result in results:
            masks = result.masks
            if masks is not None:
                masks = masks.xy
                for mask in masks:
                    scaled_mask = [(int(x * scale_x), int(y * scale_y)) for x, y in mask]
                    segmentation_outputs.append(scaled_mask)
        return segmentation_outputs, classes, conf, annotated_img
