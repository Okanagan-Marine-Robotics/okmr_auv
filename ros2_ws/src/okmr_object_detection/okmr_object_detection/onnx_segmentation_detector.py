import onnxruntime as ort
import okmr_object_detection.detector
from okmr_object_detection.detector import ObjectDetectorNode
import rclpy
import numpy as np
import numpy.typing as npt
import cv2
import cv2.typing as cvt
import os
import json
import threading
from typing import Tuple, Optional, Any
from okmr_msgs.srv import ChangeModel, SetInferenceCamera


def _sigmoid(x: npt.NDArray[Any]):
    return 1 / (1 + np.exp(-x))


# Reason why file is so long is from pre+post process methods i found to be necessary when testing outside of ros2


class OnnxSegmentationDetector(ObjectDetectorNode):
    def __init__(self) -> None:
        super().__init__(node_name="onnx_segmentation_detector")

        default_providers: list[str | tuple[str, dict[str, Any]]] = [
            (
                "TensorrtExecutionProvider",
                {
                    "trt_fp16_enable": True,
                    "trt_engine_cache_enable": True,
                    "trt_engine_cache_path": "trt_cache",
                },
            ),
            "CUDAExecutionProvider",
            "CPUExecutionProvider",
        ]
        self.declare_parameter("model_path", "gate.onnx")
        self.declare_parameter("conf_threshold", 0.4)
        self.declare_parameter("mask_threshold", 0.3)
        self.declare_parameter("input_size", 640)
        self.declare_parameter("top_k", 5)  # -1 means no limit
        self.declare_parameter("providers", json.dumps(default_providers))
        self.declare_parameter("debug", True)

        # Get parameters
        model_filename = (
            self.get_parameter("model_path").get_parameter_value().string_value
        )
        
        # Check if it's a full path or just filename
        if os.path.isabs(model_filename):
            self.model_path: str = model_filename
        else:
            # Use the installed models directory
            from ament_index_python.packages import get_package_share_directory
            package_share = get_package_share_directory('okmr_object_detection')
            self.model_path: str = os.path.join(package_share, 'models', model_filename)
        self.conf_threshold: float = (
            self.get_parameter("conf_threshold").get_parameter_value().double_value
        )
        self.mask_threshold: float = (
            self.get_parameter("mask_threshold").get_parameter_value().double_value
        )
        self.input_size: int = (
            self.get_parameter("input_size").get_parameter_value().integer_value
        )
        self.top_k: int | None = self.get_parameter("top_k").get_parameter_value().integer_value
        raw_providers: str = (
            self.get_parameter("providers").get_parameter_value().string_array_value
        )
        parsed = json.loads(raw_providers) if raw_providers else default_providers
        self.providers: list[str | tuple[str, dict[str, Any]]] = [
            (item[0], item[1]) if isinstance(item, list) and len(item) == 2 else item
            for item in parsed
        ]
        self.debug: bool = self.get_parameter("debug").get_parameter_value().bool_value

        if self.top_k == -1:
            self.top_k = None

        # Model mapping
        self.model_mapping = {
            ChangeModel.Request.GATE: "gate.onnx",
            ChangeModel.Request.SHARK: "shark.onnx",
            ChangeModel.Request.SWORDFISH: "swordfish.onnx",
            ChangeModel.Request.PATH_MARKER: "path_marker.onnx",
            ChangeModel.Request.SLALOM_CENTER: "slalom_center.onnx",
            ChangeModel.Request.SLALOM_OUTER: "slalom_outer.onnx",
            ChangeModel.Request.DROPPER_BIN: "dropper_bin.onnx",
            ChangeModel.Request.TORPEDO_BOARD: "torpedo_board.onnx"
        }

        # Create services
        self.change_model_srv = self.create_service(
            ChangeModel,
            '/change_model',
            self.change_model_callback
        )

        self.set_inference_camera_srv = self.create_service(
            SetInferenceCamera,
            '/set_inference_camera',
            self.set_inference_camera_callback
        )
        
        # Camera state tracking
        self.camera_mode = SetInferenceCamera.Request.FRONT_CAMERA  # Default to front camera
        self.inference_enabled = True

        
        self.model_lock = threading.Lock()

        self.load_model()

        self.get_logger().info(f"providers: {self.providers}")
        self.get_logger().info(f"ONNX Segmentation Detector initialized")
        self.get_logger().info(f"Model: {self.model_path}")
        self.get_logger().info(f"Confidence threshold: {self.conf_threshold}")
        self.get_logger().info(f"Input size: {self.input_size}")

    def change_model_callback(
            self, request: ChangeModel.Request, response: ChangeModel.Response
        ) -> ChangeModel.Response:
        """Service callback to change the model file"""
        with self.model_lock:
            try:
                if request.model_id not in self.model_mapping:
                    response.success = False
                    response.message = f"Invalid model ID: {request.model_id}. Valid IDs are: {list(self.model_mapping.keys())}"
                    return response

                # Get the model filename
                model_filename = self.model_mapping[request.model_id]
                
                # Construct the full path to the installed models directory
                from ament_index_python.packages import get_package_share_directory
                package_share = get_package_share_directory('okmr_object_detection')
                new_model_path = os.path.join(package_share, 'models', model_filename)
                
                # Check if the model file exists
                if not os.path.isfile(new_model_path):
                    response.success = False
                    response.message = f"Model file not found: {new_model_path}"
                    return response

                # Update the model path and reload
                old_model = self.model_path
                self.model_path = new_model_path
                
                try:
                    self.load_model()
                    response.success = True
                    response.message = f"Successfully changed model from {os.path.basename(old_model)} to {model_filename}"
                    self.get_logger().info(f"Model changed to: {self.model_path}")
                    
                except Exception as e:
                    # Revert to old model if loading fails
                    self.model_path = old_model
                    self.load_model()
                    response.success = False
                    response.message = f"Failed to load new model, reverted to previous: {str(e)}"
                    
            except Exception as e:
                response.success = False
                response.message = f"Service error: {str(e)}"
            
        return response

    def set_inference_camera_callback(
            self, request: SetInferenceCamera.Request, response: SetInferenceCamera.Response
        ) -> SetInferenceCamera.Response:
        """Service callback to set inference camera mode"""
        try:
            if request.camera_mode == SetInferenceCamera.Request.DISABLED:
                self.inference_enabled = False
                self.camera_mode = request.camera_mode
                response.success = True
                response.message = "Inference disabled"
                self.get_logger().info("Inference disabled")
                
            elif request.camera_mode == SetInferenceCamera.Request.FRONT_CAMERA:
                self.inference_enabled = True
                self.camera_mode = request.camera_mode
                response.success = True
                response.message = "Inference enabled for front camera"
                self.get_logger().info("Inference enabled for front camera")
                
            elif request.camera_mode == SetInferenceCamera.Request.BOTTOM_CAMERA:
                self.inference_enabled = True
                self.camera_mode = request.camera_mode
                response.success = True
                response.message = "Inference enabled for bottom camera"
                self.get_logger().info("Inference enabled for bottom camera")
                
            else:
                response.success = False
                response.message = f"Invalid camera mode: {request.camera_mode}. Valid modes: 0=disabled, 1=front, 2=bottom"
                
        except Exception as e:
            response.success = False
            response.message = f"Service error: {str(e)}"
            
        return response

    def load_model(self) -> None:
        """Load the ONNX model"""
        if not os.path.isfile(self.model_path):
            self.get_logger().error(f"ONNX model not found: {self.model_path}")
            raise FileNotFoundError(f"ONNX model not found: {self.model_path}")

        try:
            self.session = ort.InferenceSession(
                self.model_path, providers=self.providers
            )

            # Inspect output names & shapes
            outs = self.session.get_outputs()
            names_shapes = [(o.name, o.shape) for o in outs]

            self.get_logger().debug("")
            
            for i,( n, s) in enumerate(names_shapes):
                self.get_logger().debug(f"ONNX output {i}:  {n} shape={s}")

            # Single-input name
            self.input_name = self.session.get_inputs()[0].name

            # Determine model type based on number of outputs
            if len(outs) == 3:
                # Standard seg export: [det, coefs, proto]
                det3, coef3, proto3 = outs
                self.det_name = det3.name
                self.coef_name = coef3.name
                self.proto_name = proto3.name
                self.mode_2out = False
                self.get_logger().info("loaded 3-output segmentation model")

            elif len(outs) == 2:
                # Raw export: [raw_preds, proto]
                raw, proto = outs
                self.raw_name = raw.name
                self.proto_name = proto.name
                self.det_name = None
                self.coef_name = None
                self.mode_2out = True
                self.get_logger().info("loaded 2-output raw model") # type: ignore

            else:
                raise ValueError(f"Expected 2 or 3 outputs, got: {names_shapes}")

        except Exception as e:
            self.get_logger().error(f"failed to load ONNX model: {e}") # type: ignore
            raise

    def apply_depth_masking(self, img: npt.NDArray[Any], depth: npt.NDArray[Any]) -> npt.NDArray[Any]:
        """Apply depth-based masking to turn distant pixels blue"""
        img_masked = img.copy()
        
        # Create mask for pixels at 10+ meters (assuming depth is in meters)
        distant_mask = depth >= 10.0
        
        # Set distant pixels to blue (BGR format: [255, 0, 0])
        img_masked[distant_mask] = [255, 90, 90]
        
        return img_masked

    def preprocess(
        self, img: npt.NDArray[Any], depth: Optional[npt.NDArray[Any]] = None
    ) -> Tuple[npt.NDArray[Any], float, int, int]:
        """Preprocess image for ONNX inference"""
        # Apply depth masking if depth data is available
        if depth is not None:
            img = self.apply_depth_masking(img, depth)
        
        h0, w0 = img.shape[:2]
        scale = self.input_size / max(h0, w0)
        nw, nh = int(w0 * scale), int(h0 * scale)
        img_resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)

        # Padding
        pad_w, pad_h = self.input_size - nw, self.input_size - nh
        top, bot = pad_h // 2, pad_h - pad_h // 2
        left, right = pad_w // 2, pad_w - pad_w // 2
        img_padded = cv2.copyMakeBorder(
            img_resized, top, bot, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114),
        )

        # BGR→RGB, HWC→CHW, normalize
        img_preprocessed = (
            img_padded[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
        )
        return np.expand_dims(img_preprocessed, 0), scale, left, top

    def postprocess(
        self, det: npt.NDArray[Any], coefs: npt.NDArray[Any], proto: npt.NDArray[Any],
        orig_shape: Tuple[int, int], scale: float, pad_x: int, pad_y: int,
    ) -> npt.NDArray[np.int32]:
        """Postprocess ONNX inference results to create segmentation mask"""

        # Remove batch dimension
        det = det[0]
        coefs = coefs[0]
        proto = proto[0]  # (M, Hp, Wp)

        # Filter by confidence
        scores = det[:, 4]
        keep = scores > self.conf_threshold
        det_filtered = det[keep]
        coefs_filtered = coefs[keep]

        self.get_logger().debug( # type: ignore
            f"detections after confidence filtering ({self.conf_threshold}): {len(det_filtered)}"
        )

        # Apply top-k filtering if specified
        if self.top_k is not None and len(det_filtered) > self.top_k:
            conf_indices = np.argsort(det_filtered[:, 4])[::-1][: self.top_k]
            det_filtered = det_filtered[conf_indices]
            coefs_filtered = coefs_filtered[conf_indices]
            self.get_logger().debug( # type: ignore
                f"keeping only top {self.top_k} most confident detections"
            )

        # Initialize combined mask
        H0, W0 = orig_shape[:2]
        combined_mask = np.zeros((H0, W0), dtype=np.int32)

        if len(det_filtered) == 0:
            self.get_logger().debug(
                "no detections found! Returning empty mask."
            )
            return combined_mask

        # Decode masks
        M, Hp, Wp = proto.shape
        proto_flat = proto.reshape(M, -1)
        masks = coefs_filtered @ proto_flat
        masks = masks.reshape(-1, Hp, Wp)
        for i, d in enumerate(det_filtered):
            x1, y1, x2, y2, _, cls = d
            # undo letterbox & scale
            x1 = int((x1 - pad_x) / scale)
            y1 = int((y1 - pad_y) / scale)
            x2 = int((x2 - pad_x) / scale)
            y2 = int((y2 - pad_y) / scale)

            # Process mask
            mask = _sigmoid(masks[i])
            # proto is in letterboxed input space (stride 4): upsample to input as shown online
            # size, strip the letterbox padding, then resize to original image
            in_w, in_h = Wp * 4, Hp * 4
            mask: cvt.MatLike = cv2.resize(mask, (in_w, in_h))
            top, left = int(round(pad_y)), int(round(pad_x))
            bottom = int(round(pad_y + H0 * scale))
            right = int(round(pad_x + W0 * scale))
            mask = mask[top:bottom, left:right]
            mask = cv2.resize(mask, (W0, H0))
            
            # keep only the pixels inside this detection's box
            bx1, by1 = max(x1, 0), max(y1, 0)
            bx2, by2 = min(x2, W0), min(y2, H0)
            box_mask = np.zeros_like(mask)
            box_mask[by1:by2, bx1:bx2] = mask[by1:by2, bx1:bx2]
            bin_mask = (box_mask > self.mask_threshold).astype(np.int32) * 255 

            # Using class ID + 1 to differentiate between classes (0 = background)
            class_mask = bin_mask * (int(cls) + 1)

            # Combine masks (take maximum to avoid overwriting)
            combined_mask = np.maximum(combined_mask, class_mask)

        return combined_mask

    def generate_mask(self, rgb: npt.NDArray[Any], depth: npt.NDArray[Any]) -> npt.NDArray[np.int32]:
        """
        Main inference method called by ObjectDetectorNode

        Args:
            rgb: RGB image as numpy array (H, W, 3)
            depth: Depth image as numpy array (H, W)

        Returns:
            label_img: Segmentation mask as numpy array (H, W) with class IDs
        """
        try:
            # Preprocess image
            inp, scale, pad_x, pad_y = self.preprocess(rgb, depth)

            # Run ONNX inference 
            with self.model_lock:
                outs: list[npt.NDArray[Any]] = self.session.run(None, {self.input_name: inp}) # type: ignore

            if self.mode_2out:
                # Handle 2-output model (raw predictions + proto)
                raw_preds, proto = outs
                _, C, _ = raw_preds.shape
                M = proto.shape[1]

                # Transpose raw → (1,N,C)
                raw = raw_preds.transpose(0, 2, 1)

                # Split channels
                xywh = raw[..., :4]
                obj_conf = raw[..., 4:5]

                # Calculate number of classes dynamically
                num_classes = (
                    C - 5 - M
                )  # Total - bbox(4) - objectness(1) - mask_coeffs(M)

                self.get_logger().debug( # type: ignore
                    f"calculated number of classes: {num_classes}"
                )

                if num_classes <= 0:
                    # Single class model
                    cls_scores = obj_conf
                    cls_id = np.zeros_like(obj_conf)
                    mask_coefs = raw[..., 5:]
                else:
                    # Multi-class model
                    cls_scores = raw[..., 5 : 5 + num_classes]
                    mask_coefs = raw[..., 5 + num_classes :]
                    cls_id = np.expand_dims(cls_scores.argmax(-1), axis=-1)
                    cls_conf = np.expand_dims(cls_scores.max(-1), axis=-1)
                    obj_conf = obj_conf * cls_conf

                # Decode bounding boxes
                xc, yc, w, h = (
                    xywh[..., 0:1],
                    xywh[..., 1:2],
                    xywh[..., 2:3],
                    xywh[..., 3:4],
                )
                x1 = xc - w / 2
                y1 = yc - h / 2
                x2 = xc + w / 2
                y2 = yc + h / 2

                # Combine into detection format
                det = np.concatenate([x1, y1, x2, y2, obj_conf, cls_id], axis=-1)
                coefs = mask_coefs

            else:
                # Handle 3-output model (standard segmentation export)
                det, coefs, proto = outs[0], outs[1], outs[2]

            # Create segmentation mask
            label_img = self.postprocess(
                det, coefs, proto, rgb.shape, scale, pad_x, pad_y # type: ignore
            )
            return label_img

        except Exception as e:
            self.get_logger().error(f"error during mask generation: {e}") # type: ignore
            # Return empty mask on error
            return np.zeros((rgb.shape[0], rgb.shape[1]), dtype=np.int32)


def main(args: list[str] | None = None):
    rclpy.init(args=args)
    node = OnnxSegmentationDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
