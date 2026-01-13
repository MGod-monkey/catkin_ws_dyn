# onboard_detector/scripts/yolo_detector/realtime_tennis_detector.py
import cv2
import torch
import time
import numpy as np
import pyrealsense2 as rs # Added pyrealsense2
from utils.tool import handle_preds # Assuming handle_preds is in utils.tool
from module.detector import Detector # Assuming Detector is in module.detector

# --- Configuration ---
WEIGHT_PATH = "weights/weight_AP05:0.253207_280-epoch.pth"
CLASS_NAMES_PATH = "config/coco.names"
DEVICE = "cpu" # or "cuda" if available and setup
CONF_THRESHOLD = 0.5 # Confidence threshold for detection
MODEL_INPUT_SIZE = (352, 352)
# CAMERA_INDEX = 1 # Removed, not needed for pyrealsense2
TARGET_CLASS_NAME = "sports ball" # Class name to detect
# --- RealSense Configuration ---
RS_WIDTH = 640 # Adjust based on your camera/performance needs
RS_HEIGHT = 480
RS_FPS = 30

# --- Load Class Names ---
try:
    with open(CLASS_NAMES_PATH, 'r') as f:
        LABEL_NAMES = [line.strip() for line in f.readlines()]
except FileNotFoundError:
    print(f"Error: Class names file not found at {CLASS_NAMES_PATH}")
    exit()

# Find the index for the target class
try:
    TARGET_CLASS_INDEX = LABEL_NAMES.index(TARGET_CLASS_NAME)
    print(f"Targeting class: '{TARGET_CLASS_NAME}' (Index: {TARGET_CLASS_INDEX})")
except ValueError:
    print(f"Error: Target class '{TARGET_CLASS_NAME}' not found in {CLASS_NAMES_PATH}")
    exit()

# --- Load Model ---
print(f"Loading model from {WEIGHT_PATH} onto {DEVICE}...")
try:
    # Assuming the model takes num_classes and fuse_conv_bn arguments
    # Adjust num_classes if your model differs from standard COCO (80 classes)
    model = Detector(len(LABEL_NAMES), True).to(DEVICE)
    model.load_state_dict(torch.load(WEIGHT_PATH, map_location=DEVICE))
    model.eval() # Set model to evaluation mode
    print("Model loaded successfully.")
except FileNotFoundError:
    print(f"Error: Weight file not found at {WEIGHT_PATH}")
    exit()
except Exception as e:
    print(f"Error loading model: {e}")
    exit()

# --- Initialize Camera (Using pyrealsense2) ---
print("Initializing RealSense camera...")
pipeline = rs.pipeline()
config = rs.config()

# Get device product line for setting a supporting resolution
pipeline_wrapper = rs.pipeline_wrapper(pipeline)
pipeline_profile = config.resolve(pipeline_wrapper)
device = pipeline_profile.get_device()
device_product_line = str(device.get_info(rs.camera_info.product_line))

found_rgb = False
for s in device.sensors:
    if s.get_info(rs.camera_info.name) == 'RGB Camera':
        found_rgb = True
        break
if not found_rgb:
    print("The demo requires Depth camera with Color sensor")
    exit(0)

# Enable streams
config.enable_stream(rs.stream.color, RS_WIDTH, RS_HEIGHT, rs.format.bgr8, RS_FPS) # Request BGR8 format directly

try:
    # Start streaming
    pipeline.start(config)
    print("RealSense camera initialized. Starting detection loop...")
except Exception as e:
    print(f"Error initializing RealSense camera: {e}")
    print("Ensure the camera is connected and the pyrealsense2 library is installed correctly.")
    exit()

# print(f"Initializing camera index {CAMERA_INDEX}...")
# cap = cv2.VideoCapture(CAMERA_INDEX)

# if not cap.isOpened():
#     print(f"Error: Could not open camera at index {CAMERA_INDEX}.")
#     print("Ensure the camera is connected and the index is correct.")
#     print("For RealSense cameras, you might need the pyrealsense2 library.")
#     exit()

# print("Camera initialized. Starting detection loop...") # Old message removed

frame_count = 0
start_time = time.time()

# --- Detection Loop ---
while True:
    # Wait for a coherent pair of frames: depth and color
    frames = pipeline.wait_for_frames()
    color_frame = frames.get_color_frame()
    if not color_frame:
        print("Error: Failed to capture color frame from RealSense.")
        # Optionally, add a small delay or continue to try again
        time.sleep(0.1)
        continue

    # Convert images to numpy arrays
    # Frame is already BGR8 as requested
    frame = np.asanyarray(color_frame.get_data())

    # ret, frame = cap.read() # Old way
    # if not ret:
    #     print("Error: Failed to capture frame.")
    #     break

    ori_img = frame.copy() # Use the frame directly
    H, W, _ = ori_img.shape

    # --- Preprocessing ---
    res_img = cv2.resize(ori_img, MODEL_INPUT_SIZE, interpolation=cv2.INTER_LINEAR)
    img_tensor = torch.from_numpy(res_img.transpose(2, 0, 1)).unsqueeze(0) # HWC to CHW, add batch dim
    img_tensor = img_tensor.to(DEVICE).float() / 255.0

    # --- Inference ---
    with torch.no_grad(): # No need to track gradients during inference
        inference_start = time.perf_counter()
        preds = model(img_tensor)
        inference_end = time.perf_counter()
        inference_time = (inference_end - inference_start) * 1000 # ms

    # --- Postprocessing ---
    # handle_preds likely expects predictions, device, and threshold
    # Adjust signature if necessary based on your utils.tool.handle_preds implementation
    output_boxes = handle_preds(preds, DEVICE, CONF_THRESHOLD) # List of detections for batch index 0

    # --- Filtering and Drawing ---
    detected_target_count = 0
    if output_boxes is not None and len(output_boxes) > 0:
         # output_boxes[0] contains detections for the first (and only) image in the batch
        for box in output_boxes[0]:
            box = box.tolist() # Convert tensor to list
            
            obj_score = box[4]
            class_idx = int(box[5])

            # Check if the detected class is our target class
            if class_idx == TARGET_CLASS_INDEX:
                detected_target_count += 1
                category = LABEL_NAMES[class_idx]

                # Convert normalized coordinates (0-1 range) to pixel coordinates
                # Box format might be [x1, y1, x2, y2, score, class] - verify this
                x1 = int(box[0] * W)
                y1 = int(box[1] * H)
                x2 = int(box[2] * W)
                y2 = int(box[3] * H)

                # Draw bounding box
                cv2.rectangle(ori_img, (x1, y1), (x2, y2), (0, 255, 0), 2)

                # Prepare text label
                label = f'{category}: {obj_score:.2f}'

                # Get text size for background rectangle
                (text_width, text_height), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)

                # Draw background rectangle for text
                cv2.rectangle(ori_img, (x1, y1 - text_height - baseline), (x1 + text_width, y1), (0, 255, 0), -1)

                # Put text label
                cv2.putText(ori_img, label, (x1, y1 - baseline), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)


    # --- Calculate and Display FPS ---
    frame_count += 1
    end_time = time.time()
    elapsed_time = end_time - start_time
    fps = frame_count / elapsed_time if elapsed_time > 0 else 0
    cv2.putText(ori_img, f"FPS: {fps:.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.putText(ori_img, f"Inference: {inference_time:.2f} ms", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.putText(ori_img, f"Detected {TARGET_CLASS_NAME}s: {detected_target_count}", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    # --- Display Result ---
    print("Attempting to display frame...") # DEBUG PRINT
    cv2.imshow("Real-time Tennis Ball Detection", ori_img)
    print("Frame display attempted. Waiting for key press...") # DEBUG PRINT

    # --- Exit Condition ---
    key = cv2.waitKey(1) # Store key result
    print(f"waitKey(1) returned: {key}") # DEBUG PRINT
    if key & 0xFF == ord('q'):
        print("Exiting...")
        break

# --- Cleanup ---
print("Stopping RealSense pipeline...") # New message
pipeline.stop() # Use pipeline.stop() for pyrealsense2
# cap.release() # Old cleanup
cv2.destroyAllWindows()
print("Resources released.") 