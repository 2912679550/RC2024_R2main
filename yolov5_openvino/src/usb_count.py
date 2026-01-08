import cv2 
import numpy as np
import time

cap = cv2.VideoCapture(4)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# Define the codec and create VideoWriter object
fourcc = cv2.VideoWriter_fourcc(*'XVID')
out = cv2.VideoWriter('output.avi', fourcc, 20.0, (1280, 480))  # Adjust width to accommodate both frame and curve_image

prev_time = time.time()
frame_count = 0

while True:
    ret, frame = cap.read()
    
    avg_color_per_row = np.average(frame, axis=1)
    
    # Create a blank image to draw the curves
    curve_image = np.zeros((480, 640, 3), dtype=np.uint8)  # Adjust the height to match frame
    
    for i in range(1, avg_color_per_row.shape[0]):
        # Draw the BGR curves
        cv2.line(curve_image, (i-1, int(avg_color_per_row[i-1, 2])), (i, int(avg_color_per_row[i, 2])), (255, 0, 0), 1)
        cv2.line(curve_image, (i-1, int(avg_color_per_row[i-1, 1])), (i, int(avg_color_per_row[i, 1])), (0, 255, 0), 1)
        cv2.line(curve_image, (i-1, int(avg_color_per_row[i-1, 0])), (i, int(avg_color_per_row[i, 0])), (0, 0, 255), 1)
    
    # Concatenate frame and curve_image horizontally
    combined_image = np.hstack((frame, curve_image))
    
    cv2.imshow('Combined Frame and Curves', combined_image)
    
    # Write the frame to the output video
    out.write(combined_image)
    
    frame_count += 1
    if frame_count >= 10:  # Calculate FPS every 10 frames
        curr_time = time.time()
        fps = frame_count / (curr_time - prev_time)
        print("FPS: ", fps)
        prev_time = curr_time
        frame_count = 0
    
    if(cv2.waitKey(1) == ord('q')):
        break

cap.release()
out.release()  # Release the VideoWriter
cv2.destroyAllWindows()


