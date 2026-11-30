import cv2
camera = cv2.VideoCapture(0) # try other numbers if you have other cameras

#Is the camera Open?
if not camera.isOpened():
	print("camera is not availabale")

#Keep the camera open until the user presses q
while True:
	ret, frame = camera.read()
	frame = cv2.flip(frame, 1)
	if not ret:
		break

	cv2.imshow("Camera", frame)
	if cv2.waitKey(1) & 0xFF == ord('q'): # this function draws your frame; press q to quit
		break

#Release the camera and close all windows
camera.release()
cv2.destroyAllWindows()
