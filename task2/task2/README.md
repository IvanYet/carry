# Guest enrollment and recognition test

This standalone webcam app tests YOLO person tracking, OpenCV YuNet/SFace face recognition, and the project's OSNet body-appearance encoder. It does not start ROS, RealSense, navigation, or the receptionist task. Camera frames are processed locally and not saved. The local gallery stores only face and body embedding vectors.

From the project root:

```bash
python3 test_guest/guest_register.py --guest-id guest_1 --label Alice
```

The first run downloads the YuNet and SFace model files from the OpenCV Zoo into `test_guest/models/`. YOLO confidence defaults to `0.20`; set another value with `--confidence`, such as `--confidence 0.15`. BoT-SORT uses `botsort_follow.yaml` and retains lost tracks for 60 frames to help with brief occlusions. A bound identity stays assigned through two consecutive weak appearance checks and is unbound on a third. Press **E** to enroll one person. Stand far enough back for your full body and face to be visible, then slowly turn your head and body until ten varied samples are collected. Leave the frame for two seconds and return to test recognition. Press **Q** to quit.

To add another person, run the command with another guest ID and label. Use `--overwrite` to replace a guest's enrollment. Use `--camera 1` if the webcam is not device 0.

A clear face match is combined with body appearance. OSNet appearance is used as a fallback when no usable face is detected. The default similarity thresholds are starting values, not accuracy guarantees; test them with your camera and lighting. Ask guests' permission before enrolling them, and delete `test_guest/guest_gallery.json` when finished.

Model references: [OpenCV YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) and [OpenCV SFace](https://github.com/opencv/opencv_zoo/tree/main/models/face_recognition_sface).
