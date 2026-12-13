# Lab 4: Face Detection with ROS 2 Image Topics & Custom Messages

ROS 2 Humble pipeline that streams frames from a webcam or video file, detects faces with OpenCV, and publishes both an annotated image and a list of bounding boxes using a custom message.

## Team

| Name | ID |
|---|---|
| Youssef Tharwat | 9370 |
| Logina Alaa | 9318 |
| Shahd Ahmed | 9369 |

## Demo video

[▶ Watch the detection demo](docs/demo.webm): face detection running in rqt_image_view, with `/raw_detection` publishing in real time.

## Packages

| Package | Type | Contents |
|---|---|---|
| `detection_interfaces` | ament_cmake | Custom messages `BBox.msg` and `BBoxArray.msg` |
| `face_detection` | ament_python | `image_publisher` node, `face_detector` node, launch file |

### Custom messages

`BBox.msg`
~~~
float64 x
float64 y
float64 w
float64 h
geometry_msgs/Pose pose
~~~

`BBoxArray.msg`
~~~
std_msgs/Header header
BBox[] boxes
~~~

## Nodes and topics

| Topic | Type | Publisher | Purpose |
|---|---|---|---|
| `/image_raw` | `sensor_msgs/Image` | `image_publisher` | Raw frames from camera or video file |
| `/image_with_detection` | `sensor_msgs/Image` | `face_detector` | Frames with bounding boxes drawn |
| `/raw_detection` | `detection_interfaces/BBoxArray` | `face_detector` | List of detected bounding boxes |

**image_publisher**: reads frames with OpenCV (`VideoCapture`) and publishes them on `/image_raw`.

| Parameter | Default | Description |
|---|---|---|
| `source` | `0` | Camera index or path to a video file |
| `fps` | `30.0` | Publish rate |
| `loop` | `true` | Restart the video file when it ends |

**face_detector**: subscribes to `/image_raw`, detects faces with OpenCV's Haar cascade (`haarcascade_frontalface_default.xml`), and publishes the annotated image and the bounding boxes.

| Parameter | Default | Description |
|---|---|---|
| `scale_factor` | `1.1` | Haar cascade scale step |
| `min_neighbors` | `5` | Higher = fewer false detections |
| `min_size` | `40` | Minimum face size in pixels |
| `face_width_m` | `0.15` | Assumed real face width (for pose) |
| `hfov_deg` | `60.0` | Camera horizontal field of view (for pose) |

## Bonus: estimated pose

Each `BBox` includes an estimated `geometry_msgs/Pose` in the camera optical frame (x right, y down, z forward), computed with a pinhole camera model:

- focal length: `fx = (image_width / 2) / tan(hfov / 2)`
- depth: `z = fx * face_width_m / w`
- `x = (cx - image_width / 2) * z / fx`, `y = (cy - image_height / 2) * z / fx`

Orientation is not estimated (identity quaternion). The estimated distance is also drawn on the image.

## Requirements

Ubuntu 22.04 + ROS 2 Humble:

~~~bash
sudo apt install -y ros-humble-cv-bridge ros-humble-rqt-image-view \
  ros-humble-rmw-cyclonedds-cpp python3-opencv opencv-data
~~~

## Build

~~~bash
mkdir -p ~/lab4_ws && cd ~/lab4_ws
git clone https://github.com/yousseftharwat5/ros2-face-detection-lab4.git .
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
~~~

## Run

Everything (publisher + detector + viewer) with one command:

~~~bash
ros2 launch face_detection face_detection.launch.py
~~~

With a video file instead of the webcam:

~~~bash
ros2 launch face_detection face_detection.launch.py source:=/path/to/face.mp4
~~~

Add `view:=false` to skip opening the viewer.

Or run the nodes separately:

~~~bash
ros2 run face_detection image_publisher
ros2 run face_detection face_detector
ros2 run rqt_image_view rqt_image_view /image_with_detection
~~~

Check the detections:

~~~bash
ros2 topic echo /raw_detection
ros2 topic hz /image_with_detection
~~~

## Notes

- **Use Cyclone DDS.** With the default Fast DDS, the ~1 MB image messages stalled (about 0.5 FPS). Cyclone DDS fixed it:

~~~bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
~~~

- The webcam is opened with V4L2 + MJPG at 640x480. In low light, disable the camera's dynamic frame rate:

~~~bash
v4l2-ctl -d /dev/video0 -c exposure_dynamic_framerate=0
~~~

- **Large-image freezes:** if the stream freezes after a few seconds, raise the network receive buffers (each frame is ~1 MB):

~~~bash
sudo sysctl -w net.core.rmem_max=2147483647
export CYCLONEDDS_URI='<CycloneDDS><Domain><Internal><SocketReceiveBufferSize min="10MB"/></Internal></Domain></CycloneDDS>'
~~~
