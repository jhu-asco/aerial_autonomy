# Shim around Ubuntu 18.04's OpenCV 3.2 config (used via -DOpenCV_DIR).
# aerial_autonomy's CMakeLists.txt aborts with "Opencv3 Tracking Module not found" unless the contrib
# "tracking" module is present, but no source file uses it (the only tracking header included is
# opencv2/video/tracking.hpp, cv::KalmanFilter from the main video module). Ubuntu's libopencv-contrib-dev
# 3.2 does not ship the tracking module, so report it as found and add the modules it would have pulled in
# (video, imgproc, core) to OpenCV_LIBS, instead of building OpenCV + contrib from source.
include(/usr/share/OpenCV/OpenCVConfig.cmake)
if(OpenCV_FIND_COMPONENTS)
  set(OpenCV_tracking_FOUND TRUE)
  list(APPEND OpenCV_LIBS opencv_video opencv_imgproc opencv_core)
endif()
