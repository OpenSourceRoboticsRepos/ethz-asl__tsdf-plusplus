# Export the system PCL (libpcl-dev 1.10 on Ubuntu 20.04) through pcl_catkin.
find_package(PCL 1.10 REQUIRED)
list(APPEND pcl_catkin_INCLUDE_DIRS ${PCL_INCLUDE_DIRS})
list(APPEND pcl_catkin_LIBRARIES ${PCL_LIBRARIES})
add_definitions(${PCL_DEFINITIONS})
