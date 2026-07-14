cmake_minimum_required(VERSION 3.8)
project(rover_slam_ros2_wrapper)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ===================================================================
# 1. ENCONTRAR DEPENDENCIAS (Primero busquemos todo en el sistema)
# ===================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED) # <--- Buscado antes del ejecutable
find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED) 
find_package(GLEW REQUIRED) 

set(OpenCV_DIR /opt/opencv_3_4_11/share/OpenCV)
find_package(OpenCV 3.4 REQUIRED)

# ===================================================================
# 2. CONFIGURAR RUTAS DE ROVER SLAM
# ===================================================================
set(ROVER_SLAM_DIR "/root/workspace/ROVER-SLAM/Rover-SLAM") 

# Añadimos los directorios de inclusión globales
include_directories(
  include
  ${ROVER_SLAM_DIR}/include
  ${ROVER_SLAM_DIR}/include/CameraModels 
  ${Eigen3_INCLUDE_DIRS}
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty
  ${message_filters_INCLUDE_DIRS} # <--- Inyectamos las cabeceras de filtros por seguridad
)

# ===================================================================
# 3. CREAR EL EJECUTABLE DEL NODO (Ahora que CMake conoce todo)
# ===================================================================
add_executable(rover_slam_node
  src/rover_slam_node.cpp
  src/main.cpp
)

# Añadimos los directorios de inclusión específicos del target
target_include_directories(rover_slam_node PUBLIC
  include
  /root/workspace/ROVER-SLAM/Rover-SLAM
  /root/workspace/ROVER-SLAM/Rover-SLAM/include
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty
  ${EIGEN3_INCLUDE_DIRS}  
  ${OPENGL_INCLUDE_DIR}   
  ${GLEW_INCLUDE_DIRS}     
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty/Sophus
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty/Sophus/sophus
  /root/workspace/ROVER-SLAM/onnxruntime-linux-x64-gpu-1.16.3/include
)

# ===================================================================
# 4. ENLAZAR DEPENDENCIAS Y LIBRERÍAS AL TARGET
# ===================================================================
ament_target_dependencies(rover_slam_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  message_filters # <--- Ahora sí se aplica perfectamente
)

target_link_libraries(rover_slam_node
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${OpenCV_LIBRARIES}
  ${OPENGL_LIBRARIES} 
  pangolin
  
  # Binarios dinámicos del SLAM y Terceros
  /root/workspace/ROVER-SLAM/Rover-SLAM/lib/libORB_SLAM3.so
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty/DBoW3/lib/libDBoW3.so
  /root/workspace/ROVER-SLAM/Rover-SLAM/Thirdparty/g2o/lib/libg2o.so
  
  # Binario dinámico de ONNX Runtime
  /root/workspace/ROVER-SLAM/onnxruntime-linux-x64-gpu-1.16.3/lib/libonnxruntime.so
  ${GLEW_LIBRARIES} 
)

# ===================================================================
# 5. INSTALACIÓN
# ===================================================================
install(TARGETS
  rover_slam_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()