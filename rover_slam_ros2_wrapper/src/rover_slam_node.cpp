#include "rover_slam_ros2_wrapper/rover_slam_node.hpp"
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>
#include <opencv2/core/core.hpp>
std::mutex mtx_imu;
std::queue<sensor_msgs::msg::Imu::SharedPtr> imu_buf;

RoverSlamNode::RoverSlamNode() : Node("rover_slam_node")
{

  slam_mode_ = this->declare_parameter<std::string>("slam_mode", "Monocular"); 
  vocab_path_ = this->declare_parameter<std::string>("vocabulary_path", "path/to/ORBvoc.txt");
  settings_path_ = this->declare_parameter<std::string>("settings_path", "path/to/rover_config.yaml");

  
  ORB_SLAM3::System::eSensor sensor_type = ORB_SLAM3::System::MONOCULAR;  //IMU_MONOCULAR o MONOCULAR
  slam_system_ = std::make_unique<ORB_SLAM3::System>(vocab_path_, settings_path_, sensor_type, true);
  pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/rover_slam/pose", 10);

  setupSubscriptions();
  RCLCPP_INFO(this->get_logger(), "Nodo Rover SLAM (Híbrido Protegido) Inicializado.");


//   if (vImuMeas.size() >= 5) {
//     slam_system_->TrackMonocular(cv_ptr->image, timestamp, vImuMeas);
//   } else {
//     RCLCPP_WARN(this->get_logger(), "No hay suficientes mediciones IMU para procesar la imagen. Se requieren al menos 5 muestras.");
//   }

}

void RoverSlamNode::setupSubscriptions()
{
    // Usamos perfiles de QoS consistentes para ambos sensores
    rclcpp::QoS qos(rclcpp::KeepLast(15));
    qos.best_effort();
    qos.durability_volatile();

    // Suscripción a la cámara
    sub_image_mono_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/cam0/image_raw", qos,
        std::bind(&RoverSlamNode::monoCallback, this, std::placeholders::_1)
    );
    // Suscripción a la IMU (simplificada)
    if (slam_mode_ == "Monocular-Inertial") {
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu0", qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 250, "¡IMU recibida!");
            std::lock_guard<std::mutex> lock(this->mtx_imu);
            this->imu_buf.push(msg);
        }
    );

    }
   
    
}


// --- Callback independiente para la imagen: procesa el frame y consume la IMU ---
void RoverSlamNode::monoCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  // 1. Filtro de seguridad
  if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) return;
  
  // 2. Conversión
  cv_bridge::CvImagePtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
  } catch (cv_bridge::Exception& e) { return; }
  
  double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  static double last_timestamp = 0.0;
    if (timestamp <= last_timestamp) {
        RCLCPP_WARN(this->get_logger(), "Imagen descartada por timestamp desordenado.");
        return; 
    }
    last_timestamp = timestamp;
  
  // 3. Lógica de Tracking
  if (slam_mode_ == "Monocular") {

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
          "DEBUG SLAM -> Image Stamp: %.6f | Resolution: %dx%d", 
          timestamp, cv_ptr->image.cols, cv_ptr->image.rows);
      
      // Verifica si la imagen está vacía o es corrupta
      if (cv_ptr->image.empty()) {
          RCLCPP_ERROR(this->get_logger(), "¡IMAGEN VACÍA DETECTADA!");
          return;
      }


      slam_system_->TrackMonocular(cv_ptr->image, timestamp);
      // Vaciar búfer para evitar que crezca sin control
      std::lock_guard<std::mutex> lock(mtx_imu);
      while(!imu_buf.empty()) imu_buf.pop();
  } 
  else if (slam_mode_ == "Monocular-Inertial") {
    if (!imu_buf.empty()) {
        double imu_time = imu_buf.front()->header.stamp.sec + imu_buf.front()->header.stamp.nanosec * 1e-9;
        double diff = std::abs(timestamp - imu_time);

        // Si la diferencia es mayor a 0.1s (100ms), es una alerta roja
        if (diff > 0.1) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "¡ALERTA DE SINCRONIZACIÓN! Diff: %f s | Imagen: %f | IMU: %f", diff, timestamp, imu_time);
        }
      }
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
          "Diagnóstico VIO -> IMU Buffer size: %zu | Modo: %s", 
          imu_buf.size(), slam_mode_.c_str());

      std::vector<ORB_SLAM3::IMU::Point> vImuMeas;
      {
          std::lock_guard<std::mutex> lock(mtx_imu);
          if (imu_buf.size() < 5) return; 

          while(!imu_buf.empty()) {
              auto imu_msg = imu_buf.front();
              double imu_time = imu_msg->header.stamp.sec + imu_msg->header.stamp.nanosec * 1e-9;
              if(imu_time > timestamp + 0.05) break;

              if (std::isnan(imu_msg->linear_acceleration.x) || std::abs(imu_msg->linear_acceleration.x) > 500.0) {
                  imu_buf.pop(); continue;
              }

              cv::Point3f acc(imu_msg->linear_acceleration.x, imu_msg->linear_acceleration.y, imu_msg->linear_acceleration.z);
              cv::Point3f gyr(imu_msg->angular_velocity.x, imu_msg->angular_velocity.y, imu_msg->angular_velocity.z);
              vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc, gyr, imu_time));
              imu_buf.pop();
          }
      }
      
      if (!vImuMeas.empty()) {
          slam_system_->TrackMonocular(cv_ptr->image, timestamp, vImuMeas);
      }
  }

  // 4. Lógica de control de estado (Se aplica a ambos modos)
//   if (slam_system_->GetTrackingState() == ORB_SLAM3::Tracking::LOST) {
//       RCLCPP_WARN(this->get_logger(), "Tracking perdido, reseteando...");
//       slam_system_->Reset();
//   }

    // 4. Lógica de control de estado más inteligente
    static int lost_counter = 0;

    if (slam_system_->GetTrackingState() == ORB_SLAM3::Tracking::LOST) {
        lost_counter++;

        // Si estamos perdidos, no reseteamos de inmediato. 
        // Damos un margen de 20 frames (aprox 0.5s - 1s) para que el sistema intente relocalizarse.
        if (lost_counter < 20) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                "Tracking perdido. Intentando relocalización (Intento: %d)...", lost_counter);
        } 
        else {
            // Solo si después de 20 frames sigue perdido, hacemos reset
            RCLCPP_ERROR(this->get_logger(), "No se pudo relocalizar. Reseteando sistema...");
            slam_system_->Reset();
            lost_counter = 0; 
        }
    } else {
        // Si el tracking está OK (OK o INITIALIZING), reseteamos el contador
        lost_counter = 0;
    }
}
RoverSlamNode::~RoverSlamNode() { slam_system_->Shutdown(); }