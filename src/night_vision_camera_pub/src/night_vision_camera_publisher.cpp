#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>

using namespace std::chrono_literals;

class NightVisionCameraPublisher : public rclcpp::Node
{
public:
  NightVisionCameraPublisher()
  : Node("night_vision_camera_publisher"),
    running_(true)
  {
    this->declare_parameter<int>("device_index", 4);
    this->declare_parameter<std::string>("topic_name", "/camera/night_vision_image_raw");
    this->declare_parameter<std::string>("debug_topic_name", "/camera/night_vision_debug/compressed");
    this->declare_parameter<std::string>("frame_id", "camera_optical_frame");
    this->declare_parameter<double>("fps", 30.0);
    this->declare_parameter<int>("width", 640);
    this->declare_parameter<int>("height", 480);
    this->declare_parameter<int>("jpeg_quality", 80);

    device_index_ = this->get_parameter("device_index").as_int();
    topic_name_ = this->get_parameter("topic_name").as_string();
    debug_topic_name_ = this->get_parameter("debug_topic_name").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();
    fps_ = this->get_parameter("fps").as_double();
    width_ = this->get_parameter("width").as_int();
    height_ = this->get_parameter("height").as_int();
    jpeg_quality_ = this->get_parameter("jpeg_quality").as_int();

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    qos.best_effort();
    qos.durability_volatile();

    raw_publisher_ =
      this->create_publisher<sensor_msgs::msg::Image>(topic_name_, qos);

    compressed_publisher_ =
      this->create_publisher<sensor_msgs::msg::CompressedImage>(debug_topic_name_, qos);

    if (!cap_.open(device_index_, cv::CAP_V4L2)) {
      RCLCPP_ERROR(this->get_logger(), "카메라를 열 수 없습니다: /dev/video%d", device_index_);
      throw std::runtime_error("Cannot open camera");
    }

    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);

    int actual_fourcc = static_cast<int>(cap_.get(cv::CAP_PROP_FOURCC));
    char fourcc_str[] = {
      static_cast<char>(actual_fourcc & 0xFF),
      static_cast<char>((actual_fourcc >> 8) & 0xFF),
      static_cast<char>((actual_fourcc >> 16) & 0xFF),
      static_cast<char>((actual_fourcc >> 24) & 0xFF),
      '\0'
    };

    double actual_w = cap_.get(cv::CAP_PROP_FRAME_WIDTH);
    double actual_h = cap_.get(cv::CAP_PROP_FRAME_HEIGHT);
    double actual_fps = cap_.get(cv::CAP_PROP_FPS);

    RCLCPP_INFO(
      this->get_logger(),
      "Camera opened: /dev/video%d, fourcc=%s, width=%.0f, height=%.0f, fps=%.2f",
      device_index_, fourcc_str, actual_w, actual_h, actual_fps
    );

    capture_thread_ = std::thread(&NightVisionCameraPublisher::capture_loop, this);

    auto period = std::chrono::duration<double>(1.0 / fps_);
    publish_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&NightVisionCameraPublisher::publish_latest_frame, this)
    );

    last_log_time_ = this->now();
    publish_count_ = 0;
  }

  ~NightVisionCameraPublisher() override
  {
    shutdown_camera();
  }

private:
  void capture_loop()
  {
    cv::Mat frame;
    while (rclcpp::ok() && running_) {
      if (!cap_.read(frame)) {
        std::this_thread::sleep_for(2ms);
        continue;
      }

      if (frame.empty()) {
        continue;
      }

      {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        latest_frame_ = frame.clone();
      }
    }
  }

  void publish_latest_frame()
  {
    cv::Mat frame_copy;

    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      if (latest_frame_.empty()) {
        return;
      }
      frame_copy = latest_frame_.clone();
    }

    auto stamp = this->get_clock()->now();

    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = frame_id_;

    auto raw_msg = cv_bridge::CvImage(header, "bgr8", frame_copy).toImageMsg();
    raw_publisher_->publish(*raw_msg);

    sensor_msgs::msg::CompressedImage compressed_msg;
    compressed_msg.header = header;
    compressed_msg.format = "jpeg";

    std::vector<int> encode_params = {
      cv::IMWRITE_JPEG_QUALITY, jpeg_quality_
    };

    if (cv::imencode(".jpg", frame_copy, compressed_msg.data, encode_params)) {
      compressed_publisher_->publish(compressed_msg);
    } else {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "night vision JPEG 인코딩 실패"
      );
    }

    publish_count_++;
    auto now = this->now();
    if ((now - last_log_time_).seconds() >= 2.0) {
      double dt = (now - last_log_time_).seconds();
      double hz = static_cast<double>(publish_count_) / dt;
      RCLCPP_INFO(this->get_logger(), "publish fps ~ %.2f", hz);
      publish_count_ = 0;
      last_log_time_ = now;
    }
  }

  void shutdown_camera()
  {
    running_ = false;

    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }

    if (cap_.isOpened()) {
      cap_.release();
    }
  }

private:
  int device_index_;
  int width_;
  int height_;
  int jpeg_quality_;
  double fps_;
  std::string topic_name_;
  std::string debug_topic_name_;
  std::string frame_id_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  cv::VideoCapture cap_;
  std::thread capture_thread_;
  std::atomic<bool> running_;

  std::mutex frame_mutex_;
  cv::Mat latest_frame_;

  rclcpp::Time last_log_time_;
  size_t publish_count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<NightVisionCameraPublisher>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    std::cerr << "Exception: " << e.what() << std::endl;
  }

  rclcpp::shutdown();
  return 0;
}