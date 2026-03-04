#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <opencv2/opencv.hpp>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>

#include <vector>
#include <string>
// threading and synchronization for serial auto-reconnect
#include <atomic>
#include <thread>
#include <chrono>
#include <mutex>

using std::placeholders::_1;

#pragma pack(push,1)
struct Dart_aim_Packet {
  float err_of_pix;
  float keep_1;
  float keep_2;
  float keep_3;
};
#pragma pack(pop)

static speed_t baudToSpeed(int baud) {
  switch (baud) {
    case 0: return B0;
    case 50: return B50;
    case 75: return B75;
    case 110: return B110;
    case 134: return B134;
    case 150: return B150;
    case 200: return B200;
    case 300: return B300;
    case 600: return B600;
    case 1200: return B1200;
    case 1800: return B1800;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
#ifdef B57600
    case 57600: return B57600;
#endif
#ifdef B115200
    case 115200: return B115200;
#endif
#ifdef B230400
    case 230400: return B230400;
#endif
    default:
#ifdef B115200
      return B115200;
#else
      return B9600;
#endif
  }
}

class DartAimNode : public rclcpp::Node {
public:
  explicit DartAimNode(const rclcpp::NodeOptions & options) : Node("dart_aim_node", options) {
     // parameters
    // only declare defaults when not already provided via overrides (YAML/launch)
    if (!this->has_parameter("h_min")) this->declare_parameter("h_min", 35);
    if (!this->has_parameter("s_min")) this->declare_parameter("s_min", 50);
    if (!this->has_parameter("v_min")) this->declare_parameter("v_min", 50);
    if (!this->has_parameter("h_max")) this->declare_parameter("h_max", 200);
    if (!this->has_parameter("s_max")) this->declare_parameter("s_max", 255);
    if (!this->has_parameter("v_max")) this->declare_parameter("v_max", 255);
    if (!this->has_parameter("offset_x")) this->declare_parameter("offset_x", 0.0);
    if (!this->has_parameter("offset_y")) this->declare_parameter("offset_y", 0.0);
    // bound_rate 表示波特率
    if (!this->has_parameter("bound_rate")) this->declare_parameter("bound_rate", 115200);
    if (!this->has_parameter("usart_port")) this->declare_parameter("usart_port", std::string("/dev/ttyACM0"));
    // whether to use serial port; if false node runs without UART
    if (!this->has_parameter("use_serial")) this->declare_parameter("use_serial", true);
    if (!this->has_parameter("publish_debug_image")) this->declare_parameter("publish_debug_image", true);
    if (!this->has_parameter("publish_compressed")) this->declare_parameter("publish_compressed", true);
    // whether to publish compressed mask image (PNG)
    if (!this->has_parameter("publish_compressed_mask")) this->declare_parameter("publish_compressed_mask", false);
    if (!this->has_parameter("image_topic")) this->declare_parameter("image_topic", std::string("/image_raw"));
    // p_err parameter for proportional scaling of err_x (dynamic adjustable)
    if (!this->has_parameter("p_err")) this->declare_parameter("p_err", 1.0);

    // publishers
    debug_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/dart_debug", 10);
    // image debug publishers (annotated bgr image and mask)
    debug_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/dart_debug/image", 10);
    mask_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/dart_debug/mask", 10);
    compressed_image_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("/dart_debug/image_compressed", 10);
    compressed_mask_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("/dart_debug/mask_compressed", 10);

    // create subscription using parameter
    std::string topic = this->get_parameter("image_topic").as_string();
    createImageSubscription(topic);

    // param change callback
    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&DartAimNode::onParamChange, this, std::placeholders::_1)
    );

    // open serial (will read bound_rate parameter inside) if enabled
    use_serial_.store(this->get_parameter("use_serial").as_bool());
    if (use_serial_) {
      std::string port = this->get_parameter("usart_port").as_string();
      openSerial(port);
    } else {
      RCLCPP_INFO(this->get_logger(), "serial disabled by parameter 'use_serial' -> running without UART");
    }

    // start monitor thread for auto-reconnect
    stop_threads_.store(false);
    serial_monitor_thread_ = std::thread([this]() {
      while (!stop_threads_.load()) {
        // attempt reconnect if enabled and serial_fd_ is invalid
        if (use_serial_.load()) {
          std::lock_guard<std::mutex> lock(serial_mutex_);
          if (serial_fd_ < 0) {
            std::string port = this->get_parameter("usart_port").as_string();
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Attempting to reconnect serial on %s", port.c_str());
            openSerial(port);
          }
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
      }
    });

    // read initial p_err into member
    p_err_ = this->get_parameter("p_err").as_double();
    RCLCPP_INFO(this->get_logger(), "DartAimNode started (p_err=%f)", p_err_);
  }

  ~DartAimNode() {
    // stop monitor thread
    stop_threads_.store(true);
    if (serial_monitor_thread_.joinable()) {
      serial_monitor_thread_.join();
    }
    if (serial_fd_ >= 0) close(serial_fd_);
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_mask_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  int serial_fd_ = -1;
  std::atomic<bool> use_serial_{true};
  std::atomic<bool> stop_threads_{false};
  std::thread serial_monitor_thread_;
  std::mutex serial_mutex_;
  double p_err_ = 1.0;

  rcl_interfaces::msg::SetParametersResult onParamChange(const std::vector<rclcpp::Parameter> &params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "";
    for (const auto &p : params) {
      if (p.get_name() == "use_serial") {
        bool new_use = p.as_bool();
        use_serial_.store(new_use);
        if (!new_use) {
          std::lock_guard<std::mutex> lock(serial_mutex_);
          if (serial_fd_ >= 0) { close(serial_fd_); serial_fd_ = -1; }
          RCLCPP_INFO(this->get_logger(), "serial disabled by parameter change");
        }
        continue;
      }
      if (p.get_name() == "usart_port") {
        std::string port = p.as_string();
        if (serial_fd_ >= 0) {
          close(serial_fd_);
          serial_fd_ = -1;
        }
        if (use_serial_.load()) openSerial(port);
      } else if (p.get_name() == "bound_rate") {
        // baud changed, reopen serial with new speed
        std::string port = this->get_parameter("usart_port").as_string();
        if (serial_fd_ >= 0) {
          close(serial_fd_);
          serial_fd_ = -1;
        }
        if (use_serial_.load()) openSerial(port);
      } else if (p.get_name() == "image_topic") {
        std::string new_topic = p.as_string();
        // recreate subscription
        createImageSubscription(new_topic);
        RCLCPP_INFO(this->get_logger(), "image subscription changed to %s", new_topic.c_str());
      } else if (p.get_name() == "p_err") {
        p_err_ = p.as_double();
        RCLCPP_INFO(this->get_logger(), "p_err updated: %f", p_err_);
        continue;
      }
    }
    return result;
  }

  void createImageSubscription(const std::string &topic) {
    // reset existing subscription first
    image_sub_.reset();
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, 10, std::bind(&DartAimNode::imageCallback, this, _1)
    );
  }

  void openSerial(const std::string &port) {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    // open non-blocking to avoid blocking when device absent
    serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC | O_NONBLOCK);
    if (serial_fd_ < 0) {
      RCLCPP_WARN(this->get_logger(), "open serial %s failed", port.c_str());
      serial_fd_ = -1;
      return;
    }
    struct termios tty{};
    if (tcgetattr(serial_fd_, &tty) != 0) {
      RCLCPP_WARN(this->get_logger(), "tcgetattr failed");
      close(serial_fd_);
      serial_fd_ = -1;
      return;
    }

    int baud = this->get_parameter("bound_rate").as_int();
    speed_t speed = baudToSpeed(baud);
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cc[VTIME] = 1;
    tty.c_cc[VMIN] = 0;
    tcflush(serial_fd_, TCIOFLUSH);
    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      RCLCPP_WARN(this->get_logger(), "tcsetattr failed");
      close(serial_fd_);
      serial_fd_ = -1;
      return;
    }
    RCLCPP_INFO(this->get_logger(), "serial %s opened at %d", port.c_str(), baud);
  }

  void send_uart(float err_pix) {
    if (!use_serial_.load()) return;
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (serial_fd_ < 0) return;
    Dart_aim_Packet pkt{};
    pkt.err_of_pix = err_pix;
    pkt.keep_1 = pkt.keep_2 = pkt.keep_3 = 0.0f;

    unsigned char head = 0xAA;
    unsigned char tail = 0x55;

    // compute simple additive checksum over payload bytes
    const unsigned char *payload = reinterpret_cast<const unsigned char *>(&pkt);
    size_t payload_size = sizeof(pkt);
    uint8_t checksum = 0;
    for (size_t i = 0; i < payload_size; ++i) {
      checksum = static_cast<uint8_t>(checksum + payload[i]);
    }

    // write head
    ssize_t w = write(serial_fd_, &head, 1);
    if (w != 1) { RCLCPP_DEBUG(this->get_logger(), "uart write head failed"); return; }
    // write payload
    ssize_t written = 0;
    while (written < static_cast<ssize_t>(payload_size)) {
      w = write(serial_fd_, payload + written, payload_size - written);
      if (w <= 0) { RCLCPP_DEBUG(this->get_logger(), "uart write payload failed"); return; }
      written += w;
    }
    // write checksum byte
    w = write(serial_fd_, &checksum, 1);
    if (w != 1) { RCLCPP_DEBUG(this->get_logger(), "uart write checksum failed"); return; }
    // write tail
    w = write(serial_fd_, &tail, 1);
    if (w != 1) { RCLCPP_DEBUG(this->get_logger(), "uart write tail failed"); }
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    cv::Mat img;
    try {
      img = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    int width = img.cols;
    int height = img.rows;
    int cx = width / 2;
    int cy = height / 2;

    // get params
    int h_min = this->get_parameter("h_min").as_int();
    int s_min = this->get_parameter("s_min").as_int();
    int v_min = this->get_parameter("v_min").as_int();
    int h_max = this->get_parameter("h_max").as_int();
    int s_max = this->get_parameter("s_max").as_int();
    int v_max = this->get_parameter("v_max").as_int();
    double offset_x = this->get_parameter("offset_x").as_double();
    double offset_y = this->get_parameter("offset_y").as_double();
    bool publish_debug_image = this->get_parameter("publish_debug_image").as_bool();

    // convert to hsv and threshold
    cv::Mat hsv;
    cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask;
    cv::inRange(hsv, cv::Scalar(h_min, s_min, v_min), cv::Scalar(h_max, s_max, v_max), mask);

    // find contours
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    cv::Point2f target(-1,-1);
    double max_area = 0.0;
    for (auto &c : contours) {
      double area = cv::contourArea(c);
      if (area < 5) continue;
      if (area > max_area) {
        max_area = area;
        cv::Moments m = cv::moments(c);
        if (m.m00 != 0) target = cv::Point2f(m.m10/m.m00, m.m01/m.m00);
      }
    }

    // apply minimal area filter
    double img_area = width * height;
    if (max_area < img_area * 0.0001) {
      target = cv::Point2f(-1,-1);
    }

    // draw result
    cv::Point center_img(cx + (int)offset_x, cy + (int)offset_y);
    if (target.x >= 0) {
      // compute error in pixels between target and offset center
      float err_x = (float)(target.x - center_img.x);
      float err_y = (float)(target.y - center_img.y);

      // draw blue circle at adjusted center
      cv::circle(img, center_img, 6, cv::Scalar(255,0,0), 2);
      // draw green contour center
      cv::circle(img, target, 4, cv::Scalar(0,255,0), -1);

      // apply proportional gain p_err (adjustable) before publishing/sending
      double scaled_err_x = static_cast<double>(err_x) * p_err_;
      double scaled_err_y = static_cast<double>(err_y) * p_err_;
      geometry_msgs::msg::Point pt;
      pt.x = scaled_err_x; pt.y = scaled_err_y; pt.z = 0;
      debug_pub_->publish(pt);

      // send uart with scaled error
      send_uart(static_cast<float>(scaled_err_x));
    }
    else
    {
      send_uart(static_cast<float>(0));
    }

    // publish debug images if enabled
    if (publish_debug_image) {
      try {
        cv_bridge::CvImage out_img;
        out_img.header = msg->header;
        out_img.encoding = "bgr8";
        out_img.image = img;
        debug_image_pub_->publish(*out_img.toImageMsg());

        if (this->get_parameter("publish_compressed").as_bool()) {
          try {
            std::vector<unsigned char> buf;
            std::vector<int> params; params.push_back(cv::IMWRITE_JPEG_QUALITY); params.push_back(90);
            if (cv::imencode(".jpg", img, buf, params)) {
              sensor_msgs::msg::CompressedImage comp_msg;
              comp_msg.header = msg->header;
              comp_msg.format = "jpeg";
              comp_msg.data.assign(buf.begin(), buf.end());
              compressed_image_pub_->publish(comp_msg);
            }
          } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "failed publish compressed image: %s", e.what());
          }
        }
        // publish compressed mask (PNG) if enabled
        if (this->get_parameter("publish_compressed_mask").as_bool()) {
          try {
            std::vector<unsigned char> mbuf;
            // use PNG to preserve mask (lossless)
            if (cv::imencode(".png", mask, mbuf)) {
              sensor_msgs::msg::CompressedImage mcomp;
              mcomp.header = msg->header;
              mcomp.format = "png";
              mcomp.data.assign(mbuf.begin(), mbuf.end());
              compressed_mask_pub_->publish(mcomp);
            }
          } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "failed publish compressed mask: %s", e.what());
          }
        }
      } catch (const std::exception &e) {
        RCLCPP_WARN(this->get_logger(), "failed publish debug images: %s", e.what());
      }
    }

    // For debugging show mask and image - not used in headless
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<DartAimNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
