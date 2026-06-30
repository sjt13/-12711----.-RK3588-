#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

using namespace std::chrono_literals;

struct DetectionBox
{
  double cx{0.0};
  double cy{0.0};
  double sx{0.0};
  double sy{0.0};
  double score{0.0};
  std::string label;
};

class YoloAnnotatorNode : public rclcpp::Node
{
public:
  YoloAnnotatorNode() : Node("yolo_annotator_node")
  {
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/color/image_raw");
    detections_topic_ = declare_parameter<std::string>("detections_topic", "/yolo/detections");
    annotated_topic_ = declare_parameter<std::string>("annotated_topic", "/yolo/image_annotated");
    compressed_topic_ = declare_parameter<std::string>(
      "compressed_topic", annotated_topic_ + "/compressed");
    publish_hz_ = declare_parameter<double>("publish_hz", 30.0);
    publish_raw_ = declare_parameter<bool>("publish_raw", true);
    publish_compressed_ = declare_parameter<bool>("publish_compressed", true);
    output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
    jpeg_quality_ = declare_parameter<int>("jpeg_quality", 80);
    max_detection_age_sec_ = declare_parameter<double>("max_detection_age_sec", 0.25);
    draw_labels_ = declare_parameter<bool>("draw_labels", true);
    draw_fps_ = declare_parameter<bool>("draw_fps", true);

    auto sensor_qos = rclcpp::SensorDataQoS();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, sensor_qos,
      std::bind(&YoloAnnotatorNode::imageCallback, this, std::placeholders::_1));
    detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detections_topic_, rclcpp::QoS(10),
      std::bind(&YoloAnnotatorNode::detectionsCallback, this, std::placeholders::_1));
    if (publish_raw_) {
      annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic_, sensor_qos);
    }
    if (publish_compressed_) {
      auto compressed_qos = rclcpp::QoS(rclcpp::KeepLast(3)).reliable();
      compressed_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(compressed_topic_, compressed_qos);
    }

    last_publish_ = now();
    RCLCPP_INFO(
      get_logger(),
      "yolo_annotator_node started: image=%s detections=%s annotated=%s compressed=%s publish_hz=%.1f jpeg_quality=%d",
      image_topic_.c_str(), detections_topic_.c_str(), annotated_topic_.c_str(),
      publish_compressed_ ? compressed_topic_.c_str() : "disabled", publish_hz_, jpeg_quality_);
  }

private:
  void detectionsCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
  {
    std::vector<DetectionBox> boxes;
    boxes.reserve(msg->detections.size());
    for (const auto & det : msg->detections) {
      DetectionBox box;
      box.cx = det.bbox.center.position.x;
      box.cy = det.bbox.center.position.y;
      box.sx = det.bbox.size_x;
      box.sy = det.bbox.size_y;
      if (!det.results.empty()) {
        box.label = det.results.front().hypothesis.class_id;
        box.score = det.results.front().hypothesis.score;
      }
      boxes.push_back(std::move(box));
    }

    std::lock_guard<std::mutex> lock(mutex_);
    latest_boxes_ = std::move(boxes);
    latest_detection_stamp_ = rclcpp::Time(msg->header.stamp);
    has_detections_ = true;
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    const auto stamp_now = now();
    if (publish_hz_ > 0.0 && publish_hz_ < 29.0) {
      const double dt = (stamp_now - last_publish_).seconds();
      if (dt < (1.0 / publish_hz_)) {
        return;
      }
    }
    last_publish_ = stamp_now;

    std::vector<DetectionBox> boxes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_detections_ && (stamp_now - latest_detection_stamp_).seconds() <= max_detection_age_sec_) {
        boxes = latest_boxes_;
      }
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, msg->encoding);
    } catch (const cv_bridge::Exception & exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge conversion failed: %s", exc.what());
      return;
    }

    cv::Mat annotated = cv_ptr->image.clone();
    const bool is_rgb = msg->encoding == "rgb8";
    const cv::Scalar box_color = is_rgb ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);
    const cv::Scalar text_color = is_rgb ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
    const int width = annotated.cols;
    const int height = annotated.rows;

    for (const auto & box : boxes) {
      int x1 = static_cast<int>(std::round(box.cx - box.sx * 0.5));
      int y1 = static_cast<int>(std::round(box.cy - box.sy * 0.5));
      int x2 = static_cast<int>(std::round(box.cx + box.sx * 0.5));
      int y2 = static_cast<int>(std::round(box.cy + box.sy * 0.5));
      x1 = std::clamp(x1, 0, std::max(0, width - 1));
      y1 = std::clamp(y1, 0, std::max(0, height - 1));
      x2 = std::clamp(x2, 0, std::max(0, width - 1));
      y2 = std::clamp(y2, 0, std::max(0, height - 1));
      if (x2 <= x1 || y2 <= y1) {
        continue;
      }
      cv::rectangle(annotated, cv::Point(x1, y1), cv::Point(x2, y2), box_color, 2);
      if (draw_labels_) {
        char label[128];
        std::snprintf(label, sizeof(label), "%s %.2f", box.label.c_str(), box.score);
        cv::putText(
          annotated, label, cv::Point(x1, std::max(20, y1 + 20)),
          cv::FONT_HERSHEY_SIMPLEX, 0.55, text_color, 2);
      }
    }

    if (draw_fps_) {
      const double dt = (stamp_now - last_fps_stamp_).seconds();
      if (dt >= 1.0) {
        fps_ = frame_count_ / std::max(dt, 1e-6);
        frame_count_ = 0;
        last_fps_stamp_ = stamp_now;
      }
      ++frame_count_;
      char fps_text[64];
      std::snprintf(fps_text, sizeof(fps_text), "annotated %.1f fps", fps_);
      cv::putText(annotated, fps_text, cv::Point(20, 50), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
    }

    auto out_header = msg->header;
    if (!output_frame_id_.empty()) {
      out_header.frame_id = output_frame_id_;
    }
    auto out = cv_bridge::CvImage(out_header, msg->encoding, annotated).toImageMsg();
    if (annotated_pub_) {
      annotated_pub_->publish(*out);
    }
    if (compressed_pub_) {
      cv::Mat bgr;
      if (msg->encoding == "rgb8") {
        cv::cvtColor(annotated, bgr, cv::COLOR_RGB2BGR);
      } else {
        bgr = annotated;
      }
      std::vector<uchar> encoded;
      std::vector<int> params{
        cv::IMWRITE_JPEG_QUALITY,
        std::clamp(jpeg_quality_, 1, 100),
      };
      if (cv::imencode(".jpg", bgr, encoded, params)) {
        sensor_msgs::msg::CompressedImage compressed;
        compressed.header = out_header;
        compressed.format = "jpeg";
        compressed.data.assign(encoded.begin(), encoded.end());
        compressed_pub_->publish(compressed);
      }
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "annotator published %.1f fps with %zu boxes", fps_, boxes.size());
  }

  std::string image_topic_;
  std::string detections_topic_;
  std::string annotated_topic_;
  std::string compressed_topic_;
  std::string output_frame_id_;
  double publish_hz_{30.0};
  bool publish_raw_{true};
  bool publish_compressed_{true};
  int jpeg_quality_{80};
  double max_detection_age_sec_{0.25};
  bool draw_labels_{true};
  bool draw_fps_{true};

  std::mutex mutex_;
  std::vector<DetectionBox> latest_boxes_;
  rclcpp::Time latest_detection_stamp_{0, 0, RCL_ROS_TIME};
  bool has_detections_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub_;

  rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_fps_stamp_{0, 0, RCL_ROS_TIME};
  int frame_count_{0};
  double fps_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YoloAnnotatorNode>());
  rclcpp::shutdown();
  return 0;
}
