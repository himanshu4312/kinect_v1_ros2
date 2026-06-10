#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <libfreenect.h>
#include <thread>
#include <cstring>
#include <limits>
#include <mutex>

class KinectNode : public rclcpp::Node
{
public:
  KinectNode()
  : Node("kinect_node")
  {
    RCLCPP_INFO(this->get_logger(), "Starting Kinect v1 ROS2 node");

    // Depth publishers
    depth_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/kinect/depth/image_raw", 10);
    pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/kinect/points", 10);

    // RGB publishers
    rgb_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/kinect/rgb/image_raw", 10);
    rgb_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/kinect/rgb/camera_info", 10);

    init_kinect();
    freenect_thread_ = std::thread(&KinectNode::freenect_loop, this);
  }

  ~KinectNode()
  {
    freenect_stop_depth(f_dev_);
    freenect_stop_video(f_dev_);
    freenect_close_device(f_dev_);
    freenect_shutdown(f_ctx_);
    freenect_thread_.join();
  }

private:

  void init_kinect()
  {
    if (freenect_init(&f_ctx_, nullptr) < 0)
    {
      RCLCPP_FATAL(this->get_logger(), "freenect_init() failed");
      rclcpp::shutdown();
      return;
    }

    freenect_set_log_level(f_ctx_, FREENECT_LOG_INFO);

    if (freenect_num_devices(f_ctx_) < 1)
    {
      RCLCPP_FATAL(this->get_logger(), "No Kinect devices found");
      rclcpp::shutdown();
      return;
    }

    if (freenect_open_device(f_ctx_, &f_dev_, 0) < 0)
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to open Kinect");
      rclcpp::shutdown();
      return;
    }

    freenect_set_user(f_dev_, this);

    // --- Depth stream setup ---
    freenect_set_depth_mode(
      f_dev_,
      freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_11BIT));
    freenect_set_depth_callback(f_dev_, depth_callback);
    freenect_start_depth(f_dev_);
    RCLCPP_INFO(this->get_logger(), "Kinect depth stream started");

    // --- RGB stream setup ---
    freenect_set_video_mode(
      f_dev_,
      freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB));
    freenect_set_video_callback(f_dev_, video_callback);
    freenect_start_video(f_dev_);
    RCLCPP_INFO(this->get_logger(), "Kinect RGB stream started");
  }

  /* ---------- Depth Callback ----------*/
  static void depth_callback(
    freenect_device* dev,
    void* depth,
    uint32_t /*timestamp*/)
  {
    auto* node = static_cast<KinectNode*>(freenect_get_user(dev));
    node->publish_depth(reinterpret_cast<uint16_t*>(depth));
  }

  void publish_depth(uint16_t* depth)
  {
    {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      depth_buf_.assign(depth, depth + (640 * 480));
    }

    // ---------- Publish Depth Image ---------- //
    sensor_msgs::msg::Image img;
    img.header.stamp = this->now();
    img.header.frame_id = "camera_depth_optical_frame";
    img.height = 480;
    img.width  = 640;
    img.encoding = "16UC1";
    img.step = img.width * sizeof(uint16_t);
    img.data.resize(img.height * img.step);
    std::memcpy(img.data.data(), depth, img.data.size());
    depth_pub_->publish(img);

    // ---------- Publish PointCloud ----------
    publish_pointcloud(depth);
  }

  /* ---------- RGB Callback ---------- */
  static void video_callback(
    freenect_device* dev,
    void* rgb,
    uint32_t /*timestamp*/)
  {
    auto* node = static_cast<KinectNode*>(freenect_get_user(dev));
    node->publish_rgb(reinterpret_cast<uint8_t*>(rgb));
  }

  void publish_rgb(uint8_t* rgb)
  {
    auto stamp = this->now(); 
    {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      rgb_buf_.assign(rgb, rgb + (640 * 480 * 3));
    }


    // ---------- Publish RGB Image ---------- //
    sensor_msgs::msg::Image img;
    img.header.stamp    = stamp;
    //img.header.frame_id = "kinect_rgb_frame";
    img.header.frame_id = "camera_rgb_optical_frame";
    img.height   = 480;
    img.width    = 640;
    img.encoding = "rgb8";
    img.step     = img.width * 3;
    img.data.resize(img.height * img.step);
    std::memcpy(img.data.data(), rgb, img.data.size());
    rgb_pub_->publish(img);

    // ---------- Publish CameraInfo ---------- //

    sensor_msgs::msg::CameraInfo ci;
    ci.header = img.header;
    //ci.header.frame_id  = "camera_rgb_optical_frame";
    ci.width  = 640;
    ci.height = 480;

    ci.distortion_model = "plumb_bob";
    ci.d = {0.0, 0.0, 0.0, 0.0, 0.0};

    ci.k = {
      525.0,   0.0, 319.5,
        0.0, 525.0, 239.5,
        0.0,   0.0,   1.0
    };

    // R = identity (rectification matrix, monocular)
    ci.r = {1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0};

    // P = projection matrix (3×4), same as K with a zero column
    ci.p = {
      525.0,   0.0, 319.5, 0.0,
        0.0, 525.0, 239.5, 0.0,
        0.0,   0.0,   1.0, 0.0
    };

    rgb_info_pub_->publish(ci);
  }

  /* ---------- PointCloud (XYZRGB) ---------- */
  void publish_pointcloud(uint16_t* depth)
  {
    const int   width  = 640;
    const int   height = 480;
    const float fx = 525.0f;
    const float fy = 525.0f;
    const float cx = 319.5f;
    const float cy = 239.5f;

    std::vector<uint8_t> rgb_snap;
    {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      rgb_snap = rgb_buf_;   
    }
    const bool has_rgb = (static_cast<int>(rgb_snap.size()) == width * height * 3);

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp    = last_depth_stamp_;  
    cloud.header.frame_id = "camera_depth_optical_frame";
    cloud.height   = 1;          
    cloud.is_dense = false;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    if (has_rgb)
      modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    else
      modifier.setPointCloud2FieldsByString(1, "xyz");

    modifier.resize(width * height);

    sensor_msgs::PointCloud2Iterator<float>   iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float>   iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float>   iter_z(cloud, "z");

    std::unique_ptr<sensor_msgs::PointCloud2Iterator<uint8_t>> iter_r, iter_g, iter_b;
    if (has_rgb)
    {
      iter_r = std::make_unique<sensor_msgs::PointCloud2Iterator<uint8_t>>(cloud, "r");
      iter_g = std::make_unique<sensor_msgs::PointCloud2Iterator<uint8_t>>(cloud, "g");
      iter_b = std::make_unique<sensor_msgs::PointCloud2Iterator<uint8_t>>(cloud, "b");
    }

    size_t valid_points = 0;

    for (int v = 0; v < height; ++v)
    {
      for (int u = 0; u < width; ++u)
      {
        uint16_t d = depth[v * width + u];

        if (d < 500 || d > 4000)
          continue;

        float x = 1.0f / (d * -0.0030711016f + 3.3309495161f);
        float y = (u - cx) * x / fx;  // horizontal
        float z = -(v - cy) * x / fy; // vertical


        *iter_x = x;
        *iter_y = y;
        *iter_z = z;

        if (has_rgb)
        {
          int idx = (v * width + u) * 3;
          **iter_r = rgb_snap[idx + 0];
          **iter_g = rgb_snap[idx + 1];
          **iter_b = rgb_snap[idx + 2];
          ++(*iter_r);
          ++(*iter_g);
          ++(*iter_b);
        }

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++valid_points;
      }
    }

    modifier.resize(valid_points);
    cloud.width = static_cast<uint32_t>(valid_points);
    pc_pub_->publish(cloud);
  }

  /* ---------- Freenect Loop ---------- */
  void freenect_loop()
  {
    while (rclcpp::ok())
    {
      if (freenect_process_events(f_ctx_) < 0)
      {
        RCLCPP_ERROR(this->get_logger(), "freenect_process_events failed");
        break;
      }
    }
  }

  /* ---------- Members ---------- */

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       rgb_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr  rgb_info_pub_;
  rclcpp::Time last_depth_stamp_;
  // Freenect handles
  freenect_context* f_ctx_{nullptr};
  freenect_device*  f_dev_{nullptr};
  std::thread       freenect_thread_;

  std::mutex             rgb_mutex_;
  std::vector<uint8_t>   rgb_buf_;           
  std::vector<uint16_t>  depth_buf_;         
};

/* ---------- main ---------- */
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KinectNode>());
  rclcpp::shutdown();
  return 0;
}