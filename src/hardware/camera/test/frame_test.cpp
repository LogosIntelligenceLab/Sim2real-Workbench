#include "../drivers/uvc/timestamp.hpp"
#include "../drivers/uvc/format.hpp"
#include "../drivers/sv1/initializer.hpp"
#include "frame.hpp"
#include "metadata.hpp"
#include "qos.hpp"
#include <future>
#include <iostream>

void require(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}
void test_uvc_formats() {
  using namespace camera;
  CameraOptions options;
  require(uvc::capture_format(options).fourcc == V4L2_PIX_FMT_MJPEG, "default must remain MJPEG");
  options.driver_options["pixel_format"] = "yuyv";
  Stream stream;
  stream.width = stream.height = 2;
  stream.encoding = uvc::capture_format(options).encoding;
  Frame f;
  const uint8_t data[] = {16,128,235,128,0,0, 235,128,16,128,0,0};
  require(uvc::unpack(f, stream, data, sizeof(data), 6) && f.encoding == Encoding::bgr8 &&
          f.data == std::vector<uint8_t>{0,0,0,255,255,255,255,255,255,0,0,0}, "YUYV stride or conversion");
  options.driver_options["pixel_format"] = "z16_mm";
  stream.encoding = uvc::capture_format(options).encoding;
  require(uvc::unpack(f, stream, data, sizeof(data), 6) && f.encoding == Encoding::depth_mm16 &&
          f.data == std::vector<uint8_t>{16,128,235,128,235,128,16,128}, "Z16 padding or units changed");
  require(!uvc::unpack(f, stream, data, 8, 6) && !uvc::unpack(f, stream, data, 12, 3), "short buffer or stride accepted");
}

void test_uvc() {
  test_uvc_formats();
  camera::Frame f;
  f.received_ns = 1700000000123456000LL;
  f.driver_sequence = 0;
  const int64_t driver_ns = 1000000000;
  uint32_t flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
  camera::uvc::stamp(f, flags, driver_ns, 1010000000);
  require(f.stamp_ns == f.received_ns - 10000000 && f.timestamp_source == "v4l2_monotonic", "monotonic clock conversion");
  cv::Mat pixels(8, 16, CV_8UC3, cv::Scalar(23, 90, 172));
  cv::imencode(".jpg", pixels, f.data);
  camera::Stream stream;
  stream.fps = 30; stream.pixel_format = "MJPG";
  stream.width = 16; stream.height = 8; stream.frame_id = "left_wrist_rgb_camera_optical_frame";
  auto jpeg = camera::jpeg_frame(f, stream);
  auto raw = camera::raw_frame(f, stream);
  require(jpeg.data == f.data, "JPEG passthrough changed bytes");
  camera::CameraOptions options;
  options.name = "left_wrist_rgb"; options.device = "/dev/video4";
  options.frame_id = "left_wrist_rgb_camera_optical_frame";
  camera::CameraIdentity identity{"/dev/video4", "UVC", "usb-1", "v4l2", "cpp_uvc_mjpeg", {stream}};
  camera::CameraStats stats{8, 7, 6, 1, 2, 0, 3};
  const auto metadata = camera::frame_metadata(f, options, stream, identity, "stream-1", stats, 1700000000999999999LL);
  const nlohmann::json expected = {{"device", "/dev/video4"}, {"resolved_device", "/dev/video4"},
    {"card", "UVC"}, {"bus_info", "usb-1"}, {"negotiated_fps", 30.0},
    {"device_initialization", "v4l2"}, {"pipeline", "cpp_uvc_mjpeg"},
    {"stream_id", "stream-1"}, {"sequence", f.sequence}, {"driver_sequence", *f.driver_sequence},
    {"v4l2_flags", flags}, {"v4l2_timestamp_ns", driver_ns},
    {"header_timestamp_ns", f.stamp_ns}, {"received_unix_ns", f.received_ns},
    {"timestamp_source", "v4l2_monotonic"}, {"publish_unix_ns", 1700000000999999999LL},
    {"width", 16}, {"height", 8}, {"pixel_format", "MJPG"},
    {"frame_id", options.frame_id}, {"captured", 8}, {"raw_published", 7},
    {"compressed_published", 6}, {"raw_dropped", 1}, {"compressed_dropped", 2},
    {"bad_buffers", 0}, {"driver_sequence_gaps", 3}, {"error", ""}};
  require(metadata == expected, "camera metadata fields changed");
  const auto image_qos = camera::image_qos().get_rmw_qos_profile();
  require(image_qos.depth == 2 && image_qos.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT &&
          image_qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE,
          "camera image/metadata QoS changed");
  require(raw.header == jpeg.header && raw.encoding == "bgr8" && raw.step == 48 && raw.data.size() == 384,
    "raw layout or matching timestamp lost");
  auto decoded = cv::imdecode(f.data, cv::IMREAD_COLOR);
  require(std::equal(raw.data.begin(), raw.data.end(), decoded.data), "raw differs from JPEG decode");
  bool rejected = false;
  try { stream.width = 17; camera::raw_frame(f, stream); } catch (const std::exception&) { rejected = true; }
  require(rejected, "wrong frame size accepted");
  for (auto flags : {0U, unsigned(V4L2_BUF_FLAG_TIMESTAMP_COPY)}) {
    camera::uvc::stamp(f, flags, driver_ns, 1010000000);
    require(f.stamp_ns == f.received_ns && f.timestamp_source == "host_capture_return", "unknown clock not rejected");
  }
  camera::uvc::stamp(f, flags, driver_ns, 999000000);
  require(f.stamp_ns == f.received_ns, "future timestamp not rejected");
  camera::uvc::stamp(f, flags, driver_ns, 9000000000);
  require(f.stamp_ns == f.received_ns, "stale timestamp not rejected");
}

void test_packed() {
  camera::Stream options;
  options.width = 12; options.height = 8;
  camera::Frame frame;
  options.encoding = frame.encoding = camera::Encoding::rgb8;
  for (int i = 0; i < 96; ++i) frame.data.insert(frame.data.end(), {10, 20, 30});
  auto rgb = camera::raw_frame(frame, options);
  auto jpeg = camera::jpeg_frame(frame, options);
  auto decoded = cv::imdecode(jpeg.data, cv::IMREAD_COLOR);
  require(rgb.data[0] == 30 && rgb.data[2] == 10 && rgb.header == jpeg.header, "RGB8 did not convert to BGR8");
  require(decoded.cols == 12 && decoded.rows == 8 && decoded.at<cv::Vec3b>(0, 0)[0] > 25, "RGB8 JPEG conversion failed");
  options.encoding = frame.encoding = camera::Encoding::bgr8;
  require(camera::raw_frame(frame, options).data == frame.data, "BGR8 changed on raw output");
  frame.data.pop_back();
  bool rejected = false;
  try { camera::validate_frame(frame, options); } catch (const std::exception&) { rejected = true; }
  require(rejected, "truncated packed frame accepted");
}

void test_multistream() {
  using camera::Encoding;
  auto rejects = [](auto action) {
    try { action(); } catch (const std::exception&) { return true; }
    return false;
  };
  camera::CameraOptions options;
  options.name = "bench";
  std::vector<camera::Stream> streams;
  auto prepare = [&] { camera::prepare_streams(streams, options); };
  require(rejects(prepare), "empty stream list accepted");
  streams.push_back({"depth", 3, 2, 20, Encoding::depth_m32, "F32", {}, {}});
  prepare();
  require(streams.front().frame_id == "bench_depth_camera_optical_frame", "wrong default frame");
  streams.push_back(streams.front());
  require(rejects(prepare), "duplicate stream accepted");
  streams.back().name = "bad/name";
  require(rejects(prepare), "invalid stream name accepted");
  streams.back().name = "ir";
  streams.back().calibration = camera::Calibration{};
  require(rejects(prepare), "zero focal length accepted");
  for (auto encoding : {Encoding::depth_m32, Encoding::depth_mm16, Encoding::mono8, Encoding::mono16}) {
    auto s = streams.front();
    camera::Frame f;
    f.stream = s.name;
    s.encoding = f.encoding = encoding;
    auto spec = camera::layout(encoding);
    f.data.assign(6 * spec.bytes, 0xab);
    auto raw = camera::raw_frame(f, s);
    require(raw.data == f.data && !raw.is_bigendian && raw.step == 3 * spec.bytes, "raw pixels changed");
    require(rejects([&] { camera::jpeg_frame(f, s); }), "noncolor frame encoded as JPEG");
    f.data.pop_back();
    require(rejects([&] { camera::validate_frame(f, s); }), "truncated frame accepted");
    f.data.push_back(0);
    f.encoding = Encoding::rgb8;
    require(rejects([&] { camera::validate_frame(f, s); }), "wrong encoding accepted");
  }
}

int main() {
  try {
    cv::setNumThreads(1);
    test_uvc();
    test_packed();
    test_multistream();
    cv::Mat pixels(8, 16, CV_8UC3, cv::Scalar(23, 90, 172));
    // Non-contiguous/cropped matrices must preserve row layout.
    pixels = pixels(cv::Rect(1, 0, 13, 8));
    camera::Frame f;
    f.stamp_ns = 1700000000123456000;
    const auto header = camera::image_header(f, "head_rgb_stereo_frame");
    const auto raw = camera::raw_image(pixels, header);
    require(raw.header == header, "raw header lost");
    require(raw.header.stamp.sec == 1700000000 && raw.header.stamp.nanosec == 123456000, "nanosecond stamp lost");
    require(raw.encoding == "bgr8" && raw.step == 39 && raw.data.size() == 312, "raw layout changed");
    for (size_t i = 0; i < raw.data.size(); ++i)
      require(raw.data[i] == (i % 3 == 0 ? 23 : i % 3 == 1 ? 90 : 172), "raw pixels changed");
    camera::LatestFrame<camera::Frame> pending;
    f.sequence = 1; pending.put(f);
    f.sequence = 2; pending.put(f);
    require(pending.dropped() == 1 && pending.take()->sequence == 2, "backlog is not bounded/latest");
    auto waiter = std::async(std::launch::async, [&] { return pending.take(); });
    pending.close();
    require(waiter.wait_for(std::chrono::seconds(1)) == std::future_status::ready && !waiter.get(),
      "shutdown did not unblock publisher");
    pending.put(f);
    require(!pending.take(), "closed queue accepted a frame");
    std::atomic<bool> stopping{false};
    camera::initialize_device({"/bin/true"}, stopping);
    for (const auto& args : std::vector<std::vector<std::string>>{
        {"/bin/false"}, {"/does-not-exist/camera-helper"}, {"/bin/sleep", "5"}}) {
      bool failed = false;
      try { camera::initialize_device(args, stopping, std::chrono::milliseconds(40)); }
      catch (const std::exception&) { failed = true; }
      require(failed, "failed/missing/timed-out initializer accepted");
    }
    stopping = true;
    bool cancelled = false;
    try { camera::initialize_device({"/bin/sleep", "5"}, stopping); }
    catch (const std::exception&) { cancelled = true; }
    require(cancelled, "shutdown did not cancel initializer");
    int status = 0;
    require(waitpid(-1, &status, WNOHANG) == -1 && errno == ECHILD, "initializer child not reaped");
    std::cout << "camera frame, JPEG, timestamp, backlog and shutdown checks passed\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
